#!/usr/bin/env python3
"""Stage 0 offline rosbag2 audit for the three sensor topics (no DDS/robot)."""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

NS = 1_000_000_000
EXPECTED = {
    "/camera/cam1/image_raw": ("sensor_msgs/msg/Image", "front_cam"),
    "/camera/sync/cam2/image_raw": ("sensor_msgs/msg/Image", "rear_cam"),
    "/imu/data": ("sensor_msgs/msg/Imu", "imu760"),
}


def _rate(samples: int, first_ns: int | None, last_ns: int | None) -> float | None:
    if samples < 2 or first_ns is None or last_ns is None or last_ns <= first_ns:
        return None
    return (samples - 1) * NS / (last_ns - first_ns)


def _seconds(ns: int, samples: int) -> float | None:
    return ns / NS if samples else None


@dataclass
class TopicAudit:
    expected_type: str
    expected_frame: str
    count: int = 0
    wrong_type: int = 0
    wrong_frame: int = 0
    header_regressions: int = 0
    receive_regressions: int = 0
    frame_ids: dict[str, int] = field(default_factory=dict)
    header_gap_samples: int = 0
    receive_gap_samples: int = 0
    header_samples: int = 0
    receive_samples: int = 0
    first_header_ns: int | None = None
    last_header_ns: int | None = None
    previous_header_ns: int | None = None
    first_receive_ns: int | None = None
    last_receive_ns: int | None = None
    previous_receive_ns: int | None = None
    worst_header_gap_ns: int = 0
    worst_receive_gap_ns: int = 0

    def add(
        self, *, type_ok: bool, frame_id: str, header_ns: int | None, receive_ns: int | None
    ) -> None:
        self.count += 1
        if receive_ns is not None:
            if self.first_receive_ns is None:
                self.first_receive_ns = self.last_receive_ns = receive_ns
            else:
                if receive_ns >= self.previous_receive_ns:
                    self.worst_receive_gap_ns = max(
                        self.worst_receive_gap_ns, receive_ns - self.previous_receive_ns
                    )
                    self.receive_gap_samples += 1
                else:
                    self.receive_regressions += 1
                self.last_receive_ns = receive_ns
            self.previous_receive_ns = receive_ns
            self.receive_samples += 1
        if not type_ok:
            self.wrong_type += 1
            return
        self.frame_ids[frame_id] = self.frame_ids.get(frame_id, 0) + 1
        if frame_id != self.expected_frame:
            self.wrong_frame += 1
        if header_ns is None:
            return
        if self.first_header_ns is None:
            self.first_header_ns = self.last_header_ns = header_ns
        else:
            if header_ns <= self.previous_header_ns:
                self.header_regressions += 1
            else:
                self.worst_header_gap_ns = max(
                    self.worst_header_gap_ns, header_ns - self.previous_header_ns
                )
                self.header_gap_samples += 1
            self.last_header_ns = header_ns
        self.previous_header_ns = header_ns
        self.header_samples += 1

    def report(self) -> dict:
        header_gap = _seconds(self.worst_header_gap_ns, self.header_gap_samples)
        receive_gap = _seconds(self.worst_receive_gap_ns, self.receive_gap_samples)
        gaps = [gap for gap in (header_gap, receive_gap) if gap is not None]
        missing = self.count == 0
        return {
            "count": self.count,
            "expected_type": self.expected_type,
            "expected_frame": self.expected_frame,
            "header_rate_hz": _rate(self.header_samples, self.first_header_ns, self.last_header_ns),
            "receive_rate_hz": _rate(
                self.receive_samples, self.first_receive_ns, self.last_receive_ns
            ),
            "worst_gap_s": max(gaps) if gaps else None,
            "worst_header_gap_s": header_gap,
            "worst_receive_gap_s": receive_gap,
            "header_regressions": self.header_regressions,
            "receive_regressions": self.receive_regressions,
            "frame_ids": dict(sorted(self.frame_ids.items())),
            "failures": {
                "missing": missing,
                "wrong_type": self.wrong_type,
                "wrong_frame": self.wrong_frame,
            },
        }


def new_audits() -> dict[str, TopicAudit]:
    return {topic: TopicAudit(kind, frame) for topic, (kind, frame) in EXPECTED.items()}


def build_report(
    audits: dict[str, TopicAudit], directory: str = "", bag_types: dict[str, str] | None = None
) -> dict:
    bag_types = bag_types or {}
    topics = {}
    ok = set(audits) == set(EXPECTED)
    for name, audit in audits.items():
        entry = audit.report()
        entry["bag_type"] = bag_types.get(name)
        failures = entry["failures"]
        ok = (
            ok
            and not any(failures.values())
            and not audit.header_regressions
            and not audit.receive_regressions
            and audit.header_samples == audit.count
            and audit.receive_samples == audit.count
            and entry["header_rate_hz"] is not None
            and entry["receive_rate_hz"] is not None
        )
        topics[name] = entry
    return {"directory": str(directory), "ok": ok, "topics": topics}


def read_bag(directory: str) -> tuple[dict[str, TopicAudit], dict[str, str]]:
    """Lazily import ROS; stream the bag without DDS."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    directory = Path(directory)
    if not (directory / "metadata.yaml").is_file():
        raise ValueError("missing rosbag2 metadata")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(directory), storage_id=""),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    bag_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    classes = {topic: get_message(kind) for topic, (kind, _) in EXPECTED.items()}
    audits = new_audits()
    while reader.has_next():
        topic, data, receive_ns = reader.read_next()
        if topic not in audits:
            continue
        audit = audits[topic]
        if bag_types.get(topic) != audit.expected_type:
            audit.add(type_ok=False, frame_id="", header_ns=None, receive_ns=receive_ns)
            continue
        header = deserialize_message(data, classes[topic]).header
        stamp_ns = header.stamp.sec * NS + header.stamp.nanosec
        audit.add(type_ok=True, frame_id=header.frame_id, header_ns=stamp_ns, receive_ns=receive_ns)
    return audits, bag_types


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(f"usage: {Path(sys.argv[0]).name} DIRECTORY", file=sys.stderr)
        return 2
    try:
        audits, bag_types = read_bag(argv[0])
    except (RuntimeError, OSError, ValueError, ImportError) as exc:
        print(json.dumps({"error": str(exc)}))
        return 2
    report = build_report(audits, bag_types=bag_types)
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
