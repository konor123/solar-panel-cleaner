"""Offline camera saturation audit for SPC section 2.5."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

FIELDS = (
    "camera",
    "exposure_ns",
    "done_ns",
    "valid",
    "throttled",
    "safety_miss",
    "temperature_c",
)
CAMERAS = ("front", "rear")
MIN_DURATION_NS = 30 * 60 * 1_000_000_000
LATENCY_LIMIT_NS = {10: 80_000_000, 15: 55_000_000}
NS_PER_S = 1_000_000_000
NS_PER_MS = 1_000_000
MAX_NS = (1 << 63) - 1

_INT_RE = re.compile(r"[0-9]+")
_FLAG_RE = re.compile(r"[01]")
_NUMBER_RE = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")


class InputError(ValueError):
    """Malformed arguments or CSV input."""


@dataclass(frozen=True)
class Frame:
    camera: str
    exposure_ns: int
    done_ns: int
    valid: int
    throttled: int
    safety_miss: int
    temperature_c: float


def _parse_ns(text: str, where: str) -> int:
    if not _INT_RE.fullmatch(text):
        raise InputError(f"{where}: expected a non-negative integer nanosecond timestamp")
    try:
        value = int(text)
    except ValueError as exc:
        raise InputError(f"{where}: timestamp is too large") from exc
    if value > MAX_NS:
        raise InputError(f"{where}: timestamp exceeds signed 64-bit nanoseconds")
    return value


def _parse_flag(text: str, where: str) -> int:
    if not _FLAG_RE.fullmatch(text):
        raise InputError(f"{where}: expected 0 or 1")
    return int(text)


def _parse_temperature(text: str, where: str) -> float:
    if not _NUMBER_RE.fullmatch(text):
        raise InputError(f"{where}: expected a finite decimal number")
    value = float(text)
    if not math.isfinite(value):
        raise InputError(f"{where}: temperature must be finite")
    return value


def load_frames(path: str | Path) -> list[Frame]:
    """Read and strictly validate every CSV row, including rows outside the audit interval."""
    frames: list[Frame] = []
    last_exposure: dict[str, int] = {}

    try:
        with Path(path).open("r", encoding="utf-8", newline="") as handle:
            reader = csv.reader(handle, strict=True)
            try:
                header = next(reader)
            except StopIteration as exc:
                raise InputError("CSV is empty; missing header") from exc
            if tuple(header) != FIELDS:
                raise InputError("CSV header must be exactly: " + ",".join(FIELDS))

            for line_no, row in enumerate(reader, start=2):
                if len(row) != len(FIELDS):
                    raise InputError(
                        f"line {line_no}: expected {len(FIELDS)} fields, got {len(row)}"
                    )
                camera, exposure_s, done_s, valid_s, throttled_s, miss_s, temp_s = row
                if camera not in CAMERAS:
                    raise InputError(f"line {line_no}: camera must be 'front' or 'rear'")
                exposure_ns = _parse_ns(exposure_s, f"line {line_no} exposure_ns")
                done_ns = _parse_ns(done_s, f"line {line_no} done_ns")
                if done_ns < exposure_ns:
                    raise InputError(f"line {line_no}: done_ns precedes exposure_ns")
                valid = _parse_flag(valid_s, f"line {line_no} valid")
                throttled = _parse_flag(throttled_s, f"line {line_no} throttled")
                safety_miss = _parse_flag(miss_s, f"line {line_no} safety_miss")
                temperature_c = _parse_temperature(temp_s, f"line {line_no} temperature_c")

                previous = last_exposure.get(camera)
                if previous is not None and exposure_ns <= previous:
                    reason = "duplicate" if exposure_ns == previous else "non-monotonic"
                    raise InputError(f"line {line_no}: {reason} exposure_ns for {camera}")
                last_exposure[camera] = exposure_ns

                frames.append(
                    Frame(
                        camera=camera,
                        exposure_ns=exposure_ns,
                        done_ns=done_ns,
                        valid=valid,
                        throttled=throttled,
                        safety_miss=safety_miss,
                        temperature_c=temperature_c,
                    )
                )
    except InputError:
        raise
    except OSError as exc:
        raise InputError(f"cannot read CSV: {exc}") from exc
    except UnicodeDecodeError as exc:
        raise InputError(f"CSV is not valid UTF-8: {exc}") from exc
    except csv.Error as exc:
        raise InputError(f"malformed CSV: {exc}") from exc

    return frames


def _camera_report(
    frames: Iterable[Frame],
    start_ns: int,
    end_ns: int,
    hz: int,
) -> dict[str, object]:
    duration_ns = end_ns - start_ns
    required_valid_frames = (hz * duration_ns + NS_PER_S - 1) // NS_PER_S
    limit_ns = LATENCY_LIMIT_NS[hz]

    valid_exposures: list[int] = []
    latencies: list[int] = []
    temperatures: list[float] = []
    throttles = 0
    safety_misses = 0

    for frame in frames:
        if not (start_ns <= frame.exposure_ns < end_ns):
            continue
        temperatures.append(frame.temperature_c)
        throttles += frame.throttled
        safety_misses += frame.safety_miss
        if frame.valid:
            valid_exposures.append(frame.exposure_ns)
            latencies.append(frame.done_ns - frame.exposure_ns)

    valid_count = len(valid_exposures)
    rate_ok = valid_count >= required_valid_frames

    latencies.sort()
    if latencies:
        rank = (95 * len(latencies) + 99) // 100
        p95_ns: int | None = latencies[rank - 1]
        latency_ok = p95_ns <= limit_ns
    else:
        p95_ns = None
        latency_ok = False

    if valid_exposures:
        worst_gap_ns = valid_exposures[0] - start_ns
        previous = valid_exposures[0]
        for exposure_ns in valid_exposures[1:]:
            worst_gap_ns = max(worst_gap_ns, exposure_ns - previous)
            previous = exposure_ns
        worst_gap_ns = max(worst_gap_ns, end_ns - valid_exposures[-1])
    else:
        worst_gap_ns = duration_ns

    events_ok = throttles == 0 and safety_misses == 0
    passed = rate_ok and latency_ok and events_ok
    return {
        "passed": passed,
        "valid_frames": valid_count,
        "required_valid_frames": required_valid_frames,
        "effective_valid_rate_hz": valid_count * NS_PER_S / duration_ns,
        "rate_ok": rate_ok,
        "p95_latency_ms": None if p95_ns is None else p95_ns / NS_PER_MS,
        "latency_limit_ms": limit_ns / NS_PER_MS,
        "latency_ok": latency_ok,
        "throttle_count": throttles,
        "safety_miss_count": safety_misses,
        "zero_throttle_and_miss_ok": events_ok,
        "min_temperature_c": min(temperatures) if temperatures else None,
        "max_temperature_c": max(temperatures) if temperatures else None,
        "worst_valid_gap_ms": worst_gap_ns / NS_PER_MS,
    }


def evaluate(
    frames: Sequence[Frame],
    start_ns: int,
    end_ns: int,
    hz: int,
) -> dict[str, object]:
    if hz not in LATENCY_LIMIT_NS:
        raise InputError("hz must be 10 or 15")
    if start_ns < 0 or end_ns > MAX_NS or end_ns <= start_ns:
        raise InputError("interval requires 0 <= start_ns < end_ns <= 2**63-1")

    duration_ns = end_ns - start_ns
    duration_ok = duration_ns >= MIN_DURATION_NS

    cameras = {
        camera: _camera_report(
            (frame for frame in frames if frame.camera == camera),
            start_ns,
            end_ns,
            hz,
        )
        for camera in CAMERAS
    }
    passed = duration_ok and all(camera["passed"] for camera in cameras.values())
    return {
        "passed": passed,
        "hz": hz,
        "latency_limit_ms": LATENCY_LIMIT_NS[hz] / NS_PER_MS,
        "interval": {
            "start_ns": start_ns,
            "end_ns": end_ns,
            "duration_s": duration_ns / NS_PER_S,
            "required_duration_s": MIN_DURATION_NS / NS_PER_S,
            "duration_ok": duration_ok,
        },
        "cameras": cameras,
    }


def audit_csv(path: str | Path, start_ns: int, end_ns: int, hz: int) -> dict[str, object]:
    if hz not in LATENCY_LIMIT_NS:
        raise InputError("hz must be 10 or 15")
    if start_ns < 0 or end_ns > MAX_NS or end_ns <= start_ns:
        raise InputError("interval requires 0 <= start_ns < end_ns <= 2**63-1")
    return evaluate(load_frames(path), start_ns, end_ns, hz)


class _ArgumentParser(argparse.ArgumentParser):
    def error(self, message: str) -> None:
        raise ValueError(message)


def _arg_ns(text: str) -> int:
    try:
        return _parse_ns(text, "argument")
    except InputError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def _build_parser() -> argparse.ArgumentParser:
    parser = _ArgumentParser(
        description="Audit an offline camera saturation CSV.",
        epilog="Frames are selected by exposure_ns in the half-open interval [start_ns, end_ns).",
    )
    parser.add_argument("csv_path", help="CSV with the camera saturation schema")
    parser.add_argument("--start-ns", required=True, type=_arg_ns, help="inclusive interval start")
    parser.add_argument("--end-ns", required=True, type=_arg_ns, help="exclusive interval end")
    parser.add_argument("--hz", required=True, type=int, choices=(10, 15))
    return parser


def _print_error(message: str) -> int:
    print(json.dumps({"status": "error", "error": message}, indent=2))
    return 2


def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    try:
        args = parser.parse_args(argv)
    except ValueError as exc:
        return _print_error(f"invalid arguments: {exc}")

    try:
        report = audit_csv(args.csv_path, args.start_ns, args.end_ns, args.hz)
    except InputError as exc:
        return _print_error(str(exc))

    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
