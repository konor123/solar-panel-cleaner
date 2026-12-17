"""Audit a single monotonic-clock interval of downward ToF acquisitions."""

import argparse
from collections.abc import Iterable, Iterator
import csv
from dataclasses import asdict, dataclass
import json
import sys

from .safety_gate import DOWNWARD_CHANNELS, TOF_DIAGNOSTIC_CAP_MS

MIN_DURATION_NS = 1800 * 1_000_000_000
_COLUMNS = ["channel", "seq", "acq_ns", "received_ns", "status"]


@dataclass
class ChannelStats:
    samples: int = 0
    missing: int = 0
    sequence_errors: int = 0
    acquisition_errors: int = 0
    deadline_misses: int = 0
    max_age_ns: int = 0

    def record_age(self, age_ns: int, deadline_ns: int) -> None:
        self.max_age_ns = max(self.max_age_ns, age_ns)
        if age_ns > deadline_ns:
            self.deadline_misses += 1

    @property
    def valid(self) -> bool:
        return self.samples > 0 and not (
            self.missing or self.sequence_errors or self.acquisition_errors or self.deadline_misses
        )


@dataclass
class AuditReport:
    duration_ns: int
    deadline_ms: int
    channels: dict[str, ChannelStats]

    @property
    def passed(self) -> bool:
        return self.duration_ns >= MIN_DURATION_NS and all(
            channel.valid for channel in self.channels.values()
        )


def _uint(value: int, bits: int) -> bool:
    return type(value) is int and 0 <= value < 1 << bits


def audit_tof(
    samples: Iterable[tuple[str, int, int, int]],
    *,
    start_ns: int,
    end_ns: int,
    deadline_ms: int,
) -> AuditReport:
    """Check valid acquisitions in receive order, including both recording edges."""
    if not _uint(start_ns, 64) or not _uint(end_ns, 64) or start_ns >= end_ns:
        raise ValueError("invalid recording interval")
    if type(deadline_ms) is not int or not 1 <= deadline_ms <= TOF_DIAGNOSTIC_CAP_MS:
        raise ValueError(f"deadline must be 1–{TOF_DIAGNOSTIC_CAP_MS} ms")

    deadline_ns = deadline_ms * 1_000_000
    channels = {name: ChannelStats() for name in DOWNWARD_CHANNELS}
    previous: dict[str, tuple[int, int]] = {}
    last_rx = start_ns
    for i, (name, seq, acq, rx) in enumerate(samples, 1):
        if name not in channels or not _uint(seq, 32):
            raise ValueError(f"sample {i}: invalid channel or sequence")
        if not (_uint(acq, 64) and _uint(rx, 64) and start_ns <= acq <= rx <= end_ns):
            raise ValueError(f"sample {i}: invalid acquisition or receipt time")
        if rx < last_rx:
            raise ValueError(f"sample {i}: receive time regressed")
        last_rx = rx
        stats = channels[name]
        stats.samples += 1
        prev_acq = start_ns
        if name in previous:
            prev_seq, prev_acq = previous[name]
            if seq <= prev_seq:
                stats.sequence_errors += 1
            else:
                stats.missing += seq - prev_seq - 1
            if acq <= prev_acq:
                stats.acquisition_errors += 1

        # The old sample remains in use until its replacement actually arrives.
        stats.record_age(rx - prev_acq, deadline_ns)
        previous[name] = seq, acq

    for name, stats in channels.items():
        last_acq = previous[name][1] if name in previous else start_ns
        stats.record_age(end_ns - last_acq, deadline_ns)
    return AuditReport(end_ns - start_ns, deadline_ms, channels)


def _read_csv(lines: Iterable[str]) -> Iterator[tuple[str, int, int, int]]:
    rows = csv.reader(lines, strict=True)
    if next(rows, None) != _COLUMNS:
        raise ValueError("expected CSV header " + ",".join(_COLUMNS))
    for row in rows:
        if len(row) != 5 or not all(s.isascii() and s.isdecimal() for s in row[1:]):
            raise ValueError(f"invalid CSV row at line {rows.line_num}")
        if row[4] != "0":
            raise ValueError(f"non-OK ToF status at line {rows.line_num}")
        yield row[0], int(row[1]), int(row[2]), int(row[3])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start-ns", type=int, required=True)
    parser.add_argument("--end-ns", type=int, required=True)
    parser.add_argument("--deadline-ms", type=int, required=True)
    args = parser.parse_args()
    try:
        report = audit_tof(_read_csv(sys.stdin), **vars(args))
    except (ValueError, csv.Error) as error:
        parser.error(str(error))
    print(json.dumps({"passed": report.passed, **asdict(report)}))
    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
