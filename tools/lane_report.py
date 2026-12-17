#!/usr/bin/env python3
"""Audit lane traverses from a strict CSV file and emit a JSON report."""

import argparse
import csv
from collections import Counter
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re
import sys

from spc_control.lane_audit import TraverseMeasurements, audit_traverse

HEADER = "run,direction,tool_error_m,yaw_error_deg,trim_ratio,crab_deg,safety_trip".split(",")
MIN_ACCEPTED = 5
_NUMBER = re.compile(
    r"[+-]?(?:(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?|inf(?:inity)?|nan)",
    re.IGNORECASE,
)


@dataclass
class RunGroup:
    run: str
    direction: str
    rows: list[tuple[float, float, float, float, bool]] = field(default_factory=list)
    reasons: list[str] = field(default_factory=list)


def _number(text: str, line: int, column: str) -> float:
    if not _NUMBER.fullmatch(text):
        raise ValueError(f"line {line}: invalid {column}")
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"line {line}: non-finite {column}")
    return value


def read_groups(path: Path) -> list[RunGroup]:
    groups: list[RunGroup] = []
    current: RunGroup | None = None
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle, strict=True)
        try:
            header = next(reader)
        except StopIteration:
            raise ValueError("empty CSV") from None
        if header != HEADER:
            raise ValueError("header must be " + ",".join(HEADER))
        for line, row in enumerate(reader, start=2):
            if len(row) != len(HEADER):
                raise ValueError(f"line {line}: expected {len(HEADER)} columns")
            run, direction, tool, yaw, trim, crab, trip = row
            if not run or run.strip() != run:
                raise ValueError(f"line {line}: invalid run")
            if direction not in ("+X", "-X"):
                raise ValueError(f"line {line}: invalid direction")
            if trip not in ("0", "1"):
                raise ValueError(f"line {line}: invalid safety_trip")
            values = (_number(tool, line, "tool_error_m"),
                      _number(yaw, line, "yaw_error_deg"),
                      _number(trim, line, "trim_ratio"),
                      _number(crab, line, "crab_deg"))
            if current is None or run != current.run:
                current = RunGroup(run, direction)
                groups.append(current)
            if direction != current.direction and "MIXED_DIRECTION" not in current.reasons:
                current.reasons.append("MIXED_DIRECTION")
            current.rows.append((*values, trip == "1"))
    counts = Counter(group.run for group in groups)
    for group in groups:
        if counts[group.run] > 1:
            group.reasons.append("REPEATED_RUN_ID")
    return groups


def audit_group(group: RunGroup, spacing_m: float) -> dict:
    tool, yaw, trim, crab, trips = zip(*group.rows)
    audit = audit_traverse(
        TraverseMeasurements(tool, yaw, trim, crab, spacing_m, any(trips))
    )
    metrics = asdict(audit)
    for name, value in metrics.items():
        if isinstance(value, float) and not math.isfinite(value):
            metrics[name] = None
    return {
        **metrics,
        "run": group.run,
        "direction": group.direction,
        "samples": len(group.rows),
        "accepted": not group.reasons and audit.accepted,
        "reasons": [*group.reasons, *audit.reasons],
    }


def summarize(runs: list[dict]) -> dict:
    accepted = {
        direction: sum(run["accepted"] and run["direction"] == direction for run in runs)
        for direction in ("+X", "-X")
    }
    rejected = sum(not run["accepted"] for run in runs)
    reasons = [
        f"INSUFFICIENT_ACCEPTED_{direction}"
        for direction in ("+X", "-X")
        if accepted[direction] < MIN_ACCEPTED
    ]
    if rejected:
        reasons.append("REJECTED_RUNS")
    return {
        "accepted_by_direction": accepted,
        "rejected": rejected,
        "min_accepted_per_direction": MIN_ACCEPTED,
        "passed": not reasons,
        "reasons": reasons,
    }


def _error(message: str) -> int:
    print(json.dumps({"error": message}, sort_keys=True))
    return 2


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--spacing-m", required=True, type=float)
    args = parser.parse_args(argv)
    if not math.isfinite(args.spacing_m) or args.spacing_m <= 0.0:
        return _error("--spacing-m must be finite and positive")
    try:
        groups = read_groups(args.path)
    except (OSError, UnicodeError, csv.Error, ValueError) as exc:
        return _error(str(exc))
    runs = [audit_group(group, args.spacing_m) for group in groups]
    summary = summarize(runs)
    print(json.dumps({"runs": runs, "summary": summary}, allow_nan=False, sort_keys=True))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
