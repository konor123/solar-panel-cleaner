#!/usr/bin/env python3
import argparse
import csv
import json
import re
import sys
from decimal import Decimal

TIME_RE = re.compile(r"[0-9]+\Z")
DEC_RE = re.compile(r"[0-9]+(?:\.[0-9]+)?\Z")
HEADER = ["elapsed_ms", "cumulative_mm", "persistent_creep", "unpowered"]


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)


def parse_positive_int(text):
    if not TIME_RE.fullmatch(text) or int(text) <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return int(text)


def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f, strict=True))
    if not rows or rows[0] != HEADER:
        raise ValueError("header must be " + ",".join(HEADER))
    if len(rows) < 2:
        raise ValueError("no samples")
    samples, prev_t, prev_c = [], None, None
    for n, row in enumerate(rows[1:], 2):
        if len(row) != 4:
            raise ValueError(f"row {n}: expected 4 fields")
        t_s, c_s, creep_s, unpowered_s = row
        if not TIME_RE.fullmatch(t_s):
            raise ValueError(f"row {n}: invalid elapsed_ms")
        t = int(t_s)
        if not DEC_RE.fullmatch(c_s):
            raise ValueError(f"row {n}: invalid cumulative_mm")
        c = Decimal(c_s)
        if creep_s not in ("0", "1") or unpowered_s not in ("0", "1"):
            raise ValueError(f"row {n}: flags must be 0 or 1")
        if prev_t is None:
            if t != 0 or c != 0:
                raise ValueError("first sample must start at elapsed_ms=0 and cumulative_mm=0")
        elif t <= prev_t:
            raise ValueError(f"row {n}: elapsed_ms must strictly increase")
        if prev_c is not None and c < prev_c:
            raise ValueError(f"row {n}: cumulative_mm must not decrease")
        samples.append((t, c, creep_s == "1", unpowered_s == "1"))
        prev_t, prev_c = t, c
    return samples


def audit(samples, recovery_ms):
    duration = samples[-1][0]
    required = max(600000, recovery_ms)
    peak = samples[-1][1]
    reasons = []
    if duration < required:
        reasons.append(f"duration_ms {duration} < required {required}")
    if not all(unpowered for _, _, _, unpowered in samples):
        reasons.append("all samples must be unpowered")
    if any(creep for _, _, creep, _ in samples):
        reasons.append("persistent creep present")
    if peak > Decimal("2"):
        reasons.append(f"cumulative_mm {peak} > 2")
    return {
        "status": "pass" if not reasons else "fail",
        "duration_ms": duration,
        "samples": len(samples),
        "cumulative_mm": str(peak),
        "reasons": reasons,
    }


def main(argv=None):
    parser = Parser()
    parser.add_argument("csv")
    parser.add_argument("--recovery-ms", required=True, type=parse_positive_int)
    try:
        args = parser.parse_args(argv)
        result = audit(load(args.csv), args.recovery_ms)
        code = 0 if result["status"] == "pass" else 1
    except (OSError, ValueError, csv.Error) as exc:
        result, code = {"status": "error", "error": str(exc)}, 2
    print(json.dumps(result, sort_keys=True))
    return code


if __name__ == "__main__":
    sys.exit(main())
