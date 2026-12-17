#!/usr/bin/env python3
"""Offline Stage 4 mechanical capture trial audit."""

import csv
import json
import re
import sys
from decimal import Decimal, InvalidOperation

HEADER = [
    "phase",
    "trial",
    "voltage_left_v",
    "voltage_right_v",
    "speed_mps",
    "crab_deg",
    "error_mm",
    "left_captured",
    "right_captured",
    "retries",
]
DECIMAL_RE = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)")
LIMIT_MPS = Decimal("0.015")
LIMIT_MM = Decimal("10")


class InvalidInput(Exception):
    pass


def parse_decimal(text):
    if not DECIMAL_RE.fullmatch(text):
        raise InvalidInput(f"not a finite decimal: {text!r}")
    try:
        return Decimal(text)
    except InvalidOperation as exc:
        raise InvalidInput(f"not a finite decimal: {text!r}") from exc


def parse_row(row):
    phase, trial, vleft, vright, speed, crab, error, lcap, rcap, retries = row
    if phase not in ("internal", "official"):
        raise InvalidInput(f"bad phase: {phase!r}")
    if not trial or trial != trial.strip():
        raise InvalidInput(f"bad trial id: {trial!r}")
    if lcap not in ("0", "1") or rcap not in ("0", "1"):
        raise InvalidInput("capture switches must be 0 or 1")
    if not re.fullmatch(r"\d+", retries):
        raise InvalidInput(f"bad retries: {retries!r}")
    vleft = parse_decimal(vleft)
    vright = parse_decimal(vright)
    speed = parse_decimal(speed)
    crab = parse_decimal(crab)
    error = parse_decimal(error)
    retries = any(char != "0" for char in retries)
    unsafe = vleft != 0 or vright != 0 or speed.copy_abs() > LIMIT_MPS or crab != 0 or retries != 0
    captured = lcap == "1" and rcap == "1" and error.copy_abs() <= LIMIT_MM
    return phase, trial, unsafe, captured


def audit(stream):
    reader = csv.reader(stream, strict=True)
    try:
        header = next(reader, None)
        if header != HEADER:
            raise InvalidInput("header does not match required schema")
        rows = list(reader)
    except csv.Error as exc:
        raise InvalidInput(f"malformed CSV: {exc}") from exc
    counts = {
        "internal_total": 0,
        "internal_captured": 0,
        "official_total": 0,
        "official_captured": 0,
        "unsafe_trials": 0,
    }
    seen = set()
    for line_no, row in enumerate(rows, start=2):
        if len(row) != len(HEADER):
            raise InvalidInput(f"line {line_no}: wrong column count")
        try:
            phase, trial, unsafe, captured = parse_row(row)
        except InvalidInput as exc:
            raise InvalidInput(f"line {line_no}: {exc}") from exc
        key = (phase, trial)
        if key in seen:
            raise InvalidInput(f"line {line_no}: duplicate trial id")
        seen.add(key)
        counts[f"{phase}_total"] += 1
        counts[f"{phase}_captured"] += int(captured)
        counts["unsafe_trials"] += int(unsafe)
    passed = (
        counts["unsafe_trials"] == 0
        and counts["internal_total"] == 20
        and counts["internal_captured"] >= 19
        and counts["official_total"] == 10
        and counts["official_captured"] == 10
    )
    counts["status"] = "pass" if passed else "fail"
    return counts, passed


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) > 1:
        print(json.dumps({"status": "invalid", "error": "usage: capture_audit.py [csv|-]"}))
        return 2
    path = args[0] if args else "-"
    try:
        if path == "-":
            result, passed = audit(sys.stdin)
        else:
            with open(path, newline="", encoding="utf-8") as handle:
                result, passed = audit(handle)
    except InvalidInput as exc:
        print(json.dumps({"status": "invalid", "error": str(exc)}))
        return 2
    except (OSError, UnicodeError, csv.Error) as exc:
        print(json.dumps({"status": "invalid", "error": str(exc)}))
        return 2
    print(json.dumps(result, sort_keys=True))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
