"""Offline audit of encoder turns from a CSV file."""

import csv
import json
import re
import sys
from decimal import Decimal, InvalidOperation
from itertools import product

HEADER = ("side", "direction", "trial", "reference_turns", "encoder_turns")
SIDES = ("left", "right")
DIRECTIONS = ("forward", "reverse")
GROUPS = tuple(product(SIDES, DIRECTIONS))
REFERENCE = Decimal("10")
LIMIT = Decimal("0.01")
DECIMAL_RE = re.compile(r"^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$")


def _decimal(text):
    if not DECIMAL_RE.fullmatch(text):
        raise ValueError(f"invalid decimal: {text!r}")
    try:
        value = Decimal(text)
    except InvalidOperation as exc:
        raise ValueError(f"invalid decimal: {text!r}") from exc
    if (
        not value.is_finite()
        or len(value.as_tuple().digits) > 24
        or not -24 <= value.adjusted() <= 24
    ):
        raise ValueError(f"invalid measurement precision or magnitude: {text!r}")
    return value


def _num(value):
    return int(value) if value == value.to_integral_value() else float(value)


def analyze(path):
    with open(path, encoding="utf-8", newline="") as handle:
        rows = list(csv.reader(handle, strict=True))
    if not rows or tuple(rows[0]) != HEADER:
        raise ValueError("header must be exactly: " + ",".join(HEADER))
    groups = {key: {} for key in GROUPS}
    max_error = Decimal(0)
    for line, row in enumerate(rows[1:], start=2):
        if len(row) != 5:
            raise ValueError(f"row {line}: expected 5 fields")
        side, direction, trial_text, ref_text, enc_text = row
        if side not in SIDES or direction not in DIRECTIONS:
            raise ValueError(f"row {line}: invalid side or direction")
        if not trial_text or trial_text.strip() != trial_text:
            raise ValueError(f"row {line}: empty trial")
        reference, encoder = _decimal(ref_text), _decimal(enc_text)
        if reference <= 0 or encoder <= 0:
            raise ValueError(f"row {line}: counts must be positive")
        if reference != REFERENCE:
            raise ValueError(f"row {line}: reference_turns must be exactly 10")
        trials = groups[(side, direction)]
        if trial_text in trials:
            raise ValueError(f"row {line}: duplicate trial")
        trials[trial_text] = encoder
        max_error = max(max_error, abs(encoder - reference) / reference)
    for key in GROUPS:
        if len(groups[key]) != 3:
            raise ValueError(f"{key[0]}/{key[1]}: expected 3 unique trials")
    max_range = Decimal(0)
    reports = {}
    for key in GROUPS:
        values = list(groups[key].values())
        span = max(values) - min(values)
        max_range = max(max_range, span)
        reports["/".join(key)] = {
            "trials": len(values),
            "range": _num(span),
            "range_ratio": _num(span / REFERENCE),
            "repeatable": span / REFERENCE <= LIMIT,
        }
    ok = max_error <= LIMIT and all(g["repeatable"] for g in reports.values())
    return {
        "ok": ok,
        "rows": len(rows) - 1,
        "max_abs_relative_error": _num(max_error),
        "max_abs_relative_error_limit": _num(LIMIT),
        "max_repeatability_range": _num(max_range),
        "max_repeatability_ratio": _num(max_range / REFERENCE),
        "repeatability_ratio_limit": _num(LIMIT),
        "groups": reports,
    }


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        report = {"ok": False, "error": "usage: encoder_audit.py <input.csv>"}
    else:
        try:
            report = analyze(args[0])
        except (OSError, UnicodeError, csv.Error, ValueError) as exc:
            report = {"ok": False, "error": str(exc)}
    print(json.dumps(report, ensure_ascii=False, sort_keys=True))
    return 2 if "error" in report else int(not report["ok"])


if __name__ == "__main__":
    raise SystemExit(main())
