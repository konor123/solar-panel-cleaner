import csv
import io
import json
import re
import sys
from fractions import Fraction

FAULTS = ("brake", "controller", "power", "tof", "estop")
HEADER = [
    "fault",
    "trial",
    "detected",
    "breach",
    "restarted",
    "L_m",
    "D_m",
    "displacement_m",
    "error_m",
    "hold_m",
]
DECIMAL = re.compile(r"(?:0|[1-9]\d*)(?:\.\d+)?\Z")
MIN_TRIALS = 30


class Malformed(Exception):
    pass


def _decimal(text, name):
    if not DECIMAL.fullmatch(text):
        raise Malformed(f"invalid decimal for {name}: {text!r}")
    if len(text) > 64:
        raise Malformed(f"excessive precision for {name}")
    return Fraction(text)


def evaluate(text):
    reader = csv.reader(io.StringIO(text, newline=""), strict=True)
    if next(reader, None) != HEADER:
        raise Malformed("invalid header")
    counts = {fault: 0 for fault in FAULTS}
    seen = set()
    failed = []
    for row in reader:
        if len(row) != len(HEADER):
            raise Malformed("invalid column count")
        rec = dict(zip(HEADER, row))
        fault, trial = rec["fault"], rec["trial"]
        if fault not in FAULTS:
            raise Malformed(f"invalid fault: {fault!r}")
        if not trial or trial != trial.strip():
            raise Malformed("empty trial ID")
        key = (fault, trial)
        if key in seen:
            raise Malformed(f"duplicate trial ID: {fault}/{trial}")
        seen.add(key)
        for flag in ("detected", "breach", "restarted"):
            if rec[flag] not in ("0", "1"):
                raise Malformed(f"invalid flag for {flag}: {rec[flag]!r}")
        L = _decimal(rec["L_m"], "L_m")
        if L <= 0:
            raise Malformed("L_m must be positive")
        D = _decimal(rec["D_m"], "D_m")
        disp = _decimal(rec["displacement_m"], "displacement_m")
        err = _decimal(rec["error_m"], "error_m")
        hold = _decimal(rec["hold_m"], "hold_m")
        counts[fault] += 1
        reasons = []
        if rec["detected"] != "1":
            reasons.append("missed")
        if rec["breach"] != "0":
            reasons.append("breach")
        if rec["restarted"] != "0":
            reasons.append("restart")
        if L <= Fraction(3, 2) * max(D, disp) + err + hold:
            reasons.append("L_margin")
        if reasons:
            failed.append({"fault": fault, "trial": trial, "reasons": reasons})
    incomplete = any(n < MIN_TRIALS for n in counts.values())
    return (1 if incomplete or failed else 0), {"counts": counts, "failed_trials": failed}


def main(argv):
    if len(argv) != 2:
        print(json.dumps({"error": "usage: bench_audit.py FILE"}))
        return 2
    try:
        with open(argv[1], newline="", encoding="utf-8") as handle:
            code, payload = evaluate(handle.read())
    except (OSError, UnicodeError, csv.Error, Malformed) as exc:
        print(json.dumps({"error": str(exc)}))
        return 2
    print(json.dumps(payload))
    return code


if __name__ == "__main__":
    sys.exit(main(sys.argv))
