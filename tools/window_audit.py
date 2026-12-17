#!/usr/bin/env python3
import argparse
import csv
import json
import re
import statistics
import sys
from pathlib import Path

from spc_bringup.config import load_config

CHANNELS = ("tof2_left", "tof3_right", "tof4_front")
DIGITS = re.compile(r"[0-9]+")


def integer(text, low, high):
    s = str(text).strip()
    if not DIGITS.fullmatch(s) or not low <= int(s) <= high:
        raise ValueError(f"invalid integer: {text!r}")
    return int(s)


def load_windows(path):
    windows = load_config(Path(path))["tof_windows_mm"]
    return {name: (windows[name]["min_mm"], windows[name]["max_mm"]) for name in CHANNELS}


def audit(csv_path, config_path):
    wins = load_windows(config_path)
    rows = {c: {"values": [], "invalid": 0, "outside": 0} for c in CHANNELS}
    with open(csv_path, newline="", encoding="utf-8-sig") as f:
        reader = csv.reader(f, strict=True)
        if next(reader, None) != ["channel", "range_mm", "status"]:
            raise ValueError("bad CSV header")
        for row in reader:
            if len(row) != 3 or row[0].strip() not in rows:
                raise ValueError("malformed CSV row")
            c = row[0].strip()
            value, status = integer(row[1], 1, 65535), integer(row[2], 0, 4)
            r = rows[c]
            r["values"].append(value)
            r["invalid"] += status != 0
            r["outside"] += not wins[c][0] <= value <= wins[c][1]
    missing = [c for c in CHANNELS if not rows[c]["values"]]
    channels = {
        c: {
            "min": min(r["values"]),
            "median": statistics.median(r["values"]),
            "max": max(r["values"]),
            "invalid": r["invalid"],
            "out_of_window": r["outside"],
        }
        for c, r in rows.items()
        if r["values"]
    }
    ok = not missing and all(not x["invalid"] and not x["out_of_window"] for x in channels.values())
    return {"channels": channels, "missing_channels": missing}, 0 if ok else 1


def main():
    p = argparse.ArgumentParser(description="Audit Stage 1C TOF ranges")
    p.add_argument("csv")
    p.add_argument("--config", required=True)
    a = p.parse_args()
    try:
        report, code = audit(a.csv, a.config)
    except (ValueError, OSError, csv.Error) as e:
        print(json.dumps({"error": str(e)}), file=sys.stderr)
        return 2
    print(json.dumps(report, indent=2))
    return code


if __name__ == "__main__":
    sys.exit(main())
