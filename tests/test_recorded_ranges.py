"""Historical range-only regression, without imputing sensor status or timing."""

import csv
from pathlib import Path
from statistics import median

from spc_bringup.config import load_config

ROOT = Path(__file__).resolve().parents[1]


def test_recorded_downward_ranges_before_and_after_front_clearance():
    windows = load_config(ROOT / "config/spc_params.yaml")["tof_windows_mm"]
    cases = [
        (
            "run_2026-12-16/timeline.csv",
            1834,
            ("tof2_mm", "tof3_mm", "tof4_mm"),
            [(64, 77, 122, 0), (84, 122, 550, 32), (11, 15, 20, 1834)],
        ),
        (
            "run_2026-12-17/telemetry.csv",
            642,
            ("left_mm", "right_mm", "front_mm"),
            [(62, 76, 117, 0), (105, 119, 133, 0), (54, 97.5, 125, 0)],
        ),
    ]
    for path, count, columns, expected in cases:
        with (ROOT / "references/field_data" / path).open(encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == count
        for channel, column, reference in zip(
            ("tof2_left", "tof3_right", "tof4_front"), columns, expected
        ):
            values = [int(row[column]) for row in rows]
            w = windows[channel]
            outside = sum(not w["min_mm"] <= v <= w["max_mm"] for v in values)
            assert (min(values), median(values), max(values), outside) == reference
