"""Compute a whole-millisecond ToF budget from one stopping test case."""

import argparse
from fractions import Fraction
import json
import math

from .safety_gate import (
    TOF_DIAGNOSTIC_CAP_MS,
    is_stopping_margin_sufficient,
    worst_case_stopping_distance_m,
)


def derive_tof_deadline_ms(
    *,
    effective_L_m: float,
    v_mps: float,
    a_down_mps2: float,
    b_brake_mps2: float,
    measured_disp_m: float,
    measurement_error_m: float,
    hold_margin_m: float,
    other_delays_ms: float,
) -> int:
    """Return zero if even 1 ms fails the strict margin or inputs are invalid."""
    values = (
        effective_L_m, v_mps, a_down_mps2, b_brake_mps2, measured_disp_m,
        measurement_error_m, hold_margin_m, other_delays_ms,
    )
    try:
        if any(type(x) not in (int, float) or not math.isfinite(x) or x < 0 for x in values):
            return 0
        if b_brake_mps2 == 0:
            return 0

        # Keep strict equality exact for decimal measurements at millisecond boundaries.
        length, speed, accel, brake, measured, error, hold, other = (
            Fraction(str(x)) for x in values
        )
        lo, hi = 0, TOF_DIAGNOSTIC_CAP_MS
        while lo < hi:
            mid = (lo + hi + 1) // 2
            distance = worst_case_stopping_distance_m(
                speed, (mid + other) / 1000, accel, brake
            )
            if is_stopping_margin_sufficient(
                length, distance, measured, error, hold, safety_factor=Fraction(3, 2)
            ):
                lo = mid
            else:
                hi = mid - 1
        return lo
    except OverflowError:
        return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--effective-l-m", dest="effective_L_m", type=float, required=True)
    parser.add_argument("--v-mps", type=float, required=True)
    parser.add_argument("--a-down-mps2", type=float, required=True)
    parser.add_argument("--b-brake-mps2", type=float, required=True)
    parser.add_argument("--measured-disp-m", type=float, required=True)
    parser.add_argument("--measurement-error-m", type=float, required=True)
    parser.add_argument("--hold-margin-m", type=float, required=True)
    parser.add_argument("--other-delays-ms", type=float, required=True)
    deadline = derive_tof_deadline_ms(**vars(parser.parse_args()))
    print(json.dumps({"derived_tof_deadline_ms": deadline}))
    return 0 if deadline else 1


if __name__ == "__main__":
    raise SystemExit(main())
