"""Tests for the derived time-of-flight deadline budget."""

import math

import pytest

from spc_safety.tof_budget import derive_tof_deadline_ms

_BASE = {
    "effective_L_m": 2.0,
    "v_mps": 1.0,
    "a_down_mps2": 0.0,
    "b_brake_mps2": 0.5,
    "measured_disp_m": 0.0,
    "measurement_error_m": 0.0,
    "hold_margin_m": 0.0,
    "other_delays_ms": 0,
}


def _derive(**overrides: object) -> int:
    return derive_tof_deadline_ms(**{**_BASE, **overrides})


def test_strict_margin_rejects_exact_boundary() -> None:
    # At 125 ms: 1.5 * (1.0 * 0.125 + 1.0**2 / (2 * 0.5)) == 1.6875.
    assert _derive(effective_L_m=1.6875) == 124


def test_total_delay_includes_other_delays() -> None:
    # 99 ms ToF plus 25 ms other delay is 124 ms; 100 + 25 ms is equality.
    assert _derive(effective_L_m=1.6875, other_delays_ms=25) == 99


def test_diagnostics_cap_is_250_ms() -> None:
    assert _derive() == 250


def test_measured_displacement_dominates_when_larger() -> None:
    # The maximum calculated stopping distance is 0.03 m.
    common = {
        "v_mps": 0.1,
        "b_brake_mps2": 1.0,
        "measured_disp_m": 2.0,
        "measurement_error_m": 0.1,
        "hold_margin_m": 0.2,
    }
    assert _derive(effective_L_m=3.31, **common) == 250
    assert _derive(effective_L_m=3.3, **common) == 0


@pytest.mark.parametrize(
    "overrides",
    [
        {"effective_L_m": 0.0},
        {"effective_L_m": -1.0},
        {"v_mps": -0.1},
        {"a_down_mps2": -0.1},
        {"b_brake_mps2": 0.0},
        {"measured_disp_m": -0.1},
        {"measurement_error_m": -0.1},
        {"hold_margin_m": -0.1},
        {"other_delays_ms": -1},
    ],
)
def test_invalid_values_return_zero(overrides: dict[str, float]) -> None:
    assert _derive(**overrides) == 0


@pytest.mark.parametrize("field", list(_BASE))
@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_nonfinite_values_return_zero(field: str, value: float) -> None:
    assert _derive(**{field: value}) == 0


@pytest.mark.parametrize(
    ("effective_L_m", "expected"),
    [(0.5, 90), (0.8, 150), (1.2, 212)],
)
def test_representative_budgets(effective_L_m: float, expected: int) -> None:
    assert _derive(
        effective_L_m=effective_L_m,
        v_mps=0.2,
        a_down_mps2=3.355,
        b_brake_mps2=1.0,
        measured_disp_m=0.05,
        measurement_error_m=0.02,
        hold_margin_m=0.05,
        other_delays_ms=50,
    ) == expected


def test_specification_example_and_exhausted_budget():
    case = dict(effective_L_m=0.03, v_mps=0.015, a_down_mps2=3.355, b_brake_mps2=1.0)
    assert _derive(**case) == 47
    assert _derive(**case, other_delays_ms=46) == 1
    assert _derive(**case, other_delays_ms=47) == 0
    assert _derive(**case, other_delays_ms=50) == 0
