import math

import pytest

from spc_control.lane_audit import (
    PEAK_TRIM_RATIO_LIMIT,
    PEAK_YAW_LIMIT_DEG,
    P95_TOOL_LIMIT_M,
    TraverseMeasurements,
    audit_traverse,
    nearest_rank_p95,
)


def make_samples(**overrides) -> TraverseMeasurements:
    values = {
        "tool_error_m": (0.0,) * 20,
        "yaw_error_deg": (0.0,) * 20,
        "trim_ratio": (0.0,) * 20,
        "crab_deg": (0.0,) * 20,
        "lane_spacing_m": 0.50,
        "safety_trip": False,
    }
    values.update(overrides)
    return TraverseMeasurements(**values)


def test_nearest_rank_p95_boundaries():
    assert nearest_rank_p95([float(i) for i in range(1, 101)]) == 95.0
    assert nearest_rank_p95([0.0] * 19 + [1.0]) == 0.0
    with pytest.raises(ValueError, match="empty"):
        nearest_rank_p95([])


def test_p95_uses_absolute_error_and_is_inclusive_not_peak_error():
    samples = make_samples(tool_error_m=(-0.020,) * 19 + (0.030,))
    result = audit_traverse(samples)
    assert result.accepted
    assert result.p95_tool_error_m == P95_TOOL_LIMIT_M
    assert result.max_tool_error_m == 0.030

    rejected = audit_traverse(
        make_samples(tool_error_m=(-0.021,) * 19 + (0.0,))
    )
    assert not rejected.accepted
    assert "TOOL_P95_EXCEEDED" in rejected.reasons


def test_peak_yaw_uses_absolute_value_and_boundary():
    assert audit_traverse(
        make_samples(yaw_error_deg=(-PEAK_YAW_LIMIT_DEG,) + (0.0,) * 19)
    ).accepted
    result = audit_traverse(
        make_samples(yaw_error_deg=(0.0,) * 19 + (-3.001,))
    )
    assert not result.accepted
    assert "YAW_PEAK_EXCEEDED" in result.reasons


def test_peak_trim_uses_absolute_value_and_boundary():
    assert audit_traverse(
        make_samples(trim_ratio=(-PEAK_TRIM_RATIO_LIMIT,) + (0.0,) * 19)
    ).accepted
    result = audit_traverse(
        make_samples(trim_ratio=(0.0,) * 19 + (-0.801,))
    )
    assert not result.accepted
    assert "TRIM_PEAK_EXCEEDED" in result.reasons


def test_coverage_uses_max_abs_error_worst_abs_crab_and_inclusive_limit():
    # s + 2*e_max == W_eff passes; worst crab is the largest absolute angle.
    e_max = 0.025
    accepted = audit_traverse(
        make_samples(
            tool_error_m=(0.0,) * 19 + (-e_max,),
            crab_deg=(0.0,) * 19 + (-11.74,),
            lane_spacing_m=0.60 * math.cos(math.radians(11.74)) - 2 * e_max,
        )
    )
    assert accepted.accepted
    assert accepted.worst_crab_deg == 11.74
    assert accepted.coverage_margin_m == pytest.approx(0.0, abs=1e-12)

    failed = audit_traverse(
        make_samples(
            tool_error_m=(0.0,) * 19 + (e_max,),
            lane_spacing_m=0.560,
        )
    )
    assert not failed.accepted
    assert "COVERAGE_FAILED" in failed.reasons


@pytest.mark.parametrize(
    "field",
    ["tool_error_m", "yaw_error_deg", "trim_ratio", "crab_deg"],
)
def test_rejects_each_empty_series(field):
    result = audit_traverse(make_samples(**{field: ()}))
    assert not result.accepted
    assert result.reasons == ("EMPTY_DATA",)
    assert math.isnan(result.p95_tool_error_m)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("tool_error_m", (math.nan,) + (0.0,) * 19),
        ("yaw_error_deg", (math.inf,) + (0.0,) * 19),
        ("trim_ratio", (-math.inf,) + (0.0,) * 19),
        ("crab_deg", (math.nan,) + (0.0,) * 19),
        ("lane_spacing_m", math.nan),
    ],
)
def test_rejects_nonfinite_values(field, value):
    samples = make_samples(**{field: value})
    result = audit_traverse(samples)
    assert not result.accepted
    assert result.reasons == ("NONFINITE_MEASUREMENT",)


def test_rejects_safety_trip_and_reports_measurement_failures():
    tripped = audit_traverse(make_samples(safety_trip=True))
    assert not tripped.accepted
    assert tripped.reasons == ("SAFETY_TRIP",)

    result = audit_traverse(
        make_samples(
            yaw_error_deg=(4.0,) + (0.0,) * 19,
            trim_ratio=(0.9,) + (0.0,) * 19,
            safety_trip=True,
        )
    )
    assert result.reasons == (
        "SAFETY_TRIP",
        "YAW_PEAK_EXCEEDED",
        "TRIM_PEAK_EXCEEDED",
    )


def test_clean_traverse_has_finite_audit_metrics():
    result = audit_traverse(make_samples())
    assert result.accepted
    assert result.reasons == ()
    assert result.effective_brush_width_m == pytest.approx(0.60)
    assert result.coverage_margin_m == pytest.approx(0.10)


@pytest.mark.parametrize("change", [
    {"safety_trip": None}, {"yaw_error_deg": (0.0,)}, {"crab_deg": (360.0,) * 20},
])
def test_incomplete_or_invalid_measurements(change):
    assert not audit_traverse(make_samples(**change)).accepted
