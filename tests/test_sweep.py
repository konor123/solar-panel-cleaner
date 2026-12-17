"""Edge tests for the offline straight-segment sweep planner."""

import math

import pytest
from spc_control.lane_guard import check_coverage_inequality, check_dock_clearance
from spc_control.sweep import (
    check_plus_y_transition,
    minimum_radius_lane_stride,
    plan_sweep,
    vertical_fallback_allowed,
)


def make_plan(**overrides):
    kwargs = dict(
        bounds_xy=(0.0, 0.0, 6.4, 1.5),
        footprint_xy=(-0.20, -0.10, 0.20, 0.10),
        dock_box_xy=(7.1, -1.0, 8.0, 2.0),
        lane_spacing_m=0.50,
        e_max_m=0.02,
        min_turn_radius_m=0.20,
    )
    kwargs.update(overrides)
    return plan_sweep(**kwargs)


def test_right_dock_start_alternates_x_and_uses_only_plus_y_shifts():
    plan = make_plan()

    assert plan.ok, plan.reason
    assert plan.start_pose_xy_yaw == pytest.approx((6.2, 0.1, math.pi))
    assert plan.lane_count == 4
    assert [s.heading_rad for s in plan.lanes] == pytest.approx([math.pi, 0.0, math.pi, 0.0])
    assert plan.lanes[0].start_xy == pytest.approx((6.2, 0.1))
    assert plan.lanes[0].end_xy == pytest.approx((0.2, 0.1))
    assert plan.lanes[-1].end_xy == pytest.approx((6.2, 1.4))
    assert len(plan.transitions) == plan.lane_count - 1
    for previous, shift, following in zip(plan.lanes, plan.transitions, plan.lanes[1:]):
        assert shift.start_xy == previous.end_xy
        assert shift.end_xy == following.start_xy
        assert shift.heading_rad == pytest.approx(math.pi / 2.0)
        assert shift.end_xy[1] > shift.start_xy[1]
        assert shift.start_xy[0] == shift.end_xy[0]
    assert plan.turns_validated is False
    assert plan.sensor_shift_validated is False


def test_segments_include_translated_footprint_swept_extents():
    plan = make_plan()
    assert plan.ok, plan.reason
    for segment in plan.segments:
        xmin, ymin, xmax, ymax = segment.swept_bounds_xy
        assert xmin >= 0.0
        assert ymin >= 0.0
        assert xmax <= 6.4
        assert ymax <= 1.5
        assert segment.start_xy[0] >= xmin
        assert segment.end_xy[0] <= xmax

    first = plan.segments[0]
    assert first.swept_bounds_xy == pytest.approx((0.0, 0.0, 6.4, 0.2))
    shift = plan.segments[1]
    assert shift.swept_bounds_xy[0] == 0.0
    assert shift.swept_bounds_xy[1] == 0.0
    assert shift.swept_bounds_xy[2] == 0.4
    assert shift.swept_bounds_xy[3] == pytest.approx(plan.lanes[1].start_xy[1] + 0.10)


def test_one_lane_needs_no_transition_or_turn_claim():
    plan = make_plan(
        bounds_xy=(0.0, 0.0, 4.0, 0.2),
        footprint_xy=(-0.1, -0.1, 0.1, 0.1),
        dock_box_xy=(5.0, -1.0, 6.0, 1.0),
        min_turn_radius_m=100.0,
    )
    assert plan.ok, plan.reason
    assert plan.lane_count == 1
    assert plan.transitions == ()
    assert plan.turns_validated is False


@pytest.mark.parametrize(
    "overrides",
    [
        {"lane_spacing_m": math.nan},
        {"lane_spacing_m": math.inf},
        {"lane_spacing_m": 0.0},
        {"e_max_m": -0.001},
        {"e_max_m": math.nan},
        {"min_turn_radius_m": -0.1},
        {"min_turn_radius_m": math.inf},
        {"brush_width_m": 0.0},
        {"crab_deg": 90.0},
        {"min_clearance_m": 0.599},
        {"bounds_xy": (0.0, math.nan, 6.4, 1.5)},
        {"footprint_xy": (0.0, 0.0, math.inf, 1.0)},
    ],
)
def test_rejects_nonfinite_or_invalid_parameters(overrides):
    plan = make_plan(**overrides)
    assert not plan.ok
    assert plan.segments == ()
    assert plan.reason in {
        "NONFINITE_OR_INVALID_PARAMETER",
        "INVALID_BOX",
        "COVERAGE_INEQUALITY",
    }


@pytest.mark.parametrize(
    "box",
    [
        (0.0, 0.0, 0.0, 1.0),
        (1.0, 0.0, 0.0, 1.0),
        (0.0, 1.0, 1.0, 0.0),
    ],
)
def test_rejects_degenerate_boxes(box):
    assert make_plan(bounds_xy=box).reason == "INVALID_BOX"


def test_rejects_footprint_larger_than_bounds():
    plan = make_plan(
        bounds_xy=(0.0, 0.0, 0.3, 1.0),
        footprint_xy=(-0.2, -0.1, 0.2, 0.1),
    )
    assert not plan.ok
    assert plan.reason == "FOOTPRINT_EXCEEDS_BOUNDS"
    assert plan.segments == ()


def test_coverage_gate_is_enforced_not_just_reported():
    lane_ok, w_eff = check_coverage_inequality(0.50, 0.05, 0.60, 11.74)
    assert not lane_ok
    plan = make_plan(e_max_m=0.05)
    assert not plan.ok
    assert plan.reason == "COVERAGE_INEQUALITY"
    assert plan.effective_brush_width_m == pytest.approx(w_eff)
    assert plan.segments == ()


def test_minimum_radius_rejects_when_adjacent_lane_turn_is_too_tight():
    plan = make_plan(min_turn_radius_m=0.30)
    assert not plan.ok
    assert plan.reason == "MIN_RADIUS_REQUIRES_LANE_SKIP"
    assert plan.lane_skip_index == 2
    assert plan.segments == ()


@pytest.mark.parametrize(
    ("spacing", "radius", "expected"),
    [(0.5, 0.0, 1), (0.5, 0.25, 1), (0.5, 0.25001, 2), (0.5, 0.75, 3)],
)
def test_minimum_radius_lane_stride(spacing, radius, expected):
    assert minimum_radius_lane_stride(spacing, radius) == expected


@pytest.mark.parametrize("spacing,radius", [(0.0, 0.1), (-0.5, 0.1), (0.5, -1.0)])
def test_minimum_radius_lane_stride_rejects_invalid(spacing, radius):
    with pytest.raises(ValueError):
        minimum_radius_lane_stride(spacing, radius)


def test_dock_clearance_boundary_and_near_boundary():
    # The first lane's swept box is x=[0, 4], y=[0, 0.2].
    common = dict(
        bounds_xy=(0.0, 0.0, 4.0, 1.0),
        footprint_xy=(-0.1, -0.1, 0.1, 0.1),
        lane_spacing_m=0.5,
        e_max_m=0.02,
        min_turn_radius_m=0.1,
    )
    boundary = plan_sweep(dock_box_xy=(4.6, 0.0, 5.0, 0.2), **common)
    assert not boundary.ok
    assert boundary.reason == "DOCK_CLEARANCE"
    assert boundary.min_dock_clearance_m == pytest.approx(0.6)
    assert boundary.failed_segment_index == 0
    assert boundary.segments == ()

    clear = plan_sweep(dock_box_xy=(4.600001, 0.0, 5.0, 0.2), **common)
    assert clear.ok, clear.reason
    assert clear.min_dock_clearance_m > 0.60


def test_dock_clearance_checks_all_segments_including_swept_shift():
    plan = make_plan()
    assert plan.ok
    for segment in plan.segments:
        ok, distance = check_dock_clearance(segment.swept_bounds_xy, (7.1, -1.0, 8.0, 2.0))
        assert ok
        assert distance > 0.6

    # Move the dock over the first +Y transition at the left end. Its swept
    # box must reject the whole plan rather than returning earlier lanes.
    blocked = make_plan(dock_box_xy=(-0.3, 0.1, -0.05, 0.3))
    assert not blocked.ok
    assert blocked.reason == "DOCK_CLEARANCE"
    assert blocked.failed_segment_index is not None
    assert blocked.segments == ()


def test_plus_y_shift_requires_measured_vision_tof_and_positive_progress():
    args = dict(
        encoder_dy_m=0.5,
        vision_dy_m=0.5,
        vision_valid=True,
        max_discrepancy_m=0.02,
        tof_margins_ok=True,
        target_dy_m=0.5,
    )
    assert check_plus_y_transition(**args) == (True, "OK")

    for overrides, reason in [
        ({"vision_valid": False}, "VISION_Y_PHASE_UNAVAILABLE"),
        ({"tof_margins_ok": False}, "TOF_MARGIN_UNSAFE"),
        ({"encoder_dy_m": -0.5}, "NONPOSITIVE_Y_PROGRESS"),
        ({"vision_dy_m": 0.0}, "NONPOSITIVE_Y_PROGRESS"),
        ({"vision_dy_m": math.nan}, "NONFINITE_OR_INVALID_SHIFT"),
        ({"vision_dy_m": 0.4}, "TARGET_SHIFT_MISMATCH"),
        ({"encoder_dy_m": 0.4}, "Y_SLIP_DISCREPANCY_EXCEEDED"),
    ]:
        ok, actual = check_plus_y_transition(**{**args, **overrides})
        assert not ok
        assert actual == reason


def test_vertical_fallback_never_follows_horizontal_failure():
    assert vertical_fallback_allowed(False, True) is True
    assert vertical_fallback_allowed(False, False) is False
    assert vertical_fallback_allowed(True, True) is False
    assert vertical_fallback_allowed(True, False) is False
