import pytest

from spc_control.lane_guard import (
    allow_vertical_fallback, check_dock_clearance, check_lane_shift_guard,
)


@pytest.mark.parametrize("robot,dock,margin", [
    ((0, 0, .1, 1), (.7, 0, 1, 1), .60),
    ((0, 0, .8, 1), (1.4, 0, 2, 1), .60),
    ((0, 0, .1, 1), (.6, 0, 1, 1), .40),
    ((1, 0, 0, 1), (2, 0, 3, 1), .60),
])
def test_clearance_floor_and_ordered_geometry(robot, dock, margin):
    assert not check_dock_clearance(robot, dock, margin)[0]


def test_missing_evidence_or_relaxed_threshold_is_rejected():
    assert not check_lane_shift_guard(.005, .005, True, .01, True, min_progress_m=.002)[0]
    assert not check_lane_shift_guard(.5, .5, True, .01, "false")[0]
    assert not allow_vertical_fallback(None, True)
