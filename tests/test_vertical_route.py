import math

import pytest

from spc_control.vertical_route import compute_even_lane_count, vertical_route


def test_default_route_six_even_lanes_and_direct_reverse_return():
    route = vertical_route()
    assert route == vertical_route(0.20, width_x_m=3.0, length_y_m=2.0, brush_width_m=0.50)
    assert len(route) == 25
    assert [(p.x_m, p.y_m, p.yaw_deg) for p in route[:3]] == [
        (-0.20, 0.0, 180),
        (-0.20, 0.0, 90),
        (-0.20, 2.0, 90),
    ]
    lanes = [leg for leg in route if leg.action in ("uphill", "downhill")]
    assert len(lanes) == 6
    assert [leg.y_m for leg in lanes] == [2.0, 0.0] * 3
    assert [leg.x_m for leg in lanes] == pytest.approx([-0.20 - 0.50 * i for i in range(6)])
    assert lanes[0].x_m - lanes[-1].x_m + 0.50 == pytest.approx(3.0)
    assert [(p.action, p.x_m, p.y_m, p.yaw_deg, p.turn_deg, p.reverse) for p in route[-2:]] == [
        ("turn_for_reverse", -2.70, 0.0, 180, -90, False),
        ("reverse_to_dock", pytest.approx(0.54), 0.0, 180, 0, True),
    ]
    assert vertical_route(dock_exit_m=0.20)[-1].x_m == pytest.approx(0.54)


@pytest.mark.parametrize(
    ("width_x_m", "expected_lanes"),
    [
        (0.5, 2),
        (1.0, 2),
        (1.5, 4),
        (2.0, 4),
        (2.5, 6),
        (3.0, 6),
        (3.5, 8),
        (4.0, 8),
    ],
)
def test_dynamic_even_lanes_and_geometry_invariants(width_x_m, expected_lanes):
    exit_m = 0.75
    length_y_m = 2.5
    brush_width_m = 0.50
    assert compute_even_lane_count(width_x_m, brush_width_m) == expected_lanes

    route = vertical_route(
        dock_exit_m=exit_m,
        width_x_m=width_x_m,
        length_y_m=length_y_m,
        brush_width_m=brush_width_m,
    )
    assert [leg.action for leg in route[:3]] == ["exit_dock", "turn_uphill", "uphill"]
    assert route[0].x_m == -exit_m
    assert route[1].turn_deg == -90

    x, y, yaw = 0.0, 0.0, 180
    for leg in route:
        dx, dy = leg.x_m - x, leg.y_m - y
        if leg.turn_deg:
            assert (dx, dy) == (0, 0)
            assert (yaw + leg.turn_deg - leg.yaw_deg) % 360 == 0
        else:
            assert leg.yaw_deg == yaw
            bearing = math.degrees(math.atan2(dy, dx))
            assert math.remainder(bearing - yaw - 180 * leg.reverse, 360) == pytest.approx(0)
        x, y, yaw = leg.x_m, leg.y_m, leg.yaw_deg

    lanes = [leg for leg in route if leg.action in ("uphill", "downhill")]
    assert len(lanes) == expected_lanes
    assert len(lanes) % 2 == 0
    assert [leg.y_m for leg in lanes] == [length_y_m, 0.0] * (expected_lanes // 2)
    spacing = lanes[0].x_m - lanes[1].x_m
    assert 0.0 <= spacing <= brush_width_m + 1e-12
    assert (x, y, yaw) == pytest.approx((0.20 * abs(lanes[-1].x_m), 0.0, 180))
    assert [leg.action for leg in route[-2:]] == ["turn_for_reverse", "reverse_to_dock"]
    assert [leg.action for leg in route if leg.reverse] == ["reverse_to_dock"]


@pytest.mark.parametrize("bad", [0, -1, math.nan, math.inf])
def test_rejects_invalid_route_dimensions(bad):
    with pytest.raises(ValueError):
        vertical_route(dock_exit_m=bad)
    with pytest.raises(ValueError):
        vertical_route(width_x_m=bad)
    with pytest.raises(ValueError):
        vertical_route(length_y_m=bad)
    with pytest.raises(ValueError):
        vertical_route(brush_width_m=bad)
