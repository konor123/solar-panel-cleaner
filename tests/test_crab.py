import math
from dataclasses import replace

import pytest
from spc_control.crab import CrabReplay, Gains, TrackPair, initial_heading

STRAIGHT = TrackPair(14, 14, 0.1, 0.0, 0.0, 30, 0.02, 1.0, 0.02)
TURN = replace(STRAIGHT, right=15, yaw_rate=0.1)
GAINS = Gains(1.0, 0.1, 1.0, 0.1, 0.2)


def build(*rows):
    return CrabReplay(rows or [STRAIGHT, TURN], GAINS, "right", 0.1, 0.0)


def test_heading_signs_and_hold_hysteresis():
    delta = math.atan2(0.02, 0.1)
    for direction, expected in [
        ("left", math.pi - delta),
        ("right", delta),
        ("reverse", math.pi + delta),
    ]:
        assert initial_heading(direction, 0.02, 0.1) == pytest.approx(expected)
    loop = build()
    assert loop.step(0, 0.0, 0.0, lateral_error_m=0.0, healthy=True) == STRAIGHT
    for t in (10, 20):
        assert loop.step(t, -0.1, 0.0, healthy=True) == STRAIGHT
    assert loop.step(30, -0.055, 0.0, healthy=True) == STRAIGHT
    assert loop.step(40, -0.1, 0.0, healthy=True) == TURN
    assert loop.step(50, -0.1, 0.0, healthy=False) is None
    assert loop.step(60, 0.0, 0.0, healthy=True) is None


def test_lateral_loop_and_no_windup_on_excess_trim():
    loop = build()
    for t in range(0, 100, 10):
        assert loop.step(t, 0.0, 0.0, lateral_error_m=0.01 if not t else None, healthy=True)
    assert loop.yaw_ref < 0
    before = loop.integral
    assert loop.step(100, 0.0, 0.0, lateral_error_m=0.2, healthy=True) is None
    assert loop.fault == "TRIM_LIMIT" and loop.integral == before


@pytest.mark.parametrize(
    "change",
    [
        {"left": 11},
        {"right": 20},
        {"left": -14},
        {"current_a": math.nan},
        {"hold_ms": -1},
        {"stopping_m": -0.1},
        {"vx_mps": -0.1},
    ],
)
def test_invalid_lut(change):
    with pytest.raises(ValueError):
        build(replace(STRAIGHT, **change))


def test_no_stale_vision_or_unmeasured_pair():
    with pytest.raises(ValueError):
        build(STRAIGHT, STRAIGHT)
    loop = build()
    assert loop.step(0, 0.0, 0.0, healthy=True) is None
    assert loop.fault == "VISION_TIMING"
