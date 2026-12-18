import pytest

from spc_localization.travel import StraightTravel


def tracker():
    return StraightTravel(max_speed_mm_s=200, phase_error_mm=5, agreement_mm=8, max_skew_ms=3)


def test_signed_correction_crosses_multiple_cells_and_reverses():
    tr = tracker()
    for i, mm in enumerate([*range(0, 401, 10), *range(390, -201, -10)]):
        t = 1_000_000_000 + i * 100_000_000
        result = tr.observe(t, t+1_000_000, (3-mm) % 160, (154+mm) % 160, 240+1.2*mm, t)
        assert result["travel_mm"] == pytest.approx(mm)
        assert result["correction_mm"] == pytest.approx(-.2*mm)
    assert "encoder_delta_mm" not in tracker().observe(1, 1, 0, 0, None)


@pytest.mark.parametrize("args,reason", [
    ((100_000_001, 100_000_001, None, 10, 20), "GRID_LOST"),
    ((100_000_001, 104_000_001, 150, 10, 20), "CAMERA_SKEW"),
    ((375_000_001, 375_000_001, 150, 10, 20), "CELL_INDEX_AMBIGUOUS"),
    ((1, 1, 150, 10, 20), "EXPOSURE_REGRESSION"),
    ((100_000_001, 100_000_001, 100, 60, 20), "MOTION_BOUND"),
    ((100_000_001, 100_000_001, 150, 150, 20), "CAMERA_DISAGREEMENT"),
    ((100_000_001, 100_000_001, 150, 10, None), "ENCODER_AVAILABILITY_CHANGED"),
    ((100_000_001, 100_000_001, 150, 10, float("nan")), "INVALID_ENCODER"),
])
def test_bad_samples_latch_and_suppress_distance(args, reason):
    tr = tracker()
    assert tr.observe(1, 1, 0, 0, 0, 1)["valid"]
    fault = {"valid": False, "reason": reason}
    assert tr.observe(*args, args[0] if args[-1] is not None else None) == fault
    assert tr.observe(200_000_001, 200_000_001, 140, 20, 20) == fault


def test_small_step_disagreement_cannot_accumulate_unchecked():
    tr = tracker()
    for i in range(4):
        t = 1 + i*100_000_000
        result = tr.observe(t, t, (160-10*i) % 160, 13*i, None)
    assert result == {"valid": False, "reason": "CAMERA_DISAGREEMENT"}


def test_stale_encoder_cannot_bias_correction():
    tr = tracker()
    assert tr.observe(1, 1, 0, 0, 0, 1)["valid"]
    assert tr.observe(100000001, 100000001, 150, 10, 20, 1)["reason"] == "ENCODER_TIMING"
