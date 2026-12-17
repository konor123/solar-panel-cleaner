import numpy as np
import pytest

from spc_localization.vo import phase_shift_px, vo_anomaly
from spc_vision.grid import grid_features
from spc_vision.masks import valid_mask


def features(gray):
    return grid_features(gray, valid_mask(gray, vibration_px=2),
                         width_m=.640, line_threshold=180)


@pytest.mark.parametrize("width", [3, 4, 5, 6])
@pytest.mark.parametrize("seam", [40, 50, 60])
def test_grid_and_seam_separation(width, seam):
    gray = np.zeros((360, 640), np.uint8)
    for x in (30, 190, 350):
        gray[:, x:x+width] = 200
        gray[:, x+50:x+52] = 200
    for y in (60, 220):
        gray[y:y+width, :] = 200
    gray[:, 450:450+seam] = 225
    gray[10:50, 15:80] = 255
    gray[300:, :] = 200
    x, y = features(gray)
    assert len(x.lines_m) == 3 and len(y.lines_m) == 2
    assert x.phase_m == pytest.approx((30 + (width-1)/2) / 1000)
    assert y.phase_m == pytest.approx((60 + (width-1)/2) / 1000)
    assert x.seams_m == pytest.approx(((450 + (seam-1)/2) / 1000,))
    assert not y.seams_m


def test_ambiguous_grid_and_full_glare_do_not_reuse_prior_phase():
    gray = np.zeros((360, 640), np.uint8)
    gray[:, 30:35] = gray[:, 190:195] = 220
    assert features(gray)[0].phase_m is not None
    gray[:, 250:255] = 220
    assert features(gray)[0].phase_m is None
    gray.fill(255)
    assert all(a.phase_m is None and not a.seams_m for a in features(gray))


def test_phase_correlation_motion_stall_and_ambiguous_repetition():
    previous = np.random.default_rng(7).integers(0, 200, (64, 80), dtype=np.uint8)
    valid = np.ones_like(previous, bool)
    current = np.roll(previous, (-4, 8), axis=(0, 1))
    shift = phase_shift_px(previous, current, valid)
    assert shift == (8, -4)
    assert not vo_anomaly(shift, (8, -4), 0)
    assert vo_anomaly(shift, (0, 0), 1)
    tiled = np.tile(previous[:, :8], (1, 10))
    assert phase_shift_px(tiled, tiled, valid) is None
    assert vo_anomaly(None, (0, 0), 0)
    assert phase_shift_px(previous, current, ~valid) is None
