import numpy as np
import pytest

from spc_vision.ipm import build_map, holdout_errors


def test_holdout_nearest_rank_and_maximum_are_independent():
    samples = {i: [(3, 4), (0, 0)] for i in range(30, 40)}
    samples[31][0] = (6, 8)
    errors = holdout_errors(range(30), samples)
    assert errors.accepted and errors.p95_mm == 5 and errors.maximum_mm == 10
    samples[31][0] = (6, 8.01)
    assert not holdout_errors(range(30), samples).accepted
    samples[31] = [(5.1, 0), (0, 5.1)]
    assert not holdout_errors(range(30), samples).accepted


@pytest.mark.parametrize("training,holdouts", [
    ([0] * 30, range(30, 40)), (range(30), range(29, 40)), (range(30), range(30, 39)),
])
def test_reject_insufficient_independent_images(training, holdouts):
    with pytest.raises(ValueError):
        holdout_errors(training, {i: [(0, 0)] for i in holdouts})


@pytest.mark.parametrize("bad", [[], [(0, np.nan)], [(0,)], [0, 0]])
def test_holdout_missing_or_invalid_residuals(bad):
    samples = {i: [(0, 0)] for i in range(30, 40)}
    samples[39] = bad
    with pytest.raises(ValueError):
        holdout_errors(range(30), samples)


def test_bilinear_remap_masks_borders_and_glare():
    lut = build_map((6, 6), (6, 6), .006, np.eye(3), (1, 1, .5, .5), [0] * 5)
    gray = np.arange(36, dtype=np.uint8).reshape(6, 6) * 2
    mask = np.ones_like(gray, dtype=bool)
    mask[1, 1] = False
    image, valid = lut.remap(gray, mask)
    assert not valid[:2, :2].any() and not valid[-1].any() and not valid[:, -1].any()
    assert valid.sum() == 21 and image[2, 3] == gray[2, 3] + 7
    assert not image[~valid].any()
    with pytest.raises(ValueError):
        lut.remap(gray[1:], mask[1:])


def test_known_ray_radial_and_tangential_distortion():
    lut = build_map((480, 640), (3, 3), .003, np.diag([.1, .2, 1]),
                    (100, 200, 300, 200), (.1, 0, .01, -.01, 0))
    assert lut.u[1, 1] == pytest.approx(310.02)
    assert lut.v[1, 1] == pytest.approx(240.38)


@pytest.mark.parametrize("h", [np.zeros((3, 3)), -np.eye(3), np.ones((2, 3))])
def test_invalid_homography(h):
    with pytest.raises(ValueError):
        build_map((480, 640), (3, 3), .003, h, (1, 1, 0, 0), [0] * 5)
