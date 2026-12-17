import numpy as np
import pytest

from spc_vision.masks import check_sampling, valid_mask


def test_static_roller_cover_uses_ceil_18_percent_plus_vibration():
    gray = np.full((101, 7), 100, dtype=np.uint8)
    mask = valid_mask(gray, vibration_px=2, dilation_px=0)

    assert mask.dtype == np.bool_
    assert mask.shape == gray.shape
    assert mask[:80].all()
    assert not mask[80:].any()  # ceil(101 * 0.18) = 19 rows, plus 2 margin rows


def test_glare_threshold_is_inclusive_and_dilation_is_square():
    gray = np.full((41, 41), 244, dtype=np.uint8)
    gray[10, 10] = 245
    gray[0, 0] = 244
    original = gray.copy()

    undilated = valid_mask(gray, vibration_px=0, dilation_px=0)
    assert not undilated[10, 10]
    assert undilated[0, 0]

    mask = valid_mask(gray, vibration_px=0, dilation_px=2)
    assert mask[7, 10] and mask[13, 10] and mask[10, 7] and mask[10, 13]
    assert not mask[8:13, 8:13].any()
    assert not mask[33:].any()  # 8 static roller-cover rows (ceil(41 * 0.18))
    np.testing.assert_array_equal(gray, original)


@pytest.mark.parametrize(
    "gray",
    [
        np.zeros((8, 8), dtype=np.float32),
        np.zeros((8, 8, 1), dtype=np.uint8),
        [[0] * 8 for _ in range(8)],
    ],
)
def test_valid_mask_rejects_non_raw_2d_uint8(gray):
    with pytest.raises(ValueError):
        valid_mask(gray, vibration_px=0)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"vibration_px": -1},
        {"vibration_px": 1.5},
        {"vibration_px": True},
        {"glare_threshold": -1},
        {"glare_threshold": 256},
        {"dilation_px": -1},
        {"dilation_px": 2.5},
    ],
)
def test_valid_mask_validates_parameters(kwargs):
    gray = np.zeros((32, 32), dtype=np.uint8)
    with pytest.raises(ValueError):
        valid_mask(gray, **{"vibration_px": 0, **kwargs})


def test_sampling_returns_metres_per_pixel_and_enforces_limit():
    assert check_sampling(640, 0.96) == pytest.approx(0.0015)
    assert check_sampling(960, 1.0) == pytest.approx(1.0 / 960)
    with pytest.raises(ValueError):
        check_sampling(640, 0.9601)


@pytest.mark.parametrize(
    ("width_px", "width_m"),
    [
        (0, 0.5),
        (-640, 0.96),
        (640.0, 0.96),
        (True, 0.96),
        (640, 0.0),
        (640, -0.96),
        (640, float("nan")),
        (640, float("inf")),
    ],
)
def test_sampling_rejects_invalid_inputs(width_px, width_m):
    with pytest.raises(ValueError):
        check_sampling(width_px, width_m)
