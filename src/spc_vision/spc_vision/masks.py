"""Static roller-cover and per-frame glare masks for raw grayscale ROI images."""

import numpy as np

ROLLER_COVER_NUMERATOR = 18
ROLLER_COVER_DENOMINATOR = 100
MAX_METRES_PER_PIXEL = 0.0015


def _nonnegative_int(name, value):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, np.integer)):
        raise ValueError(f"{name} must be an integer")
    value = int(value)
    if value < 0:
        raise ValueError(f"{name} must be >= 0")
    return value


def _dilate_square(mask, radius):
    """Dilate a 2-D boolean mask by a square radius in O(height * width)."""
    height, width = mask.shape
    if radius == 0 or not mask.any():
        return mask.copy()

    radius = min(radius, max(height, width))
    integral = np.zeros((height + 1, width + 1), dtype=np.int64)
    integral[1:, 1:] = mask.cumsum(axis=0).cumsum(axis=1)
    y, x = np.ogrid[:height, :width]
    top, bottom = np.maximum(y - radius, 0), np.minimum(y + radius + 1, height)
    left, right = np.maximum(x - radius, 0), np.minimum(x + radius + 1, width)
    return (integral[bottom, right] - integral[top, right]
            - integral[bottom, left] + integral[top, left]) > 0


def valid_mask(gray, *, vibration_px, glare_threshold=245, dilation_px=2):
    """Return a boolean mask where True marks pixels usable for grid features.

    The bottom ceil(18%) roller-cover rows plus ``vibration_px`` margin rows are
    rejected. Pixels at or above ``glare_threshold`` are rejected together with
    a square neighbourhood of radius ``dilation_px``.
    """
    if not isinstance(gray, np.ndarray):
        raise ValueError("gray must be a numpy ndarray")
    if gray.ndim != 2 or not gray.size:
        raise ValueError("gray must be a 2-D array")
    if gray.dtype != np.uint8:
        raise ValueError("gray must have dtype uint8")

    vibration_px = _nonnegative_int("vibration_px", vibration_px)
    dilation_px = _nonnegative_int("dilation_px", dilation_px)
    glare_threshold = _nonnegative_int("glare_threshold", glare_threshold)
    if glare_threshold > 255:
        raise ValueError("glare_threshold must be <= 255")

    height, width = gray.shape
    valid = np.ones((height, width), dtype=bool)
    roller_rows = (
        ROLLER_COVER_NUMERATOR * height + ROLLER_COVER_DENOMINATOR - 1
    ) // ROLLER_COVER_DENOMINATOR
    rejected_rows = min(height, roller_rows + vibration_px)
    if rejected_rows:
        valid[height - rejected_rows:, :] = False

    glare = gray >= glare_threshold
    if dilation_px:
        glare = _dilate_square(glare, dilation_px)
    valid[glare] = False
    return valid


def check_sampling(width_px, width_m):
    """Return ground metres per pixel, rejecting resolutions above 1.5 mm/px."""
    if (
        isinstance(width_px, (bool, np.bool_))
        or not isinstance(width_px, (int, np.integer))
        or width_px <= 0
    ):
        raise ValueError("width_px must be a positive integer")
    if (
        isinstance(width_m, (bool, np.bool_))
        or not isinstance(width_m, (int, float, np.integer, np.floating))
        or not np.isfinite(width_m)
        or width_m <= 0
    ):
        raise ValueError("width_m must be a finite positive number")

    metres_per_pixel = float(width_m) / int(width_px)
    if metres_per_pixel > MAX_METRES_PER_PIXEL:
        raise ValueError("ground resolution exceeds 0.0015 m/px")
    return metres_per_pixel
