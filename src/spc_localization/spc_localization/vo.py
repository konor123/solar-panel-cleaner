"""Independent image displacement check for rectified pure translations."""

import math

import numpy as np


def phase_shift_px(previous, current, valid):
    """Return signed (column, row) motion or None for an ambiguous peak."""
    if (previous.ndim != 2 or previous.shape != current.shape or previous.shape != valid.shape
            or valid.dtype != np.bool_ or min(previous.shape) < 4):
        raise ValueError("expected matching two-dimensional images and validity mask")
    if np.count_nonzero(valid) < valid.size / 2:
        return None

    def spectrum(gray):
        centered = np.where(valid, gray - gray[valid].mean(), 0.)
        return np.fft.fft2(centered)

    cross = spectrum(current) * spectrum(previous).conj()
    power = np.abs(cross)
    if not np.isfinite(power).all() or power.max() == 0:
        return None
    phase = np.divide(cross, power, out=np.zeros_like(cross), where=power > power.max() * 1e-9)
    correlation = np.fft.ifft2(phase).real
    peak = np.unravel_index(correlation.argmax(), correlation.shape)
    best = correlation[peak]
    correlation[peak] = 0
    if best < .2 or best < 2 * correlation.max():
        return None
    if any(2 * index == size for index, size in zip(peak, previous.shape)):
        return None
    dy, dx = (int(i if i * 2 < n else i - n) for i, n in zip(peak, previous.shape))
    return dx, dy


def vo_anomaly(shift_px, expected_px, tolerance_px):
    """Compare with predicted image motion without contributing an EKF measurement."""
    if (shift_px is None or not math.isfinite(tolerance_px) or tolerance_px < 0
            or len(shift_px) != 2 or len(expected_px) != 2
            or not all(map(math.isfinite, (*shift_px, *expected_px)))):
        return True
    return math.dist(shift_px, expected_px) > tolerance_px
