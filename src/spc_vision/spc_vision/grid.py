"""Bright-line projections in a panel-aligned, square-pixel IPM region."""

from dataclasses import dataclass

import numpy as np

from .masks import check_sampling


@dataclass(frozen=True)
class AxisFeatures:
    phase_m: float | None
    lines_m: tuple[float, ...]
    seams_m: tuple[float, ...]


def _axis(bright, valid, axis, scale):
    # Require a majority of the full cross-section, even near glare.
    support = valid.sum(axis=axis)
    votes = bright.sum(axis=axis)
    peaks = (support >= valid.shape[axis] * .5) & (votes >= .75 * support)
    edges = np.diff(np.pad(peaks.astype(np.int8), 1))
    lines, seams = [], []
    for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if start == 0 or end == peaks.size:
            continue
        width = (end - start) * scale
        center = (start + end - 1) * scale / 2
        if .003 <= width <= .006:
            lines.append(center)
        elif .040 <= width <= .060:
            seams.append(center)

    phase = None
    if len(lines) >= 2:
        pitch = .160
        # Require a neighbouring pair and agreement across all visible lines.
        offsets = (np.asarray(lines) - lines[0] + pitch / 2) % pitch - pitch / 2
        if (np.abs(offsets) <= 2 * scale).all() and (
            np.abs(np.diff(lines) - pitch) <= 2 * scale
        ).any():
            phase = float((lines[0] + offsets.mean()) % pitch)
    return AxisFeatures(phase, tuple(lines), tuple(seams))


def grid_features(gray, valid, *, width_m, line_threshold):
    """Return x and y features in metres from the first pixel centre."""
    if (gray.ndim != 2 or gray.dtype != np.uint8 or gray.shape != valid.shape
            or valid.dtype != np.bool_ or not gray.size):
        raise ValueError("expected grayscale uint8 and matching boolean mask")
    if type(line_threshold) is not int or not 0 < line_threshold <= 255:
        raise ValueError("invalid line threshold")
    scale = check_sampling(gray.shape[1], width_m)
    bright = valid & (gray >= line_threshold)
    return tuple(_axis(bright, valid, axis, scale) for axis in (0, 1))
