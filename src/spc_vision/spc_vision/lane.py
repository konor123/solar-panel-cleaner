"""Lateral and angular displacement of a grid line in a rectified camera ROI."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class LaneReference:
    along: str
    target_m: float
    window_m: float

    def validate(self, shape, scale):
        if self.along not in ("columns", "rows"):
            raise ValueError("lane direction must be columns or rows")
        cross_size = shape[0 if self.along == "columns" else 1]
        if not 0 < self.window_m < 0.080:
            raise ValueError("lane search radius must be less than half a cell")
        if not self.window_m <= self.target_m <= (cross_size - 1) * scale - self.window_m:
            raise ValueError("lane search window lies outside calibrated ROI")


def lane_error(gray, valid, scale, threshold, reference):
    """Fit transverse line centre against longitudinal distance at 25 cross-sections."""
    if reference.along == "columns":
        gray, valid = gray.T, valid.T
    length, width = gray.shape
    samples = []
    for index in np.unique(np.linspace(0, length - 1, 25, dtype=int)):
        mask = valid[index]
        bright = mask & (gray[index] >= threshold)
        edges = np.diff(np.pad(bright.astype(np.int8), 1))
        starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
        centres = (starts + ends - 1) * (scale / 2)
        widths = (ends - starts) * scale
        narrow = (widths >= .003) & (widths <= .006) & (starts > 0) & (ends < width)
        intact = np.flatnonzero(narrow)
        # Both edges must border observed dark pixels, including at masked cutouts.
        intact = [i for i in intact if mask[starts[i] - 1] and mask[ends[i]]]
        lines = centres[intact]
        candidates = lines[np.abs(lines - reference.target_m) <= reference.window_m]
        if len(candidates) > 1:
            return None
        if len(candidates) == 1:
            centre = candidates[0]
            if (np.abs(np.abs(lines - centre) - .160) <= 2 * scale).any():
                samples.append((index, centre))

    if len(samples) < 15 or samples[0][0] > .2 * length or samples[-1][0] < .8 * (length - 1):
        return None
    indices, centres = np.asarray(samples).T
    distances = (indices - (length - 1) / 2) * scale
    slope, centre = np.polyfit(distances, centres, 1)
    if np.max(np.abs(centres - (centre + slope * distances))) > 2 * scale:
        return None
    return float(centre - reference.target_m), math.atan(slope)
