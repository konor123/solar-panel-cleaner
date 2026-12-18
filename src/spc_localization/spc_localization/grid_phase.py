"""Transverse phase on a rectified grid sampled at one millimetre per row."""

import cv2
import numpy as np

from .travel import PITCH_MM


def transverse_phase(strip, *, fit_pitch=False):
    strip = strip.astype(np.float32, copy=False)
    background = cv2.blur(strip, (1, 35))
    votes = ((strip > 100) & (strip - background > 28)).mean(axis=1)
    edges = np.diff(np.pad((votes > (.70 if fit_pitch else .5)).astype(np.int8), 1))
    centres = []
    for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if start == 0 or end == len(votes):
            continue
        if end - start > 18:
            return None
        if end - start >= (4 if fit_pitch else 2):
            centres.append(np.average(np.arange(start, end), weights=votes[start:end]))
    if fit_pitch:
        # Estimate the local projected pitch around the centre of the strip.
        # Both views must subsequently agree on the signed, unwrapped motion.
        if len(centres) < 2:
            return None
        steps = np.diff(centres)
        pitch = float(np.mean(steps))
        if not 0.85 * PITCH_MM <= pitch <= 1.20 * PITCH_MM or np.ptp(steps) > 8:
            return None
        centre = (len(strip) - 1) / 2
        return float(((centres[0] - centre) * PITCH_MM / pitch + centre) % PITCH_MM)
    if len(centres) < 2 or not np.any(np.abs(np.diff(centres) - PITCH_MM) <= 6):
        return None
    offsets = (np.array(centres) - centres[0] + PITCH_MM / 2) % PITCH_MM - PITCH_MM / 2
    if np.ptp(offsets) > 6:
        return None
    return float((centres[0] + offsets.mean()) % PITCH_MM)
