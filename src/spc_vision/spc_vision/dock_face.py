"""Locate the untagged dock face and its two brass contacts in raw camera pixels."""

from dataclasses import dataclass
from bisect import bisect_right

import cv2
import numpy as np


@dataclass(frozen=True)
class DockFace:
    # Axis-aligned, zero-based (x, y, width, height) in the input image.
    bbox_px: tuple[int, int, int, int]
    left_contact_px: tuple[float, float]
    right_contact_px: tuple[float, float]


def _contacts(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    # Brass shifts toward pale yellow-green under the rear camera white balance.
    gold = cv2.inRange(hsv, (9, 32, 55), (54, 255, 255))
    contours, _ = cv2.findContours(gold, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if w >= 5 and h >= 3 and 1.15 <= w / h <= 2.8 and cv2.contourArea(contour) >= .50 * w * h:
            candidates.append((x + (w - 1) / 2, y + (h - 1) / 2, w, h))
    return sorted(candidates)


def _edge(profile, start, end, direction):
    """Find a sustained bright-to-dark (+1) or dark-to-bright (-1) boundary."""
    positions = np.arange(start, end + 1)
    contrast = direction * (profile[positions - 2] - profile[positions + 2])
    best = int(np.argmax(contrast))
    return int(positions[best]) if contrast[best] >= 15 else None


def _face_at(gray, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    if (abs(dy) > .35 * dx or not 1.05 * max(a[2], b[2]) <= dx <= 2.4 * min(a[2], b[2])
            or max(a[3], b[3]) > 1.5 * min(a[3], b[3])):
        return None

    # Normalize roll and scale around the contact midpoint, at 24 pixels per contact pitch.
    basis = np.array([[dx, -dy], [dy, dx]]) / 24
    origin = (np.array(a[:2]) + b[:2]) / 2 - basis @ [96, 72]
    patch = cv2.warpAffine(gray, np.column_stack((basis, origin)), (193, 117),
                           flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                           borderMode=cv2.BORDER_REPLICATE)
    vertical = np.median(patch[:, 58:135], axis=1)
    top = _edge(vertical, 12, 51, 1)
    bottom = _edge(vertical, 82, 108, -1)
    if top is None or bottom is None:
        return None
    horizontal = np.median(patch[top + 3:66], axis=0)
    left = _edge(horizontal, 6, 51, 1)
    right = _edge(horizontal, 141, 186, -1)
    if left is None or right is None:
        return None
    if not 1.65 <= (right - left) / (bottom - top) <= 3.4:
        return None
    # Most of the face must be dark, with both pads brighter than the face.
    surface = np.percentile(patch[top + 2:bottom - 1, left + 2:right - 1], 80)
    contacts = min(np.median(patch[70:75, col - 2:col + 3]) for col in (84, 108))
    # Backlight lifts the black enclosure in close-up; require stronger pad
    # contrast for these brighter surfaces.
    if surface > max(90, .58 * contacts) or contacts < surface + 27:
        return None
    outline = [[left, top], [right, top], [96, bottom]]
    for column, inward in ((left, 1), (right, -1)):
        corner = origin + basis @ [column, bottom]
        local_bottom = bottom
        if corner[1] >= gray.shape[0] - 2:
            # At close range the wide-angle image bows the bottom edge. Require
            # a local transition at the affected side instead of clipping the box.
            centre = column + 7 * inward
            profile = np.median(patch[:, centre - 4:centre + 5], axis=1)
            local_bottom = _edge(profile, bottom - 14, bottom + 5, -1)
            if local_bottom is None:
                return None
        outline.append([column, local_bottom])
    corners = np.array(outline) @ basis.T + origin
    lo = np.floor(corners.min(axis=0)).astype(int)
    hi = np.ceil(corners.max(axis=0)).astype(int)
    if (lo <= 0).any() or (hi >= np.array(gray.shape[::-1]) - 1).any():
        return None
    return DockFace(tuple(map(int, [*lo, *(hi - lo + 1)])), a[:2], b[:2])


def detect_dock_face(bgr):
    """Return one corroborated appearance, or None for missing/ambiguous evidence."""
    if bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3 or not bgr.size:
        raise ValueError("expected a nonempty uint8 BGR image")
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    contacts = _contacts(bgr)
    detection = None
    columns = [c[0] for c in contacts]
    for i, a in enumerate(contacts):
        stop = bisect_right(columns, a[0] + 2.4 * a[2], lo=i + 1)
        for b in contacts[i + 1:stop]:
            face = _face_at(gray, a, b)
            if face is not None:
                if detection is not None:
                    return None
                detection = face
    return detection
