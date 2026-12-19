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
    v_chan = hsv[:, :, 2]
    contours, _ = cv2.findContours(gold, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if w < 5 or h < 3:
            continue
        if w >= 24 and h >= 12:
            roi_mask = np.zeros((h, w), np.uint8)
            cv2.drawContours(roi_mask, [contour], -1, 255, -1, offset=(-x, -y))
            roi_v = v_chan[y:y + h, x:x + w]
            vals = roi_v[roi_mask > 0]
            if vals.size > 0:
                thresh = int(round(0.55 * float(np.percentile(vals, 85))))
                if thresh > 55:
                    sub_mask = ((roi_mask > 0) & (roi_v >= thresh)).astype(np.uint8) * 255
                    sub_contours, _ = cv2.findContours(sub_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    for sc in sub_contours:
                        sx, sy, sw, sh = cv2.boundingRect(sc)
                        if sw >= 5 and sh >= 3 and 1.15 <= sw / sh <= 2.8 and cv2.contourArea(sc) >= .50 * sw * sh:
                            candidates.append((x + sx + (sw - 1) / 2, y + sy + (sh - 1) / 2, sw, sh))
                    continue
        if 1.15 <= w / h <= 2.8 and cv2.contourArea(contour) >= .50 * w * h:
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

    img_h, img_w = gray.shape[:2]
    span = dx / img_w

    # Normalize roll and scale around the contact midpoint, at 24 pixels per contact pitch.
    basis = np.array([[dx, -dy], [dy, dx]]) / 24
    origin = (np.array(a[:2]) + b[:2]) / 2 - basis @ [96, 72]
    patch = cv2.warpAffine(gray, np.column_stack((basis, origin)), (193, 117),
                           flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                           borderMode=cv2.BORDER_REPLICATE)
    vertical = np.median(patch[:, 58:135], axis=1)
    top = _edge(vertical, 12, 51, 1)
    if top is None:
        return None
    bottom = _edge(vertical, 82, 108, -1)
    bottom_clipped = False
    if bottom is None and span >= 0.11:
        if (origin + basis @ [96, 108])[1] >= img_h - 1 and abs(basis[1, 1]) > 1e-6:
            r_border = int(np.floor((img_h - 2 - origin[1] - basis[1, 0] * 96) / basis[1, 1]))
            if 78 <= r_border <= 108:
                bottom = r_border
                bottom_clipped = True
    if bottom is None:
        return None
    horizontal = np.median(patch[top + 3:66], axis=0)
    left = _edge(horizontal, 6, 51, 1)
    right = _edge(horizontal, 141, 186, -1)
    side_clipped = False
    if (left is None or right is None) and span >= 0.16 and abs(basis[0, 0]) > 1e-6:
        if left is None and (origin + basis @ [6, 50])[0] <= 1:
            l_border = int(np.ceil((1 - origin[0] - basis[0, 1] * 50) / basis[0, 0]))
            if 0 <= l_border <= 51:
                left = l_border
                side_clipped = True
        if right is None and (origin + basis @ [186, 50])[0] >= img_w - 2:
            r_col = int(np.floor((img_w - 2 - origin[0] - basis[0, 1] * 50) / basis[0, 0]))
            if 141 <= r_col <= 192:
                right = r_col
                side_clipped = True
    if left is None or right is None:
        return None
    clipped = bottom_clipped or side_clipped
    if not clipped:
        if not 1.65 <= (right - left) / (bottom - top) <= 3.4:
            return None
    elif right - left < 80 or bottom - top < 25 or not 1.1 <= (right - left) / (bottom - top) <= 4.5:
        return None
    # Most of the face must be dark, with both pads brighter than the face.
    surface = np.percentile(patch[top + 2:bottom - 1, left + 2:right - 1], 80)
    contacts = min(np.median(patch[70:75, col - 2:col + 3]) for col in (84, 108))
    # Backlight lifts the black enclosure in close-up; require stronger pad
    # contrast for these brighter surfaces.
    if surface > max(90, .58 * contacts) or contacts < surface + 27:
        return None
    if bottom_clipped:
        below = patch[78:bottom, max(left + 2, 58):min(right - 1, 135)]
        if below.size == 0 or np.percentile(below, 80) > max(90, .58 * contacts):
            return None
    outline = [[left, top], [right, top], [96, bottom]]
    for column, inward in ((left, 1), (right, -1)):
        corner = origin + basis @ [column, bottom]
        local_bottom = bottom
        if not bottom_clipped and corner[1] >= img_h - 2:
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
    if not clipped:
        if (lo <= 0).any() or (hi >= np.array(gray.shape[::-1]) - 1).any():
            return None
    else:
        for pt in (a[:2], b[:2]):
            if not (4 <= pt[0] <= img_w - 5 and 4 <= pt[1] <= img_h - 5):
                return None
        lo = np.maximum(lo, 0)
        hi = np.minimum(hi, np.array([img_w - 1, img_h - 1]))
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
