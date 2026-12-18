#!/usr/bin/env python3
"""Measure a camera-local lane against one fixed 160 mm grid reference."""

import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np


PITCH_MM = 160
SEARCH_MM = 40


def load_marks(path, camera, frame):
    marks = {}
    with path.open(newline="", encoding="utf-8-sig") as file:
        for row in csv.DictReader(file):
            if row["camera"] != camera or int(row["frame"]) != frame:
                continue
            key = int(row["row_index"]), int(row["boundary_index"])
            if key in marks:
                raise ValueError("duplicate reference corner")
            marks[key] = float(row["u_px"]), float(row["v_px"])
    count = len(marks) // 2
    if count < 3 or set(marks) != {(r, c) for r in range(count) for c in (0, 1)}:
        raise ValueError("expected both boundaries of at least three consecutive grid rows")
    return np.array([marks[k] for k in sorted(marks)]).reshape(count, 2, 2)


class CameraLaneReplay:
    def __init__(self, marks, shape):
        h, w = shape
        self.shape = shape
        if len(marks.shape) != 3 or marks.shape[1:] != (2, 2) or len(marks) < 3:
            raise ValueError("expected at least three paired grid rows")
        rows = len(marks)
        if (not np.isfinite(marks).all() or (marks < 0).any()
                or (marks >= [w, h]).any() or (marks[:, 0, 0] >= marks[:, 1, 0]).any()
                or (np.diff(marks[:, :, 1], axis=0) >= 0).any()):
            raise ValueError("expected visible left/right corners ordered from near to far")
        plane = np.array([[(c - .5) * PITCH_MM, r * PITCH_MM]
                          for r in range(rows) for c in (0, 1)], dtype=float)
        pixels = marks.reshape(-1, 2)
        homography, _ = cv2.findHomography(plane, pixels)
        if homography is None:
            raise ValueError("degenerate reference")
        projected = cv2.perspectiveTransform(plane[:, None], homography)[:, 0]
        if np.max(np.linalg.norm(projected - pixels, axis=1)) > 3:
            raise ValueError("reference corners do not fit the local plane")
        line = homography.T @ np.array([1., 0., -(w - 1) / 2])
        if abs(line[0]) < 1e-9:
            raise ValueError("image centreline does not span the reference rows")
        self.axis_x = -line[2] / line[0]
        self.axis_angle = math.atan(-line[1] / line[0])

        self.plane_to_image = homography
        self.length = (rows - 1) * PITCH_MM
        self.depths = np.linspace(0, self.length, 65)
        self.cross = np.arange(-136, 137)
        xy = np.stack(np.meshgrid(self.cross, self.depths), axis=-1).astype(float)
        denominators = xy @ homography[2, :2] + homography[2, 2]
        if denominators.min() * denominators.max() <= 0:
            raise ValueError("sampled region crosses the projective horizon")
        coords = cv2.perspectiveTransform(xy, homography)
        if (not np.isfinite(coords).all() or (coords < 0).any()
                or (coords >= [w - 1, h - 1]).any()):
            raise ValueError("sampled region falls outside the source image")
        self.u, self.v = (np.ascontiguousarray(c, dtype=np.float32) for c in coords.transpose(2, 0, 1))

    def check_reference(self, image):
        fit = self.observe(image)
        if fit["valid"]:
            near = self.axis_x - fit["offset_mm"]
            slope = math.tan(self.axis_angle - math.radians(fit["angle_deg"]))
            if max(abs(near), abs(near + slope * self.length)) <= 5:
                return
        raise ValueError("reference image does not corroborate the marked lane")

    def candidates(self, strip, centre):
        # Threshold all cross-sections together, then measure only narrow runs.
        window = np.abs(self.cross - centre) <= SEARCH_MM + 12
        x = self.cross[window]
        values = strip[:, window]
        dark = np.percentile(values, 30, axis=1)
        threshold = np.maximum(145., dark + np.maximum(65., .56 * (values.max(axis=1) - dark)))
        lit = values >= threshold[:, None]
        edges = np.diff(np.pad(lit.astype(np.int8), ((0, 0), (1, 1))), axis=1)
        rows, starts = np.nonzero(edges == 1)
        _, ends = np.nonzero(edges == -1)
        widths = ends - starts
        keep = (widths >= 2) & (widths <= 12) & (starts >= 4) & (ends + 4 <= len(x))
        rows, starts, ends = rows[keep], starts[keep], ends[keep]

        # Each row has a different number of candidate bands and each band has
        # a different width. Pad the shorter bands for a single indexed read.
        indices = starts[:, None] + np.arange(12)
        band = values[rows[:, None], np.minimum(indices, ends[:, None] - 1)]
        peak = band.max(axis=1)
        left = values[rows[:, None], starts[:, None] + np.arange(-4, 0)].mean(axis=1)
        right = values[rows[:, None], ends[:, None] + np.arange(4)].mean(axis=1)
        weights = (band - dark[rows, None]) * (indices < ends[:, None])
        positions = x[0] + (indices * weights).sum(axis=1) / weights.sum(axis=1)
        good = (peak - np.maximum(left, right) >= 50) & (np.abs(positions - centre) <= SEARCH_MM)
        found = [[] for _ in strip]
        for row, pos in zip(rows[good], positions[good]):
            found[row].append(pos)
        return found

    def observe(self, gray):
        if gray.shape != self.shape or gray.dtype != np.uint8:
            raise ValueError("image format or resolution differs from reference")
        strip = cv2.remap(gray, self.u, self.v, cv2.INTER_LINEAR).astype(float)
        samples = []
        single_edges = []
        left_edges = self.candidates(strip, -PITCH_MM / 2)
        right_edges = self.candidates(strip, PITCH_MM / 2)
        for y, left, right in zip(self.depths, left_edges, right_edges):
            pairs = [(a, b) for a in left for b in right if abs(b - a - PITCH_MM) <= 10]
            if len(pairs) == 1:
                a, b = pairs[0]
                samples.append((y, (a + b) / 2))
            elif len(left) == 1 and not right:
                single_edges.append((y, left[0] + PITCH_MM / 2))
            elif len(right) == 1 and not left:
                single_edges.append((y, right[0] - PITCH_MM / 2))

        result = {"valid": False, "support": len(samples)}
        if len(samples) < len(strip) / 2:
            return {**result, "reason": "insufficient_pairs"}
        y, mid = np.array(samples).T
        if np.ptp(y) < .5 * self.length:
            return {**result, "reason": "insufficient_span"}
        slope, intercept = np.polyfit(y, mid, 1)
        # Where glare hides one edge, check the visible edge against the paired fit.
        # Single edges can corroborate longitudinal coverage but cannot set the pose.
        if np.max(np.abs(mid - (intercept + y * slope))) > 5:
            return {**result, "reason": "inconsistent_pairs"}
        supported = list(y)
        for depth, single_mid in single_edges:
            if abs(single_mid - (intercept + depth * slope)) <= 5:
                supported.append(depth)
        support_y = np.array(supported)
        if (np.sum(support_y <= .2 * self.length) < 3
                or np.sum(support_y >= .8 * self.length) < 3):
            return {**result, "reason": "insufficient_span"}
        return {"valid": True, "support": len(samples), "offset_mm": self.axis_x - intercept,
                "angle_deg": math.degrees(self.axis_angle - math.atan(slope))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("camera", choices=["front", "rear"])
    parser.add_argument("marks", type=Path)
    parser.add_argument("reference", type=Path, help="raw image used to mark the grid")
    parser.add_argument("images", nargs="+", type=Path)
    parser.add_argument("--frame", type=int, default=1)
    args = parser.parse_args()
    try:
        reference = cv2.imread(str(args.reference), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        if reference is None:
            raise ValueError("unreadable reference image")
        tracker = CameraLaneReplay(load_marks(args.marks, args.camera, args.frame), reference.shape)
        tracker.check_reference(reference)
        for path in args.images:
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
            if image is None:
                raise ValueError(f"unreadable image: {path}")
            print(json.dumps({"camera": args.camera, "image": str(path), **tracker.observe(image)}))
    except (KeyError, OSError, ValueError, cv2.error) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
