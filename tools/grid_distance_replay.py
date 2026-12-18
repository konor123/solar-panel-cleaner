#!/usr/bin/env python3
"""Replay synchronized straight travel using transverse 160 mm grid lines."""

import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from spc_localization.grid_phase import transverse_phase
from spc_localization.travel import StraightTravel
if __package__:
    from .camera_lane_replay import CameraLaneReplay, load_marks
else:
    from camera_lane_replay import CameraLaneReplay, load_marks


class TravelGrid:
    def __init__(self, marks, reference):
        self.lane = CameraLaneReplay(marks, reference.shape)
        self.lane.check_reference(reference)
        # Sample across the cell interior, excluding both longitudinal edges.
        xy = np.stack(np.meshgrid(np.arange(-55, 56, 2), np.arange(self.lane.length + 1)), axis=-1)
        self.map = cv2.perspectiveTransform(xy.astype(float), self.lane.plane_to_image).astype(np.float32)
        self.reference_angle = math.degrees(self.lane.axis_angle)
        if self.phase(reference) is None:
            raise ValueError("reference lacks a consistent transverse grid")

    def phase(self, gray):
        lane = self.lane.observe(gray)
        if not lane["valid"] or abs(lane["angle_deg"] - self.reference_angle) > 3:
            return None
        strip = cv2.remap(gray, self.map, None, cv2.INTER_LINEAR).astype(float)
        return transverse_phase(strip)


def image(path):
    result = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
    if result is None:
        raise ValueError(f"unreadable image: {path}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("marks", type=Path)
    parser.add_argument("front_reference", type=Path)
    parser.add_argument("rear_reference", type=Path)
    parser.add_argument("samples", type=Path)
    parser.add_argument("--reference-frame", type=int, default=1)
    parser.add_argument("--max-speed-mm-s", type=float, required=True)
    parser.add_argument("--phase-error-mm", type=float, required=True)
    parser.add_argument("--agreement-mm", type=float, required=True)
    parser.add_argument("--max-skew-ms", type=float, required=True)
    args = parser.parse_args()
    try:
        tracker = StraightTravel(max_speed_mm_s=args.max_speed_mm_s, phase_error_mm=args.phase_error_mm,
                                 agreement_mm=args.agreement_mm, max_skew_ms=args.max_skew_ms)
        grids = [TravelGrid(load_marks(args.marks, side, args.reference_frame), image(path))
                 for side, path in (("front", args.front_reference), ("rear", args.rear_reference))]
        with args.samples.open(newline="", encoding="utf-8-sig") as f:
            reader = csv.DictReader(f, strict=True)
            if reader.fieldnames != ["front_ns", "rear_ns", "front_image", "rear_image", "encoder_ns", "encoder_mm"]:
                raise ValueError("invalid sample header")
            seen = False
            for row in reader:
                if None in row or None in row.values():
                    raise ValueError("invalid sample row")
                stamps = [int(row[key]) for key in ("front_ns", "rear_ns")]
                phases = [grid.phase(image(args.samples.parent / row[key])) for grid, key in
                          zip(grids, ("front_image", "rear_image"))]
                encoder = float(row["encoder_mm"]) if row["encoder_mm"] else None
                encoder_ns = int(row["encoder_ns"]) if row["encoder_ns"] else None
                result = tracker.observe(*stamps, *phases, encoder, encoder_ns)
                print(json.dumps({"front_ns": stamps[0], "rear_ns": stamps[1], **result}, allow_nan=False))
                if not result["valid"]:
                    return 1
                seen = True
            if not seen:
                raise ValueError("empty sample file")
    except (ValueError, KeyError, OSError, csv.Error, cv2.error) as exc:
        parser.exit(2, f"{exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
