"""Offline straight-segment X sweep planner.

``bounds_xy`` is the measured axis-aligned keep-in box for the whole robot.
``footprint_xy`` is the measured axis-aligned footprint in the lane-reference
frame. All boxes are ``(xmin, ymin, xmax, ymax)``. Only lane straights and +Y
shifts are planned; turns, crab/slip behavior, docking, and sensor shifts are
not validated by this module.
"""

import math
from dataclasses import dataclass

from .lane_guard import (
    allow_vertical_fallback,
    check_coverage_inequality,
    check_dock_clearance,
    check_lane_shift_guard,
)

Box = tuple[float, float, float, float]
Point = tuple[float, float]
_EPS = 1e-12
_MIN_SHIFT_M = 0.01


@dataclass(frozen=True)
class Segment:
    kind: str
    start_xy: Point
    end_xy: Point
    heading_rad: float
    swept_bounds_xy: Box


@dataclass(frozen=True)
class SweepPlan:
    ok: bool
    reason: str
    start_pose_xy_yaw: tuple[float, float, float] | None = None
    segments: tuple[Segment, ...] = ()
    lane_count: int = 0
    lane_spacing_m: float = math.nan
    effective_brush_width_m: float = math.nan
    lane_skip_index: int = 0
    min_dock_clearance_m: float = math.nan
    failed_segment_index: int | None = None
    turns_validated: bool = False
    sensor_shift_validated: bool = False

    @property
    def accepted(self) -> bool:
        return self.ok

    @property
    def lanes(self) -> tuple[Segment, ...]:
        return tuple(s for s in self.segments if s.kind == "lane")

    @property
    def transitions(self) -> tuple[Segment, ...]:
        return tuple(s for s in self.segments if s.kind == "+Y_transition")


def _finite(*values: float) -> bool:
    try:
        return all(math.isfinite(v) for v in values)
    except (TypeError, ValueError):
        return False


def _valid_box(box: Box) -> bool:
    try:
        return len(box) == 4 and _finite(*box) and box[0] < box[2] and box[1] < box[3]
    except (TypeError, ValueError):
        return False


def _swept_box(start: Point, end: Point, footprint: Box) -> Box:
    """Exact AABB swept by an axis-aligned translating straight segment."""
    return (
        min(start[0] + footprint[0], end[0] + footprint[0]),
        min(start[1] + footprint[1], end[1] + footprint[1]),
        max(start[0] + footprint[2], end[0] + footprint[2]),
        max(start[1] + footprint[3], end[1] + footprint[3]),
    )


def _inside(inner: Box, outer: Box) -> bool:
    return (
        inner[0] >= outer[0] - _EPS
        and inner[1] >= outer[1] - _EPS
        and inner[2] <= outer[2] + _EPS
        and inner[3] <= outer[3] + _EPS
    )


def minimum_radius_lane_stride(lane_spacing_m: float, min_turn_radius_m: float) -> int:
    """Return k = ceil(2*R_min/s), at least one lane-index interval."""
    if (
        not _finite(lane_spacing_m, min_turn_radius_m)
        or lane_spacing_m <= 0.0
        or min_turn_radius_m < 0.0
    ):
        raise ValueError("lane spacing must be positive and radius nonnegative")
    return max(1, math.ceil(2.0 * min_turn_radius_m / lane_spacing_m))


def check_plus_y_transition(
    encoder_dy_m: float,
    vision_dy_m: float,
    vision_valid: bool,
    max_discrepancy_m: float,
    tof_margins_ok: bool,
    target_dy_m: float,
) -> tuple[bool, str]:
    """Apply the measured +Y shift gate; planned geometry is not a substitute."""
    return check_lane_shift_guard(
        encoder_dy_m=encoder_dy_m,
        vision_dy_m=vision_dy_m,
        vision_valid=vision_valid,
        max_discrepancy_m=max_discrepancy_m,
        tof_margins_ok=tof_margins_ok,
        target_dy_m=target_dy_m,
        min_progress_m=_MIN_SHIFT_M,
    )


def vertical_fallback_allowed(horizontal_failed: bool, independent_safety_approval: bool) -> bool:
    """Never turn a horizontal failure into vertical-mode approval."""
    return allow_vertical_fallback(horizontal_failed, independent_safety_approval)


def plan_sweep(
    *,
    bounds_xy: Box,
    footprint_xy: Box,
    dock_box_xy: Box,
    lane_spacing_m: float,
    e_max_m: float,
    min_turn_radius_m: float,
    brush_width_m: float = 0.60,
    crab_deg: float = 11.74,
    min_clearance_m: float = 0.60,
) -> SweepPlan:
    """Plan alternating -X/+X lanes from the right dock at yaw pi.

    A rejected plan contains no partial path. The minimum-radius check uses
    k = ceil(2*R_min/s). If k > 1, full coverage would require skipped lanes
    and a return path, which is outside this +Y-only planner, so it rejects.
    Turn safety remains unvalidated even when the straight segments pass.
    """
    if (
        not _finite(
            lane_spacing_m,
            e_max_m,
            min_turn_radius_m,
            brush_width_m,
            crab_deg,
            min_clearance_m,
        )
        or lane_spacing_m <= 0.0
        or e_max_m < 0.0
        or min_turn_radius_m < 0.0
        or brush_width_m <= 0.0
        or abs(crab_deg) >= 90.0
        or min_clearance_m < 0.60
    ):
        return SweepPlan(False, "NONFINITE_OR_INVALID_PARAMETER")
    if not all(_valid_box(b) for b in (bounds_xy, footprint_xy, dock_box_xy)):
        return SweepPlan(False, "INVALID_BOX")

    coverage_ok, w_eff = check_coverage_inequality(lane_spacing_m, e_max_m, brush_width_m, crab_deg)
    if not coverage_ok:
        return SweepPlan(False, "COVERAGE_INEQUALITY", effective_brush_width_m=w_eff)

    x_min = bounds_xy[0] - footprint_xy[0]
    y_min = bounds_xy[1] - footprint_xy[1]
    x_max = bounds_xy[2] - footprint_xy[2]
    y_max = bounds_xy[3] - footprint_xy[3]
    if x_min >= x_max or y_min > y_max:
        return SweepPlan(False, "FOOTPRINT_EXCEEDS_BOUNDS", effective_brush_width_m=w_eff)

    y_span = y_max - y_min
    if not _finite(y_span / lane_spacing_m) or y_span / lane_spacing_m > 10000:
        return SweepPlan(False, "INVALID_LANE_COUNT")
    intervals = 0 if y_span == 0.0 else max(1, math.ceil(y_span / lane_spacing_m))
    lane_count = intervals + 1
    spacing = y_span / intervals if intervals else 0.0
    lane_skip = 1
    if intervals:
        if spacing < _MIN_SHIFT_M:
            return SweepPlan(
                False,
                "LANE_SHIFT_BELOW_MIN_PROGRESS",
                lane_count=lane_count,
                lane_spacing_m=spacing,
                effective_brush_width_m=w_eff,
            )
        lane_skip = minimum_radius_lane_stride(spacing, min_turn_radius_m)
        if lane_skip > 1:
            # Skipping lanes here would silently leave part of the bounds
            # uncovered; a separate return/replan is not represented.
            return SweepPlan(
                False,
                "MIN_RADIUS_REQUIRES_LANE_SKIP",
                lane_count=lane_count,
                lane_spacing_m=spacing,
                effective_brush_width_m=w_eff,
                lane_skip_index=lane_skip,
            )

    ys = tuple(y_min + y_span * i / intervals for i in range(lane_count)) if intervals else (y_min,)
    segments: list[Segment] = []
    for i, y in enumerate(ys):
        if i % 2 == 0:
            start, end, heading = (x_max, y), (x_min, y), math.pi
        else:
            start, end, heading = (x_min, y), (x_max, y), 0.0
        segments.append(
            Segment(
                "lane",
                start,
                end,
                heading,
                _swept_box(start, end, footprint_xy),
            )
        )
        if i + 1 < lane_count:
            shift_end = (end[0], ys[i + 1])
            segments.append(
                Segment(
                    "+Y_transition",
                    end,
                    shift_end,
                    math.pi / 2.0,
                    _swept_box(end, shift_end, footprint_xy),
                )
            )

    min_clearance = math.inf
    for index, segment in enumerate(segments):
        common = {
            "lane_count": lane_count,
            "lane_spacing_m": spacing,
            "effective_brush_width_m": w_eff,
            "lane_skip_index": lane_skip,
            "failed_segment_index": index,
        }
        if not _inside(segment.swept_bounds_xy, bounds_xy):
            return SweepPlan(False, "FOOTPRINT_OUTSIDE_BOUNDS", **common)
        clear, distance = check_dock_clearance(
            segment.swept_bounds_xy, dock_box_xy, min_clearance_m
        )
        if not clear:
            return SweepPlan(
                False,
                "DOCK_CLEARANCE",
                min_dock_clearance_m=distance,
                **common,
            )
        min_clearance = min(min_clearance, distance)

    return SweepPlan(
        True,
        "OK",
        start_pose_xy_yaw=(x_max, ys[0], math.pi),
        segments=tuple(segments),
        lane_count=lane_count,
        lane_spacing_m=spacing,
        effective_brush_width_m=w_eff,
        lane_skip_index=lane_skip,
        min_dock_clearance_m=min_clearance,
    )
