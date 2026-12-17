"""Horizontal coverage, lane-shift, dock-clearance, and fallback guards."""

from .lane_guard import (
    allow_vertical_fallback,
    check_dock_clearance,
    check_coverage_inequality,
    check_lane_shift_guard,
    effective_brush_width_m,
)

__all__ = [
    "allow_vertical_fallback",
    "check_coverage_inequality",
    "check_dock_clearance",
    "check_lane_shift_guard",
    "effective_brush_width_m",
]
