"""Lane coverage, lateral-shift, clearance, and fallback safety checks."""

import math


def effective_brush_width_m(brush_width_m: float, crab_deg: float) -> float:
    """Project brush width onto the lane axis at the given crab angle."""
    return brush_width_m * math.cos(math.radians(crab_deg))


def check_coverage_inequality(
    lane_spacing_m: float,
    e_max_m: float,
    brush_width_m: float = 0.60,
    crab_deg: float = 0.0,
) -> tuple[bool, float]:
    """Check lane spacing plus twice the lateral error against effective width."""
    if not all(
        math.isfinite(v) for v in (lane_spacing_m, e_max_m, brush_width_m, crab_deg)
    ) or lane_spacing_m <= 0.0 or e_max_m < 0.0 or brush_width_m <= 0.0 or abs(crab_deg) >= 90:
        return False, math.nan
    w_eff = effective_brush_width_m(brush_width_m, crab_deg)
    return lane_spacing_m + 2.0 * e_max_m <= w_eff, w_eff


def check_lane_shift_guard(
    encoder_dy_m: float,
    vision_dy_m: float,
    vision_valid: bool,
    max_discrepancy_m: float,
    tof_margins_ok: bool,
    target_dy_m: float | None = None,
    min_progress_m: float = 0.01,
) -> tuple[bool, str]:
    """Validate positive +Y progress, vision/ToF agreement, and optional target match."""
    if (
        not all(
            math.isfinite(v)
            for v in (encoder_dy_m, vision_dy_m, max_discrepancy_m, min_progress_m)
        )
        or max_discrepancy_m < 0.0
        or min_progress_m < 0.01
    ):
        return False, "NONFINITE_OR_INVALID_SHIFT"
    if vision_valid is not True:
        return False, "VISION_Y_PHASE_UNAVAILABLE"
    if tof_margins_ok is not True:
        return False, "TOF_MARGIN_UNSAFE"
    if encoder_dy_m <= 0.0 or vision_dy_m < min_progress_m:
        return False, "NONPOSITIVE_Y_PROGRESS"
    if target_dy_m is not None:
        if (
            not math.isfinite(target_dy_m)
            or target_dy_m < min_progress_m
            or abs(vision_dy_m - target_dy_m) > max_discrepancy_m
        ):
            return False, "TARGET_SHIFT_MISMATCH"
    if abs(vision_dy_m - encoder_dy_m) > max_discrepancy_m:
        return False, "Y_SLIP_DISCREPANCY_EXCEEDED"
    return True, "OK"


def check_dock_clearance(
    robot_box_xy: tuple[float, float, float, float],
    dock_box_xy: tuple[float, float, float, float],
    min_clearance_m: float = 0.60,
) -> tuple[bool, float]:
    """Check strict Euclidean clearance between two axis-aligned boxes."""
    if not all(math.isfinite(v) for v in (*robot_box_xy, *dock_box_xy, min_clearance_m)):
        return False, math.nan
    a_xmin, a_ymin, a_xmax, a_ymax = robot_box_xy
    b_xmin, b_ymin, b_xmax, b_ymax = dock_box_xy
    if (min_clearance_m < 0.60 or a_xmin >= a_xmax or a_ymin >= a_ymax
            or b_xmin >= b_xmax or b_ymin >= b_ymax):
        return False, math.nan
    dx = max(0.0, max(a_xmin - b_xmax, b_xmin - a_xmax))
    dy = max(0.0, max(a_ymin - b_ymax, b_ymin - a_ymax))
    dist = math.hypot(dx, dy)
    # Subtracting two map coordinates can round a boundary contact upward.
    return dist > min_clearance_m and not math.isclose(
        dist, min_clearance_m, rel_tol=0, abs_tol=1e-12
    ), dist


def allow_vertical_fallback(
    horizontal_failed: bool, vertical_safety_approved: bool
) -> bool:
    """Block vertical fallback whenever horizontal failed; require independent approval."""
    return horizontal_failed is False and vertical_safety_approved is True
