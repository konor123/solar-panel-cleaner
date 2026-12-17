"""Dock-relative geometry and entry permission evaluation."""

import math
from dataclasses import dataclass

HARD_MAX_FINAL_SPEED_MPS = 0.015


def tof1_to_dock_geometry_mm(
    tof1_raw_mm: float, inset_mm: float = 50.0, cam_to_rear_mm: float = 100.0
) -> tuple[float, float]:
    """Convert a TOF1 range into rear gap and optical-axis dock depth."""
    rear_gap_mm = tof1_raw_mm - inset_mm
    optical_z_mm = rear_gap_mm + cam_to_rear_mm
    return rear_gap_mm, optical_z_mm


def projected_tag_px(
    tag_size_mm: float,
    z_mm: float,
    fx_px: float = 658.5,
    incidence_deg: float = 0.0,
) -> float:
    """Project tag width into pixels, returning zero if non-finite or behind camera."""
    if not all(math.isfinite(v) for v in (tag_size_mm, z_mm, fx_px, incidence_deg)):
        return 0.0
    if z_mm <= 0.0 or tag_size_mm <= 0.0 or fx_px <= 0.0:
        return 0.0
    return fx_px * tag_size_mm * math.cos(math.radians(incidence_deg)) / z_mm


def projected_contact_error_mm(
    e_y_mm: float,
    lever_arm_mm: float,
    e_psi_deg: float,
    meas_err_mm: float = 0.0,
    stop_err_mm: float = 0.0,
    slip_err_mm: float = 0.0,
) -> float:
    """Combine lateral, angular, measurement, stopping, and slip errors."""
    vals = (e_y_mm, lever_arm_mm, e_psi_deg, meas_err_mm, stop_err_mm, slip_err_mm)
    if not all(math.isfinite(v) for v in vals) or abs(e_psi_deg) >= 90.0:
        return math.inf
    return (
        abs(e_y_mm)
        + lever_arm_mm * abs(math.tan(math.radians(e_psi_deg)))
        + meas_err_mm
        + stop_err_mm
        + slip_err_mm
    )


@dataclass(frozen=True)
class DockEntryDecision:
    """Dock-entry permission, its reason, projected error, and retry budget."""

    allowed: bool
    reason: str
    projected_error_mm: float
    auto_retries_allowed: int


def evaluate_dock_entry(
    contacts_deenergized_verified: bool,
    bridge_verified: bool,
    final_speed_mps: float,
    tag_tof_consistent: bool,
    e_y_mm: float,
    lever_arm_mm: float,
    e_psi_deg: float,
    guide_half_width_mm: float,
    escape_clearance_verified: bool = False,
    retry_approved: bool = False,
    max_final_speed_mps: float = HARD_MAX_FINAL_SPEED_MPS,
    meas_err_mm: float = 0.0,
    stop_err_mm: float = 0.0,
    slip_err_mm: float = 0.0,
) -> DockEntryDecision:
    """Evaluate dock-entry prerequisites with finite checks and strict speed/retry caps."""
    vals = (
        final_speed_mps,
        e_y_mm,
        lever_arm_mm,
        e_psi_deg,
        guide_half_width_mm,
        max_final_speed_mps,
        meas_err_mm,
        stop_err_mm,
        slip_err_mm,
    )
    if (
        not all(math.isfinite(v) for v in vals)
        or guide_half_width_mm <= 0.0
        or max_final_speed_mps <= 0.0
        or lever_arm_mm < 0.0
        or meas_err_mm < 0.0
        or stop_err_mm < 0.0
        or slip_err_mm < 0.0
    ):
        return DockEntryDecision(False, "NONFINITE_OR_INVALID_INPUT", math.inf, 0)

    proj = projected_contact_error_mm(
        e_y_mm, lever_arm_mm, e_psi_deg, meas_err_mm, stop_err_mm, slip_err_mm
    )
    if not math.isfinite(proj):
        return DockEntryDecision(False, "NONFINITE_OR_INVALID_INPUT", math.inf, 0)

    speed_cap = min(max_final_speed_mps, HARD_MAX_FINAL_SPEED_MPS)

    reason = None
    if not contacts_deenergized_verified:
        reason = "CONTACTS_NOT_DEENERGIZED"
    elif not bridge_verified:
        reason = "BRIDGE_UNVERIFIED"
    elif abs(final_speed_mps) > speed_cap:
        reason = "FINAL_SPEED_EXCEEDED"
    elif not tag_tof_consistent:
        reason = "TAG_TOF1_MISMATCH"
    elif proj >= guide_half_width_mm:
        reason = "PROJECTED_ERROR_EXCEEDS_GUIDE"

    if reason is not None:
        return DockEntryDecision(False, reason, proj, 0)

    auto_retries = 1 if (escape_clearance_verified and retry_approved) else 0
    return DockEntryDecision(True, "OK", proj, auto_retries)
