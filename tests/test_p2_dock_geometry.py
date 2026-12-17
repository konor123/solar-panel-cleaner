"""Minimal tests for P2 rear docking geometry and pre-capture safety rules."""

import math
import pytest

from spc_docking.dock_geometry import (
    evaluate_dock_entry,
    projected_contact_error_mm,
    projected_tag_px,
    tof1_to_dock_geometry_mm,
)


def test_tof1_geometry_and_dual_tag_projection() -> None:
    gap_mm, z_mm = tof1_to_dock_geometry_mm(100.0, inset_mm=50.0, cam_to_rear_mm=100.0)
    assert gap_mm == pytest.approx(50.0)
    assert z_mm == pytest.approx(150.0)

    far_px = projected_tag_px(120.0, 1100.0, fx_px=658.5, incidence_deg=30.0)
    near_px = projected_tag_px(40.0, 350.0, fx_px=658.5, incidence_deg=30.0)
    assert far_px >= 60.0 and far_px == pytest.approx(62.2, abs=0.2)
    assert near_px >= 60.0 and near_px == pytest.approx(65.2, abs=0.2)


def test_crab_angle_deviation_and_dock_entry_gates() -> None:
    crab_err_mm = projected_contact_error_mm(0.0, lever_arm_mm=100.0, e_psi_deg=11.74)
    assert crab_err_mm > 20.0

    assert evaluate_dock_entry(
        False, True, 0.015, True, 2.0, 100.0, 1.0, 25.0, escape_clearance_verified=True, retry_approved=True
    ).reason == "CONTACTS_NOT_DEENERGIZED"
    assert evaluate_dock_entry(
        True, False, 0.015, True, 2.0, 100.0, 1.0, 25.0
    ).reason == "BRIDGE_UNVERIFIED"
    assert evaluate_dock_entry(
        True, True, 0.0308, True, 2.0, 100.0, 1.0, 25.0
    ).reason == "FINAL_SPEED_EXCEEDED"
    assert evaluate_dock_entry(
        True, True, -0.0308, True, 2.0, 100.0, 1.0, 25.0, max_final_speed_mps=0.05
    ).reason == "FINAL_SPEED_EXCEEDED"
    assert evaluate_dock_entry(
        True, True, math.nan, True, 2.0, 100.0, 1.0, 25.0
    ).reason == "NONFINITE_OR_INVALID_INPUT"

    denied = evaluate_dock_entry(
        True, True, -0.015, True, 5.0, 100.0, 11.74, 25.0, escape_clearance_verified=True, retry_approved=True
    )
    assert not denied.allowed and denied.reason == "PROJECTED_ERROR_EXCEEDS_GUIDE"
    assert denied.auto_retries_allowed == 0

    ok_default = evaluate_dock_entry(
        True, True, -0.015, True, 2.0, 100.0, 1.5, 25.0, escape_clearance_verified=True
    )
    assert ok_default.allowed and ok_default.auto_retries_allowed == 0

    ok_approved = evaluate_dock_entry(
        True, True, -0.015, True, 2.0, 100.0, 1.5, 25.0, escape_clearance_verified=True, retry_approved=True
    )
    assert ok_approved.allowed and ok_approved.auto_retries_allowed == 1
