"""Minimal tests for P1 cycle-slip integrity, horizontal coverage, and +Y guards."""

import math
import pytest

from spc_control.lane_guard import (
    allow_vertical_fallback,
    check_coverage_inequality,
    check_dock_clearance,
    check_lane_shift_guard,
)
from spc_localization.integrity_gate import (
    CycleSlipGate,
    EkfState,
    compute_axis_error_bound_m,
    propagate_kinematics,
)


def test_cycle_slip_gate_bounds_and_3frame_reacquire() -> None:
    gate = CycleSlipGate(pitch_min_m=0.16, required_reacquire_frames=3)
    assert gate.limit_m == pytest.approx(0.08)

    ok = gate.evaluate(0.045, 0.050, candidate_count=1, vo_anomaly=False)
    assert ok.gate_ok and not ok.latched

    gap_bound = compute_axis_error_bound_m(0.0, 0.0, 0.0, 0.15, 0.593, 0.0)
    assert gap_bound == pytest.approx(0.08895)
    fail = gate.evaluate(gap_bound, 0.020, candidate_count=1, vo_anomaly=False)
    assert not fail.gate_ok and fail.latched and fail.manual_resume_required

    assert gate.submit_reacquire_frame(True).latched
    assert gate.submit_reacquire_frame(True).latched
    assert gate.submit_reacquire_frame(True, operator_manual_resume=False).latched
    cleared = gate.submit_reacquire_frame(True, operator_manual_resume=True)
    assert cleared.gate_ok and not cleared.latched


def test_cycle_slip_gate_latches_on_nan_tie_or_vo_and_kinematics() -> None:
    s0 = EkfState(x=1.0, y=0.5, psi=0.0, v_slip_y=-0.03, b_gz=0.01)
    s1 = propagate_kinematics(s0, u_mps=0.10, omega_normal_rps=0.01, dt_s=1.0)
    assert s1.x == pytest.approx(1.10)
    assert s1.y == pytest.approx(0.47)
    assert s1.psi == pytest.approx(0.0)

    assert CycleSlipGate().evaluate(math.nan, 0.02, 1, False).latched
    assert CycleSlipGate().evaluate(0.02, 0.02, 2, False).latched
    assert CycleSlipGate().evaluate(0.02, 0.02, 1, True).latched


def test_coverage_lane_shift_dock_clearance_and_vertical_lock() -> None:
    passed, w_eff = check_coverage_inequality(0.50, 0.040, brush_width_m=0.60, crab_deg=11.74)
    assert w_eff == pytest.approx(0.5874, abs=1e-3)
    assert passed
    assert not check_coverage_inequality(0.50, 0.050, brush_width_m=0.60, crab_deg=11.74)[0]

    assert not check_lane_shift_guard(0.50, 0.50, False, 0.05, True)[0]
    assert not check_lane_shift_guard(0.50, 0.50, True, 0.05, False)[0]
    assert not check_lane_shift_guard(0.50, 0.40, True, 0.05, True)[0]
    assert not check_lane_shift_guard(-0.50, -0.50, True, 0.05, True)[0]
    assert not check_lane_shift_guard(0.0, 0.0, True, 0.05, True)[0]
    assert not check_lane_shift_guard(math.nan, 0.50, True, 0.05, True)[0]
    assert not check_lane_shift_guard(0.20, 0.20, True, 0.05, True, target_dy_m=0.50)[0]
    assert check_lane_shift_guard(0.50, 0.48, True, 0.05, True, target_dy_m=0.50)[0]

    dock = (5.8, 0.0, 6.4, 0.8)
    assert not check_dock_clearance((5.2, 0.0, 5.5, 0.6), dock, min_clearance_m=0.60)[0]
    assert not check_dock_clearance((4.9, 0.0, 5.2, 0.6), dock, min_clearance_m=0.60)[0]
    assert check_dock_clearance((4.8, 0.0, 5.1, 0.6), dock, min_clearance_m=0.60)[0]

    assert not allow_vertical_fallback(horizontal_failed=True, vertical_safety_approved=False)
    assert not allow_vertical_fallback(horizontal_failed=True, vertical_safety_approved=True)
    assert allow_vertical_fallback(horizontal_failed=False, vertical_safety_approved=True)
