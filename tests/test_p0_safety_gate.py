"""Minimal tests for P0 safety gate transitions, fault latches, and stopping budget."""

import math
import pytest

from spc_safety.safety_gate import (
    DriveCommandEnvelope,
    P0Flags,
    RunMode,
    SafetyGate,
    SafetyStateCode,
    TofChannelConfig,
    TofReading,
    TofStatus,
    is_stopping_margin_sufficient,
    worst_case_stopping_distance_m,
)


def _tof_configs() -> dict[str, TofChannelConfig]:
    return {
        "tof2_left": TofChannelConfig("tof2_left", 40, 150),
        "tof3_right": TofChannelConfig("tof3_right", 70, 180),
        "tof4_front": TofChannelConfig("tof4_front", 45, 165),
    }


def _good_tof(now_ns: int, left_mm: int = 76, seq: int = 1) -> dict[str, TofReading]:
    return {
        "tof2_left": TofReading(left_mm, now_ns, seq=seq, status=TofStatus.OK),
        "tof3_right": TofReading(119, now_ns, seq=seq, status=TofStatus.OK),
        "tof4_front": TofReading(98, now_ns, seq=seq, status=TofStatus.OK),
    }


def _verified_p0(**overrides: object) -> P0Flags:
    kwargs: dict[str, object] = {
        "real_drop_protection_verified": True,
        "unpowered_hold_verified": True,
        "bms_regen_verified": True,
        "stop_margin_verified": True,
        "derived_tof_deadline_ms": 100.0,
    }
    kwargs.update(overrides)
    return P0Flags(**kwargs)  # type: ignore[arg-type]


def _armed_gate(session_id: int = 7, p0: P0Flags | None = None) -> SafetyGate:
    gate = SafetyGate(
        mode=RunMode.AUTONOMY,
        session_id=session_id,
        p0_flags=p0 or _verified_p0(),
        tof_configs=_tof_configs(),
    )
    t = 1_000_000_000
    assert not gate.run_self_test(_good_tof(t, seq=1), t)
    assert not gate.run_self_test(_good_tof(t + 50_000_000, seq=2), t + 50_000_000)
    assert gate.run_self_test(_good_tof(t + 100_000_000, seq=3), t + 100_000_000)
    assert not gate.arm(is_live_snapshot=False, operator_confirmed=True)
    assert gate.arm(is_live_snapshot=True, operator_confirmed=True, snapshot_age_ms=20.0)
    return gate


def test_constructor_and_self_test_reject_missing_channels_and_reused_tof() -> None:
    with pytest.raises(ValueError):
        SafetyGate(RunMode.AUTONOMY, 0, _verified_p0(), _tof_configs())
    with pytest.raises(ValueError):
        SafetyGate(RunMode.AUTONOMY, 1, _verified_p0(), {})

    gate = SafetyGate(RunMode.AUTONOMY, 1, _verified_p0(), _tof_configs())
    t = 1_000_000_000
    same_sample = _good_tof(t, seq=1)
    assert not gate.run_self_test(same_sample, t)
    assert not gate.run_self_test(same_sample, t + 10_000_000)
    assert gate.consecutive_tof_sets == 0


def test_shadow_mode_never_allows_motion_or_roller() -> None:
    gate = SafetyGate(RunMode.SHADOW, 1, _verified_p0(), _tof_configs())
    t = 1_000_000_000
    assert not gate.run_self_test(_good_tof(t, seq=1), t)
    cmd = DriveCommandEnvelope(1, 1, t, 100, "control", 0.05, 0.0, 14, 14, roller_enable=True)
    dec = gate.arbitrate(cmd, _good_tof(t, seq=1), t)
    assert not dec.motion_allowed
    assert not dec.roller_enable
    assert not dec.command_accepted


def test_arm_integrity_session_rotation_and_prerequisite_revocation() -> None:
    gate = _armed_gate(session_id=42)
    t = 2_000_000_000
    good_cmd = DriveCommandEnvelope(42, 1, t - 10_000_000, 100, "control", 0.05, 0.0, 14, 14, roller_enable=True)
    dec = gate.arbitrate(good_cmd, _good_tof(t, seq=4), t)
    assert dec.command_accepted and dec.motion_allowed and dec.roller_enable

    no_code_cmd = DriveCommandEnvelope(42, 2, t, 100, "control", 0.05, 0.0, 0, 0, roller_enable=True)
    dec_no_code = gate.arbitrate(no_code_cmd, _good_tof(t + 10_000_000, seq=5), t + 10_000_000)
    assert dec_no_code.command_accepted and not dec_no_code.roller_enable

    gate.p0_flags.unpowered_hold_verified = False
    dec_lost = gate.arbitrate(
        DriveCommandEnvelope(42, 3, t + 20_000_000, 100, "control", 0.05, 0.0, 14, 14),
        _good_tof(t + 20_000_000, seq=6),
        t + 20_000_000,
    )
    assert dec_lost.state == SafetyStateCode.FAULT_LATCHED
    assert dec_lost.first_fault_reason == "P0_PREREQUISITE_LOST"

    gate.p0_flags.unpowered_hold_verified = True
    assert not gate.reset_latch(fault_cleared=True, operator_confirmed=False)
    assert gate.reset_latch(fault_cleared=True, operator_confirmed=True)
    assert gate.session_id == 43
    t_rearm = t + 100_000_000
    assert not gate.run_self_test(_good_tof(t_rearm, seq=7), t_rearm)
    assert not gate.run_self_test(_good_tof(t_rearm + 10_000_000, seq=8), t_rearm + 10_000_000)
    assert gate.run_self_test(_good_tof(t_rearm + 20_000_000, seq=9), t_rearm + 20_000_000)
    assert gate.arm(is_live_snapshot=True, operator_confirmed=True, snapshot_age_ms=5.0)
    replay = gate.arbitrate(
        DriveCommandEnvelope(42, 1, t_rearm + 20_000_000, 100, "control", 0.05, 0.0, 14, 14),
        _good_tof(t_rearm + 25_000_000, seq=10),
        t_rearm + 25_000_000,
    )
    assert replay.state == SafetyStateCode.FAULT_LATCHED
    assert replay.first_fault_reason == "SESSION_MISMATCH"


@pytest.mark.parametrize(
    ("bad_cmd", "bad_tof_left", "tof_age_ms", "expected_reason"),
    [
        (DriveCommandEnvelope(99, 1, 2_000_000_000, 100, "control", 0.05, 0.0, 14, 14), 76, 0, "SESSION_MISMATCH"),
        (DriveCommandEnvelope(7, 0, 2_000_000_000, 100, "control", 0.05, 0.0, 14, 14), 76, 0, "NON_MONOTONIC_SEQ"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", -0.015, 0.0, -12, -12), 76, 0, "REVERSE_FORBIDDEN"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", math.nan, 0.0, 14, 14), 76, 0, "NONFINITE_COMMAND"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", 0.05, 0.0, 32767, 14), 76, 0, "INVALID_DRIVE_CODE"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", 0.0, 0.0, 14, 14), 76, 0, "ZERO_VEL_NONZERO_CODE"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "docking", 0.01, 0.0, 12, 12), 76, 0, "DOCK_ENTRY_NOT_PERMITTED"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", 0.05, 0.0, 14, 14), 276, 0, "TOF_OUT_OF_WINDOW:tof2_left:276"),
        (DriveCommandEnvelope(7, 1, 2_000_000_000, 100, "control", 0.05, 0.0, 14, 14), 76, 150, "TOF_STALE:tof2_left"),
    ],
)
def test_p0_fault_triggers_latch(
    bad_cmd: DriveCommandEnvelope, bad_tof_left: int, tof_age_ms: int, expected_reason: str
) -> None:
    gate = _armed_gate(session_id=7)
    now_ns = 2_000_000_000
    tof = _good_tof(now_ns, left_mm=bad_tof_left, seq=4)
    if tof_age_ms > 0:
        tof["tof2_left"] = TofReading(76, now_ns - tof_age_ms * 1_000_000, seq=4, status=TofStatus.OK)
    dec = gate.arbitrate(bad_cmd, tof, now_ns)
    assert dec.state == SafetyStateCode.FAULT_LATCHED
    assert not dec.motion_allowed
    assert dec.first_fault_reason == expected_reason


def test_reverse_budget_consumption_and_stopping_margin() -> None:
    p0 = _verified_p0(
        reverse_budget_mm=50.0,
        rear_drop_protection_verified=True,
        bridge_and_guides_verified=True,
    )
    gate = _armed_gate(session_id=11, p0=p0)
    t = 2_000_000_000
    rev = DriveCommandEnvelope(11, 1, t, 100, "docking", -0.015, 0.0, -12, -12, roller_enable=True)
    ok = gate.arbitrate(rev, _good_tof(t, seq=4), t, reverse_step_mm=30.0, dock_entry_permitted=True)
    assert ok.command_accepted and not ok.roller_enable
    over = DriveCommandEnvelope(11, 2, t + 10_000_000, 100, "docking", -0.015, 0.0, -12, -12)
    blocked = gate.arbitrate(over, _good_tof(t + 10_000_000, seq=5), t + 10_000_000, reverse_step_mm=30.0, dock_entry_permitted=True)
    assert blocked.state == SafetyStateCode.FAULT_LATCHED
    assert blocked.first_fault_reason == "REVERSE_FORBIDDEN"

    d_stop = worst_case_stopping_distance_m(0.015, 0.050, a_down_mps2=3.355, b_brake_mps2=1.0)
    assert d_stop == pytest.approx(0.02164, abs=1e-4)
    assert not is_stopping_margin_sufficient(0.030, d_stop)
    assert is_stopping_margin_sufficient(0.040, d_stop)
    assert not is_stopping_margin_sufficient(0.100, d_stop, measured_disp_m=math.nan)
    assert math.isinf(worst_case_stopping_distance_m(0.015, 0.050, b_brake_mps2=0.0))
    assert not is_stopping_margin_sufficient(0.100, math.inf)
