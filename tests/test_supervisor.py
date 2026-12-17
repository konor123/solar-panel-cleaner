import math
from dataclasses import replace

import pytest
from spc_safety.safety_gate import (
    DriveCommandEnvelope,
    P0Flags,
    RunMode,
    SafetyGate,
    TofChannelConfig,
    TofReading,
)
from spc_safety.safety_gate import SafetyStateCode as State
from spc_safety.supervisor import CYCLE_NS, Envelope, Observation, Supervisor

RANGES = {"tof2_left": 76, "tof3_right": 119, "tof4_front": 98}


def sample(n):
    stamp = n * CYCLE_NS
    readings = {key: TofReading(value, stamp, n) for key, value in RANGES.items()}
    return Observation(
        stamp, True, True, True, False, stamp, True, 1.0, 1.0, 0.01, 0.01, stamp, readings
    )


def build():
    flags = P0Flags(True, True, True, True, derived_tof_deadline_ms=100.0)
    windows = {key: TofChannelConfig(key, val - 20, val + 20) for key, val in RANGES.items()}
    gate = SafetyGate(RunMode.AUTONOMY, 5, flags, windows)
    return Supervisor(gate, Envelope((0.0, 0.0, 3.0, 2.0), 0.4, 0.3))


def ready(owner="control"):
    s = build()
    for n in range(1, 4):
        assert not s.tick(n * CYCLE_NS, sample(n), []).motion_allowed
    assert not s.request_arm(3 * CYCLE_NS, 4, True, True)
    assert not s.request_arm(3 * CYCLE_NS, 5, True, False)
    assert s.request_arm(3 * CYCLE_NS, 5, True, True, owner)
    return s


def cmd(n=4, **changes):
    c = DriveCommandEnvelope(5, n, n * CYCLE_NS, 100, "control", 0.01, 0.0, 12, 12, True)
    return replace(c, **changes)


@pytest.mark.parametrize(
    "changes",
    [
        {"x": 0.41},
        {"error_x": 0.08},
        {"error_y": math.nan},
        {"integrity_ok": False},
        {"hardware_ns": 0},
        {"serial_connected": False},
        {"bms_verified": False},
        {"localization_ns": 4 * CYCLE_NS + 1},
        {"tof_rx_ns": 0},
    ],
)
def test_fault_preserved_through_reconnection_and_manual_recovery(changes):
    s = ready()
    d = s.tick(4 * CYCLE_NS, replace(sample(4), **changes), [("control", cmd())])
    assert d.state == State.FAULT_LATCHED and not d.roller_enable
    assert s.tick(5 * CYCLE_NS, None, []) == d
    assert not s.reset(5 * CYCLE_NS, 5, True, True)
    assert s.tick(6 * CYCLE_NS, sample(6), []) == d
    assert not s.request_arm(6 * CYCLE_NS, 5, False, True)
    assert not s.reset(6 * CYCLE_NS, 4, True, True)
    assert s.reset(6 * CYCLE_NS, 5, True, True)
    assert s.gate.state == State.DISARMED and s.gate.session_id == 6
    assert not s.request_arm(6 * CYCLE_NS, 6, True, True)


def test_duplicate_set_does_not_count_and_manual_handover_needs_fresh_data():
    s = build()
    for i in range(3):
        s.tick((i + 1) * CYCLE_NS, sample(1), [])
    assert not s.request_arm(3 * CYCLE_NS, 5, True, True)
    s = ready()
    assert s.tick(4 * CYCLE_NS, sample(4), [("control", cmd())]).roller_enable
    assert s.request_arm(4 * CYCLE_NS, 5, False, True)
    assert s.gate.session_id == 6
    for n in range(5, 8):
        s.tick(n * CYCLE_NS, sample(n), [])
    assert s.request_arm(7 * CYCLE_NS, 6, True, True, "docking")
    d = s.tick(
        8 * CYCLE_NS, sample(8), [("docking", cmd(8, source="docking"))], dock_entry_permitted=True
    )
    assert d.first_fault_reason == "SESSION_MISMATCH"


@pytest.mark.parametrize(
    "commands,reason",
    [
        ([], "CMD_MISSING"),
        ([("docking", cmd())], "SOURCE_MISMATCH"),
        ([("control", cmd()), ("docking", cmd(source="docking"))], "SOURCE_CONFLICT"),
        ([("control", cmd(seq=math.nan))], "NON_MONOTONIC_SEQ"),
        ([("control", cmd(ttl_ms=math.nan))], "COMMAND_TTL_EXPIRED"),
        ([("control", cmd(stamp_monotonic_ns=math.nan))], "COMMAND_TTL_EXPIRED"),
        ([("control", cmd(left_code=12.5))], "INVALID_DRIVE_CODE"),
        ([("control", cmd(left_code=-12))], "REVERSE_FORBIDDEN"),
    ],
)
def test_arbitration_fails_closed(commands, reason):
    d = ready().tick(4 * CYCLE_NS, sample(4), commands)
    assert d.first_fault_reason == reason and not d.motion_allowed


def test_deadline_and_exhausted_session():
    s = ready()
    assert s.tick(4 * CYCLE_NS + 1, sample(4), []).first_fault_reason == "CYCLE_DEADLINE"
    s = ready()
    s.gate.session_id = 2**64 - 1
    assert not s.request_arm(3 * CYCLE_NS, s.gate.session_id, False, True)
    assert s.gate.state == State.FAULT_LATCHED


def test_future_acquisition_relative_to_receipt_trips():
    s = ready()
    observation = replace(sample(4), tof_rx_ns=4 * CYCLE_NS - 1)
    assert s.tick(4 * CYCLE_NS, observation, []).first_fault_reason == "INVALID_TOF_TIMING"
