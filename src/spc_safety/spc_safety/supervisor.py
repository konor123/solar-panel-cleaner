"""Safety cycle for replaying independent sources and service requests."""

import math
from dataclasses import dataclass

from .safety_gate import DriveCommandEnvelope, SafetyGate, TofReading
from .safety_gate import SafetyStateCode as State

CYCLE_NS = 50_000_000
MAX_INPUT_AGE_NS = 100_000_000


@dataclass(frozen=True)
class Envelope:
    """Approved panel rectangle and stopping envelope in panel coordinates."""

    bounds: tuple[float, float, float, float]
    reach_x_m: float
    reach_y_m: float

    def contains(self, x, y, error_x, error_y):
        left, bottom, right, top = self.bounds
        rx, ry = self.reach_x_m, self.reach_y_m
        if not all(map(math.isfinite, (*self.bounds, rx, ry, x, y, error_x, error_y))):
            return False
        return (
            rx > 0
            and ry > 0
            and 0 <= error_x < 0.08
            and 0 <= error_y < 0.08
            and left + rx + error_x < x < right - rx - error_x
            and bottom + ry + error_y < y < top - ry - error_y
        )


@dataclass(frozen=True)
class Observation:
    hardware_ns: int
    serial_connected: bool
    bms_verified: bool
    brake_confirmed: bool
    roller_running: bool
    localization_ns: int
    integrity_ok: bool
    x: float
    y: float
    error_x: float
    error_y: float
    tof_rx_ns: int
    readings: dict[str, TofReading]

    def fault(self, now, envelope, *, stopped):
        if any(
            type(t) is not int or t < 0 or not 0 <= now - t <= MAX_INPUT_AGE_NS
            for t in (self.hardware_ns, self.localization_ns, self.tof_rx_ns)
        ):
            return "INPUT_TIMEOUT"
        if any(
            type(r.acq_monotonic_ns) is not int or r.acq_monotonic_ns > self.tof_rx_ns
            for r in self.readings.values()
        ):
            return "INVALID_TOF_TIMING"
        if self.serial_connected is not True or self.bms_verified is not True:
            return "HARDWARE_UNAVAILABLE"
        if type(self.roller_running) is not bool or type(self.brake_confirmed) is not bool:
            return "INVALID_FEEDBACK"
        if stopped and (self.brake_confirmed is not True or self.roller_running is not False):
            return "STOP_UNCONFIRMED"
        if self.integrity_ok is not True:
            return "LOCALIZATION_LOST"
        if not envelope.contains(self.x, self.y, self.error_x, self.error_y):
            return "OUTSIDE_GEOFENCE"
        return ""


class Supervisor:
    """One command owner per session. Only an explicit stop permits handover."""

    def __init__(self, gate: SafetyGate, envelope: Envelope):
        self.gate = gate
        self.envelope = envelope
        self.owner = None
        self.last_tick = None
        self.observation = None
        self.last_set = None

    def _fault(self, now, stopped=True):
        if not self.observation:
            return "INPUT_MISSING"
        return self.observation.fault(now, self.envelope, stopped=stopped)

    def _fresh(self, now):
        if self._fault(now) or not self.gate.p0_drive_ready():
            return False
        return self.gate.evaluate_tof(self.observation.readings, now)[0]

    def request_arm(self, now, session, arm, confirmed, owner="control"):
        g = self.gate
        if type(session) is not int or session != g.session_id or confirmed is not True:
            return False
        if arm is False:
            if g.state == State.FAULT_LATCHED:
                return False
            g.disarm()
            self.owner = self.observation = self.last_set = None
            return g.state == State.DISARMED
        if (
            arm is not True
            or owner not in ("control", "docking")
            or g.state != State.SELF_TEST
            or self.last_tick is None
            or not 0 <= now - self.last_tick <= CYCLE_NS
            or not self._fresh(now)
        ):
            return False
        if not g.arm(True, confirmed, (now - self.last_tick) / 1e6):
            return False
        self.owner = owner
        return True

    def reset(self, now, session, cleared, confirmed):
        g = self.gate
        if (
            type(session) is not int
            or session != g.session_id
            or g.state != State.FAULT_LATCHED
            or cleared is not True
            or confirmed is not True
            or not self._fresh(now)
        ):
            return False
        if not g.reset_latch(cleared, confirmed):
            return False
        self.owner = self.observation = self.last_set = None
        return True

    def tick(
        self,
        now: int,
        observation: Observation | None,
        candidates: list[tuple[str, DriveCommandEnvelope]],
        *,
        dock_entry_permitted=False,
        reverse_step_mm=0.0,
    ):
        g = self.gate
        if type(now) is not int or not 0 <= now < 2**64:
            raise ValueError("invalid monotonic time")
        late = self.last_tick is not None and not 0 < now - self.last_tick <= CYCLE_NS
        self.last_tick, self.observation = now, observation
        if g.state == State.FAULT_LATCHED:
            return g.stopped()
        armed = g.state == State.ARMED
        reason = self._fault(now, stopped=not armed)
        if armed:
            if late:
                return g.trip(301, "CYCLE_DEADLINE")
            if reason:
                return g.trip(302, reason)
            if len(candidates) > 1:
                return g.trip(303, "SOURCE_CONFLICT")
            cmd = None
            if candidates:
                sender, cmd = candidates[0]
                if sender != self.owner or cmd.source != sender:
                    return g.trip(304, "SOURCE_MISMATCH")
                if sender == "docking" and abs(cmd.linear_x_mps) > 0.015:
                    return g.trip(305, "DOCK_SPEED")
            result = g.arbitrate(
                cmd, observation.readings, now, reverse_step_mm, dock_entry_permitted
            )
            if observation.roller_running and not result.roller_enable:
                return g.trip(306, "UNEXPECTED_ROLLER")
            return result
        if late or reason or candidates or not g.p0_drive_ready():
            g.consecutive_tof_sets = 0
        elif observation.tof_rx_ns != self.last_set:
            self.last_set = observation.tof_rx_ns
            g.run_self_test(observation.readings, now)
        else:
            g.evaluate_tof(observation.readings, now)
        return g.stopped()
