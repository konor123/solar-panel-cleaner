"""Safety gating for autonomous drive commands."""

from dataclasses import dataclass
from enum import Enum, IntEnum
import math

TOF_DIAGNOSTIC_CAP_MS = 250
DOWNWARD_CHANNELS = ("tof2_left", "tof3_right", "tof4_front")


class RunMode(str, Enum):
    """Operating mode for the safety gate."""

    VENDOR = "vendor"
    SHADOW = "shadow"
    AUTONOMY = "autonomy"


class SafetyStateCode(IntEnum):
    """Safety gate state."""

    DISARMED = 0
    SELF_TEST = 1
    ARMED = 2
    FAULT_LATCHED = 3


class TofStatus(IntEnum):
    """Time-of-flight sensor status."""

    OK = 0
    INVALID = 1
    STALE = 2
    STUCK = 3
    OUT_OF_WINDOW = 4


@dataclass
class P0Flags:
    """Prerequisites and operating-area constraints for powered motion."""

    real_drop_protection_verified: bool = False
    unpowered_hold_verified: bool = False
    bms_regen_verified: bool = False
    stop_margin_verified: bool = False
    rear_drop_protection_verified: bool = False
    bridge_and_guides_verified: bool = False
    reverse_budget_mm: float = 0.0
    derived_tof_deadline_ms: float = 0.0
    flat_ground_test: bool = False
    ground_beyond_panel_supported: bool = False


@dataclass
class TofChannelConfig:
    """Valid range for one time-of-flight channel."""

    name: str
    min_mm: int
    max_mm: int


@dataclass
class TofReading:
    """One time-of-flight measurement."""

    range_mm: int
    acq_monotonic_ns: int
    seq: int = 0
    status: TofStatus = TofStatus.OK


@dataclass
class DriveCommandEnvelope:
    """A sequenced drive command and its validity metadata."""

    session_id: int
    seq: int
    stamp_monotonic_ns: int
    ttl_ms: int
    source: str
    linear_x_mps: float = 0.0
    angular_z_rps: float = 0.0
    left_code: int = 0
    right_code: int = 0
    roller_enable: bool = False
    emergency_stop: bool = False


@dataclass
class SafetyDecision:
    """The gate's disposition of a drive command."""

    state: SafetyStateCode
    motion_allowed: bool
    roller_allowed: bool
    reverse_allowed: bool
    command_accepted: bool
    first_fault_code: int
    first_fault_reason: str
    left_code: int
    right_code: int
    roller_enable: bool


def _is_valid_drive_code(code: int) -> bool:
    """Allow stop (0) or calibrated discrete speed codes 12–19 (signed)."""
    return type(code) is int and (code == 0 or 12 <= abs(code) <= 19)


def worst_case_stopping_distance_m(
    v_mps: float,
    t_delay_s: float,
    a_down_mps2: float = 3.355,
    b_brake_mps2: float = 1.0,
) -> float:
    """Return the delay-plus-braking stopping distance, or infinity if invalid."""

    if (
        not all(math.isfinite(x) for x in (v_mps, t_delay_s, a_down_mps2, b_brake_mps2))
        or b_brake_mps2 <= 0.0
        or v_mps < 0.0
        or t_delay_s < 0.0
        or a_down_mps2 < 0.0
    ):
        return math.inf
    v_peak = v_mps + a_down_mps2 * t_delay_s
    return (
        v_mps * t_delay_s
        + (a_down_mps2 / 2) * (t_delay_s**2)
        + (v_peak**2) / (2 * b_brake_mps2)
    )


def is_stopping_margin_sufficient(
    effective_L_m: float,
    d_stop_m: float,
    measured_disp_m: float = 0.0,
    measurement_error_m: float = 0.0,
    hold_margin_m: float = 0.0,
    safety_factor: float = 1.5,
) -> bool:
    """Return whether the effective stopping margin exceeds the requirement."""

    vals = (
        effective_L_m,
        d_stop_m,
        measured_disp_m,
        measurement_error_m,
        hold_margin_m,
        safety_factor,
    )
    if not all(math.isfinite(v) for v in vals):
        return False
    if (
        effective_L_m <= 0.0
        or d_stop_m < 0.0
        or measured_disp_m < 0.0
        or measurement_error_m < 0.0
        or hold_margin_m < 0.0
        or safety_factor < 1.5
    ):
        return False
    return effective_L_m > (
        safety_factor * max(d_stop_m, measured_disp_m)
        + measurement_error_m
        + hold_margin_m
    )


class SafetyGate:
    """Evaluate sensor prerequisites and arbitrate drive commands."""

    _FLOOR_TRAP_MM = 276

    def __init__(
        self,
        mode: RunMode,
        session_id: int,
        p0_flags: P0Flags,
        tof_configs: dict[str, TofChannelConfig],
        tof_max_age_ms: int = TOF_DIAGNOSTIC_CAP_MS,
        required_consecutive_tof_sets: int = 3,
        max_command_ttl_ms: int = 100,
    ):
        """Initialize a disarmed gate with strict downward ToF and session validation."""

        if type(session_id) is not int or not 0 < session_id < 2**64:
            raise ValueError("session_id must be positive")
        if (
            type(tof_max_age_ms) is not int
            or not 1 <= tof_max_age_ms <= TOF_DIAGNOSTIC_CAP_MS
            or type(required_consecutive_tof_sets) is not int
            or required_consecutive_tof_sets < 3
            or type(max_command_ttl_ms) is not int
            or not 1 <= max_command_ttl_ms <= 100
        ):
            raise ValueError("invalid timing or streak threshold")
        if not math.isfinite(p0_flags.reverse_budget_mm) or p0_flags.reverse_budget_mm < 0.0:
            raise ValueError("reverse_budget_mm must be finite and non-negative")
        for ch in DOWNWARD_CHANNELS:
            if ch not in tof_configs:
                raise ValueError(f"missing required downward ToF channel: {ch}")
        for name, cfg in tof_configs.items():
            if not (0 < cfg.min_mm < cfg.max_mm < self._FLOOR_TRAP_MM):
                raise ValueError(
                    f"invalid ToF window for {name}: [{cfg.min_mm}, {cfg.max_mm}] must stay strictly below {self._FLOOR_TRAP_MM} mm"
                )

        self.mode = mode
        self.session_id = session_id
        self.p0_flags = p0_flags
        self.tof_configs = dict(tof_configs)
        self.tof_max_age_ms = tof_max_age_ms
        self.required_consecutive_tof_sets = required_consecutive_tof_sets
        self.max_command_ttl_ms = max_command_ttl_ms

        self.state = SafetyStateCode.DISARMED
        self.consecutive_tof_sets = 0
        self.last_cmd_seq = 0
        self.first_fault_code = 0
        self.first_fault_reason = ""
        self.remaining_reverse_budget_mm = float(p0_flags.reverse_budget_mm)

        self._last_tof_seq: dict[str, int] = {}
        self._last_tof_acq_ns: dict[str, int] = {}
        self._last_tof_range: dict[str, int] = {}
        self._channel_names = DOWNWARD_CHANNELS + tuple(
            name for name in tof_configs if name not in DOWNWARD_CHANNELS
        )

    @property
    def effective_tof_max_age_ms(self) -> float:
        """Return min(diagnostic cap, derived stopping-budget deadline), or 0 if unset."""
        d = self.p0_flags.derived_tof_deadline_ms
        if not math.isfinite(d) or d <= 0.0:
            return 0.0
        return min(float(self.tof_max_age_ms), d)

    def p0_drive_ready(self) -> bool:
        """Return whether the baseline powered-drive prerequisites are met."""

        flags = self.p0_flags
        return (
            flags.real_drop_protection_verified is True
            and flags.unpowered_hold_verified is True
            and flags.bms_regen_verified is True
            and flags.stop_margin_verified is True
            and flags.flat_ground_test is False
            and flags.ground_beyond_panel_supported is False
            and type(flags.derived_tof_deadline_ms) in (int, float)
            and math.isfinite(flags.derived_tof_deadline_ms)
            and flags.derived_tof_deadline_ms > 0.0
        )

    def reverse_ready(self) -> bool:
        """Return whether reverse motion has its additional prerequisites and budget."""

        return (
            self.p0_drive_ready()
            and self.remaining_reverse_budget_mm > 0.0
            and self.p0_flags.rear_drop_protection_verified is True
            and self.p0_flags.bridge_and_guides_verified is True
        )

    def evaluate_tof(
        self,
        readings: dict[str, TofReading],
        now_ns: int,
        require_advance: bool = False,
    ) -> tuple[bool, str]:
        """Validate all configured ToF channels, freshness, windows, and advancement."""

        if type(now_ns) is not int or not 0 <= now_ns < 2**64:
            self.consecutive_tof_sets = 0
            return False, "INVALID_CLOCK"
        eff_ms = self.effective_tof_max_age_ms
        if eff_ms <= 0.0:
            self.consecutive_tof_sets = 0
            return False, "TOF_DEADLINE_UNVERIFIED"
        max_age_ns = int(eff_ms * 1_000_000)

        for name in self._channel_names:
            cfg = self.tof_configs[name]
            reading = readings.get(name)
            if reading is None:
                self.consecutive_tof_sets = 0
                return False, f"TOF_MISSING:{name}"

            if (
                type(reading.range_mm) is not int or type(reading.status) not in (int, TofStatus)
                or type(reading.seq) is not int or not 0 <= reading.seq < 2**32
                or type(reading.acq_monotonic_ns) is not int
                or not 0 <= reading.acq_monotonic_ns < 2**64
            ):
                self.consecutive_tof_sets = 0
                return False, f"TOF_INVALID:{name}"

            if reading.status != TofStatus.OK:
                self.consecutive_tof_sets = 0
                if reading.status == TofStatus.OUT_OF_WINDOW:
                    return False, f"TOF_OUT_OF_WINDOW:{name}:{reading.range_mm}"
                if reading.status == TofStatus.STALE:
                    return False, f"TOF_STALE:{name}"
                if reading.status == TofStatus.STUCK:
                    return False, f"TOF_STUCK:{name}"
                return False, f"TOF_INVALID:{name}"

            age_ns = now_ns - reading.acq_monotonic_ns
            if age_ns < 0 or age_ns > max_age_ns:
                self.consecutive_tof_sets = 0
                return False, f"TOF_STALE:{name}"

            if not cfg.min_mm <= reading.range_mm <= cfg.max_mm:
                self.consecutive_tof_sets = 0
                return False, f"TOF_OUT_OF_WINDOW:{name}:{reading.range_mm}"

            if name in self._last_tof_seq:
                prev_seq = self._last_tof_seq[name]
                prev_acq = self._last_tof_acq_ns[name]
                if reading.seq < prev_seq or reading.acq_monotonic_ns < prev_acq:
                    self.consecutive_tof_sets = 0
                    return False, f"TOF_REGRESSION:{name}"
                repeated = (
                    reading.seq == prev_seq and reading.acq_monotonic_ns == prev_acq
                    and reading.range_mm == self._last_tof_range[name]
                )
                advanced = reading.seq > prev_seq and reading.acq_monotonic_ns > prev_acq
                if not advanced and (require_advance or not repeated):
                    self.consecutive_tof_sets = 0
                    return False, f"TOF_STUCK:{name}"

        for name in self._channel_names:
            self._last_tof_seq[name] = readings[name].seq
            self._last_tof_acq_ns[name] = readings[name].acq_monotonic_ns
            self._last_tof_range[name] = readings[name].range_mm

        return True, ""

    def run_self_test(
        self, readings: dict[str, TofReading], now_ns: int
    ) -> bool:
        """Run one self-test sample requiring fresh, advancing ToF acquisitions."""

        if (
            self.mode != RunMode.AUTONOMY
            or self.state not in (SafetyStateCode.DISARMED, SafetyStateCode.SELF_TEST)
            or not self.p0_drive_ready()
        ):
            self.consecutive_tof_sets = 0
            return False

        max_age_ns = int(self.effective_tof_max_age_ms * 1_000_000)
        if any(now_ns - stamp > max_age_ns for stamp in self._last_tof_acq_ns.values()):
            self.consecutive_tof_sets = 0
        ok, _reason = self.evaluate_tof(readings, now_ns, require_advance=True)
        if not ok:
            return False

        self.consecutive_tof_sets += 1
        if self.state == SafetyStateCode.DISARMED:
            self.state = SafetyStateCode.SELF_TEST
        return self.consecutive_tof_sets >= self.required_consecutive_tof_sets

    def arm(
        self,
        is_live_snapshot: bool,
        operator_confirmed: bool,
        snapshot_age_ms: float = 0.0,
    ) -> bool:
        """Arm from SELF_TEST when all operator, P0, and live-snapshot checks pass."""

        if not self.p0_drive_ready():
            self.consecutive_tof_sets = 0
            return False
        eff_ms = self.effective_tof_max_age_ms
        if (
            self.mode != RunMode.AUTONOMY
            or self.state != SafetyStateCode.SELF_TEST
            or is_live_snapshot is not True
            or operator_confirmed is not True
            or not math.isfinite(snapshot_age_ms)
            or not 0.0 <= snapshot_age_ms <= eff_ms
            or self.consecutive_tof_sets < self.required_consecutive_tof_sets
        ):
            return False

        self.state = SafetyStateCode.ARMED
        return True

    def _latch_fault(self, code: int, reason: str) -> None:
        """Latch a fault, preserving the first recorded fault details."""

        self.state = SafetyStateCode.FAULT_LATCHED
        self.consecutive_tof_sets = 0
        if self.first_fault_code == 0:
            self.first_fault_code = code
            self.first_fault_reason = reason

    def trip(self, code: int, reason: str) -> SafetyDecision:
        self._latch_fault(code, reason)
        return self.stopped()

    def disarm(self) -> None:
        if self.state == SafetyStateCode.FAULT_LATCHED:
            return
        if self.session_id == 2**64 - 1:
            self._latch_fault(307, "SESSION_EXHAUSTED")
            return
        self.state = SafetyStateCode.DISARMED
        self.session_id += 1
        self.consecutive_tof_sets = self.last_cmd_seq = 0

    def stopped(self) -> SafetyDecision:
        """Build a stop decision using the current state and fault information."""

        return SafetyDecision(
            state=self.state,
            motion_allowed=False,
            roller_allowed=False,
            reverse_allowed=False,
            command_accepted=False,
            first_fault_code=self.first_fault_code,
            first_fault_reason=self.first_fault_reason,
            left_code=0,
            right_code=0,
            roller_enable=False,
        )

    def arbitrate(
        self,
        cmd: DriveCommandEnvelope | None,
        tof_readings: dict[str, TofReading] | None,
        now_ns: int,
        reverse_step_mm: float = 0.0,
        dock_entry_permitted: bool = False,
    ) -> SafetyDecision:
        """Validate prerequisites, sensors, and command envelope before output."""

        if self.mode != RunMode.AUTONOMY:
            return self.stopped()

        if self.state == SafetyStateCode.FAULT_LATCHED:
            return self.stopped()

        if self.state != SafetyStateCode.ARMED:
            return self.stopped()

        if not self.p0_drive_ready():
            self._latch_fault(103, "P0_PREREQUISITE_LOST")
            return self.stopped()

        if tof_readings is None:
            self._latch_fault(101, "TOF_MISSING_SET")
            return self.stopped()

        ok, reason = self.evaluate_tof(tof_readings, now_ns)
        if not ok:
            self._latch_fault(102, reason)
            return self.stopped()

        if cmd is None:
            self._latch_fault(201, "CMD_MISSING")
            return self.stopped()

        if cmd.emergency_stop or cmd.source == "safety_stop":
            self._latch_fault(202, "EMERGENCY_STOP")
            return self.stopped()

        if cmd.source not in ("control", "docking"):
            self._latch_fault(207, "INVALID_SOURCE")
            return self.stopped()

        if type(cmd.session_id) is not int or cmd.session_id != self.session_id:
            self._latch_fault(203, "SESSION_MISMATCH")
            return self.stopped()

        if type(cmd.seq) is not int or not self.last_cmd_seq < cmd.seq < 2**64:
            self._latch_fault(204, "NON_MONOTONIC_SEQ")
            return self.stopped()

        if (
            type(cmd.ttl_ms) is not int
            or type(cmd.stamp_monotonic_ns) is not int
            or cmd.stamp_monotonic_ns < 0
            or cmd.ttl_ms <= 0
            or cmd.ttl_ms > self.max_command_ttl_ms
            or cmd.stamp_monotonic_ns > now_ns
            or now_ns - cmd.stamp_monotonic_ns > cmd.ttl_ms * 1_000_000
        ):
            self._latch_fault(205, "COMMAND_TTL_EXPIRED")
            return self.stopped()

        if not (math.isfinite(cmd.linear_x_mps) and math.isfinite(cmd.angular_z_rps)):
            self._latch_fault(208, "NONFINITE_COMMAND")
            return self.stopped()

        if not (_is_valid_drive_code(cmd.left_code) and _is_valid_drive_code(cmd.right_code)):
            self._latch_fault(209, "INVALID_DRIVE_CODE")
            return self.stopped()

        if (
            cmd.linear_x_mps == 0.0
            and cmd.angular_z_rps == 0.0
            and (cmd.left_code != 0 or cmd.right_code != 0)
        ):
            self._latch_fault(210, "ZERO_VEL_NONZERO_CODE")
            return self.stopped()

        if cmd.source == "docking" and dock_entry_permitted is not True:
            self._latch_fault(211, "DOCK_ENTRY_NOT_PERMITTED")
            return self.stopped()

        is_reverse = cmd.linear_x_mps < 0.0 or min(cmd.left_code, cmd.right_code) < 0
        if is_reverse:
            if (
                not self.reverse_ready()
                or not math.isfinite(reverse_step_mm)
                or reverse_step_mm <= 0.0
                or reverse_step_mm > self.remaining_reverse_budget_mm
            ):
                self._latch_fault(206, "REVERSE_FORBIDDEN")
                return self.stopped()
            self.remaining_reverse_budget_mm -= reverse_step_mm

        self.last_cmd_seq = cmd.seq

        has_active_codes = cmd.left_code != 0 or cmd.right_code != 0
        roller_allowed = (
            cmd.source == "control"
            and cmd.linear_x_mps > 0.0
            and not is_reverse
            and has_active_codes
        )
        roller_out = cmd.roller_enable is True and roller_allowed

        return SafetyDecision(
            state=self.state,
            motion_allowed=True,
            roller_allowed=roller_allowed,
            reverse_allowed=self.reverse_ready(),
            command_accepted=True,
            first_fault_code=self.first_fault_code,
            first_fault_reason=self.first_fault_reason,
            left_code=cmd.left_code,
            right_code=cmd.right_code,
            roller_enable=roller_out,
        )

    def reset_latch(
        self,
        fault_cleared: bool,
        operator_confirmed: bool,
        new_session_id: int | None = None,
    ) -> bool:
        """Clear a latched fault, rotate session_id against replay, and return to DISARMED."""

        if self.state != SafetyStateCode.FAULT_LATCHED or not (
            fault_cleared is True and operator_confirmed is True
        ):
            return False
        if new_session_id is None:
            new_session_id = self.session_id + 1
        if type(new_session_id) is not int or not self.session_id < new_session_id < 2**64:
            return False
        self.session_id = new_session_id

        self.state = SafetyStateCode.DISARMED
        self.consecutive_tof_sets = 0
        self.last_cmd_seq = 0
        self.first_fault_code = 0
        self.first_fault_reason = ""
        return True
