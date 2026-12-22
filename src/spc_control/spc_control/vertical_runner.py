"""Standalone AI-CR02 + IMU760 runner for the 3 m x 2 m vertical N-shape trial."""

from __future__ import annotations

import argparse
import csv
import errno
import json
import math
import os
import re
import signal
import statistics
import struct
import sys
import threading
import time
from contextlib import nullcontext
from dataclasses import asdict, dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Sequence

try:
    import termios  # type: ignore
except ImportError:  # pragma: no cover - optional on non-POSIX hosts
    termios = None  # type: ignore

try:
    import fcntl  # type: ignore
except ImportError:  # pragma: no cover - optional on non-POSIX hosts
    fcntl = None  # type: ignore

try:
    import serial  # type: ignore
except ImportError:  # pragma: no cover - optional on non-hardware hosts
    serial = None  # type: ignore

_HERE = Path(__file__).resolve()
_source_dirs = [_HERE.parent.parent]
if len(_HERE.parents) > 2:
    _source_dirs.extend(_HERE.parents[2] / pkg for pkg in ("spc_hw_bridge", "spc_vision", "spc_localization"))
for _candidate in _source_dirs:
    if _candidate.is_dir():
        _cand_str = str(_candidate)
        if _cand_str not in sys.path:
            sys.path.insert(0, _cand_str)

from spc_control.dock_return import (DOCK_GUIDE_Y_OFFSET_M, DOCK_PROXIMITY_SPAN, DOCK_RANGE_MAX_MM,
                                     DOCK_RANGE_MIN_MM, DOCK_STOP_MM, DockDecision, DockReturnGuide, RearDockFeed,
                                     stationary_view, valid_rear_range)
from spc_control.run_video import RecordingPreview, RunVideo
from spc_control.vertical_route import DEFAULT_DOCK_EXIT_M, Leg, vertical_route
from spc_control.vision_travel import VisionTravel
from spc_control.vision_lane import (
    LiveVisionFeed,
    VisionControlDecision,
    VisionLaneController,
    run_stationary_vision_check,
)

DEFAULT_VISION_REF_CSV = Path("/userdata/solar_panel_cleaner_ws/trial_routes/vision_ref/grid-points.csv")

try:
    from spc_hw_bridge.ai_cr02 import (
        CMD_BRAKE_ENGAGE,
        CMD_BRAKE_RELEASE,
        CMD_DRIVER_BUS4,
        CMD_DRIVER_BUS5,
        CMD_M1_DIR,
        CMD_M1_EN,
        CMD_M1_SPD,
        CMD_M2_DIR,
        CMD_M2_EN,
        CMD_MOTORS_STOP,
        CMD_ROLLER_LEVEL,
        CMD_ROLLER_POWER,
        CMD_TOF1_MODE,
        CMD_TOF1_QUERY,
        CMD_TOF1_START,
        CMD_TOF1_STOP,
        CMD_TOF2_MODE,
        CMD_TOF2_QUERY,
        CMD_TOF2_START,
        CMD_TOF2_STOP,
        CMD_TOF3_MODE,
        CMD_TOF3_QUERY,
        CMD_TOF3_START,
        CMD_TOF3_STOP,
        CMD_TOF4_MODE,
        CMD_TOF4_QUERY,
        CMD_TOF4_START,
        AiCr02StreamParser,
        decode_tof_distance_mm,
        encode_frame,
    )
except ImportError:  # pragma: no cover - flat bundle fallback
    from ai_cr02 import (  # type: ignore
        CMD_BRAKE_ENGAGE,
        CMD_BRAKE_RELEASE,
        CMD_DRIVER_BUS4,
        CMD_DRIVER_BUS5,
        CMD_M1_DIR,
        CMD_M1_EN,
        CMD_M1_SPD,
        CMD_M2_DIR,
        CMD_M2_EN,
        CMD_MOTORS_STOP,
        CMD_ROLLER_LEVEL,
        CMD_ROLLER_POWER,
        CMD_TOF1_MODE,
        CMD_TOF1_QUERY,
        CMD_TOF1_START,
        CMD_TOF1_STOP,
        CMD_TOF2_MODE,
        CMD_TOF2_QUERY,
        CMD_TOF2_START,
        CMD_TOF2_STOP,
        CMD_TOF3_MODE,
        CMD_TOF3_QUERY,
        CMD_TOF3_START,
        CMD_TOF3_STOP,
        CMD_TOF4_MODE,
        CMD_TOF4_QUERY,
        CMD_TOF4_START,
        AiCr02StreamParser,
        decode_tof_distance_mm,
        encode_frame,
    )

CMD_M2_SPD = 0x54
MIN_DRIVE_CODE = 13
IMU_TIMEOUT_S = 2.0
DRIVER_FAULT_CONSECUTIVE = 3
CLEANING_ROLLER_LEVEL = 10
_ROLLER_OFF = (bytes([CMD_ROLLER_LEVEL, 0]), bytes([CMD_ROLLER_POWER, 0]))
_FLUSH_EINTR_ERRORS: tuple[type[BaseException], ...] = (
    (OSError, termios.error) if termios is not None else (OSError,)
)
STOP_FILE_PATH = Path("/tmp/spc_vertical_stop")
DEFAULT_SERIAL_LOCK_PATH = Path("/tmp/spc_ttys5.lock")
DEFAULT_COUNTS_PER_METER = 9_000_000.0
DEFAULT_UPHILL_SCALE = 0.91
DEFAULT_DOWNHILL_SCALE = 0.5974
DEFAULT_HORIZONTAL_SCALE = 0.7566
DEFAULT_DOCK_Y_OFFSET_M = DOCK_GUIDE_Y_OFFSET_M
DEFAULT_CRUISE_CODE = 15
DEFAULT_SLOW_CODE = 14
DEFAULT_DOWNHILL_CODE = 14
DEFAULT_TURN_CODE = 14
DEFAULT_TOF_EDGE_HOLD_S = 2.0
ACTIVE_TOFS = ("tof2", "tof3", "tof4")
SIDE_TOFS = ("tof2", "tof3")
SIDE_TOF_TRIGGER_CONSECUTIVE = 2
SIDE_TOF_CLEAR_CONSECUTIVE = 2
SIDE_TOF_MAX_YAW_OFFSET_DEG = 15.0
SIDE_TOF_INVALID_RELEASE = 6
SIDE_TOF_STALE_RELEASE_S = 3.0
SIDE_TOF_FAIL_CONSECUTIVE = 8
SIDE_TOF_BACKOFF_BASE_S = 8.0
SIDE_TOF_BACKOFF_MAX_S = 30.0
TURN_STOP_LEAD_S = 0.10
TURN_STOP_LEAD_CAP_DEG = 4.0
TURN_FINAL_FAST_DEG = 25.0
TURN_WRONG_SPIN_CONSECUTIVE = 2
DOCK_TOF_START_M = 1.0
DOCK_BLIND_TOF_START_M = 1.00
DOCK_LOW_SPAN_TOF_START_M = 0.60
DOCK_TOF_CLOSE_EXTEND_MAX_MM = 1000
DOCK_TOF_CLOSE_EXTEND_MAX_M = 0.80
DOCK_TOF_CLOSE_FALLBACK_MM = 350
DOCK_VISION_LOSS_TOF_CYCLES = 2
DOCK_VISION_LOSS_MIN_SPAN = 0.03
DOCK_VISION_LOSS_MIN_FRAMES = 2
DOCK_VISION_LOSS_MAX_ORIGIN_M = 1.5
DOCK_TOF_LOSS_CONSECUTIVE = 3
DOCK_TOF_WARMUP_MISSES = 6
DOCK_TOF_START_MAX_ATTEMPTS = 8
DOCK_TOF_RETRY_COOLDOWN_S = 3.0
DOCK_TOF_PROBE_INTERVAL_S = 2.0
DOCK_TOF_PROBE_MAX_FAILS = 15
DRIVER_INITIAL_QUERY_ATTEMPTS = 6
RECOVERY_POSITION_ATTEMPTS = 4
DOCK_FINAL_SLOW_MM = 350
DOCK_SENSOR_READY_TIMEOUT_S = 3.0
DOCK_YAW_LEAD_S = 0.25
DOCK_YAW_LEAD_CAP_DEG = 2.5
DOCK_GUIDE_DEADBAND_DEG = 0.50
DOCK_ROUTE_DEADBAND_DEG = 0.50
DOWNHILL_YAW_DEADBAND_DEG = 2.0
VISION_IMU_SNAP_MIN_CONSEC = 3
VISION_IMU_SNAP_MAX_GYRO_DPS = 3.0
VISION_IMU_SNAP_MAX_SPREAD_DEG = 2.0
VISION_IMU_SNAP_MIN_ERR_DEG = 0.3
VISION_IMU_SNAP_MAX_ERR_DEG = 10.0
VISION_IMU_SNAP_GAIN = 0.5
VISION_IMU_SNAP_MAX_STEP_DEG = 1.0
VISION_IMU_SNAP_COOLDOWN_S = 1.0
VISION_IMU_SNAP_MAX_PER_LEG_DEG = 4.0
INTER_LEG_SETTLE_S = 0.05
RETREAT_MAX_M = 0.20
RETREAT_NON_CLEANING_MAX_M = 0.04
RETREAT_DOWNHILL_TURN_MAX_M = 0.10
RETREAT_UPHILL_TURN_MAX_M = 0.10
RETREAT_MAX_ATTEMPTS_PER_LEG = 8
RETREAT_TIMEOUT_S = 30.0
RETREAT_HEADING_MAX_DEG = 15.0
TURN_TIMEOUT_S = 180.0
LEG_MIN_TIMEOUT_S = 180.0
EXIT_DOCK_SIGN_MISMATCH_S = 8.0
EXIT_DOCK_SIGN_MISMATCH_M = 0.05
EXIT_DOCK_NO_MOTION_S = 12.0
WRONG_TURN_MIN_ELAPSED_S = 12.0
WRONG_TURN_YAW_DEG = 35.0
WRONG_TURN_ACC_X = -2.0
WRONG_TURN_CONSECUTIVE = 10
RETREAT_ESCALATE_S = 0.4
RETREAT_ESCALATE_MAX_S = 1.5
RETREAT_SLIP_ESCALATE_M = 0.01
RETREAT_DOWNHILL_ACC_X_THRESHOLD = -1.0
RETREAT_PULSE_S = 0.12
RETREAT_REAR_MIN_MM = 250
RETREAT_MAX_PULSES = 3
RANGE_SENTINELS = (8190, 8191)


def is_downward_range(mm: object) -> bool:
    """Return True for valid downward ToF readings, including VL53L0X out-of-range sentinels (8190/8191)."""
    return valid_rear_range(mm) or (type(mm) is int and mm in RANGE_SENTINELS)


def is_downward_edge(mm: object, threshold_mm: int) -> bool:
    """Return True when a downward ToF reading exceeds threshold or reports out-of-range cliff (8190/8191)."""
    return is_downward_range(mm) and mm > threshold_mm
SAFE_STOP_X_TOL_DEG = 10.0
SAFE_STOP_X_DONE_DEG = 5.0
SAFE_STOP_ALIGN_TIMEOUT_S = 22.0

_RE_POS = re.compile(r"Pos=(-?\d+)")
_RE_VOLT = re.compile(r"V=(-?\d+)V")
_RE_CURR = re.compile(r"I=(-?\d+)mA")
_RE_SPD = re.compile(r"Spd=(-?\d+)erpm")
_RE_FAULT = re.compile(r"Fault:\s*(\d+)")
_RE_TOF_TEXT = re.compile(r"TOF([1-4]):\s*(\d+)\s*mm")

_TOF_CMDS = {
    "tof1": CMD_TOF1_QUERY,
    "tof2": CMD_TOF2_QUERY,
    "tof3": CMD_TOF3_QUERY,
    "tof4": CMD_TOF4_QUERY,
}
_TOF_ENABLE_CMDS = {
    "tof2": (CMD_TOF2_MODE, CMD_TOF2_START),
    "tof3": (CMD_TOF3_MODE, CMD_TOF3_START),
    "tof4": (CMD_TOF4_MODE, CMD_TOF4_START),
    "tof1": (CMD_TOF1_MODE, CMD_TOF1_START),
}


def wrap_deg(angle_deg: float) -> float:
    """Wrap *angle_deg* into (-180, 180]."""
    wrapped = math.remainder(angle_deg, 360.0)
    if wrapped <= -180.0:
        wrapped += 360.0
    if wrapped == -0.0:
        return 0.0
    return wrapped


def snap_yaw_90(angle_deg: float) -> float:
    """Snap an angle in degrees to the nearest 90-degree multiple in (-180, 180]."""
    if not math.isfinite(angle_deg):
        raise ValueError(f"angle_deg must be finite, got {angle_deg}")
    return wrap_deg(round(angle_deg / 90.0) * 90.0)


def clamp_code(code: int, min_code: int = MIN_DRIVE_CODE, max_code: int = 16) -> int:
    """Clamp discrete AI-CR02 speed code."""
    return max(min_code, min(max_code, int(code)))


def compute_leg_target_counts(
    leg: Leg,
    prev_xy: tuple[float, float],
    counts_per_meter: float,
    uphill_scale: float,
    downhill_scale: float,
    horizontal_scale: float = DEFAULT_HORIZONTAL_SCALE,
) -> int:
    """Return signed-magnitude target encoder counts for a straight leg."""
    if not math.isfinite(counts_per_meter) or counts_per_meter <= 0:
        raise ValueError("counts_per_meter must be finite and positive")
    dist_m = math.hypot(leg.x_m - prev_xy[0], leg.y_m - prev_xy[1])
    if leg.action == "uphill":
        scale = uphill_scale
    elif leg.action == "downhill":
        scale = downhill_scale
    else:
        scale = horizontal_scale
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError(f"invalid scale {scale} for {leg.action}")
    return round(dist_m * counts_per_meter * scale)


def downhill_trim_counts(m1: int, m2: int, target: int, counts_per_meter: float) -> int:
    """Never extend downhill travel past the nominal encoder target."""
    return 0


def compute_straight_codes(
    yaw_err_deg: float,
    base_code: int,
    reverse: bool = False,
    deadband_deg: float = 1.5,
    min_code: int = MIN_DRIVE_CODE,
    max_code: int = 16,
) -> tuple[int, int]:
    """Compute (m1_right_code, m2_left_code) differential steering trim."""
    base = clamp_code(base_code, min_code, max_code)
    if abs(yaw_err_deg) <= deadband_deg:
        return (base, base)

    # M1 is physical RIGHT, M2 is physical LEFT.
    # +yaw_err means we need CCW (+yaw, nose LEFT):
    #   forward -> M1 faster than M2
    #   reverse -> M2 backward faster than M1
    need_m1_faster = (yaw_err_deg > 0.0) if not reverse else (yaw_err_deg < 0.0)
    if base > min_code:
        if need_m1_faster:
            return (base, clamp_code(base - 1, min_code, max_code))
        return (clamp_code(base - 1, min_code, max_code), base)
    if need_m1_faster:
        return (clamp_code(base + 1, min_code, max_code), base)
    return (base, clamp_code(base + 1, min_code, max_code))


def downhill_balance(
    codes: tuple[int, int], right: int, left: int, yaw_error: float, counts_per_meter: float,
) -> tuple[int, int]:
    """Remove excess drive on the leading wheel regardless of heading error."""
    lead = right - left
    tolerance = max(.025 * counts_per_meter, .10 * (right + left) / 2)
    if min(right, left) <= 0 or abs(lead) <= tolerance:
        return codes
    if lead * (codes[0] - codes[1]) > 0:
        return (min(codes),) * 2
    return codes


def x_leg_uphill_motor(leg: Leg) -> str | None:
    """Return the uphill track motor ('m1' right, 'm2' left) for X-axis legs, else None."""
    if leg.action in ("exit_dock", "shift_lane", "reverse_to_dock"):
        return "m1"
    if leg.action == "return_to_staging":
        return "m2"
    return None


def compute_x_differential_codes(
    uphill_motor: str,
    uphill_counts: int,
    downhill_counts: int,
    yaw_deg: float,
    target_yaw_deg: float,
    base_code: int,
    *,
    ratio: float = 0.95,
    reverse: bool = False,
    deadband_counts: int | None = None,
    downhill_tilt_limit_deg: float = -2.0,
    uphill_tilt_cap_deg: float = 3.5,
    min_code: int = MIN_DRIVE_CODE,
    max_code: int = 16,
) -> tuple[int, int]:
    """Compute (m1_right_code, m2_left_code) holding an uphill-wheel drive ratio on X legs."""
    base = clamp_code(base_code, min_code, max_code)
    if ratio >= 1.0:
        return compute_straight_codes(
            wrap_deg(target_yaw_deg - yaw_deg),
            base,
            reverse=reverse,
            min_code=min_code,
            max_code=max_code,
        )

    dyaw = wrap_deg(yaw_deg - target_yaw_deg)
    if uphill_motor == "m1" and not reverse:
        path_uphill_deg = -dyaw
    elif uphill_motor == "m2" and not reverse:
        path_uphill_deg = dyaw
    elif uphill_motor == "m1" and reverse:
        path_uphill_deg = dyaw
    elif uphill_motor == "m2" and reverse:
        path_uphill_deg = -dyaw
    else:
        raise ValueError(f"invalid uphill_motor: {uphill_motor}")

    downhill_motor = "m2" if uphill_motor == "m1" else "m1"

    def _apply(slow_side: str | None) -> tuple[int, int]:
        if slow_side is None:
            return (base, base)
        if slow_side == "m1":
            if base > min_code:
                return (clamp_code(base - 1, min_code, max_code), base)
            return (base, clamp_code(base + 1, min_code, max_code))
        if base > min_code:
            return (base, clamp_code(base - 1, min_code, max_code))
        return (clamp_code(base + 1, min_code, max_code), base)

    if path_uphill_deg < downhill_tilt_limit_deg:
        return _apply(uphill_motor)
    if path_uphill_deg > uphill_tilt_cap_deg + 1.5:
        return _apply(downhill_motor)
    if path_uphill_deg > uphill_tilt_cap_deg:
        return _apply(None)

    eff_deadband = (
        deadband_counts
        if deadband_counts is not None
        else min(45_000, max(10_000, int(round((1.0 - ratio) * 1_500_000))))
    )
    rev_deadband = max(225_000, 3 * eff_deadband)
    err_c = abs(uphill_counts) - ratio * abs(downhill_counts)
    if err_c > eff_deadband:
        return _apply(uphill_motor)
    if err_c < -rev_deadband:
        return _apply(downhill_motor)
    return _apply(None)


def compute_turn_command(
    yaw_err_deg: float,
    turn_code: int = 13,
    slow_turn_code: int = MIN_DRIVE_CODE,
    slow_band_deg: float = 25.0,
) -> tuple[int, int, int, int]:
    """Return equal-and-opposite track commands for an in-place yaw correction.

    Equal track speeds are required: any left/right speed bias translates the
    body and produces a +Y offset while the route assumes a fixed pivot.
    """
    eff_turn = max(MIN_DRIVE_CODE, int(turn_code))
    eff_slow = max(MIN_DRIVE_CODE, int(slow_turn_code))
    code = eff_slow if abs(yaw_err_deg) <= slow_band_deg else eff_turn
    if yaw_err_deg < 0.0:
        # CW / RIGHT turn (-yaw): LEFT (M2) forward, RIGHT (M1) reverse
        return (0, code, 1, code)
    # CCW / LEFT turn (+yaw): RIGHT (M1) forward, LEFT (M2) reverse
    return (1, code, 0, code)


def compute_side_tof_steer_codes(
    side: str,
    base_code: int,
    *,
    yaw_deg: float,
    target_yaw_deg: float,
    reverse: bool = False,
    max_yaw_offset_deg: float = SIDE_TOF_MAX_YAW_OFFSET_DEG,
    min_code: int = MIN_DRIVE_CODE,
    max_code: int = 16,
) -> tuple[int, int]:
    """Rotate the wheel on the edge-detected side more to steer back inward."""
    if side not in SIDE_TOFS:
        raise ValueError(f"invalid side ToF channel: {side}")
    base = clamp_code(base_code, min_code, max_code)
    inward_sign = (-1.0 if side == "tof2" else 1.0) * (-1.0 if reverse else 1.0)
    if math.isfinite(yaw_deg) and math.isfinite(target_yaw_deg) and max_yaw_offset_deg > 0.0:
        inward_yaw_deg = inward_sign * wrap_deg(yaw_deg - target_yaw_deg)
        if inward_yaw_deg >= max_yaw_offset_deg:
            capped_target = wrap_deg(target_yaw_deg + inward_sign * max_yaw_offset_deg)
            return compute_straight_codes(
                wrap_deg(capped_target - yaw_deg),
                base,
                reverse=reverse,
                deadband_deg=1.5,
                min_code=min_code,
                max_code=max_code,
            )
    if base < max_code:
        fast = clamp_code(base + 1, min_code, max_code)
        slow = base
    else:
        fast = base
        slow = clamp_code(base - 1, min_code, max_code)
    return (slow, fast) if side == "tof2" else (fast, slow)


def apply_turn_side_tof_bias(
    side: str,
    m1_dir: int,
    m1_code: int,
    m2_dir: int,
    m2_code: int,
    *,
    min_code: int = MIN_DRIVE_CODE,
    max_code: int = 16,
) -> tuple[int, int, int, int]:
    """Bias a pivot turn so the wheel on the edge-detected side rotates more."""
    if side not in SIDE_TOFS:
        raise ValueError(f"invalid side ToF channel: {side}")
    c1 = clamp_code(m1_code, min_code, max_code)
    c2 = clamp_code(m2_code, min_code, max_code)
    if side == "tof2":
        if m2_dir == 1:
            if c2 < max_code:
                c2 = clamp_code(c2 + 1, min_code, max_code)
            else:
                c1 = clamp_code(c1 - 1, min_code, max_code)
        else:
            if c1 > min_code:
                c1 = clamp_code(c1 - 1, min_code, max_code)
            else:
                c2 = clamp_code(c2 + 1, min_code, max_code)
    else:
        if m1_dir == 1:
            if c1 < max_code:
                c1 = clamp_code(c1 + 1, min_code, max_code)
            else:
                c2 = clamp_code(c2 - 1, min_code, max_code)
        else:
            if c2 > min_code:
                c2 = clamp_code(c2 - 1, min_code, max_code)
            else:
                c1 = clamp_code(c1 + 1, min_code, max_code)
    return (m1_dir, c1, m2_dir, c2)


class _SideTofSteerState:
    """Tracks active inward wheel-differential recovery for side ToF2/ToF3 edges."""

    def __init__(self) -> None:
        self.active_channel: str | None = None
        self.edge_mm: int | None = None
        self.clear_count = 0
        self.invalid_streak = 0
        self.last_edge_s = 0.0
        self.active_event: dict[str, Any] | None = None

    def snapshot(self) -> dict[str, Any] | None:
        if self.active_channel is None:
            return None
        return {
            "channel": self.active_channel,
            "wheel": "m2" if self.active_channel == "tof2" else "m1",
            "edge_mm": self.edge_mm,
            "clear_count": self.clear_count,
        }

    def close_if_active(
        self,
        now_s: float,
        run_t0: float,
        status: str = "LEG_END",
        **extra: Any,
    ) -> None:
        if self.active_event is not None:
            self.active_event.update(
                status=status,
                end_s=round(now_s - run_t0, 3),
                **extra,
            )
        self.active_channel = None
        self.edge_mm = None
        self.clear_count = 0
        self.invalid_streak = 0
        self.active_event = None

    def update(
        self,
        ch: str,
        mm: int | None,
        confirmed_edge: bool | None,
        *,
        now_s: float,
        leg_idx: int,
        action: str,
        run_t0: float,
        events_log: list[dict[str, Any]],
    ) -> tuple[bool, bool]:
        if confirmed_edge is True:
            if self.active_channel is None:
                self.active_channel = ch
                self.edge_mm = mm
                self.clear_count = 0
                self.invalid_streak = 0
                self.last_edge_s = now_s
                event: dict[str, Any] = {
                    "leg_idx": leg_idx,
                    "action": action,
                    "channel": ch,
                    "wheel": "m2" if ch == "tof2" else "m1",
                    "first_mm": mm,
                    "max_mm": mm,
                    "start_s": round(now_s - run_t0, 3),
                    "cycles": 0,
                    "status": "ACTIVE",
                }
                events_log.append(event)
                self.active_event = event
                return True, False
            if self.active_channel == ch:
                self.edge_mm = mm
                if self.active_event is not None and mm is not None:
                    prev_max = self.active_event.get("max_mm")
                    if prev_max is None or mm > prev_max:
                        self.active_event["max_mm"] = mm
                self.last_edge_s = now_s
                self.clear_count = 0
                self.invalid_streak = 0
                return False, False
            self.close_if_active(now_s, run_t0, status="BOTH_SIDES_RELEASED")
            return True, True
        if confirmed_edge is False:
            if self.active_channel == ch:
                self.invalid_streak = 0
                self.clear_count += 1
                if self.clear_count >= SIDE_TOF_CLEAR_CONSECUTIVE:
                    self.close_if_active(now_s, run_t0, status="RETURNED", clear_mm=mm)
                    return True, True
            return False, False
        if self.active_channel == ch:
            self.invalid_streak += 1
            if (
                self.invalid_streak >= SIDE_TOF_INVALID_RELEASE
                or (now_s - self.last_edge_s) >= SIDE_TOF_STALE_RELEASE_S
            ):
                self.close_if_active(now_s, run_t0, status="INVALID_RELEASED")
                return True, True
        return False, False


def tof_edge_triggered(
    distances_mm: dict[str, int | None],
    threshold_mm: int,
    consecutive_counts: dict[str, int],
    required_consecutive: int,
    active_channels: Sequence[str] = ("tof2", "tof3", "tof4"),
    *,
    first_trigger_s: dict[str, float] | None = None,
    now_s: float | None = None,
    hold_s: float = 0.0,
    ignore_invalid: bool = False,
) -> str | None:
    """Update consecutive edge counters and return fault reason if sustained."""
    for ch in active_channels:
        if ch not in distances_mm:
            continue
        val = distances_mm[ch]
        if ignore_invalid and not is_downward_range(val):
            consecutive_counts[ch] = 0
            if first_trigger_s is not None:
                first_trigger_s.pop(ch, None)
            continue
        if val is None or val <= 0 or val >= 0xFFFF or val > threshold_mm:
            consecutive_counts[ch] = consecutive_counts.get(ch, 0) + 1
            elapsed = 0.0
            if first_trigger_s is not None and now_s is not None:
                started = first_trigger_s.setdefault(ch, now_s)
                elapsed = max(0.0, now_s - started)
            held_long_enough = (
                hold_s <= 0.0 or first_trigger_s is None or now_s is None or elapsed >= hold_s
            )
            if consecutive_counts[ch] >= required_consecutive and held_long_enough:
                if val is None:
                    return f"TOF_TIMEOUT:{ch.upper()}"
                if val <= 0 or val >= 0xFFFF:
                    return f"TOF_INVALID:{ch.upper()}={val}"
                return f"TOF_EDGE:{ch.upper()}={val}"
        else:
            consecutive_counts[ch] = 0
            if first_trigger_s is not None:
                first_trigger_s.pop(ch, None)
    return None


def front_hazard(sample: dict[str, int | None], threshold: int) -> str | None:
    if "tof4" not in sample:
        return None
    mm = sample["tof4"]
    if mm is None:
        return "TOF_TIMEOUT:TOF4"
    if not is_downward_range(mm):
        return f"TOF_INVALID:TOF4={mm}"
    if mm > threshold:
        return f"TOF_EDGE:TOF4={mm}"
    return None


def should_align_x_on_abort(abort_reason: str | None) -> bool:
    """Return True when pivoting to horizontal X orientation before locking brakes is safe."""
    if not abort_reason:
        return False
    return not abort_reason.startswith(
        (
            "TOF_TIMEOUT:",
            "TOF_INVALID:",
            "TOF_EDGE:TOF4",
            "RETREAT_",
            "DOWNHILL_ENCODER",
            "DOWNHILL_TOF_UNVERIFIED",
            "DRIVER_FAULT",
            "IMU_TIMEOUT",
            "IMU_INVALID",
            "WRONG_TURN_DIRECTION_GRAVITY",
            "NO_ENCODER_MOTION",
            "ENCODER_SIGN_MISMATCH",
            "DOCK_",
            "HARD_STOP",
        )
    )


def choose_safe_stop_x_yaw(
    current_yaw_deg: float,
    abort_reason: str | None = None,
) -> tuple[float, float]:
    """Select (target_x_yaw_deg, yaw_err_deg) to park across the slope."""
    if abort_reason:
        abort_reason = abort_reason.replace("TOF_INVALID:", "TOF_EDGE:", 1)
    err_0 = wrap_deg(0.0 - current_yaw_deg)
    err_180 = wrap_deg(180.0 - current_yaw_deg)
    if abs(err_0) <= SAFE_STOP_X_TOL_DEG:
        return 0.0, err_0
    if abs(err_180) <= SAFE_STOP_X_TOL_DEG:
        return 180.0, err_180
    if 75.0 <= abs(current_yaw_deg) <= 105.0:
        if abort_reason and abort_reason.startswith("TOF_EDGE:TOF2"):
            target_yaw = 180.0 if current_yaw_deg < 0.0 else 0.0
        elif abort_reason and abort_reason.startswith("TOF_EDGE:TOF3"):
            target_yaw = 0.0 if current_yaw_deg < 0.0 else 180.0
        else:
            target_yaw = 0.0
    else:
        target_yaw = 0.0 if abs(err_0) <= abs(err_180) else 180.0
    return target_yaw, wrap_deg(target_yaw - current_yaw_deg)


@dataclass(frozen=True)
class ImuPacket:
    """Decoded RION IMU760 binary frame."""

    tid: int
    acc_mps2: tuple[float, float, float] | None
    gyro_dps: tuple[float, float, float] | None
    euler_pry_deg: tuple[float, float, float] | None
    sample_us: int | None


@dataclass(frozen=True)
class ImuSnapshot:
    """Thread-safe snapshot of integrated IMU state."""

    yaw_deg: float
    gyro_z_dps: float
    acc_mps2: tuple[float, float, float]
    sample_count: int
    age_s: float
    acc_mono_s: float | None = None


@dataclass(frozen=True)
class DriverStatus:
    """Parsed reply from 0x66 (M1 right) or 0x67 (M2 left) driver query."""

    bus_cmd: int
    pos: int | None
    voltage_v: int | None
    current_ma: int | None
    speed_erpm: int | None
    fault: int | None
    ack: bool
    received_s: float | None = None


class Imu760Parser:
    """Incremental parser for RION IMU760 0x59 0x53 binary packets."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, chunk: bytes) -> list[ImuPacket]:
        """Consume bytes and return all valid IMU760 packets."""
        if not chunk:
            return []
        self._buf.extend(chunk)
        packets: list[ImuPacket] = []
        i = 0
        n = len(self._buf)
        while i + 5 <= n:
            if self._buf[i] != 0x59 or self._buf[i + 1] != 0x53:
                i += 1
                continue
            plen = self._buf[i + 4]
            total = 5 + plen + 2
            if i + total > n:
                break
            ck1 = 0
            ck2 = 0
            for b in self._buf[i + 2 : i + 5 + plen]:
                ck1 = (ck1 + b) & 0xFF
                ck2 = (ck2 + ck1) & 0xFF
            if ck1 != self._buf[i + 5 + plen] or ck2 != self._buf[i + 6 + plen]:
                self.crc_errors += 1
                i += 1
                continue
            tid = self._buf[i + 2] | (self._buf[i + 3] << 8)
            acc = None
            gyro = None
            euler = None
            sample_us = None
            j = i + 5
            end = i + 5 + plen
            while j + 2 <= end:
                did = self._buf[j]
                dlen = self._buf[j + 1]
                if j + 2 + dlen > end:
                    break
                data = bytes(self._buf[j + 2 : j + 2 + dlen])
                if did == 0x10 and dlen == 12:
                    ax, ay, az = struct.unpack("<iii", data)
                    acc = (ax * 1e-6, ay * 1e-6, az * 1e-6)
                elif did == 0x20 and dlen == 12:
                    gx, gy, gz = struct.unpack("<iii", data)
                    gyro = (gx * 1e-6, gy * 1e-6, gz * 1e-6)
                elif did == 0x40 and dlen == 12:
                    p, r, y = struct.unpack("<iii", data)
                    euler = (p * 1e-6, r * 1e-6, y * 1e-6)
                elif did == 0x51 and dlen == 4:
                    sample_us = struct.unpack("<I", data)[0]
                j += 2 + dlen
            packets.append(ImuPacket(tid, acc, gyro, euler, sample_us))
            i += total
        if i > 0:
            del self._buf[:i]
        return packets


class Imu760Reader:
    """Background IMU760 reader integrating FLU yaw (+CCW / -CW)."""

    def __init__(self, port: str = "/dev/imu760", baud: int = 460800) -> None:
        if serial is None:
            raise RuntimeError("pyserial is required for hardware IMU760")
        self._port_path = port
        self._baud = baud
        self._ser = serial.Serial(port, baud, timeout=0.05)
        self._ser.reset_input_buffer()
        self._parser = Imu760Parser()
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None

        self._bias_z_dps = 0.0
        self._yaw_deg = 0.0
        self._gyro_z_dps = 0.0
        self._acc = (0.0, 0.0, 0.0)
        self._acc_mono_s: float | None = None
        self._sample_count = 0
        self._last_rx_mono = 0.0
        self._last_gyro_mono = 0.0
        self._prev_sample_us: int | None = None
        self._prev_pkt_mono: float | None = None
        self._cal_samples: list[float] | None = None

    def start(self) -> None:
        """Start background serial reading."""
        if self._thread is not None:
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, name="imu760-reader", daemon=True)
        self._thread.start()

    def close(self) -> None:
        """Stop reader thread and close serial port."""
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def calibrate(self, duration_s: float = 0.6) -> tuple[float, float, int]:
        """Collect stationary samples, set gyro Z bias, and zero yaw."""
        with self._lock:
            self._cal_samples = []
        time.sleep(duration_s)
        with self._lock:
            samples = list(self._cal_samples or [])
            self._cal_samples = None
            if len(samples) < 30:
                raise RuntimeError(f"insufficient IMU samples during calibration: {len(samples)}")
            mean = sum(samples) / len(samples)
            var = sum((x - mean) ** 2 for x in samples) / len(samples)
            std = math.sqrt(var)
            if abs(mean) > 5.0 or std > 1.0:
                raise RuntimeError(f"IMU not stationary during calibration: mean={mean:.3f} std={std:.3f}")
            self._bias_z_dps = mean
            self._yaw_deg = 0.0
            self._prev_sample_us = None
            self._prev_pkt_mono = None
            return mean, std, len(samples)

    def adjust_yaw_deg(self, delta_deg: float) -> float:
        """Apply a bounded yaw drift correction while preserving gyro integration."""
        if not math.isfinite(delta_deg):
            return self.snapshot().yaw_deg
        with self._lock:
            self._yaw_deg = wrap_deg(self._yaw_deg + delta_deg)
            return self._yaw_deg

    def snapshot(self) -> ImuSnapshot:
        """Return latest integrated yaw, gyro_z, accel, count, and age."""
        now = time.monotonic()
        with self._lock:
            last = min(self._last_rx_mono, self._last_gyro_mono)
            age = now - last if last > 0 else 999.0
            return ImuSnapshot(
                yaw_deg=wrap_deg(self._yaw_deg),
                gyro_z_dps=self._gyro_z_dps,
                acc_mps2=self._acc,
                sample_count=self._sample_count,
                age_s=age,
                acc_mono_s=self._acc_mono_s,
            )

    def _run(self) -> None:
        while not self._stop_evt.is_set():
            try:
                waiting = self._ser.in_waiting
                chunk = self._ser.read(max(1, min(waiting or 1, 2048)))
            except Exception:
                time.sleep(0.01)
                continue
            if not chunk:
                continue
            now = time.monotonic()
            packets = self._parser.feed(chunk)
            if not packets:
                continue
            with self._lock:
                for pkt in packets:
                    self._last_rx_mono = now
                    self._sample_count += 1
                    if pkt.acc_mps2 is not None:
                        self._acc_mono_s = now
                        ax0, ay0, az0 = self._acc
                        if ax0 == 0.0 and ay0 == 0.0 and az0 == 0.0:
                            self._acc = pkt.acc_mps2
                        else:
                            alpha = 0.2
                            self._acc = (
                                ax0 * (1 - alpha) + pkt.acc_mps2[0] * alpha,
                                ay0 * (1 - alpha) + pkt.acc_mps2[1] * alpha,
                                az0 * (1 - alpha) + pkt.acc_mps2[2] * alpha,
                            )
                    if pkt.gyro_dps is not None:
                        self._last_gyro_mono = now
                        gz = pkt.gyro_dps[2]
                        if self._cal_samples is not None:
                            self._cal_samples.append(gz)
                        dt_s = 0.0
                        if pkt.sample_us is not None and self._prev_sample_us is not None:
                            du = (pkt.sample_us - self._prev_sample_us) & 0xFFFFFFFF
                            if 0 < du <= 200_000:
                                dt_s = du * 1e-6
                        if dt_s <= 0.0 and self._prev_pkt_mono is not None:
                            dm = now - self._prev_pkt_mono
                            if 0.0 < dm <= 0.2:
                                dt_s = dm
                        if pkt.sample_us is not None:
                            self._prev_sample_us = pkt.sample_us
                        self._prev_pkt_mono = now
                        rate = gz - self._bias_z_dps
                        self._gyro_z_dps = rate
                        if dt_s > 0.0:
                            self._yaw_deg = wrap_deg(self._yaw_deg + rate * dt_s)


class AiCr02Controller:
    """Direct /dev/ttyS5 serial controller using AI_CR02_v1.0 binary framing."""

    def __init__(
        self,
        port: str = "/dev/ttyS5",
        baud: int = 115200,
        *,
        lock_path: Path | None = DEFAULT_SERIAL_LOCK_PATH,
        lock_timeout_s: float = 10.0,
    ) -> None:
        if serial is None:
            raise RuntimeError("pyserial is required for hardware AI-CR02")
        self._lock_fd: int | None = None
        if lock_path is not None and fcntl is not None:
            lock_path.parent.mkdir(parents=True, exist_ok=True)
            fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR, 0o666)
            deadline = time.monotonic() + max(0.0, lock_timeout_s)
            while True:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        os.close(fd)
                        raise RuntimeError(f"timed out waiting for serial lock {lock_path}")
                    time.sleep(0.05)
            self._lock_fd = fd
        try:
            self._ser = serial.Serial(port, baud, timeout=0.04)
        except Exception:
            if self._lock_fd is not None and fcntl is not None:
                try:
                    fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
                except OSError:
                    pass
                os.close(self._lock_fd)
                self._lock_fd = None
            raise
        self._ser.reset_input_buffer()
        self._parser = AiCr02StreamParser(capture_text=True)
        self._roller_running = False
        self._roller_stop_pending = False
        self._reset_tracks()

    def close(self) -> None:
        """Close serial port and release advisory bus lock."""
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        if self._lock_fd is not None:
            if fcntl is not None:
                try:
                    fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
                except OSError:
                    pass
            try:
                os.close(self._lock_fd)
            except OSError:
                pass
            self._lock_fd = None

    def _send(self, payload: bytes, pace_s: float = 0.018) -> None:
        self._ser.write(encode_frame(payload))
        for attempt in range(3):
            try:
                self._ser.flush()
                break
            except _FLUSH_EINTR_ERRORS as exc:
                err_no = getattr(exc, "errno", None)
                if err_no is None and exc.args and isinstance(exc.args[0], int):
                    err_no = exc.args[0]
                if err_no != errno.EINTR:
                    raise
                if attempt >= 2:
                    break
        if pace_s > 0.0:
            time.sleep(pace_s)

    tof_log: Any = None
    _tof_rx: bytearray | None = None

    def _drain_into_parser(self, max_wait_s: float = 0.0) -> list[Any]:
        frames: list[Any] = []
        deadline = time.monotonic() + max_wait_s
        while True:
            waiting = self._ser.in_waiting
            chunk = self._ser.read(waiting if waiting > 0 else (1 if max_wait_s > 0 else 0))
            if chunk:
                if self._tof_rx is not None:
                    self._tof_rx.extend(chunk)
                frames.extend(self._parser.feed(chunk))
            if time.monotonic() >= deadline:
                break
        return frames

    def drain(self, wait_s: float = 0.05) -> None:
        """Drain pending serial bytes and discard stale ASCII diagnostic lines."""
        self._drain_into_parser(wait_s)
        self._parser.clear_text()

    def stop_rear_tof(self) -> bool:
        self.drain(0.02)
        self._send(bytes([CMD_TOF1_STOP]))
        self._drain_into_parser(0.25)
        return any(f"cmd=0x{CMD_TOF1_STOP:02x}" in line.lower() for line in self._parser.text_lines)

    def stop_side_tofs(self) -> dict[str, bool]:
        """Request stop ranging on the two side channels while stationary."""
        replies = {}
        for name, cmd in (("tof2", CMD_TOF2_STOP), ("tof3", CMD_TOF3_STOP)):
            self.drain(0.02)
            self._send(bytes([cmd]))
            self._drain_into_parser(0.25)
            replies[name] = any(f"cmd=0x{cmd:02x}" in line.lower() for line in self._parser.text_lines)
        return replies

    def enable_tofs(
        self,
        mode: int = 0,
        channels: Sequence[str] = ACTIVE_TOFS,
    ) -> bool:
        """Configure ranging and report whether all requested START commands were acknowledged."""
        self.drain(0.02)
        for ch in channels:
            pair = _TOF_ENABLE_CMDS.get(ch)
            if pair is None:
                raise ValueError(f"unknown ToF channel: {ch}")
            mode_cmd, start_cmd = pair
            self._send(bytes([mode_cmd, mode & 0xFF]), pace_s=0.05)
            self._send(bytes([start_cmd]), pace_s=0.05)
        self._drain_into_parser(0.25)
        lines = tuple(line.lower() for line in self._parser.text_lines)
        self._parser.text_lines.clear()
        return all(any(f"cmd=0x{_TOF_ENABLE_CMDS[ch][1]:02x}" in line for line in lines) for ch in channels)

    def _reset_tracks(self) -> None:
        self._last_m1_dir = None
        self._last_m1_spd = None
        self._last_m2_dir = None
        self._last_m2_spd = None
        self._tracks_refresh_count = 0
        self._dir_confirm_resends = 0

    def prepare_drive(self) -> None:
        """Keep the roller off until a forward cleaning pass starts."""
        self._reset_tracks()
        self._roller_running = False
        for payload in _ROLLER_OFF:
            self._send(payload)
        self.release_brake()

    def release_brake(self) -> None:
        self._send(bytes([CMD_BRAKE_RELEASE]))

    def start_roller(self) -> None:
        """Start once and keep the roller running across track direction changes."""
        if self._roller_running:
            return
        self.drain(0.0)
        self._roller_running = True
        self._roller_stop_pending = True
        self._send(bytes([CMD_ROLLER_POWER, 1]))
        self._send(bytes([CMD_ROLLER_LEVEL, CLEANING_ROLLER_LEVEL]))
        self._check_roller_reply(CMD_ROLLER_LEVEL, rf"PPM:\s*{CLEANING_ROLLER_LEVEL}(?!\d)")

    def _check_roller_reply(self, opcode: int, pattern: str) -> None:
        deadline = time.monotonic() + 0.10
        value_seen = False
        while time.monotonic() < deadline:
            self._drain_into_parser(0.005)
            for line in self._parser.text_lines:
                if re.search(pattern, line):
                    value_seen = True
                if value_seen and f"cmd=0x{opcode:02x}" in line.lower():
                    self._parser.text_lines.clear()
                    return
            self._parser.text_lines.clear()
        print(f"WARN ROLLER_NOT_ACKNOWLEDGED:0x{opcode:02x}", flush=True)

    def send_stop(self, disable: bool = False, *, stop_roller: bool | None = None) -> None:
        should_stop_roller = disable if stop_roller is None else stop_roller
        self._reset_tracks()
        frames = [bytes([CMD_MOTORS_STOP])]
        if should_stop_roller:
            self._roller_running = False
            frames.extend(_ROLLER_OFF)
        if disable:
            frames.extend((bytes([CMD_BRAKE_ENGAGE]), bytes([CMD_M1_EN, 0]), bytes([CMD_M2_EN, 0])))
        # A failed write must not suppress the remaining power-off or brake commands.
        first_error = None
        for payload in frames:
            try:
                self._send(payload)
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error
        if should_stop_roller and self._roller_stop_pending:
            self._check_roller_reply(CMD_ROLLER_POWER, r"BDC Enable:\s*0\b")
            self._roller_stop_pending = False

    def keepalive_stop(self) -> None:
        """Refresh MCU motor-stop watchdog without altering roller/enable state."""
        self._send(bytes([CMD_MOTORS_STOP]))

    def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
        """Send changed (and periodic refresh) direction/speed commands and refresh both enables."""
        m1_code = clamp_code(m1_code, MIN_DRIVE_CODE, 20)
        m2_code = clamp_code(m2_code, MIN_DRIVE_CODE, 20)
        self._tracks_refresh_count += 1
        force_resend = self._tracks_refresh_count % 10 == 0
        dir_flipped = (
            (self._last_m1_dir is not None and m1_dir != self._last_m1_dir)
            or (self._last_m2_dir is not None and m2_dir != self._last_m2_dir)
        )
        if dir_flipped:
            self._dir_confirm_resends = 2
            confirm_dir = False
        elif self._dir_confirm_resends > 0:
            self._dir_confirm_resends -= 1
            confirm_dir = True
        else:
            confirm_dir = False
        force_dir_spd = force_resend or confirm_dir
        if force_dir_spd or m1_dir != self._last_m1_dir:
            self._send(bytes([CMD_M1_DIR, m1_dir]))
            self._last_m1_dir = m1_dir
        if force_dir_spd or m1_code != self._last_m1_spd:
            self._send(bytes([CMD_M1_SPD, m1_code]))
            self._last_m1_spd = m1_code
        if force_dir_spd or m2_dir != self._last_m2_dir:
            self._send(bytes([CMD_M2_DIR, m2_dir]))
            self._last_m2_dir = m2_dir
        if force_dir_spd or m2_code != self._last_m2_spd:
            self._send(bytes([CMD_M2_SPD, m2_code]))
            self._last_m2_spd = m2_code
        self._send(bytes([CMD_M1_EN, 0x01]))
        self._send(bytes([CMD_M2_EN, 0x01]))

    def refresh_tracks(self) -> None:
        """Re-assert motor enable keepalive without changing active direction or speed."""
        if self._last_m1_dir is None or self._last_m2_dir is None:
            return
        self._send(bytes([CMD_M1_EN, 0x01]))
        self._send(bytes([CMD_M2_EN, 0x01]))

    def query_driver(self, bus_cmd: int, timeout_s: float = 0.45) -> DriverStatus:
        """Query 0x66 (M1 right) or 0x67 (M2 left) and parse ASCII telemetry."""
        self.drain(0.0)
        self._send(bytes([bus_cmd]), pace_s=0.0)
        expected_rx = f"cmd=0x{bus_cmd:02x}"
        lines: list[str] = []
        ack = False
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            chunk = self._ser.read(max(1, self._ser.in_waiting))
            if chunk:
                self._parser.feed(chunk)
                while self._parser.text_lines:
                    line = self._parser.text_lines.pop(0)
                    lines.append(line)
                    if expected_rx in line.lower():
                        ack = True
                if ack:
                    break
        text = "\n".join(lines)
        pos_m = _RE_POS.search(text)
        volt_m = _RE_VOLT.search(text)
        curr_m = _RE_CURR.search(text)
        spd_m = _RE_SPD.search(text)
        fault_m = _RE_FAULT.search(text)
        return DriverStatus(
            bus_cmd=bus_cmd,
            pos=int(pos_m.group(1)) if pos_m else None,
            voltage_v=int(volt_m.group(1)) if volt_m else None,
            current_ma=int(curr_m.group(1)) if curr_m else None,
            speed_erpm=int(spd_m.group(1)) if spd_m else None,
            fault=int(fault_m.group(1)) if fault_m else None,
            ack=ack,
            received_s=time.monotonic(),
        )

    def query_tof(self, ch_name: str, timeout_s: float = 0.22) -> int | None:
        """Read a distance correlated with the requested MCU channel."""
        cmd = _TOF_CMDS[ch_name]
        self.drain(0.0)
        started = time.monotonic()
        raw = bytearray()
        self._tof_rx = raw
        crc0, framing0 = self._parser.crc_errors, self._parser.framing_errors
        frames_hex: list[str] = []
        ack = False
        tagged = None
        other_channel = False
        distances: set[int] = set()
        value = None
        result = "io_error"
        try:
            self._send(bytes([cmd]), pace_s=0.0)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                frames = self._drain_into_parser(.005)
                frames_hex.extend(f.raw.hex() for f in frames)
                distances.update(decode_tof_distance_mm(f.payload) for f in frames if len(f.payload) == 2)
                for line in self._parser.text_lines:
                    if f"cmd=0x{cmd:02x}" in line.lower():
                        ack = True
                    match = _RE_TOF_TEXT.search(line)
                    if match and match[1] == ch_name[-1]:
                        tagged = int(match[2])
                    elif match:
                        other_channel = True
                    elif f"TOF{ch_name[-1]}: FAIL" in line:
                        tagged = 0xFFFF
                    elif re.search(r"TOF[1-4]: FAIL", line):
                        other_channel = True
                        distances.discard(0xFFFF)
                self._parser.text_lines.clear()
                if ch_name != "tof1":
                    if tagged is not None:
                        value = tagged
                        result = "sensor_fail" if tagged == 0xFFFF else "label"
                        if distances and distances != {tagged}:
                            value, result = 0xFFFF, "conflicting_distance"
                        break
                    if 0xFFFF in distances and not other_channel:
                        value, result = 0xFFFF, "binary_invalid"
                        break
                if ack and not other_channel and tagged is not None and distances == {tagged}:
                    value = tagged
                    result = "sensor_fail" if tagged == 0xFFFF else "matched"
                    break
            else:
                if ch_name != "tof1" and distances:
                    if ack and not other_channel and len(distances) == 1:
                        value, result = next(iter(distances)), "binary_ack"
                    else:
                        value, result = 0xFFFF, "uncorrelated_frame"
                elif other_channel:
                    result = "wrong_channel"
                elif distances or tagged is not None:
                    result = "unmatched_reply"
                elif self._parser.crc_errors > crc0 or self._parser.framing_errors > framing0:
                    result = "frame_error"
                else:
                    result = "timeout"
            return value
        finally:
            self._tof_rx = None
            if self.tof_log is not None:
                self.tof_log.write(json.dumps({
                    "start_mono_s": started, "channel": ch_name,
                    "elapsed_ms": round((time.monotonic() - started) * 1000, 3),
                    "timeout_s": timeout_s, "tx_hex": encode_frame(bytes([cmd])).hex(),
                    "rx_hex": raw.hex(), "frames_hex": frames_hex, "ack": ack,
                    "tagged_mm": tagged, "other_channel": other_channel,
                    "crc_errors": self._parser.crc_errors - crc0,
                    "framing_errors": self._parser.framing_errors - framing0,
                    "result": result, "value_mm": value,
                }) + "\n")
                if hasattr(self.tof_log, "flush"):
                    self.tof_log.flush()



def _compute_fwd_counts(pos1: int, pos1_0: int, pos2: int, pos2_0: int) -> tuple[int, int, float]:
    """Return signed forward displacement counts for M1 (right), M2 (left), and average."""
    fwd_m1 = pos1 - pos1_0
    fwd_m2 = -(pos2 - pos2_0)
    return fwd_m1, fwd_m2, 0.5 * (fwd_m1 + fwd_m2)


class VerticalTrialRunner:
    """Executes and records the 3 m x 2 m vertical N-shape driving trial."""

    def __init__(
        self,
        controller: Any,
        imu: Any,
        *,
        dock_exit_m: float = DEFAULT_DOCK_EXIT_M,
        dock_y_offset_m: float = DEFAULT_DOCK_Y_OFFSET_M,
        width_x_m: float = 3.0,
        length_y_m: float = 2.0,
        brush_width_m: float = 0.50,
        counts_per_meter: float = DEFAULT_COUNTS_PER_METER,
        uphill_scale: float = DEFAULT_UPHILL_SCALE,
        downhill_scale: float = DEFAULT_DOWNHILL_SCALE,
        horizontal_scale: float = DEFAULT_HORIZONTAL_SCALE,
        cruise_code: int = DEFAULT_CRUISE_CODE,
        slow_code: int = DEFAULT_SLOW_CODE,
        downhill_code: int = DEFAULT_DOWNHILL_CODE,
        turn_code: int = DEFAULT_TURN_CODE,
        x_uphill_wheel_ratio: float = 0.988,
        exit_dock_uphill_bonus: float = 0.05,
        x_uphill_yaw_bias_deg: float = 0.0,
        reverse_arc_turn: bool = False,
        tof_edge_mm: int = 175,
        tof_edge_hold_s: float = DEFAULT_TOF_EDGE_HOLD_S,
        safe_stop_align_x: bool = True,
        max_lanes: int | None = None,
        side_tof_guard: bool = True,
        vision_lane_mode: str = "assist",
        vision_ref_csv: Path | str | None = DEFAULT_VISION_REF_CSV,
        vision_max_trim_deg: float = 2.5,
        vision_seam_cooldown_s: float = 1.5,
        vision_source: Any | None = None,
        dock_source: Any | None = None,
        out_dir: Path | str = "/userdata/solar_panel_cleaner_ws/trial_routes/runs",
        stop_file: Path = STOP_FILE_PATH,
        sleep_fn: Callable[[float], None] = time.sleep,
        clock_fn: Callable[[], float] = time.monotonic,
        settle_s: float = 0.5,
    ) -> None:
        if not math.isfinite(x_uphill_wheel_ratio) or not (0.5 < x_uphill_wheel_ratio <= 1.0):
            raise ValueError(f"x_uphill_wheel_ratio must be in (0.5, 1.0], got {x_uphill_wheel_ratio}")
        if not math.isfinite(exit_dock_uphill_bonus) or not (0.0 <= exit_dock_uphill_bonus <= 0.30):
            raise ValueError(f"exit_dock_uphill_bonus must be in [0.0, 0.30], got {exit_dock_uphill_bonus}")
        if not math.isfinite(x_uphill_yaw_bias_deg) or abs(x_uphill_yaw_bias_deg) > 5.0:
            raise ValueError(f"x_uphill_yaw_bias_deg must be in [-5.0, 5.0], got {x_uphill_yaw_bias_deg}")
        if vision_lane_mode not in ("off", "shadow", "assist"):
            raise ValueError(f"vision_lane_mode must be off/shadow/assist, got {vision_lane_mode!r}")
        if not math.isfinite(vision_max_trim_deg) or not (0.0 <= vision_max_trim_deg <= 5.0):
            raise ValueError(f"vision_max_trim_deg must be in [0.0, 5.0], got {vision_max_trim_deg}")
        if not math.isfinite(vision_seam_cooldown_s) or not (0.0 <= vision_seam_cooldown_s <= 10.0):
            raise ValueError(f"vision_seam_cooldown_s must be in [0.0, 10.0], got {vision_seam_cooldown_s}")
        if not math.isfinite(tof_edge_hold_s) or not (0.0 <= tof_edge_hold_s <= 10.0):
            raise ValueError(f"tof_edge_hold_s must be in [0.0, 10.0], got {tof_edge_hold_s}")
        if not math.isfinite(dock_y_offset_m) or abs(dock_y_offset_m) > 0.50:
            raise ValueError(f"dock_y_offset_m must be in [-0.50, 0.50], got {dock_y_offset_m}")
        self.ctrl = controller
        self.imu = imu
        self.dock_exit_m = dock_exit_m
        self.dock_y_offset_m = float(dock_y_offset_m)
        self.width_x_m = width_x_m
        self.length_y_m = length_y_m
        self.brush_width_m = brush_width_m
        self.counts_per_meter = counts_per_meter
        self.uphill_scale = uphill_scale
        self.downhill_scale = downhill_scale
        self.horizontal_scale = horizontal_scale
        self.cruise_code = max(MIN_DRIVE_CODE, int(cruise_code))
        self.slow_code = max(MIN_DRIVE_CODE, int(slow_code))
        self.downhill_code = max(MIN_DRIVE_CODE, int(downhill_code))
        self.turn_code = max(MIN_DRIVE_CODE, int(turn_code))
        self.x_uphill_wheel_ratio = x_uphill_wheel_ratio
        self.exit_dock_uphill_bonus = exit_dock_uphill_bonus
        self.x_uphill_yaw_bias_deg = x_uphill_yaw_bias_deg
        if reverse_arc_turn:
            raise ValueError("reverse_arc_turn is no longer supported")
        self.reverse_arc_turn = False
        self.tof_edge_mm = tof_edge_mm
        self.tof_edge_hold_s = float(tof_edge_hold_s)
        self.safe_stop_align_x = bool(safe_stop_align_x)
        self.max_lanes = max_lanes
        self.side_tof_guard = side_tof_guard
        self.vision_lane_mode = vision_lane_mode
        self.vision_ref_csv = Path(vision_ref_csv) if vision_ref_csv is not None else None
        self.vision_max_trim_deg = float(vision_max_trim_deg)
        self.vision_seam_cooldown_s = float(vision_seam_cooldown_s)
        self.dock_source = dock_source
        self._dock_guide: DockReturnGuide | None = None
        self._dock_return_start_s: float | None = None
        self._dock_stats: dict[str, Any] = {}
        self.vision_source = vision_source
        self._active_vision_ctrl: VisionLaneController | None = None
        self._active_vision_source: Any | None = None
        self._vision_stats: dict[str, Any] = {}
        self.out_dir = Path(out_dir)
        self.stop_file = Path(stop_file)
        self._sleep = sleep_fn
        self._clock = clock_fn
        self._settle_s = settle_s
        self._abort_reason: str | None = None
        self._in_safe_stop_align = False
        self._hard_stop_requested = False
        self._safe_stop_info: dict[str, Any] | None = None
        self._rear_tof_requested = False
        self._recoveries: list[dict[str, Any]] = []
        self._side_recoveries: list[dict[str, Any]] = []
        self._side_tof_fail_streak: dict[str, int] = {}
        self._side_tof_backoff_until: dict[str, float] = {}
        self._side_tof_backoff_s: dict[str, float] = {}
        self._side_tof_faults: list[dict[str, Any]] = []
        self._roller_active = False
        self._tof_invalid_count = 0
        self._shift_coast = 0.
        self._stopped_fault: str | None = None
        self._last_driver_positions: tuple[int, int] | None = None
        self._fault_counts: dict[int, int] = {}
        self._tof_counts: dict[str, int] = {}
        self._tof_since: dict[str, float] = {}

    def _keepalive_stop(self) -> None:
        if hasattr(self.ctrl, "keepalive_stop"):
            self.ctrl.keepalive_stop()
        else:
            self._send_stop(disable=False)

    def _prepare_drive(self) -> None:
        self._roller_active = False
        self.ctrl.prepare_drive()

    def _release_brake(self) -> None:
        if hasattr(self.ctrl, "release_brake"):
            self.ctrl.release_brake()
        else:
            self._prepare_drive()

    def _send_stop(self, disable: bool = False, *, stop_roller: bool | None = None) -> None:
        if stop_roller is True or (disable and stop_roller is None):
            self._roller_active = False
        if stop_roller is None:
            self.ctrl.send_stop(disable=disable)
        else:
            self.ctrl.send_stop(disable=disable, stop_roller=stop_roller)

    def _record_dock_vision_fault(self, code: str) -> None:
        self._dock_stats["vision_fault_count"] = self._dock_stats.get("vision_fault_count", 0) + 1
        self._dock_stats["last_vision_fault"] = code
        faults = self._dock_stats.setdefault("vision_faults", [])
        if code not in faults:
            faults.append(code)

    def _driver_fault(self, *drivers: DriverStatus) -> str | None:
        for drv in drivers:
            if drv.fault == 0:
                self._fault_counts[drv.bus_cmd] = 0
            elif drv.fault is not None:
                self._fault_counts[drv.bus_cmd] = self._fault_counts.get(drv.bus_cmd, 0) + 1
        for drv in drivers:
            if self._fault_counts.get(drv.bus_cmd, 0) >= DRIVER_FAULT_CONSECUTIVE:
                motor = 1 if drv.bus_cmd == CMD_DRIVER_BUS4 else 2
                return f"DRIVER_FAULT:m{motor}={drv.fault}"
        return None

    def _initial_driver(self, bus: int, *, preflight: bool = False) -> DriverStatus:
        pos = None
        for attempt in range(DRIVER_INITIAL_QUERY_ATTEMPTS):
            if preflight:
                drv = self.ctrl.query_driver(bus)
            else:
                if attempt > 0 and not self._check_stop():
                    self._send_stop(disable=False)
                drv = self._query_driver_in_motion(bus)
            if drv.pos is not None:
                pos = drv.pos
            if self._driver_fault(drv) or (drv.ack and drv.pos is not None and drv.fault == 0):
                break
            if self._check_stop():
                break
            if (
                preflight
                and attempt < DRIVER_INITIAL_QUERY_ATTEMPTS - 1
                and (drv.pos is None or drv.fault is None)
                and hasattr(self.ctrl, "drain")
            ):
                self.ctrl.drain(.3)
        return replace(drv, pos=pos)

    def preflight(self) -> dict[str, Any]:
        """Run stationary sensor & motor-driver verification without commanding motion."""
        bias_z, std_z, imu_n = self.imu.calibrate(0.6)
        snap = self.imu.snapshot()
        if not math.isfinite(snap.age_s) or snap.age_s > IMU_TIMEOUT_S:
            raise RuntimeError(f"IMU stream stale: age={snap.age_s:.3f}s")
        if snap.acc_mps2[2] <= 6.0:
            raise RuntimeError(f"unexpected IMU Z gravity: acc={snap.acc_mps2}")

        if hasattr(self.ctrl, "drain"):
            self.ctrl.drain(0.05)

        drvs: dict[str, DriverStatus] = {}
        for bus_cmd, name in ((CMD_DRIVER_BUS4, "DRV1(M1_right)"), (CMD_DRIVER_BUS5, "DRV2(M2_left)")):
            drv = self._initial_driver(bus_cmd, preflight=True)
            if drv.pos is None or drv.fault is None:
                raise RuntimeError(f"{name} did not report Pos/Fault: {drv}")
            if self._fault_counts.get(bus_cmd, 0) >= DRIVER_FAULT_CONSECUTIVE:
                raise RuntimeError(f"DRIVER_FAULT:{name}={drv.fault}")
            if drv.voltage_v is not None and drv.voltage_v < 18:
                raise RuntimeError(f"{name} low voltage: V={drv.voltage_v}V")
            drvs[name] = drv
        drv1 = drvs["DRV1(M1_right)"]
        drv2 = drvs["DRV2(M2_left)"]
        if drv1.pos is not None and drv2.pos is not None:
            self._last_driver_positions = (drv1.pos, drv2.pos)

        downward = ("tof2", "tof3", "tof4") if self.side_tof_guard else ("tof4",)
        tofs = {ch: self.ctrl.query_tof(ch, timeout_s=1.2) for ch in downward}
        threshold = min(2000, self.tof_edge_mm)
        first = tofs["tof4"]
        tof_reinitialized = False
        if any(not is_downward_range(val) for val in tofs.values()) and hasattr(self.ctrl, "enable_tofs"):
            self.ctrl.enable_tofs(mode=0, channels=downward)
            self._sleep(0.3)
            tofs = {ch: self.ctrl.query_tof(ch, timeout_s=1.2) for ch in downward}
            tof_reinitialized = True
        elif is_downward_edge(first, threshold):
            tofs["tof4"] = self.ctrl.query_tof("tof4", timeout_s=1.2)
        last = tofs["tof4"]
        diagnostics = {}
        if not is_downward_range(first) or not is_downward_range(last):
            diagnostics["tof_warning"] = {"first_mm": first, "last_mm": last}
        elif first > threshold and last > threshold:
            diagnostics["front_edge"] = f"TOF_EDGE:TOF4={last}"
        invalid_sides = {
            ch: tofs[ch] for ch in SIDE_TOFS if ch in tofs and not is_downward_range(tofs[ch])
        }
        if invalid_sides:
            diagnostics["side_tof_warning"] = invalid_sides
        return {
            **diagnostics,
            "imu": {
                "samples_0p6s": imu_n,
                "hz": round(imu_n / 0.6, 1),
                "bias_z_dps": round(bias_z, 4),
                "std_z_dps": round(std_z, 4),
                "acc_mps2": [round(v, 3) for v in snap.acc_mps2],
            },
            "drv1": asdict(drv1),
            "drv2": asdict(drv2),
            "tof_mm": tofs,
            "rear_tof1_mm": None,
            "tof_reinitialized": tof_reinitialized,
        }

    def _build_route(self) -> list[Leg]:
        full = vertical_route(
            self.dock_exit_m,
            width_x_m=self.width_x_m,
            length_y_m=self.length_y_m,
            brush_width_m=self.brush_width_m,
        )
        if self.max_lanes is None:
            return full
        out: list[Leg] = []
        lanes_done = 0
        for leg in full:
            out.append(leg)
            if leg.action in ("uphill", "downhill"):
                lanes_done += 1
                if lanes_done >= self.max_lanes:
                    break
        return out

    def _check_stop(self) -> str | None:
        if self._abort_reason:
            return self._abort_reason
        if self.stop_file.exists():
            return "STOP_FILE_TRIGGERED"
        snap = self.imu.snapshot()
        if not math.isfinite(snap.age_s) or snap.age_s > IMU_TIMEOUT_S:
            return f"IMU_TIMEOUT:{snap.age_s:.2f}s"
        if not math.isfinite(snap.yaw_deg) or not math.isfinite(snap.gyro_z_dps):
            return "IMU_INVALID:orientation"
        return None

    def _check_hard_stop(self) -> str | None:
        if self._hard_stop_requested:
            return "HARD_STOP_SIGNAL"
        if self.stop_file.exists():
            try:
                if "HARD_STOP" in self.stop_file.read_text(encoding="utf-8", errors="ignore"):
                    return "HARD_STOP_FILE"
            except OSError:
                return "HARD_STOP_FILE"
        snap = self.imu.snapshot()
        if not math.isfinite(snap.age_s) or snap.age_s > IMU_TIMEOUT_S or not math.isfinite(snap.yaw_deg):
            return f"IMU_INVALID:{snap.age_s:.2f}s"
        return None

    def _align_to_x_for_safe_stop(
        self,
        abort_reason: str | None,
        idx: int,
        prev_xy: tuple[float, float],
        run_t0: float,
        jf: Any,
    ) -> tuple[dict[str, Any] | None, dict[str, Any]]:
        if not should_align_x_on_abort(abort_reason):
            return None, {
                "attempted": False,
                "performed": False,
                "status": "SKIPPED_UNSAFE_REASON",
                "abort_reason": abort_reason,
            }
        hard = self._check_hard_stop()
        if hard:
            return None, {
                "attempted": False,
                "performed": False,
                "status": f"SKIPPED_{hard}",
                "abort_reason": abort_reason,
            }
        snap0 = self.imu.snapshot()
        target_yaw, init_err = choose_safe_stop_x_yaw(snap0.yaw_deg, abort_reason)
        if abs(init_err) <= SAFE_STOP_X_TOL_DEG:
            return None, {
                "attempted": False,
                "performed": False,
                "status": "ALREADY_ALIGNED_X",
                "start_yaw_deg": round(snap0.yaw_deg, 2),
                "target_yaw_deg": target_yaw,
                "abort_reason": abort_reason,
            }

        t0 = self._clock()
        self._in_safe_stop_align = True
        align_status = "OK"
        eff_turn_code = max(MIN_DRIVE_CODE, self.turn_code)
        stall_since: float | None = None
        try:
            self._prepare_drive()
            while True:
                hard = self._check_hard_stop()
                if hard:
                    align_status = hard
                    break
                now = self._clock()
                if now - t0 > SAFE_STOP_ALIGN_TIMEOUT_S:
                    align_status = "SAFE_STOP_ALIGN_TIMEOUT"
                    break
                snap = self.imu.snapshot()
                yaw_err = wrap_deg(target_yaw - snap.yaw_deg)
                if abs(yaw_err) <= SAFE_STOP_X_DONE_DEG:
                    align_status = "OK"
                    break
                if abs(yaw_err) > abs(init_err) + 25.0:
                    align_status = "SAFE_STOP_WRONG_TURN_DIRECTION"
                    break
                if abs(snap.gyro_z_dps) >= 1.5:
                    stall_since = None
                elif eff_turn_code < 15:
                    if stall_since is None:
                        stall_since = now
                    elif now - stall_since >= 1.5:
                        eff_turn_code += 1
                        stall_since = None
                else:
                    stall_since = None
                m1_dir, m1_code, m2_dir, m2_code = compute_turn_command(
                    yaw_err,
                    turn_code=eff_turn_code,
                    slow_turn_code=eff_turn_code,
                )
                self.ctrl.set_tracks(m1_dir, m1_code, m2_dir, m2_code)
                jf.write(
                    json.dumps(
                        {
                            "t_s": round(now - run_t0, 3),
                            "leg_idx": idx,
                            "action": "safe_stop_align_x",
                            "yaw_deg": round(snap.yaw_deg, 2),
                            "target_yaw_deg": round(target_yaw, 2),
                            "acc": [round(v, 3) for v in snap.acc_mps2],
                            "acc_mono_s": snap.acc_mono_s,
                            "cmd": [m1_dir, m1_code, m2_dir, m2_code],
                            "roller_level_cmd": CLEANING_ROLLER_LEVEL if self._roller_active else 0,
                            "tof_mm": {},
                        }
                    )
                    + "\n"
                )
                self._sleep(0.05)
        finally:
            self._in_safe_stop_align = False
            try:
                self._send_stop(disable=True)
            except Exception as exc:  # pragma: no cover - hardware emergency fallback
                print(f"WARN safe_stop send_stop failed: {exc}", flush=True)

        self._sleep(self._settle_s)
        snap_end = self.imu.snapshot()
        tilt_deg = math.degrees(
            math.atan2(math.hypot(snap_end.acc_mps2[0], snap_end.acc_mps2[1]), max(0.1, snap_end.acc_mps2[2]))
        )
        synthetic_leg = Leg(
            "safe_stop_align_x",
            prev_xy[0],
            prev_xy[1],
            wrap_deg(target_yaw + 180.0),
            turn_deg=int(round(init_err)),
        )
        row = self._format_leg_row(
            idx=idx,
            leg=synthetic_leg,
            target_yaw_imu=target_yaw,
            cmd_dist_cm=0.0,
            scale_used=1.0,
            x_wheel_ratio="",
            target_counts=0,
            m1_cm=0.0,
            m2_cm=0.0,
            avg_cm=0.0,
            coast_cm=0.0,
            elapsed_s=self._clock() - t0,
            yaw_start=snap0.yaw_deg,
            yaw_end=snap_end.yaw_deg,
            acc_x=snap_end.acc_mps2[0],
            tilt_deg=tilt_deg,
            tof_hist={"tof2": [], "tof3": [], "tof4": []},
            status=align_status,
        )
        info = {
            "attempted": True,
            "performed": True,
            "status": align_status,
            "abort_reason": abort_reason,
            "start_yaw_deg": round(snap0.yaw_deg, 2),
            "target_yaw_deg": target_yaw,
            "end_yaw_deg": round(snap_end.yaw_deg, 2),
            "elapsed_s": row["elapsed_s"],
        }
        return row, info

    def run(self, *, record_video: bool = False) -> dict[str, Any]:
        """Execute pre-flight and the configured vertical route with continuous logging."""
        run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.out_dir.mkdir(parents=True, exist_ok=True)
        path = self.out_dir / f"tof_{run_id}.jsonl"
        with path.open("w", encoding="utf-8", buffering=1) as log:
            self.ctrl.tof_log = log
            try:
                return self._run(run_id, record_video)
            finally:
                self.ctrl.tof_log = None

    def _run(self, run_id: str, record_video: bool) -> dict[str, Any]:
        self._abort_reason = None
        self._in_safe_stop_align = False
        self._hard_stop_requested = False
        self._safe_stop_info = None
        self._recoveries = []
        self._side_recoveries = []
        self._roller_active = False
        self._tof_invalid_count = 0
        self._shift_coast = 0.
        self._last_driver_positions = None
        self._fault_counts.clear()
        self._tof_counts.clear()
        self._tof_since.clear()
        jsonl_path = self.out_dir / f"vertical_{run_id}.jsonl"
        csv_path = self.out_dir / f"vertical_{run_id}_legs.csv"
        summary_path = self.out_dir / f"vertical_{run_id}_summary.json"

        def _sig_handler(signum: int, _frame: Any) -> None:
            if self._in_safe_stop_align:
                self._hard_stop_requested = True
            if self._abort_reason is None:
                self._abort_reason = f"SIGNAL_{signum}"

        old_int = signal.getsignal(signal.SIGINT)
        old_term = signal.getsignal(signal.SIGTERM)
        if threading.current_thread() is threading.main_thread():
            signal.signal(signal.SIGINT, _sig_handler)
            signal.signal(signal.SIGTERM, _sig_handler)

        self._rear_tof_requested = False
        self._side_tof_fail_streak = {}
        self._side_tof_backoff_until = {}
        self._side_tof_backoff_s = {}
        self._side_tof_faults = []
        pre = self.preflight()
        pre["rear_stop_ack"] = self.ctrl.stop_rear_tof() or self.ctrl.stop_rear_tof()
        print(f"PREFLIGHT OK: {json.dumps(pre)}", flush=True)

        route = self._build_route()
        leg_rows: list[dict[str, Any]] = []
        overall_status = "COMPLETED"
        abort_reason: str | None = None
        prev_xy = (0.0, 0.0)
        run_t0 = self._clock()
        vision_ctrl: VisionLaneController | None = None
        if self.vision_lane_mode != "off":
            vision_ctrl = VisionLaneController(
                mode=self.vision_lane_mode,
                max_trim_deg=self.vision_max_trim_deg,
                seam_cooldown_s=self.vision_seam_cooldown_s,
            )
        live_feed: LiveVisionFeed | None = None
        if (
            self.vision_source is None
            and vision_ctrl is not None
            and record_video
            and self.vision_ref_csv is not None
            and self.vision_ref_csv.is_file()
        ):
            try:
                live_feed = LiveVisionFeed(self.vision_ref_csv)
            except Exception as exc:
                print(f"WARN vision feed disabled: {exc}", flush=True)
                live_feed = None
        active_vision_source = self.vision_source if self.vision_source is not None else live_feed
        self._vision_stats = {
            "mode": self.vision_lane_mode,
            "enabled": vision_ctrl is not None and active_vision_source is not None,
            "samples": 0,
            "valid_obs": 0,
            "seam_holds": 0,
            "active_trims": 0,
            "travel_valid": 0,
            "travel_adjustments_mm": {},
            "max_abs_trim_deg": 0.0,
            "imu_yaw_snaps": 0,
            "imu_yaw_snap_total_deg": 0.0,
            "mount_angle_deg": {},
        }
        has_return = any(leg.action == "reverse_to_dock" for leg in route)
        guided = has_return and (record_video or self.dock_source is not None
                                 or not isinstance(self.ctrl, MockAiCr02Controller))
        dock_feed = None
        self._dock_guide = None
        self._dock_return_start_s = None
        self._dock_stats = {
            "required": guided,
            "rear_tof_enabled": False,
            "tof1_confirmed": False,
            "visual_pose_verified": False,
            "guided_samples": 0,
            "route_samples": 0,
            "vision_fault_count": 0,
            "vision_faults": [],
            "stop_threshold_mm": DOCK_STOP_MM,
            "proximity_span_threshold": DOCK_PROXIMITY_SPAN,
        }
        if guided and self.dock_source is None and record_video:
            try:
                dock_feed = RearDockFeed()
            except Exception as exc:
                print(f"WARN dock camera unavailable: {exc}", flush=True)
        source = self.dock_source if self.dock_source is not None else dock_feed
        callbacks = [feed.on_jpeg for feed in (live_feed, dock_feed) if feed is not None]

        if record_video:
            callbacks.append(RecordingPreview(self.out_dir.name))

        def on_frame(side, jpeg, stamp):
            for callback in callbacks:
                callback(side, jpeg, stamp)

        video_kwargs = {"frame_callback": on_frame} if callbacks else {}
        video = RunVideo(self.out_dir, run_id, time.time(), **video_kwargs) if record_video else None

        with (
            open(jsonl_path, "w", encoding="utf-8", buffering=1) as jf,
            open(csv_path, "w", encoding="utf-8", newline="") as cf,
            video if video is not None else nullcontext(),
        ):
            fieldnames = [
                "leg_idx",
                "action",
                "target_x_m",
                "target_y_m",
                "target_yaw_imu_deg",
                "cmd_dist_cm",
                "scale_used",
                "x_wheel_ratio",
                "target_counts",
                "enc_dist_m1_cm",
                "enc_dist_m2_cm",
                "enc_dist_avg_cm",
                "coast_cm",
                "elapsed_s",
                "yaw_start_deg",
                "yaw_end_deg",
                "acc_x_end",
                "tilt_end_deg",
                "tof2_min_mm",
                "tof2_max_mm",
                "tof3_min_mm",
                "tof3_max_mm",
                "tof4_min_mm",
                "tof4_max_mm",
                "status",
            ]
            writer = csv.DictWriter(cf, fieldnames=fieldnames)
            writer.writeheader()
            cf.flush()

            try:
                if vision_ctrl is not None and active_vision_source is not None:
                    if live_feed is not None:
                        warmup_deadline = time.monotonic() + 0.4
                        while time.monotonic() < warmup_deadline:
                            if self._check_stop():
                                break
                            obs0 = live_feed.latest_observations()
                            if any(o is not None for o in obs0.values()):
                                break
                            time.sleep(0.03)
                    vision_ctrl.calibrate_mount_angles(active_vision_source.latest_observations())
                self._active_vision_ctrl = vision_ctrl
                self._active_vision_source = active_vision_source
                initial_stop = self._check_stop()
                if guided:
                    self._dock_stats["docked_yaw_deg"] = self.imu.snapshot().yaw_deg
                    if not initial_stop and not math.isfinite(self._dock_stats["docked_yaw_deg"]):
                        initial_stop = "DOCK_INVALID_HEADING"
                    if source is None:
                        self._record_dock_vision_fault("DOCK_CAMERA_REQUIRED")
                if not pre["rear_stop_ack"]:
                    self._dock_stats["rear_stop_warn"] = True
                if not initial_stop:
                    initial_stop = pre.get("front_edge")
                if initial_stop:
                    overall_status, abort_reason = "ABORTED", initial_stop
                else:
                    self._prepare_drive()
                for idx, leg in enumerate(route if not initial_stop else ()):
                    if guided and leg.action in ("turn_for_reverse", "reverse_to_dock") and self._dock_guide is None:
                        self._dock_return_start_s = self._clock()
                        if dock_feed is not None:
                            try:
                                dock_feed.start()
                            except Exception as exc:
                                self._record_dock_vision_fault(f"DOCK_VISION_ERROR:{type(exc).__name__}")
                                source = None
                        if source is not None:
                            self._dock_guide = DockReturnGuide(
                                None,
                                self._dock_stats["docked_yaw_deg"],
                                self.dock_exit_m,
                                None,
                                y_offset_m=self.dock_y_offset_m,
                            )
                            self._dock_stats["y_offset_m"] = self.dock_y_offset_m
                            self._dock_stats["reference_stage"] = "return_only"
                        else:
                            self._dock_stats["reference_stage"] = "vision_unavailable"
                    target_yaw_imu = snap_yaw_90(wrap_deg(leg.yaw_deg - 180.0))
                    if leg.turn_deg != 0:
                        row, status, reason = self._execute_turn_leg(idx, leg, target_yaw_imu, run_t0, jf)
                    else:
                        row, status, reason = self._execute_straight_leg(
                            idx,
                            leg,
                            target_yaw_imu,
                            prev_xy,
                            run_t0,
                            jf,
                            dock_source=source if leg.action == "reverse_to_dock" else None,
                        )
                    prev_xy = (leg.x_m, leg.y_m)
                    leg_rows.append(row)
                    writer.writerow(row)
                    cf.flush()
                    jf.flush()
                    print(
                        f"LEG {idx:02d} {leg.action:18s} status={status} "
                        f"cmd={row['cmd_dist_cm']}cm enc={row['enc_dist_avg_cm']}cm "
                        f"coast={row['coast_cm']}cm yaw={row['yaw_start_deg']}->{row['yaw_end_deg']} "
                        f"t={row['elapsed_s']}s",
                        flush=True,
                    )
                    if status != "OK":
                        overall_status = "ABORTED"
                        abort_reason = reason or status
                        break
                if overall_status == "ABORTED" and not initial_stop and self.safe_stop_align_x:
                    align_row, self._safe_stop_info = self._align_to_x_for_safe_stop(
                        abort_reason, len(leg_rows), prev_xy, run_t0, jf
                    )
                    if align_row is not None:
                        leg_rows.append(align_row)
                        writer.writerow(align_row)
                        cf.flush()
                        jf.flush()
                        print(
                            f"LEG {align_row['leg_idx']:02d} safe_stop_align_x  status={align_row['status']} "
                            f"yaw={align_row['yaw_start_deg']}->{align_row['yaw_end_deg']} "
                            f"t={align_row['elapsed_s']}s",
                            flush=True,
                        )
            finally:
                try:
                    self._send_stop(disable=True)
                except Exception as exc:  # pragma: no cover - hardware emergency fallback
                    print(f"WARN send_stop(disable=True) failed: {exc}", flush=True)
                if self._rear_tof_requested:
                    try:
                        self._dock_stats["tof1_stop_ack"] = self.ctrl.stop_rear_tof()
                    except Exception as exc:
                        self._dock_stats["tof1_stop_ack"] = False
                        print(f"WARN ToF1 stop failed: {exc}", flush=True)
                if dock_feed is not None:
                    dock_feed.close()
                    self._dock_stats["feed"] = dock_feed.stats()
                if live_feed is not None:
                    self._vision_stats["feed"] = live_feed.stats()
                    live_feed.close()
                if vision_ctrl is not None:
                    self._vision_stats["mount_angle_deg"] = dict(vision_ctrl.mount_angle_deg)
                self._active_vision_ctrl = None
                self._active_vision_source = None
                if threading.current_thread() is threading.main_thread():
                    signal.signal(signal.SIGINT, old_int)
                    signal.signal(signal.SIGTERM, old_term)

        summary = {
            "run_id": run_id,
            "start_mono_s": run_t0,
            "status": overall_status,
            "abort_reason": abort_reason,
            "params": {
                "dock_exit_m": self.dock_exit_m,
                "width_x_m": self.width_x_m,
                "length_y_m": self.length_y_m,
                "brush_width_m": self.brush_width_m,
                "counts_per_meter": self.counts_per_meter,
                "uphill_scale": self.uphill_scale,
                "downhill_scale": self.downhill_scale,
                "horizontal_scale": self.horizontal_scale,
                "cruise_code": self.cruise_code,
                "slow_code": self.slow_code,
                "downhill_code": self.downhill_code,
                "turn_code": self.turn_code,
                "x_uphill_wheel_ratio": self.x_uphill_wheel_ratio,
                "exit_dock_uphill_bonus": self.exit_dock_uphill_bonus,
                "x_uphill_yaw_bias_deg": self.x_uphill_yaw_bias_deg,
                "reverse_arc_turn": self.reverse_arc_turn,
                "tof_edge_mm": self.tof_edge_mm,
                "side_tof_guard": self.side_tof_guard,
                "tof_edge_hold_s": self.tof_edge_hold_s,
                "safe_stop_align_x": self.safe_stop_align_x,
                "max_lanes": self.max_lanes,
                "vision_lane_mode": self.vision_lane_mode,
                "vision_max_trim_deg": self.vision_max_trim_deg,
                "vision_seam_cooldown_s": self.vision_seam_cooldown_s,
            },
            "vision_stats": dict(self._vision_stats),
            "dock_return": dict(self._dock_stats),
            "safe_stop_align_x": self._safe_stop_info,
            "front_recoveries": self._recoveries,
            "side_recoveries": self._side_recoveries,
            "side_tof_faults": self._side_tof_faults,
            "tof_invalid_count": self._tof_invalid_count,
            "reverse_arc_dx_m": 0.0,
            "preflight": pre,
            "legs_completed": sum(
                1 for r in leg_rows if r["action"] != "safe_stop_align_x" and r["status"] == "OK"
            ),
            "legs_total": len(route),
            "legs": leg_rows,
            "files": {
                "jsonl": str(jsonl_path),
                "tof_jsonl": str(self.out_dir / f"tof_{run_id}.jsonl"),
                "legs_csv": str(csv_path),
                "summary_json": str(summary_path),
            },
        }
        if video is not None:
            summary["cameras"] = video.results
        summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        return summary

    def _sample_front(self) -> tuple[int | None, str | None]:
        """Confirm a front edge while halting forward motion on the first valid exceedance."""
        counts = {}
        for attempt in range(2):
            mm = self.ctrl.query_tof("tof4")
            edge = tof_edge_triggered(
                {"tof4": mm}, self.tof_edge_mm, counts, 2, ("tof4",), ignore_invalid=True,
            )
            if attempt or (valid_rear_range(mm) and mm <= self.tof_edge_mm) or self._check_stop():
                break
            if is_downward_edge(mm, self.tof_edge_mm):
                self._send_stop(disable=False, stop_roller=False)
            elif hasattr(self.ctrl, "refresh_tracks"):
                self.ctrl.refresh_tracks()
        if not is_downward_range(mm):
            self._tof_invalid_count += 1
        self._tof_counts["tof4"] = counts["tof4"]
        return mm, edge

    def _sample_side(
        self,
        ch: str,
        active: bool,
        refresh_fn: Callable[[], None],
    ) -> tuple[int | None, bool | None]:
        """Confirm a valid side edge with two adjacent reads while refreshing the watchdog."""
        mm = self.ctrl.query_tof(ch)
        if not is_downward_range(mm):
            self._tof_invalid_count += 1
            return mm, None
        if mm <= self.tof_edge_mm:
            return mm, False
        if active:
            return mm, True
        if self._check_stop():
            return mm, False
        refresh_fn()
        mm2 = self.ctrl.query_tof(ch)
        if is_downward_edge(mm2, self.tof_edge_mm):
            return mm2, True
        if not is_downward_range(mm2):
            self._tof_invalid_count += 1
        return mm2, False

    def _side_tof_pollable(self, ch: str, now_s: float, *, in_turn: bool = False) -> bool:
        if now_s < self._side_tof_backoff_until.get(ch, 0.0):
            return False
        if in_turn and self._side_tof_fail_streak.get(ch, 0) >= SIDE_TOF_FAIL_CONSECUTIVE:
            return False
        return True

    def _record_side_tof_health(
        self,
        ch: str,
        valid: bool,
        now_s: float,
        run_t0: float,
        side_state: _SideTofSteerState,
        leg_idx: int,
        action: str,
    ) -> None:
        if valid:
            self._side_tof_fail_streak[ch] = 0
            self._side_tof_backoff_s[ch] = 0.0
            self._side_tof_backoff_until.pop(ch, None)
            return
        streak = self._side_tof_fail_streak.get(ch, 0) + 1
        self._side_tof_fail_streak[ch] = streak
        if streak >= SIDE_TOF_FAIL_CONSECUTIVE:
            prev = self._side_tof_backoff_s.get(ch, 0.0)
            backoff = SIDE_TOF_BACKOFF_BASE_S if prev <= 0.0 else min(SIDE_TOF_BACKOFF_MAX_S, prev * 2.0)
            self._side_tof_backoff_s[ch] = backoff
            self._side_tof_backoff_until[ch] = now_s + backoff
            if side_state.active_channel == ch:
                side_state.close_if_active(now_s, run_t0, status="INVALID_RELEASED")
            self._side_tof_faults.append({
                "t_s": round(now_s - run_t0, 3),
                "leg_idx": leg_idx,
                "action": action,
                "channel": ch,
                "streak": streak,
                "backoff_s": backoff,
            })

    def _refresh_turn_tracks(
        self,
        m1_dir: int,
        m1_code: int,
        m2_dir: int,
        m2_code: int,
    ) -> None:
        if self._check_stop():
            return
        if hasattr(self.ctrl, "refresh_tracks"):
            self.ctrl.refresh_tracks()
        else:
            self.ctrl.set_tracks(m1_dir, m1_code, m2_dir, m2_code)

    def _recovery_positions(
        self, fallback: tuple[int, int] | None = None,
    ) -> tuple[int, int] | None:
        self._stopped_fault = None
        pos1 = fallback[0] if fallback is not None else None
        pos2 = fallback[1] if fallback is not None else None
        for attempt in range(RECOVERY_POSITION_ATTEMPTS):
            if self._check_stop() or self._check_hard_stop():
                break
            if attempt > 0:
                self._send_stop(disable=False)
            d1 = self._query_driver_in_motion(CMD_DRIVER_BUS4)
            if self._check_stop() or self._check_hard_stop():
                break
            self._send_stop(disable=False)
            d2 = self._query_driver_in_motion(CMD_DRIVER_BUS5)
            pair = (d1, d2)
            self._stopped_fault = self._driver_fault(*pair)
            if self._stopped_fault:
                return None
            if any(d.voltage_v is not None and d.voltage_v < 18 for d in pair):
                self._stopped_fault = "RETREAT_LOW_VOLTAGE"
                return None
            if pair[0].pos is not None:
                pos1 = pair[0].pos
            if pair[1].pos is not None:
                pos2 = pair[1].pos
            if pair[0].pos is not None and pair[1].pos is not None:
                return pos1, pos2
        if pos1 is not None and pos2 is not None:
            return pos1, pos2
        return None

    def _stopped_positions(self) -> tuple[int, int] | None:
        self._stopped_fault = None
        for _ in range(4):
            if self._check_stop():
                break
            pair = (self.ctrl.query_driver(CMD_DRIVER_BUS4), self.ctrl.query_driver(CMD_DRIVER_BUS5))
            self._stopped_fault = self._driver_fault(*pair)
            if self._stopped_fault or any(d.voltage_v is not None and d.voltage_v < 18 for d in pair):
                break
            if all(d.ack and d.fault == 0 and d.speed_erpm == 0 and d.pos is not None
                   and d.voltage_v is not None for d in pair):
                return pair[0].pos, pair[1].pos
        return None

    def _front_recovery(
        self, idx: int, leg: Leg, first_mm: int, run_t0: float, jf: Any,
        *, start_positions: tuple[int, int] | None = None,
        last_positions: tuple[int, int] | None = None,
    ) -> tuple[tuple[int, int] | None, str | None, bool]:
        """Halt without disabling tracks, pause roller, and actively reverse off the edge."""
        self._send_stop(disable=False, stop_roller=True)
        edge = f"TOF_EDGE:TOF4={first_mm}"
        early_finish_straight = not leg.reverse and leg.action in ("uphill", "downhill", "shift_lane")
        prior_attempts = sum(1 for r in self._recoveries if r["leg_idx"] == idx)
        event: dict[str, Any] = {
            "leg_idx": idx, "action": leg.action, "first_mm": first_mm, "pulses": 0, "cycles": 0,
            "attempt": prior_attempts + 1,
            "start_s": round(self._clock() - run_t0, 3), "status": "BLOCKED",
        }
        self._recoveries.append(event)
        start = self._clock()
        deadline = start + RETREAT_TIMEOUT_S
        if stop := (self._check_stop() or self._check_hard_stop()):
            return None, f"RETREAT_STOP:{stop}", False
        if prior_attempts >= RETREAT_MAX_ATTEMPTS_PER_LEG:
            return None, "RETREAT_REPEATED_EDGE", False

        origin = self._recovery_positions(fallback=last_positions or self._last_driver_positions)
        if origin is None and self._stopped_fault:
            return None, self._stopped_fault, False
        if origin is not None:
            self._last_driver_positions = origin

        snap_rec = self.imu.snapshot()
        yaw0 = snap_rec.yaw_deg
        facing_downhill = (leg.action == "downhill" and not leg.reverse) or (
            not leg.reverse
            and math.isfinite(snap_rec.acc_mps2[0])
            and snap_rec.acc_mps2[0] <= RETREAT_DOWNHILL_ACC_X_THRESHOLD
        )
        downhill_turn = facing_downhill and leg.action.startswith("turn_")
        facing_uphill = (leg.action == "uphill" and not leg.reverse) or (
            not leg.reverse
            and math.isfinite(snap_rec.acc_mps2[0])
            and snap_rec.acc_mps2[0] >= abs(RETREAT_DOWNHILL_ACC_X_THRESHOLD)
        )
        uphill_turn = facing_uphill and leg.action.startswith("turn_")

        if early_finish_straight or prior_attempts >= 1:
            cap_m = RETREAT_MAX_M
        elif downhill_turn:
            cap_m = RETREAT_DOWNHILL_TURN_MAX_M
        elif uphill_turn:
            cap_m = RETREAT_UPHILL_TURN_MAX_M
        else:
            cap_m = RETREAT_NON_CLEANING_MAX_M
        max_counts = round(cap_m * self.counts_per_meter)
        if start_positions is not None and origin is not None:
            ref = origin
            if last_positions is not None and leg.action == "downhill":
                last_fwd = min(last_positions[0] - start_positions[0], start_positions[1] - last_positions[1])
                if last_fwd > 0:
                    ref = last_positions
            forward = min(ref[0] - start_positions[0], start_positions[1] - ref[1])
            if early_finish_straight and forward <= 0:
                max_counts = round(RETREAT_NON_CLEANING_MAX_M * self.counts_per_meter)
            else:
                max_counts = min(max_counts, max(0, forward))
        event["max_reverse_counts"] = max_counts
        if max_counts <= 0:
            return None, edge, False

        def warn(reason: str) -> None:
            warnings = event.setdefault("warnings", [])
            if reason not in warnings:
                warnings.append(reason)

        if origin is None:
            warn("RETREAT_DRIVE_UNVERIFIED_TIMED")
        timed_s = max(1.0, min(6.0, cap_m / 0.03))

        def blocked() -> str | None:
            stop = self._check_stop() or self._check_hard_stop()
            yaw = self.imu.snapshot().yaw_deg
            if stop:
                return "RETREAT_STOP:" + stop
            if self._clock() >= deadline:
                return "RETREAT_TIMEOUT"
            if not math.isfinite(yaw) or not math.isfinite(yaw0):
                return "IMU_INVALID:retreat_yaw"
            return None

        positions: tuple[int, int] = origin if origin is not None else (
            last_positions or self._last_driver_positions or (0, 0)
        )
        moved: tuple[int, int] = (0, 0)
        rear: int | None = None
        failure: str | None = "RETREAT_TIMEOUT"
        slip_counts = round(RETREAT_SLIP_ESCALATE_M * self.counts_per_meter)
        reverse_code = MIN_DRIVE_CODE
        reverse_start_s = self._clock()
        escalated_at: float | None = None
        escalations = 0
        hold_escalated = False
        progress_since_s = reverse_start_s
        progress_ref_max = 0
        slip_ref_min = 0
        cycle = 0

        try:
            if early_finish_straight:
                event["rear_check"] = "skipped_traversed_path"
            elif downhill_turn:
                event["rear_check"] = "skipped_downhill_slope"
            elif uphill_turn:
                event["rear_check"] = "skipped_uphill_slope"
            else:
                if not self._rear_tof_requested:
                    self._rear_tof_requested = True
                    if not self._check_stop():
                        self._send_stop(disable=False)
                    if not self.ctrl.enable_tofs(mode=0, channels=("tof1",)):
                        warn("RETREAT_REAR_START_FAILED")
                if why := blocked():
                    return None, why, False
                self._send_stop(disable=False)
                rear = self.ctrl.query_tof("tof1", timeout_s=0.35)
                event["rear_mm"] = rear
                if valid_rear_range(rear) and rear <= RETREAT_REAR_MIN_MM:
                    warn("RETREAT_REAR_OBSTACLE")
                elif not valid_rear_range(rear):
                    warn("RETREAT_REAR_OPEN" if rear in RANGE_SENTINELS else "RETREAT_REAR_UNVERIFIED")

            reverse_start_s = self._clock()
            progress_since_s = reverse_start_s
            for _ in range(512):
                if why := blocked():
                    failure = why
                    break
                now = self._clock()
                snap_loop = self.imu.snapshot()
                if math.isfinite(snap_loop.yaw_deg) and math.isfinite(yaw0):
                    drift = abs(wrap_deg(snap_loop.yaw_deg - yaw0))
                    if drift > RETREAT_HEADING_MAX_DEG:
                        warn("RETREAT_HEADING_DRIFT")
                        event["max_heading_drift_deg"] = round(
                            max(event.get("max_heading_drift_deg", 0.0), drift), 2
                        )
                downhill_now = facing_downhill or (
                    not leg.reverse
                    and math.isfinite(snap_loop.acc_mps2[0])
                    and snap_loop.acc_mps2[0] <= RETREAT_DOWNHILL_ACC_X_THRESHOLD
                )
                moved_now = (0, 0) if origin is None else (origin[0] - positions[0], positions[1] - origin[1])
                cur_max = max(moved_now)
                cur_min = min(moved_now)
                if cur_max > progress_ref_max:
                    progress_ref_max = cur_max
                    progress_since_s = now
                if cur_min > slip_ref_min:
                    slip_ref_min = cur_min
                if downhill_now:
                    if reverse_code == MIN_DRIVE_CODE and (
                        now - progress_since_s >= RETREAT_ESCALATE_S
                        or cur_min <= slip_ref_min - slip_counts
                    ):
                        reverse_code = MIN_DRIVE_CODE + 1
                        escalated_at = now
                        escalations += 1
                        if escalations >= 2:
                            hold_escalated = True
                        event["escalated_code"] = reverse_code
                        event["escalations"] = escalations
                    elif (
                        not hold_escalated
                        and escalated_at is not None
                        and reverse_code > MIN_DRIVE_CODE
                        and (cur_min > 0 or now - escalated_at >= RETREAT_ESCALATE_MAX_S)
                    ):
                        reverse_code = MIN_DRIVE_CODE
                        progress_since_s = now
                        progress_ref_max = cur_max
                        slip_ref_min = cur_min

                self.ctrl.set_tracks(0, reverse_code, 0, reverse_code)
                if event["pulses"] == 0:
                    event["pulses"] = 1
                event["cycles"] += 1
                self._sleep(0.08)
                if why := blocked():
                    failure = why
                    break

                d1, d2 = self._poll_both_drivers(
                    0, reverse_code, reverse_code, cycle, refresh=True, keepalive_only=True
                )
                if fault := self._driver_fault(d1, d2):
                    failure = fault
                    break
                if any(d.voltage_v is not None and d.voltage_v < 18 for d in (d1, d2)):
                    failure = "RETREAT_LOW_VOLTAGE"
                    break
                if origin is None and d1.pos is not None and d2.pos is not None:
                    origin = (d1.pos, d2.pos)
                    positions = origin
                    self._last_driver_positions = origin
                if origin is not None:
                    positions = (
                        d1.pos if d1.pos is not None else positions[0],
                        d2.pos if d2.pos is not None else positions[1],
                    )
                    self._last_driver_positions = positions
                    moved = (origin[0] - positions[0], positions[1] - origin[1])
                else:
                    moved = (0, 0)
                event["reverse_counts"] = [moved[0], moved[1]]

                tof_doc: dict[str, int | None] = {}
                if rear is not None or (not early_finish_straight and not downhill_turn and not uphill_turn):
                    tof_doc["tof1"] = rear
                jf.write(json.dumps({
                    "t_s": round(self._clock() - run_t0, 3), "leg_idx": idx,
                    "action": "front_retreat", "yaw_deg": self.imu.snapshot().yaw_deg,
                    "cmd": [0, reverse_code, 0, reverse_code],
                    "roller_level_cmd": 0,
                    "tof_mm": tof_doc, "tof4_ignored": True,
                    "origin": list(origin) if origin is not None else None,
                    "pos": [d1.pos, d2.pos] if origin is None else list(positions),
                    "drv": {
                        "m1": [d1.ack, d1.pos, d1.speed_erpm, d1.voltage_v],
                        "m2": [d2.ack, d2.pos, d2.speed_erpm, d2.voltage_v],
                    },
                    "escalations": escalations,
                    "reverse_counts": list(moved),
                }) + "\n")
                if hasattr(jf, "flush"):
                    jf.flush()

                if origin is None:
                    if self._clock() - reverse_start_s >= timed_s:
                        failure = None
                        break
                else:
                    avg_moved = 0.5 * (moved[0] + moved[1])
                    if avg_moved >= max_counts and (
                        min(moved[0], moved[1]) > 0 or max(moved[0], moved[1]) >= 2 * max_counts
                    ):
                        failure = None
                        break
                cycle += 1
        finally:
            try:
                self._send_stop(disable=False, stop_roller=False)
            finally:
                if self._rear_tof_requested:
                    self._rear_tof_requested = not self.ctrl.stop_rear_tof()

        if self._rear_tof_requested:
            warn("RETREAT_REAR_STOP_FAILED")
        if failure == "RETREAT_TIMEOUT" and origin is not None:
            moved = (origin[0] - positions[0], positions[1] - origin[1])
            event["reverse_counts"] = [moved[0], moved[1]]
            if 0.5 * (moved[0] + moved[1]) > 0 or max(moved[0], moved[1]) > 0:
                warn("RETREAT_PARTIAL_TIMEOUT")
                failure = None
        if failure:
            return None, failure, False
        if why := blocked():
            if why == "RETREAT_TIMEOUT":
                if origin is None:
                    warn("RETREAT_PARTIAL_TIMEOUT")
                else:
                    moved = (origin[0] - positions[0], positions[1] - origin[1])
                    if 0.5 * (moved[0] + moved[1]) > 0 or max(moved[0], moved[1]) > 0:
                        warn("RETREAT_PARTIAL_TIMEOUT")
                    else:
                        return None, why, False
            else:
                return None, why, False

        self._tof_counts.pop("tof4", None)
        self._tof_since.pop("tof4", None)
        event["tof4_ignored"] = True
        if early_finish_straight:
            event.update(status="EARLY_FINISH", end_s=round(self._clock() - run_t0, 3))
            return positions, None, True
        event.update(status="RESUMED", end_s=round(self._clock() - run_t0, 3))
        return positions, None, False

    def _execute_turn_leg(
        self,
        idx: int,
        leg: Leg,
        target_yaw_imu: float,
        run_t0: float,
        jf: Any,
    ) -> tuple[dict[str, Any], str, str | None]:
        t0 = self._clock()
        snap0 = self.imu.snapshot()
        yaw_start = snap0.yaw_deg
        tof_hist: dict[str, list[int]] = {"tof2": [], "tof3": [], "tof4": []}
        # Keep 180-deg turns from chattering across +-180 boundary.
        locked_180_sign: float | None = None
        if abs(leg.turn_deg) >= 170:
            locked_180_sign = 1.0 if leg.turn_deg > 0 else -1.0

        status = "OK"
        reason: str | None = None
        fault_sample = None
        cycle = 0
        eff_turn_code = max(MIN_DRIVE_CODE, self.turn_code)
        min_effective_slow = max(MIN_DRIVE_CODE, self.turn_code - 1)
        wrong_turn_count = 0
        wrong_spin_count = 0
        wrong_spin_resets = 0
        wrong_spin_cooldown = 0
        stall_since: float | None = None
        side_state = _SideTofSteerState()
        while True:
            stop_reason = self._check_stop()
            if stop_reason:
                status, reason = "ABORTED", stop_reason
                break
            now = self._clock()
            elapsed = now - t0
            if elapsed > TURN_TIMEOUT_S:
                status, reason = "ABORTED", f"TURN_TIMEOUT:{leg.action}"
                break

            snap = self.imu.snapshot()
            yaw_err = wrap_deg(target_yaw_imu - snap.yaw_deg)
            if locked_180_sign is not None and abs(yaw_err) > 155.0:
                yaw_err = math.copysign(abs(yaw_err), locked_180_sign)

            if leg.action == "turn_uphill":
                wrong_yaw = elapsed > WRONG_TURN_MIN_ELAPSED_S and snap.yaw_deg > WRONG_TURN_YAW_DEG
                wrong_gravity = snap.yaw_deg < -45.0 and snap.acc_mps2[0] < WRONG_TURN_ACC_X
                wrong_turn_count = wrong_turn_count + 1 if wrong_yaw or wrong_gravity else 0
                if wrong_turn_count >= WRONG_TURN_CONSECUTIVE:
                    detail = f"yaw={snap.yaw_deg:.1f}" if wrong_yaw else f"acc_x={snap.acc_mps2[0]:.2f}"
                    status, reason = "ABORTED", f"WRONG_TURN_DIRECTION_GRAVITY:{detail}"
                    break

            lead_deg = max(
                -TURN_STOP_LEAD_CAP_DEG,
                min(TURN_STOP_LEAD_CAP_DEG, TURN_STOP_LEAD_S * snap.gyro_z_dps),
            )
            pred_err = wrap_deg(yaw_err - lead_deg)
            if abs(yaw_err) <= 2.5 or (
                abs(yaw_err) <= 4.5
                and yaw_err * snap.gyro_z_dps > 0.0
                and yaw_err * pred_err <= 0.0
            ):
                break

            if abs(snap.gyro_z_dps) >= 1.5:
                stall_since = None
            elif stall_since is None:
                stall_since = now
            elif now - stall_since >= 1.5:
                if min_effective_slow == eff_turn_code and eff_turn_code < 15:
                    eff_turn_code += 1
                min_effective_slow = eff_turn_code
                stall_since = now
            m1_dir, m1_code, m2_dir, m2_code = compute_turn_command(
                yaw_err,
                turn_code=eff_turn_code,
                slow_turn_code=min_effective_slow,
            )
            if side_state.active_channel is not None:
                m1_dir, m1_code, m2_dir, m2_code = apply_turn_side_tof_bias(
                    side_state.active_channel,
                    m1_dir,
                    m1_code,
                    m2_dir,
                    m2_code,
                )
                if side_state.active_event is not None:
                    side_state.active_event["cycles"] += 1
            if wrong_spin_cooldown > 0:
                wrong_spin_cooldown -= 1
            spinning_wrong = abs(yaw_err) > 5.0 and yaw_err * snap.gyro_z_dps < -15.0
            wrong_spin_count = wrong_spin_count + 1 if spinning_wrong else 0
            if (
                wrong_spin_count >= TURN_WRONG_SPIN_CONSECUTIVE
                and wrong_spin_cooldown == 0
                and wrong_spin_resets < 3
            ):
                self._send_stop(disable=False, stop_roller=False)
                wrong_spin_count = 0
                wrong_spin_resets += 1
                wrong_spin_cooldown = 4
            self.ctrl.set_tracks(m1_dir, m1_code, m2_dir, m2_code)

            tof_sample: dict[str, int | None] = {}
            tof_sample["tof4"], front = self._sample_front()
            if self.side_tof_guard and not front and (
                abs(yaw_err) > TURN_FINAL_FAST_DEG or side_state.active_channel is not None
            ):
                if side_state.active_channel is None:
                    side_channels: tuple[str, ...] = ("tof2",) if cycle % 2 == 0 else ("tof3",)
                else:
                    other = "tof3" if side_state.active_channel == "tof2" else "tof2"
                    side_channels = (
                        (side_state.active_channel, other)
                        if cycle % 4 == 3
                        else (side_state.active_channel,)
                    )
                for side_ch in side_channels:
                    if not self._side_tof_pollable(side_ch, self._clock(), in_turn=True):
                        continue
                    if stop_reason := self._check_stop():
                        status, reason = "ABORTED", stop_reason
                        break
                    self._refresh_turn_tracks(m1_dir, m1_code, m2_dir, m2_code)
                    s_mm, s_edge = self._sample_side(
                        side_ch,
                        active=(side_state.active_channel == side_ch),
                        refresh_fn=lambda: self._refresh_turn_tracks(m1_dir, m1_code, m2_dir, m2_code),
                    )
                    tof_sample[side_ch] = s_mm
                    now_side = self._clock()
                    changed, _ = side_state.update(
                        side_ch,
                        s_mm,
                        s_edge,
                        now_s=now_side,
                        leg_idx=idx,
                        action=leg.action,
                        run_t0=run_t0,
                        events_log=self._side_recoveries,
                    )
                    self._record_side_tof_health(
                        side_ch, s_edge is not None, now_side, run_t0, side_state, idx, leg.action
                    )
                    if changed and side_state.active_channel is not None:
                        m1_dir, m1_code, m2_dir, m2_code = apply_turn_side_tof_bias(
                            side_state.active_channel,
                            m1_dir,
                            m1_code,
                            m2_dir,
                            m2_code,
                        )
                        if not self._check_stop():
                            self.ctrl.set_tracks(m1_dir, m1_code, m2_dir, m2_code)
                if status != "OK":
                    break

            for ch, val in tof_sample.items():
                if val is not None and 0 < val < 0xFFFF:
                    tof_hist[ch].append(val)

            if stop_reason := self._check_stop():
                status, reason = "ABORTED", stop_reason
                break
            if front:
                side_state.close_if_active(self._clock(), run_t0, status="FRONT_RECOVERY")
                positions, front, _ = self._front_recovery(
                    idx, leg, tof_sample["tof4"], run_t0, jf,
                    last_positions=self._last_driver_positions,
                )
                if positions is not None:
                    stall_since = None
                    cycle = 0
                    continue
            if front:
                status, reason = "ABORTED", front
                fault_sample = {
                    "t_s": round(self._clock() - run_t0, 3), "leg_idx": idx, "action": leg.action,
                    "yaw_deg": round(snap.yaw_deg, 2), "target_yaw_deg": target_yaw_imu,
                    "tof_mm": tof_sample, "abort_reason": front,
                }
                break

            sample_doc: dict[str, Any] = {
                "t_s": round(now - run_t0, 3),
                "leg_idx": idx,
                "action": leg.action,
                "yaw_deg": round(snap.yaw_deg, 2),
                "target_yaw_deg": round(target_yaw_imu, 2),
                "acc": [round(v, 3) for v in snap.acc_mps2],
                "acc_mono_s": snap.acc_mono_s,
                "cmd": [m1_dir, m1_code, m2_dir, m2_code],
                "roller_level_cmd": CLEANING_ROLLER_LEVEL if self._roller_active else 0,
                "tof_mm": tof_sample,
            }
            if side_snap := side_state.snapshot():
                sample_doc["side_steer"] = side_snap
            if leg.action == "turn_for_reverse" and not self._check_stop():
                self.ctrl.set_tracks(m1_dir, m1_code, m2_dir, m2_code)
                bus = CMD_DRIVER_BUS4 if cycle % 2 == 0 else CMD_DRIVER_BUS5
                driver = self._query_driver_in_motion(bus)
                if fault := self._driver_fault(driver):
                    status, reason = "ABORTED", fault
                    break

            jf.write(json.dumps(sample_doc) + "\n")
            cycle += 1
            self._sleep(0.02)

        side_state.close_if_active(self._clock(), run_t0, status="LEG_END")
        self._send_stop(disable=status != "OK")
        if fault_sample is not None:
            jf.write(json.dumps(fault_sample) + "\n")
        self._sleep(min(self._settle_s, INTER_LEG_SETTLE_S) if status == "OK" else self._settle_s)
        snap_end = self.imu.snapshot()
        tilt_deg = math.degrees(
            math.atan2(math.hypot(snap_end.acc_mps2[0], snap_end.acc_mps2[1]), max(0.1, snap_end.acc_mps2[2]))
        )
        row = self._format_leg_row(
            idx=idx,
            leg=leg,
            target_yaw_imu=target_yaw_imu,
            cmd_dist_cm=0.0,
            scale_used=1.0,
            x_wheel_ratio="",
            target_counts=0,
            m1_cm=0.0,
            m2_cm=0.0,
            avg_cm=0.0,
            coast_cm=0.0,
            elapsed_s=self._clock() - t0,
            yaw_start=yaw_start,
            yaw_end=snap_end.yaw_deg,
            acc_x=snap_end.acc_mps2[0],
            tilt_deg=tilt_deg,
            tof_hist=tof_hist,
            status=status if status == "OK" else (reason or "ABORTED"),
        )
        return row, status, reason

    def _query_driver_in_motion(self, bus_cmd: int) -> DriverStatus:
        """Query a driver with a tight timeout so the 500 ms motor watchdog never starves."""
        try:
            return self.ctrl.query_driver(bus_cmd, timeout_s=0.18)
        except TypeError:
            return self.ctrl.query_driver(bus_cmd)

    def _refresh_tracks_if_driving(self, m_dir: int, m1_code: int, m2_code: int) -> None:
        if self._check_stop():
            return
        if hasattr(self.ctrl, "refresh_tracks"):
            self.ctrl.refresh_tracks()
        else:
            self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)

    def _poll_both_drivers(
        self,
        m_dir: int,
        m1_code: int,
        m2_code: int,
        cycle: int,
        *,
        refresh: bool = True,
        keepalive_only: bool = False,
    ) -> tuple[DriverStatus, DriverStatus]:
        channels = (CMD_DRIVER_BUS4, CMD_DRIVER_BUS5)
        readings = {}
        for channel in (channels if cycle % 2 == 0 else reversed(channels)):
            if refresh and not self._check_stop():
                if keepalive_only:
                    self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                else:
                    self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)
            readings[channel] = self._query_driver_in_motion(channel)
        return readings[CMD_DRIVER_BUS4], readings[CMD_DRIVER_BUS5]

    def _dock_transition_or_fallback(
        self,
        failure: str | None = None,
        *,
        stop_rear: bool = True,
    ) -> tuple[tuple[int, int] | None, str | None]:
        positions = None
        if failure is None:
            positions, failure = self._verify_dock_transition()
        if stop := self._check_stop():
            return None, stop
        if failure is None or not failure.startswith(("DOCK_REAR_", "DOCK_FRONT_")):
            return positions, failure
        self._dock_stats["tof1_fallback_reason"] = failure
        if stop_rear or failure != "DOCK_REAR_RANGE_UNAVAILABLE":
            try:
                self._rear_tof_requested = not self.ctrl.stop_rear_tof()
            except OSError:
                self._rear_tof_requested = True
            self._dock_stats["tof1_stop_ack"] = not self._rear_tof_requested
        return None, self._check_stop()

    def _check_final_stop(self) -> str | None:
        reason = self._check_stop()
        if reason and reason.startswith(("IMU_TIMEOUT:", "IMU_INVALID:")):
            self._dock_stats["final_imu_stale"] = True
            return None
        return reason

    def _verify_dock_transition(self) -> tuple[tuple[int, int] | None, str | None]:
        """Keep the tracks stopped while ToF1 initializes on the shared serial link."""
        result, reason = self._wait_for_dock_sensors()
        if (reason != "DOCK_REAR_RANGE_UNAVAILABLE" or self._dock_stats.get("tof1_sentinel_streak", 0) < 3
                or self._dock_stats.get("tof1_restart_attempted")):
            return result, reason
        self._dock_stats["tof1_restart_attempted"] = True
        if stop := self._check_stop():
            return None, stop
        if self._stopped_positions() is None:
            return None, self._stopped_fault or "DOCK_REAR_TRANSITION_UNVERIFIED"
        if not self.ctrl.stop_rear_tof():
            return None, "DOCK_REAR_STOP_FAILED"
        if stop := self._check_stop():
            return None, stop
        if not self.ctrl.enable_tofs(mode=0, channels=("tof1",)):
            return None, "DOCK_REAR_START_FAILED"
        self._dock_stats["tof1_restarted"] = True
        return self._wait_for_dock_sensors()

    def _wait_for_dock_sensors(self) -> tuple[tuple[int, int] | None, str | None]:
        deadline = self._clock() + DOCK_SENSOR_READY_TIMEOUT_S
        reason = "DOCK_REAR_TRANSITION_UNVERIFIED"
        streak = 0
        for _ in range(30):
            if self._clock() >= deadline:
                break
            stop = self._check_stop()
            if stop:
                return None, stop
            self._keepalive_stop()
            self._dock_stats["tof1_ready_attempts"] = self._dock_stats.get("tof1_ready_attempts", 0) + 1
            rear = self.ctrl.query_tof("tof1", timeout_s=.4)
            self._dock_stats["approach_tof1_mm"] = rear
            streak = streak + 1 if rear in RANGE_SENTINELS else 0
            self._dock_stats["tof1_sentinel_streak"] = streak
            if rear in RANGE_SENTINELS:
                self._dock_stats["tof1_sentinel_count"] = self._dock_stats.get("tof1_sentinel_count", 0) + 1
            if not valid_rear_range(rear):
                reason = "DOCK_REAR_RANGE_UNAVAILABLE"
                self._sleep(.1)
                continue
            front = self.ctrl.query_tof("tof4")
            self._dock_stats["transition_tof4_mm"] = front
            d1 = self.ctrl.query_driver(CMD_DRIVER_BUS4)
            d2 = self.ctrl.query_driver(CMD_DRIVER_BUS5)
            if fault := self._driver_fault(d1, d2):
                return None, fault
            if (all(d.ack and d.fault == 0 and d.speed_erpm == 0 for d in (d1, d2))
                    and d1.pos is not None and d2.pos is not None and self._clock() <= deadline):
                return (d1.pos, d2.pos), None
            reason = "DOCK_REAR_TRANSITION_UNVERIFIED"
            self._sleep(.1)
        return None, reason

    def _execute_straight_leg(
        self,
        idx: int,
        leg: Leg,
        target_yaw_imu: float,
        prev_xy: tuple[float, float],
        run_t0: float,
        jf: Any,
        *,
        dock_source: Any = None,
    ) -> tuple[dict[str, Any], str, str | None]:
        t0 = self._clock()
        snap0 = self.imu.snapshot()
        yaw_start = snap0.yaw_deg

        drv1_0 = self._initial_driver(CMD_DRIVER_BUS4)
        if not self._check_stop():
            self._send_stop(disable=False)
        drv2_0 = self._initial_driver(CMD_DRIVER_BUS5)
        pos1_0, pos2_0 = drv1_0.pos or 0, drv2_0.pos or 0
        pos1, pos2 = pos1_0, pos2_0
        last_drv1, last_drv2 = drv1_0, drv2_0

        dist_m = math.hypot(leg.x_m - prev_xy[0], leg.y_m - prev_xy[1])
        if leg.action == "uphill":
            scale = self.uphill_scale
        elif leg.action == "downhill":
            scale = self.downhill_scale
        else:
            scale = self.horizontal_scale
        target_counts = compute_leg_target_counts(
            leg,
            prev_xy,
            self.counts_per_meter,
            self.uphill_scale,
            self.downhill_scale,
            self.horizontal_scale,
        )
        x_origin = (0, 0)
        shift = leg.action == "shift_lane" and not leg.reverse
        shift_allowance = 0
        paired_advance = False
        cleaning = leg.action in ("uphill", "downhill") and not leg.reverse
        sign_dir = -1 if leg.reverse else 1
        original_counts = nominal_counts = target_counts
        travel = None
        if (cleaning and self.vision_lane_mode != "off"
                and hasattr(self._active_vision_source, "travel_observations")):
            travel = VisionTravel(t0, self.counts_per_meter * scale / 1000, self.vision_lane_mode)
        downhill = leg.action == "downhill" and not leg.reverse
        m_dir = 0 if leg.reverse else 1
        short_leg = dist_m < 1.0 or leg.reverse
        slow_counts = round(0.40 * self.counts_per_meter)
        downhill_slow_counts = round(0.25 * self.counts_per_meter)
        near_counts = round(0.35 * self.counts_per_meter)

        if leg.reverse:
            active_tof: tuple[str, ...] = ("tof4",)
        elif leg.action == "exit_dock":
            active_tof = ("tof4",)
        elif self.side_tof_guard:
            active_tof = ("tof2", "tof3", "tof4")
        else:
            active_tof = ("tof4",)
        required_consec = 3

        tof_hist: dict[str, list[int]] = {"tof2": [], "tof3": [], "tof4": []}
        side_state = _SideTofSteerState()
        status = "OK"
        reason: str | None = None
        fault_sample = None
        cycle = 0
        stop_cmd_avg = 0.0
        early_finished = False
        timeout_s = max(LEG_MIN_TIMEOUT_S, dist_m * 150.0 + 60.0)
        exit_boost = False
        checked_first_motion = leg.action != "exit_dock"
        uphill_motor = x_leg_uphill_motor(leg)
        target_yaw_imu = snap_yaw_90(target_yaw_imu)
        leg_x_ratio = self.x_uphill_wheel_ratio
        if leg.action == "exit_dock" and self.exit_dock_uphill_bonus > 0.0:
            leg_x_ratio = max(0.55, self.x_uphill_wheel_ratio - self.exit_dock_uphill_bonus)
        use_x_diff = uphill_motor is not None and leg_x_ratio < 1.0
        effective_target_yaw = target_yaw_imu
        if uphill_motor is not None and self.x_uphill_yaw_bias_deg != 0.0:
            if (uphill_motor == "m1" and not leg.reverse) or (uphill_motor == "m2" and leg.reverse):
                effective_target_yaw = wrap_deg(target_yaw_imu - self.x_uphill_yaw_bias_deg)
            else:
                effective_target_yaw = wrap_deg(target_yaw_imu + self.x_uphill_yaw_bias_deg)
        base_effective_target_yaw = effective_target_yaw
        if self._active_vision_ctrl is not None:
            self._active_vision_ctrl.reset_leg(leg.action, reverse=leg.reverse)

        returning = leg.reverse and leg.action == "reverse_to_dock"
        dock = self._dock_guide if returning else None
        dock_since = self._dock_return_start_s if self._dock_return_start_s is not None else t0
        rear_active = False
        tracks_driving = False
        m1_code = m2_code = self.slow_code
        encoder_misses = 0
        seen_dock_vision = False
        vision_seen_streak = 0
        vision_lost_streak = 0
        rear_range_seen = False
        tof1_invalid_streak = 0
        tof1_warmup_misses = 0
        tof1_start_attempts = 0
        tof1_next_retry_s = -1e9
        tof1_probe_mode = False
        tof1_next_probe_s = -1e9
        tof1_probe_fails = 0
        tof1_trigger: str | None = None
        guiding = False
        min_valid_tof1_mm: int | None = None
        last_valid_tof1_mm: int | None = None
        last_valid_tof1_progress: float | None = None
        close_enc_miss_streak = 0
        origin_m = abs(prev_xy[0]) if returning else 0.0
        blind_tof_start_m = min(DOCK_BLIND_TOF_START_M, max(0.25, round(0.25 * origin_m, 4)))
        low_span_tof_start_m = min(DOCK_LOW_SPAN_TOF_START_M, max(0.12, round(0.15 * origin_m, 4)))
        max_tof_extended_counts = original_counts + round(DOCK_TOF_CLOSE_EXTEND_MAX_M * self.counts_per_meter * scale)

        def _note_valid_tof1(mm: int, prog: float) -> None:
            nonlocal rear_range_seen, tof1_invalid_streak, min_valid_tof1_mm
            nonlocal last_valid_tof1_mm, last_valid_tof1_progress
            rear_range_seen = True
            tof1_invalid_streak = 0
            last_valid_tof1_mm = mm
            last_valid_tof1_progress = prog
            min_valid_tof1_mm = mm if min_valid_tof1_mm is None else min(min_valid_tof1_mm, mm)

        def _apply_tof1_fallback_clamp(cur_progress: float) -> None:
            nonlocal target_counts
            if not returning:
                return
            if min_valid_tof1_mm is not None and min_valid_tof1_mm <= DOCK_TOF_CLOSE_FALLBACK_MM:
                ref_mm = last_valid_tof1_mm if last_valid_tof1_mm is not None else min_valid_tof1_mm
                ref_progress = last_valid_tof1_progress if last_valid_tof1_progress is not None else cur_progress
                allow_m = max(0.0, (ref_mm - DOCK_STOP_MM) / 1000.0)
                close_cap = round(ref_progress + allow_m * self.counts_per_meter * scale)
                if target_counts > close_cap:
                    target_counts = close_cap
                    self._dock_stats["close_tof1_fallback_clamped"] = True

        def _maybe_extend_close_tof1(cur_prog: float) -> bool:
            nonlocal rear_mm, rear_stamp, target_counts
            if not (returning and rear_active and target_counts < max_tof_extended_counts):
                return False
            if (
                not valid_rear_range(rear_mm)
                and last_valid_tof1_mm is not None
                and DOCK_STOP_MM < last_valid_tof1_mm <= DOCK_TOF_CLOSE_EXTEND_MAX_MM
            ):
                if tracks_driving:
                    self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                retry_mm = self.ctrl.query_tof("tof1")
                retry_stamp = self._clock()
                self._dock_stats["approach_tof1_mm"] = retry_mm
                if valid_rear_range(retry_mm):
                    rear_mm = retry_mm
                    rear_stamp = retry_stamp
                    _note_valid_tof1(retry_mm, cur_prog)
            if valid_rear_range(rear_mm) and DOCK_STOP_MM < rear_mm <= DOCK_TOF_CLOSE_EXTEND_MAX_MM:
                ext_m = max(0.05, (rear_mm - DOCK_STOP_MM) / 1000.0)
                needed = round(cur_prog + ext_m * self.counts_per_meter * scale)
                target_counts = min(max_tof_extended_counts, max(target_counts, needed))
                self._dock_stats["tof1_extended_counts"] = target_counts - original_counts
                return True
            return False

        imu_snap_samples: list[float] = []
        last_imu_snap_obs_ts: float | None = None
        last_imu_snap_s: float = -1e9
        leg_imu_snap_total: float = 0.0
        if returning:
            self._dock_stats["extra_reverse_m"] = leg.x_m
            missing = [
                f"{motor}.{field}" for motor, drv in (("m1", drv1_0), ("m2", drv2_0))
                for field in ("ack", "pos", "fault")
                if (not drv.ack if field == "ack" else getattr(drv, field) is None)
            ]
            if missing:
                self._dock_stats["missing_driver_fields"] = missing
        if drv1_0.pos is None and self._last_driver_positions is not None and not returning:
            drv1_0 = replace(drv1_0, pos=self._last_driver_positions[0])
            pos1_0 = pos1 = drv1_0.pos
        if drv2_0.pos is None and self._last_driver_positions is not None and not returning:
            drv2_0 = replace(drv2_0, pos=self._last_driver_positions[1])
            pos2_0 = pos2 = drv2_0.pos
        if drv1_0.pos is not None and drv2_0.pos is not None:
            self._last_driver_positions = (drv1_0.pos, drv2_0.pos)
        for motor, driver in (("m1", drv1_0), ("m2", drv2_0)):
            if self._fault_counts.get(driver.bus_cmd, 0) >= DRIVER_FAULT_CONSECUTIVE:
                status, reason = "ABORTED", f"DRIVER_FAULT:{motor}={driver.fault}"
                break
            if driver.pos is None:
                status = "ABORTED"
                reason = "DOCK_ENCODER_UNAVAILABLE" if returning else f"NO_ENCODER_MOTION:{motor}"
                break
        while status == "OK":
            stop_reason = self._check_stop()
            if stop_reason:
                status, reason = "ABORTED", stop_reason
                break
            now = self._clock()
            elapsed = now - t0
            if elapsed > timeout_s:
                status, reason = "ABORTED", f"LEG_TIMEOUT:{leg.action}"
                break

            fwd_m1, fwd_m2, fwd_avg = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)
            progress = sign_dir * fwd_avg
            remaining = target_counts - progress

            if not checked_first_motion and elapsed >= 4.0:
                boost_needed = abs(fwd_m1) <= 10_000 or abs(fwd_m2) <= 10_000
                both_stalled = abs(fwd_m1) <= 10_000 and abs(fwd_m2) <= 10_000
                sign_limit = round(EXIT_DOCK_SIGN_MISMATCH_M * self.counts_per_meter)
                if elapsed >= EXIT_DOCK_SIGN_MISMATCH_S and min(fwd_m1, fwd_m2) < -sign_limit:
                    status, reason = "ABORTED", f"ENCODER_SIGN_MISMATCH:m1={fwd_m1},m2={fwd_m2}"
                    break
                if both_stalled and elapsed >= EXIT_DOCK_NO_MOTION_S:
                    status, reason = "ABORTED", f"NO_ENCODER_MOTION:m1={fwd_m1},m2={fwd_m2}"
                    break
                if boost_needed:
                    exit_boost = True
                elif min(fwd_m1, fwd_m2) > 10_000:
                    checked_first_motion = True

            to_origin = 0.0
            rear_mm = None
            rear_stamp = None
            if returning:
                to_origin = -prev_xy[0] - progress / (self.counts_per_meter * scale)
                if rear_active:
                    if tracks_driving:
                        self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                    rear_mm = self.ctrl.query_tof("tof1")
                    rear_stamp = self._clock()
                    self._dock_stats["approach_tof1_mm"] = rear_mm
                    if valid_rear_range(rear_mm):
                        _note_valid_tof1(rear_mm, progress)
                        if rear_mm <= DOCK_STOP_MM:
                            stop_cmd_avg = fwd_avg
                            break
                    elif (
                        tof1_trigger in ("vision_lost", "encoder_proximity")
                        and not rear_range_seen
                        and rear_mm in RANGE_SENTINELS
                    ):
                        self._dock_stats["tof1_out_of_range_count"] = (
                            self._dock_stats.get("tof1_out_of_range_count", 0) + 1
                        )
                    elif (
                        tof1_trigger in ("vision_lost", "encoder_proximity")
                        and not rear_range_seen
                        and rear_mm is None
                        and tof1_warmup_misses < DOCK_TOF_WARMUP_MISSES
                    ):
                        tof1_warmup_misses += 1
                        self._dock_stats["tof1_warmup_miss_count"] = tof1_warmup_misses
                    else:
                        tof1_invalid_streak += 1
                        if tof1_invalid_streak < DOCK_TOF_LOSS_CONSECUTIVE:
                            self._dock_stats["tof1_transient_miss_count"] = (
                                self._dock_stats.get("tof1_transient_miss_count", 0) + 1
                            )
                        else:
                            tof1_invalid_streak = 0
                            self._send_stop()
                            tracks_driving = False
                            repeated_loss = self._dock_stats.get("tof1_reacquire_attempted")
                            self._dock_stats["tof1_reacquire_attempted"] = True
                            is_close_fallback = (
                                min_valid_tof1_mm is not None and min_valid_tof1_mm <= DOCK_TOF_CLOSE_FALLBACK_MM
                            )
                            positions, reason = self._dock_transition_or_fallback(
                                "DOCK_REAR_RANGE_UNAVAILABLE" if repeated_loss else None,
                                stop_rear=is_close_fallback,
                            )
                            if reason:
                                status = "ABORTED"
                                break
                            if positions is None:
                                rear_active = False
                                if (
                                    not is_close_fallback
                                    and self._dock_stats.get("tof1_fallback_reason") == "DOCK_REAR_RANGE_UNAVAILABLE"
                                ):
                                    tof1_probe_mode = True
                                    tof1_probe_fails = 0
                                    tof1_next_probe_s = self._clock() + DOCK_TOF_PROBE_INTERVAL_S
                                else:
                                    _apply_tof1_fallback_clamp(progress)
                                continue
                            pos1, pos2 = positions
                            ready_rear = self._dock_stats.get("approach_tof1_mm")
                            if valid_rear_range(ready_rear):
                                _note_valid_tof1(ready_rear, sign_dir * _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)[2])
                                if ready_rear <= DOCK_STOP_MM:
                                    stop_cmd_avg = fwd_avg
                                    break
                            continue
                elif tof1_probe_mode and now >= tof1_next_probe_s:
                    if tracks_driving:
                        self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                    probe_mm = self.ctrl.query_tof("tof1")
                    probe_stamp = self._clock()
                    self._dock_stats["approach_tof1_mm"] = probe_mm
                    self._dock_stats["tof1_probe_count"] = self._dock_stats.get("tof1_probe_count", 0) + 1
                    if valid_rear_range(probe_mm):
                        rear_active = True
                        tof1_probe_mode = False
                        tof1_probe_fails = 0
                        rear_mm = probe_mm
                        rear_stamp = probe_stamp
                        self._dock_stats.pop("tof1_fallback_reason", None)
                        self._dock_stats.pop("tof1_reacquire_attempted", None)
                        self._dock_stats["tof1_recovered_count"] = (
                            self._dock_stats.get("tof1_recovered_count", 0) + 1
                        )
                        _note_valid_tof1(probe_mm, progress)
                        if probe_mm <= DOCK_STOP_MM:
                            stop_cmd_avg = fwd_avg
                            break
                    else:
                        tof1_probe_fails += 1
                        if tof1_probe_fails >= DOCK_TOF_PROBE_MAX_FAILS:
                            tof1_probe_mode = False
                            try:
                                self._rear_tof_requested = not self.ctrl.stop_rear_tof()
                            except OSError:
                                self._rear_tof_requested = True
                            self._dock_stats["tof1_stop_ack"] = not self._rear_tof_requested
                        else:
                            tof1_next_probe_s = self._clock() + DOCK_TOF_PROBE_INTERVAL_S

            close_tof1_approach = (
                returning
                and rear_active
                and last_valid_tof1_mm is not None
                and last_valid_tof1_mm <= DOCK_FINAL_SLOW_MM
            )

            if remaining <= 0:
                if _maybe_extend_close_tof1(progress):
                    remaining = target_counts - progress
                else:
                    stop_cmd_avg = fwd_avg
                    break

            if leg.action == "downhill":
                base_code = MIN_DRIVE_CODE if remaining <= downhill_slow_counts else self.downhill_code
            elif close_tof1_approach or (
                returning and bool(self._dock_stats.get("close_tof1_fallback_clamped"))
            ):
                base_code = MIN_DRIVE_CODE
            else:
                base_code = (
                    self.slow_code if (short_leg or remaining <= slow_counts) else self.cruise_code
                )
            if exit_boost and base_code < 15:
                base_code += 1
            snap = self.imu.snapshot()
            vis_dec: VisionControlDecision | None = None
            obs_map: dict[str, Any] = {}
            dock_dec = None
            view = None
            frames = None
            if dock is not None and dock_source is not None:
                snap = self.imu.snapshot()
                try:
                    distance_to_dock = max(0.0, to_origin)
                    if hasattr(dock_source, "snapshot"):
                        frames = dock_source.snapshot()
                        view = frames.current
                        dock_dec = dock.update_frames(
                            frames, self._clock(), distance_to_dock, dock_since, snap.yaw_deg, rear_mm,
                        )
                    else:
                        view = dock_source.latest()
                        dock_dec = dock.update(
                            view, self._clock(), distance_to_dock, dock_since, snap.yaw_deg, rear_mm,
                        )
                except Exception as exc:
                    view = frames = None
                    dock.reset_tracking()
                    dock_dec = DockDecision("search", fault=f"DOCK_VISION_ERROR:{type(exc).__name__}")
                if dock_dec.fault == "DOCK_INVALID_HEADING":
                    self._dock_stats["last_decision"] = asdict(dock_dec)
                    status, reason = "ABORTED", dock_dec.fault
                    break
            if not returning and self._active_vision_ctrl is not None and self._active_vision_source is not None:
                obs_map = self._active_vision_source.latest_observations()
                remaining_m = max(0.0, remaining / (self.counts_per_meter * scale))
                vis_dec = self._active_vision_ctrl.update(
                    obs_map,
                    leg_action=leg.action,
                    reverse=leg.reverse,
                    remaining_m=remaining_m,
                    dock_exit_m=self.dock_exit_m,
                    yaw_deg=snap.yaw_deg,
                    target_yaw_deg=base_effective_target_yaw,
                    now_s=now,
                )
                self._vision_stats["samples"] += 1
                if vis_dec.valid:
                    self._vision_stats["valid_obs"] += 1
                if vis_dec.seam_hold:
                    self._vision_stats["seam_holds"] += 1
                if vis_dec.active:
                    self._vision_stats["active_trims"] += 1
                    abs_trim = round(abs(vis_dec.trim_deg), 3)
                    if abs_trim > self._vision_stats["max_abs_trim_deg"]:
                        self._vision_stats["max_abs_trim_deg"] = abs_trim
            imu_yaw_snap_deg = 0.0
            if (
                not returning
                and leg.action in ("uphill", "downhill", "shift_lane")
                and not leg.reverse
                and vis_dec is not None
                and self._active_vision_ctrl is not None
                and hasattr(self.imu, "adjust_yaw_deg")
            ):
                snap_obs = obs_map.get(vis_dec.camera) if vis_dec.camera else None
                if (
                    side_state.active_channel is None
                    and vis_dec.valid
                    and not vis_dec.seam_hold
                    and vis_dec.angle_err_deg is not None
                    and vis_dec.camera == "front"
                    and snap_obs is not None
                    and abs(snap.gyro_z_dps) <= VISION_IMU_SNAP_MAX_GYRO_DPS
                    and self._active_vision_ctrl.mount_angle_deg.get("front") is not None
                ):
                    if snap_obs.timestamp_s != last_imu_snap_obs_ts:
                        last_imu_snap_obs_ts = snap_obs.timestamp_s
                        yaw_from_vision = wrap_deg(target_yaw_imu - vis_dec.angle_err_deg)
                        drift_deg = wrap_deg(yaw_from_vision - snap.yaw_deg)
                        if abs(drift_deg) <= VISION_IMU_SNAP_MAX_ERR_DEG:
                            imu_snap_samples.append(drift_deg)
                            if len(imu_snap_samples) > VISION_IMU_SNAP_MIN_CONSEC:
                                del imu_snap_samples[:-VISION_IMU_SNAP_MIN_CONSEC]
                        else:
                            imu_snap_samples.clear()
                        if (
                            len(imu_snap_samples) >= VISION_IMU_SNAP_MIN_CONSEC
                            and (now - last_imu_snap_s) >= VISION_IMU_SNAP_COOLDOWN_S
                            and (max(imu_snap_samples) - min(imu_snap_samples)) <= VISION_IMU_SNAP_MAX_SPREAD_DEG
                        ):
                            med_drift = statistics.median(imu_snap_samples)
                            remaining_budget = max(0.0, VISION_IMU_SNAP_MAX_PER_LEG_DEG - abs(leg_imu_snap_total))
                            if (
                                VISION_IMU_SNAP_MIN_ERR_DEG <= abs(med_drift) <= VISION_IMU_SNAP_MAX_ERR_DEG
                                and remaining_budget > 0.0
                            ):
                                raw_step = max(
                                    -VISION_IMU_SNAP_MAX_STEP_DEG,
                                    min(VISION_IMU_SNAP_MAX_STEP_DEG, VISION_IMU_SNAP_GAIN * med_drift),
                                )
                                step_deg = max(-remaining_budget, min(remaining_budget, raw_step))
                                self.imu.adjust_yaw_deg(step_deg)
                                snap = self.imu.snapshot()
                                imu_yaw_snap_deg = round(step_deg, 3)
                                leg_imu_snap_total += step_deg
                                last_imu_snap_s = now
                                self._vision_stats["imu_yaw_snaps"] += 1
                                self._vision_stats["imu_yaw_snap_total_deg"] = round(
                                    self._vision_stats["imu_yaw_snap_total_deg"] + step_deg, 3
                                )
                                imu_snap_samples.clear()
                else:
                    imu_snap_samples.clear()
            if returning:
                snap = self.imu.snapshot()
                if not math.isfinite(snap.yaw_deg):
                    status, reason = "ABORTED", "DOCK_INVALID_HEADING"
                    break
                if dock_dec is None:
                    dock_dec = DockDecision("search")
                if dock_dec.phase == "guide" and not view.fresh(self._clock()):
                    dock.reset_tracking()
                    dock_dec = DockDecision("search")
                if dock_dec.fault:
                    self._record_dock_vision_fault(dock_dec.fault)
                self._dock_stats["last_decision"] = asdict(dock_dec)
            guiding = dock_dec is not None and dock_dec.phase == "guide"
            if returning:
                if guiding and view is not None and view.span >= DOCK_VISION_LOSS_MIN_SPAN:
                    vision_seen_streak += 1
                    if vision_seen_streak >= DOCK_VISION_LOSS_MIN_FRAMES:
                        seen_dock_vision = True
                    vision_lost_streak = 0
                else:
                    vision_seen_streak = 0
                    if seen_dock_vision and not guiding:
                        vision_lost_streak += 1
            prox_trigger = guiding and view is not None and view.span >= DOCK_PROXIMITY_SPAN
            lost_trigger = (
                seen_dock_vision
                and not guiding
                and vision_lost_streak >= DOCK_VISION_LOSS_TOF_CYCLES
                and to_origin <= DOCK_VISION_LOSS_MAX_ORIGIN_M
            )
            encoder_prox_trigger = (
                bool(self._dock_stats.get("required"))
                and (
                    (not guiding and to_origin <= blind_tof_start_m)
                    or (guiding and to_origin <= low_span_tof_start_m)
                )
            )
            can_start_tof1 = (
                not rear_active
                and not tof1_probe_mode
                and not bool(self._dock_stats.get("close_tof1_fallback_clamped"))
                and (
                    "tof1_fallback_reason" not in self._dock_stats
                    or (
                        self._dock_stats.get("tof1_fallback_reason") == "DOCK_REAR_START_FAILED"
                        and tof1_start_attempts < DOCK_TOF_START_MAX_ATTEMPTS
                        and now >= tof1_next_retry_s
                    )
                )
            )
            if (returning and can_start_tof1
                    and (prox_trigger or lost_trigger or encoder_prox_trigger)):
                is_retry = tof1_start_attempts > 0
                tof1_start_attempts += 1
                self._dock_stats["tof1_start_attempts"] = tof1_start_attempts
                if tracks_driving:
                    self._send_stop()
                    tracks_driving = False
                self._rear_tof_requested = True
                self._dock_stats["rear_tof_enabled"] = True
                tof1_trigger = (
                    "vision_proximity" if prox_trigger
                    else ("vision_lost" if lost_trigger else "encoder_proximity")
                )
                self._dock_stats["tof1_trigger"] = tof1_trigger
                if prox_trigger and view is not None:
                    self._dock_stats["tof1_started_span"] = round(view.span, 4)
                self._dock_stats["tof1_started_at_m"] = round(to_origin, 4)
                rear_active = self.ctrl.enable_tofs(mode=0, channels=("tof1",))
                self._dock_stats["tof1_start_ack"] = rear_active
                if is_retry:
                    if rear_active:
                        self._dock_stats.pop("tof1_fallback_reason", None)
                        self._dock_stats.pop("tof1_reacquire_attempted", None)
                        self._dock_stats["tof1_recovered_count"] = (
                            self._dock_stats.get("tof1_recovered_count", 0) + 1
                        )
                        tof1_invalid_streak = 0
                        tof1_warmup_misses = 0
                        if stop_reason := self._check_stop():
                            status, reason = "ABORTED", stop_reason
                            break
                        self._send_stop(disable=False)
                        continue
                    tof1_next_retry_s = self._clock() + DOCK_TOF_RETRY_COOLDOWN_S
                    _, reason = self._dock_transition_or_fallback("DOCK_REAR_START_FAILED")
                    if reason:
                        status = "ABORTED"
                        break
                    continue
                if prox_trigger:
                    is_close_fallback = (
                        min_valid_tof1_mm is not None and min_valid_tof1_mm <= DOCK_TOF_CLOSE_FALLBACK_MM
                    )
                    positions, reason = self._dock_transition_or_fallback(
                        None if rear_active else "DOCK_REAR_START_FAILED",
                        stop_rear=(not rear_active) or is_close_fallback,
                    )
                    if reason:
                        status = "ABORTED"
                        break
                    if positions is None:
                        rear_active = False
                        if (
                            not is_close_fallback
                            and self._dock_stats.get("tof1_fallback_reason") == "DOCK_REAR_RANGE_UNAVAILABLE"
                        ):
                            tof1_probe_mode = True
                            tof1_probe_fails = 0
                            tof1_next_probe_s = self._clock() + DOCK_TOF_PROBE_INTERVAL_S
                        else:
                            if self._dock_stats.get("tof1_fallback_reason") == "DOCK_REAR_START_FAILED":
                                tof1_next_retry_s = self._clock() + DOCK_TOF_RETRY_COOLDOWN_S
                            _apply_tof1_fallback_clamp(progress)
                        continue
                    pos1, pos2 = positions
                    ready_rear = self._dock_stats.get("approach_tof1_mm")
                    if valid_rear_range(ready_rear):
                        _note_valid_tof1(ready_rear, sign_dir * _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)[2])
                        if ready_rear <= DOCK_STOP_MM:
                            stop_cmd_avg = fwd_avg
                            break
                    continue
                else:
                    if not rear_active:
                        tof1_next_retry_s = self._clock() + DOCK_TOF_RETRY_COOLDOWN_S
                        _, reason = self._dock_transition_or_fallback("DOCK_REAR_START_FAILED")
                        if reason:
                            status = "ABORTED"
                            break
                        _apply_tof1_fallback_clamp(progress)
                        continue
                    if stop_reason := self._check_stop():
                        status, reason = "ABORTED", stop_reason
                        break
                    self._send_stop(disable=False)
                    continue
            effective_target_yaw = base_effective_target_yaw
            if guiding:
                effective_target_yaw = wrap_deg(dock.yaw_deg + dock_dec.trim_deg)
            yaw_err = wrap_deg(effective_target_yaw - snap.yaw_deg)
            if side_state.active_channel is not None:
                max_side_code = max(base_code, MIN_DRIVE_CODE + 1) if downhill else 16
                m1_code, m2_code = compute_side_tof_steer_codes(
                    side_state.active_channel,
                    base_code,
                    yaw_deg=snap.yaw_deg,
                    target_yaw_deg=target_yaw_imu,
                    reverse=leg.reverse,
                    max_code=max_side_code,
                )
                if side_state.active_event is not None:
                    side_state.active_event["cycles"] += 1
            else:
                # Give heading priority over cumulative track ratio on cross-panel moves.
                if shift:
                    lead = max(-2., min(2., .25 * snap.gyro_z_dps))
                    predicted_error = wrap_deg(yaw_err - lead)
                if shift and (max(abs(yaw_err), abs(predicted_error)) > 1.5 or remaining <= .08 * self.counts_per_meter):
                    m1_code, m2_code = compute_straight_codes(predicted_error, base_code, deadband_deg=1.)
                elif returning:
                    lead = max(-DOCK_YAW_LEAD_CAP_DEG, min(DOCK_YAW_LEAD_CAP_DEG, DOCK_YAW_LEAD_S * snap.gyro_z_dps))
                    predicted_error = wrap_deg(yaw_err - lead)
                    deadband = DOCK_GUIDE_DEADBAND_DEG if guiding else DOCK_ROUTE_DEADBAND_DEG
                    m1_code, m2_code = compute_straight_codes(
                        predicted_error, base_code, reverse=True, deadband_deg=deadband
                    )
                elif use_x_diff and uphill_motor is not None:
                    right, left = fwd_m1 - x_origin[0], fwd_m2 - x_origin[1]
                    up_c, dn_c = (right, left) if uphill_motor == "m1" else (left, right)
                    x_downhill_tilt = -1.0 if leg.action == "exit_dock" else -2.0
                    x_uphill_cap = 5.0 if leg.action == "exit_dock" else (2.0 if leg.reverse else 3.5)
                    m1_code, m2_code = compute_x_differential_codes(
                        uphill_motor,
                        up_c,
                        dn_c,
                        snap.yaw_deg,
                        effective_target_yaw,
                        base_code,
                        ratio=leg_x_ratio,
                        reverse=leg.reverse,
                        downhill_tilt_limit_deg=x_downhill_tilt,
                        uphill_tilt_cap_deg=x_uphill_cap,
                    )
                else:
                    deadband = (
                        DOWNHILL_YAW_DEADBAND_DEG
                        if downhill
                        else (0.8 if uphill_motor is not None else 1.5)
                    )
                    yaw_err = wrap_deg(effective_target_yaw - snap.yaw_deg)
                    m1_code, m2_code = compute_straight_codes(
                        yaw_err, base_code, reverse=leg.reverse, deadband_deg=deadband
                    )
                if downhill:
                    if paired_advance:
                        lead = fwd_m1 - fwd_m2
                        extreme_tol = max(0.15 * self.counts_per_meter, 0.25 * (fwd_m1 + fwd_m2) / 2)
                        if min(fwd_m1, fwd_m2) > 0 and abs(lead) > extreme_tol and lead * (m1_code - m2_code) > 0:
                            m1_code = m2_code = min(m1_code, m2_code)
                    if abs(yaw_err) <= DOWNHILL_YAW_DEADBAND_DEG:
                        m1_code = min(m1_code, base_code)
                        m2_code = min(m2_code, base_code)
                    else:
                        max_dn = max(base_code, MIN_DRIVE_CODE + 1)
                        m1_code = min(m1_code, max_dn)
                        m2_code = min(m2_code, max_dn)
                        if m1_code > base_code and m2_code > base_code:
                            m1_code = m2_code = base_code
            stop_reason = self._check_stop()
            if stop_reason:
                status, reason = "ABORTED", stop_reason
                break
            self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)
            tracks_driving = True
            if returning:
                self._dock_stats["guided_samples" if guiding else "route_samples"] += 1
            if cleaning and not self._roller_active:
                stop_reason = self._check_stop()
                if stop_reason:
                    status, reason = "ABORTED", stop_reason
                    break
                self.ctrl.start_roller()
                self._roller_active = True
                stop_reason = self._check_stop()
                if stop_reason:
                    status, reason = "ABORTED", stop_reason
                    break

            tof_sample: dict[str, int | None] = {}
            front = None
            if leg.reverse:
                if not (returning and rear_active):
                    tof_sample["tof4"] = self.ctrl.query_tof("tof4")
            else:
                tof_sample["tof4"], front = self._sample_front()
            if self.side_tof_guard and not front:
                if returning:
                    side_channels = ("tof2",) if (side_state.active_channel == "tof2" or cycle % 2 == 0) else ()
                elif side_state.active_channel is None:
                    side_channels: tuple[str, ...] = ("tof2",) if cycle % 2 == 0 else ("tof3",)
                else:
                    other = "tof3" if side_state.active_channel == "tof2" else "tof2"
                    side_channels = (
                        (side_state.active_channel, other)
                        if cycle % 4 == 3
                        else (side_state.active_channel,)
                    )
                for side_ch in side_channels:
                    if not self._side_tof_pollable(side_ch, self._clock(), in_turn=False):
                        continue
                    if stop_reason := self._check_stop():
                        status, reason = "ABORTED", stop_reason
                        break
                    self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                    s_mm, s_edge = self._sample_side(
                        side_ch,
                        active=(side_state.active_channel == side_ch),
                        refresh_fn=lambda: self._refresh_tracks_if_driving(m_dir, m1_code, m2_code),
                    )
                    tof_sample[side_ch] = s_mm
                    now_side = self._clock()
                    changed, released = side_state.update(
                        side_ch,
                        s_mm,
                        s_edge,
                        now_s=now_side,
                        leg_idx=idx,
                        action=leg.action,
                        run_t0=run_t0,
                        events_log=self._side_recoveries,
                    )
                    self._record_side_tof_health(
                        side_ch, s_edge is not None, now_side, run_t0, side_state, idx, leg.action
                    )
                    if released:
                        x_origin = (fwd_m1, fwd_m2)
                    if changed and side_state.active_channel is not None:
                        max_side_code = max(base_code, MIN_DRIVE_CODE + 1) if downhill else 16
                        m1_code, m2_code = compute_side_tof_steer_codes(
                            side_state.active_channel,
                            base_code,
                            yaw_deg=snap.yaw_deg,
                            target_yaw_deg=target_yaw_imu,
                            reverse=leg.reverse,
                            max_code=max_side_code,
                        )
                        if not self._check_stop():
                            self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)
                if status != "OK":
                    break

            for ch, val in tof_sample.items():
                if val is not None and 0 < val < 0xFFFF:
                    tof_hist[ch].append(val)
            if stop_reason := self._check_stop():
                status, reason = "ABORTED", stop_reason
                break
            if (front and not leg.reverse
                    and (leg.action != "exit_dock" or min(fwd_m1, fwd_m2) > RETREAT_NON_CLEANING_MAX_M * self.counts_per_meter)):
                side_state.close_if_active(self._clock(), run_t0, status="FRONT_RECOVERY")
                tracks_driving = False
                positions, front, early_finish = self._front_recovery(
                    idx, leg, tof_sample["tof4"], run_t0, jf,
                    start_positions=(pos1_0, pos2_0), last_positions=(pos1, pos2),
                )
                if positions is not None:
                    pos1, pos2 = positions
                    if early_finish:
                        early_finished = True
                        _, _, stop_cmd_avg = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)
                        break
                    x_origin = (pos1 - pos1_0, pos2_0 - pos2)
                    paired_advance = False
                    travel = None
                    if self._active_vision_ctrl is not None:
                        self._active_vision_ctrl.reset_leg(leg.action, reverse=False)
                    continue
            if front:
                status, reason = "ABORTED", front
                fault_sample = {
                    "t_s": round(self._clock() - run_t0, 3), "leg_idx": idx, "action": leg.action,
                    "yaw_deg": round(snap.yaw_deg, 2), "target_yaw_deg": target_yaw_imu,
                    "tof_mm": tof_sample, "abort_reason": front,
                }
                if downhill:
                    fault_sample["downhill_trim_counts"] = 0
                break

            if stop_reason := self._check_stop():
                status, reason = "ABORTED", stop_reason
                break
            mid_stop = False
            if close_tof1_approach and valid_rear_range(rear_mm) and not self._check_stop():
                if tracks_driving:
                    self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                mid_mm = self.ctrl.query_tof("tof1")
                mid_stamp = self._clock()
                if valid_rear_range(mid_mm):
                    rear_mm = mid_mm
                    rear_stamp = mid_stamp
                    self._dock_stats["approach_tof1_mm"] = mid_mm
                    _note_valid_tof1(mid_mm, progress)
                    if mid_mm <= DOCK_STOP_MM:
                        mid_stop = True
            if mid_stop:
                pass
            elif close_tof1_approach:
                bus = CMD_DRIVER_BUS4 if cycle % 2 == 0 else CMD_DRIVER_BUS5
                self._refresh_tracks_if_driving(m_dir, m1_code, m2_code)
                drv = self._query_driver_in_motion(bus)
                if bus == CMD_DRIVER_BUS4:
                    last_drv1 = drv
                    if drv.pos is not None:
                        pos1 = drv.pos
                else:
                    last_drv2 = drv
                    if drv.pos is not None:
                        pos2 = drv.pos
                if drv.pos is None:
                    self._dock_stats["encoder_miss_count"] = self._dock_stats.get("encoder_miss_count", 0) + 1
                    close_enc_miss_streak += 1
                    if close_enc_miss_streak >= 20:
                        status, reason = "ABORTED", "DOCK_ENCODER_UNAVAILABLE"
                        break
                else:
                    close_enc_miss_streak = 0
                    self._last_driver_positions = (pos1, pos2)
                if fault := self._driver_fault(drv):
                    status, reason = "ABORTED", fault
                    break
            elif returning or downhill or shift or remaining <= near_counts or use_x_diff:
                d1, d2 = self._poll_both_drivers(
                    m_dir, m1_code, m2_code, cycle, refresh=True, keepalive_only=returning
                )
                if returning:
                    if d1.pos is None or d2.pos is None:
                        self._dock_stats["encoder_miss_count"] = self._dock_stats.get("encoder_miss_count", 0) + 1
                    encoder_misses = encoder_misses + 1 if d1.pos is None and d2.pos is None else 0
                    if encoder_misses >= 10:
                        status, reason = "ABORTED", "DOCK_ENCODER_UNAVAILABLE"
                        break
                last_drv1, last_drv2 = d1, d2
                if d1.pos is not None:
                    pos1 = d1.pos
                if d2.pos is not None:
                    pos2 = d2.pos
                if d1.pos is not None and d2.pos is not None:
                    close_enc_miss_streak = 0
                    self._last_driver_positions = (pos1, pos2)
                if fault := self._driver_fault(d1, d2):
                    status, reason = "ABORTED", fault
                    break
            elif cycle % 3 == 0:
                self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)
                d1 = self._query_driver_in_motion(CMD_DRIVER_BUS4)
                last_drv1 = d1
                if d1.pos is not None:
                    pos1 = d1.pos
                    self._last_driver_positions = (pos1, pos2)
                if fault := self._driver_fault(d1):
                    status, reason = "ABORTED", fault
                    break
            elif cycle % 3 == 1:
                self.ctrl.set_tracks(m_dir, m1_code, m_dir, m2_code)
                d2 = self._query_driver_in_motion(CMD_DRIVER_BUS5)
                last_drv2 = d2
                if d2.pos is not None:
                    pos2 = d2.pos
                    self._last_driver_positions = (pos1, pos2)
                if fault := self._driver_fault(d2):
                    status, reason = "ABORTED", fault
                    break

            if stop_reason := self._check_stop():
                status, reason = "ABORTED", stop_reason
                break
            prev_m1, prev_m2 = fwd_m1, fwd_m2
            fwd_m1, fwd_m2, fwd_avg = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)
            travel_sample = None
            if travel is not None:
                history = self._active_vision_source.travel_observations()
                travel_sample = travel.update(
                    history, (last_drv1, last_drv2), (fwd_m1, fwd_m2), self._clock(),
                    allowed=(vis_dec is not None and not vis_dec.seam_hold
                             and side_state.active_channel is None
                             and abs(wrap_deg(target_yaw_imu - snap.yaw_deg)) <= 5
                             and not any(self._tof_counts.get(ch) for ch in active_tof)
                             and fwd_avg < nominal_counts and target_counts == nominal_counts),
                )
                if travel_sample["valid"]:
                    self._vision_stats["travel_valid"] += 1
                if travel.applied_counts and nominal_counts == original_counts:
                    target_counts = nominal_counts = original_counts - travel.applied_counts
                    self._vision_stats["travel_adjustments_mm"][idx] = round(
                        travel.applied_counts / travel.counts_per_mm, 2)
            if shift:
                # Target stays in calibrated encoder counts. Predict coast from the
                # preceding shift and round to the closest available control cycle.
                step = fwd_avg - (prev_m1 + prev_m2) / 2
                shift_allowance = 0
                if (min(fwd_m1 - prev_m1, fwd_m2 - prev_m2) > 0
                        and all(d.ack and d.fault == 0 for d in (d1, d2))):
                    shift_allowance = round(min(
                        self._shift_coast + .5 * step, .05 * self.counts_per_meter, .15 * target_counts,
                    ))
            if downhill:
                paired_advance = (
                    all(d.ack and d.pos is not None and d.fault == 0 for d in (last_drv1, last_drv2))
                    and fwd_m1 > prev_m1 and fwd_m2 > prev_m2
                )
            sample_doc: dict[str, Any] = {
                "t_s": round(self._clock() - run_t0, 3),
                "leg_idx": idx,
                "action": leg.action,
                "yaw_deg": round(snap.yaw_deg, 2),
                "target_yaw_deg": round(target_yaw_imu, 2),
                "acc": [round(v, 3) for v in snap.acc_mps2],
                "acc_mono_s": snap.acc_mono_s,
                "cmd": [m_dir, m1_code, m_dir, m2_code],
                "roller_level_cmd": CLEANING_ROLLER_LEVEL if self._roller_active else 0,
                "pos": [pos1, pos2],
                "drv": {
                    "m1": [last_drv1.voltage_v, last_drv1.current_ma, last_drv1.speed_erpm, last_drv1.fault],
                    "m2": [last_drv2.voltage_v, last_drv2.current_ma, last_drv2.speed_erpm, last_drv2.fault],
                },
                "fwd_counts": [fwd_m1, fwd_m2, round(fwd_avg, 1)],
                "target_counts": sign_dir * target_counts,
                "tof_mm": tof_sample,
            }
            if side_snap := side_state.snapshot():
                sample_doc["side_steer"] = side_snap
            if shift:
                sample_doc["shift_stop_allowance_counts"] = shift_allowance
            if travel_sample is not None:
                sample_doc["vision_travel"] = travel_sample
                travel_sample["encoder_stamps_s"] = [last_drv1.received_s, last_drv2.received_s]
                travel_sample["original_target_counts"] = original_counts
            if returning:
                sample_doc["tof1_active"] = rear_active
            if downhill:
                sample_doc["downhill_trim_counts"] = 0
            if rear_active:
                sample_doc["tof_mm"]["tof1"] = rear_mm
                sample_doc["tof1_mono_s"] = rear_stamp
            if dock_dec is not None:
                sample_doc["dock"] = {**asdict(dock_dec), "steering": "guide" if guiding else "route",
                                      "target_yaw_deg": effective_target_yaw,
                                      "frame_stamp": view.stamp if view is not None else None,
                                      "span": round(view.span, 4) if view is not None else None}
                if frames is not None and frames.previous is not None and view is not None:
                    sample_doc["dock"]["frame_gap_ms"] = round((view.stamp - frames.previous.stamp) * 1000, 2)
            if vis_dec is not None:
                vis_obs = obs_map.get(vis_dec.camera) if vis_dec.camera else None
                sample_doc["vis"] = {
                    "cam": vis_dec.camera,
                    "valid": vis_dec.valid,
                    "seam": vis_dec.seam_hold,
                    "reason": vis_dec.reason,
                    "off_mm": round(vis_obs.offset_mm, 2) if (vis_obs and vis_obs.offset_mm is not None) else None,
                    "ang_deg": round(vis_obs.angle_deg, 2) if (vis_obs and vis_obs.angle_deg is not None) else None,
                    "trim_deg": vis_dec.trim_deg,
                    "raw_trim_deg": vis_dec.raw_trim_deg,
                    "imu_yaw_snap_deg": imu_yaw_snap_deg,
                    "age_ms": vis_dec.age_ms,
                }
            jf.write(json.dumps(sample_doc) + "\n")
            cycle += 1
            if mid_stop:
                stop_cmd_avg = fwd_avg
                break
            if sign_dir * fwd_avg >= target_counts - shift_allowance:
                if not _maybe_extend_close_tof1(sign_dir * fwd_avg):
                    stop_cmd_avg = fwd_avg
                    break
            self._sleep(0.02)

        side_state.close_if_active(self._clock(), run_t0, status="LEG_END")
        if stop_cmd_avg == 0.0:
            _, _, stop_cmd_avg = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)

        if early_finished:
            fwd_m1_end, fwd_m2_end, fwd_avg_end = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)
            coast_counts = 0.0
            tof1_confirmed = False
        else:
            self._send_stop(disable=returning or status != "OK")
            if fault_sample is not None:
                jf.write(json.dumps(fault_sample) + "\n")
            self._sleep(self._settle_s if (returning or status != "OK") else min(self._settle_s, INTER_LEG_SETTLE_S))
            deadline = self._clock() + 2. if returning else None
            if status == "OK" and not returning:
                d1_end = self._query_driver_in_motion(CMD_DRIVER_BUS4)
                self._keepalive_stop()
                d2_end = self._query_driver_in_motion(CMD_DRIVER_BUS5)
            else:
                d1_end = self.ctrl.query_driver(CMD_DRIVER_BUS4)
                d2_end = self.ctrl.query_driver(CMD_DRIVER_BUS5)
            if returning and status == "OK":
                for attempt in range(21):
                    reason = self._check_final_stop() or self._driver_fault(d1_end, d2_end)
                    if reason:
                        status = "ABORTED"
                        break
                    verified = all(d.ack and d.speed_erpm == 0 and d.fault == 0 for d in (d1_end, d2_end))
                    self._dock_stats["stop_verified"] = verified
                    if verified or attempt == 20 or deadline - self._clock() < .1 + 2 * .18:
                        break
                    self._sleep(.1)
                    d1_end = self._query_driver_in_motion(CMD_DRIVER_BUS4)
                    d2_end = self._query_driver_in_motion(CMD_DRIVER_BUS5)
                self._dock_stats["return_stop_speed_erpm"] = [d1_end.speed_erpm, d2_end.speed_erpm]
            if d1_end.pos is not None and drv1_0.pos is not None:
                pos1 = d1_end.pos
            if d2_end.pos is not None and drv2_0.pos is not None:
                pos2 = d2_end.pos
            if d1_end.pos is not None and d2_end.pos is not None:
                self._last_driver_positions = (d1_end.pos, d2_end.pos)
            fwd_m1_end, fwd_m2_end, fwd_avg_end = _compute_fwd_counts(pos1, pos1_0, pos2, pos2_0)
            coast_counts = sign_dir * (fwd_avg_end - stop_cmd_avg)
            if shift and status == "OK" and all(
                d.pos is not None and d.ack and d.fault == 0 and d.speed_erpm == 0 for d in (d1_end, d2_end)
            ):
                self._shift_coast = max(0., min(coast_counts, .04 * self.counts_per_meter))

            tof1_confirmed = False
            if returning and status == "OK" and rear_active:
                readings = []
                for _ in range(3):
                    reason = self._check_final_stop()
                    if reason:
                        status = "ABORTED"
                        break
                    readings.append(self.ctrl.query_tof("tof1", timeout_s=.4))
                self._dock_stats["stopped_tof1_mm"] = readings
                tof1_confirmed = (
                    status == "OK"
                    and len(readings) == 3
                    and all(valid_rear_range(mm) and mm <= DOCK_RANGE_MAX_MM for mm in readings)
                )
                if not tof1_confirmed and status == "OK":
                    self._dock_stats["rear_unconfirmed"] = True
        if dock is not None and dock_source is not None and status == "OK":
            try:
                final, fault = stationary_view(
                    dock_source,
                    self._clock,
                    self._sleep,
                    self._check_final_stop,
                    expected=dock.reference,
                    final_check=True,
                    center_u=dock.center_u,
                    y_offset_m=dock.y_offset_m,
                    contact_spacing_m=dock.contact_spacing_m,
                )
            except Exception as exc:
                final, fault = None, f"DOCK_VISION_ERROR:{type(exc).__name__}"
            if fault in ("DOCK_FINAL_VIEW_MISSING", "DOCK_FINAL_POSE_UNVERIFIED") or (
                fault is not None and fault.startswith("DOCK_VISION_ERROR:")
            ):
                self._dock_stats["final_vision_fault"] = fault
                self._record_dock_vision_fault(fault)
                fault = None
            if fault:
                status, reason = "ABORTED", fault
            elif final is not None:
                self._dock_stats["final_view"] = asdict(final)
        if returning and status == "OK":
            if stop_reason := self._check_final_stop():
                status, reason = "ABORTED", stop_reason
            heading = self.imu.snapshot().yaw_deg
            reference = self._dock_stats.get("docked_yaw_deg", target_yaw_imu)
            error = wrap_deg(heading - reference) if math.isfinite(heading) and math.isfinite(reference) else None
            self._dock_stats["final_heading_err_deg"] = error
            self._dock_stats["final_heading_ok"] = (
                error is not None and abs(error) <= 1. and not self._dock_stats.get("final_imu_stale")
            )
            if status == "OK":
                visual_verified = "final_view" in self._dock_stats
                self._dock_stats["visual_pose_verified"] = visual_verified
                self._dock_stats["tof1_confirmed"] = tof1_confirmed
                if tof1_confirmed:
                    self._dock_stats["completion_basis"] = "tof1"
                elif visual_verified:
                    self._dock_stats["completion_basis"] = "vision"
                else:
                    self._dock_stats["completion_basis"] = "encoder"
        snap_end = self.imu.snapshot()
        tilt_deg = math.degrees(
            math.atan2(math.hypot(snap_end.acc_mps2[0], snap_end.acc_mps2[1]), max(0.1, snap_end.acc_mps2[2]))
        )
        to_cm = 100.0 / self.counts_per_meter
        x_wheel_ratio: float | str = ""
        if uphill_motor is not None:
            up_c_end = abs(fwd_m1_end) if uphill_motor == "m1" else abs(fwd_m2_end)
            dn_c_end = abs(fwd_m2_end) if uphill_motor == "m1" else abs(fwd_m1_end)
            if dn_c_end > 0:
                x_wheel_ratio = round(up_c_end / dn_c_end, 4)
        row = self._format_leg_row(
            idx=idx,
            leg=leg,
            target_yaw_imu=target_yaw_imu,
            cmd_dist_cm=dist_m * 100.0,
            scale_used=scale,
            x_wheel_ratio=x_wheel_ratio,
            target_counts=target_counts,
            m1_cm=fwd_m1_end * to_cm,
            m2_cm=fwd_m2_end * to_cm,
            avg_cm=fwd_avg_end * to_cm,
            coast_cm=coast_counts * to_cm,
            elapsed_s=self._clock() - t0,
            yaw_start=yaw_start,
            yaw_end=snap_end.yaw_deg,
            acc_x=snap_end.acc_mps2[0],
            tilt_deg=tilt_deg,
            tof_hist=tof_hist,
            status=status if status == "OK" else (reason or "ABORTED"),
        )
        return row, status, reason

    @staticmethod
    def _format_leg_row(
        *,
        idx: int,
        leg: Leg,
        target_yaw_imu: float,
        cmd_dist_cm: float,
        scale_used: float,
        x_wheel_ratio: float | str,
        target_counts: int,
        m1_cm: float,
        m2_cm: float,
        avg_cm: float,
        coast_cm: float,
        elapsed_s: float,
        yaw_start: float,
        yaw_end: float,
        acc_x: float,
        tilt_deg: float,
        tof_hist: dict[str, list[int]],
        status: str,
    ) -> dict[str, Any]:
        def _mm(vals: list[int], fn: Callable[[list[int]], int]) -> int | str:
            return fn(vals) if vals else ""

        return {
            "leg_idx": idx,
            "action": leg.action,
            "target_x_m": round(leg.x_m, 3),
            "target_y_m": round(leg.y_m, 3),
            "target_yaw_imu_deg": round(target_yaw_imu, 1),
            "cmd_dist_cm": round(cmd_dist_cm, 1),
            "scale_used": round(scale_used, 4),
            "x_wheel_ratio": x_wheel_ratio,
            "target_counts": target_counts,
            "enc_dist_m1_cm": round(m1_cm, 1),
            "enc_dist_m2_cm": round(m2_cm, 1),
            "enc_dist_avg_cm": round(avg_cm, 1),
            "coast_cm": round(coast_cm, 1),
            "elapsed_s": round(elapsed_s, 2),
            "yaw_start_deg": round(yaw_start, 2),
            "yaw_end_deg": round(yaw_end, 2),
            "acc_x_end": round(acc_x, 3),
            "tilt_end_deg": round(tilt_deg, 2),
            "tof2_min_mm": _mm(tof_hist["tof2"], min),
            "tof2_max_mm": _mm(tof_hist["tof2"], max),
            "tof3_min_mm": _mm(tof_hist["tof3"], min),
            "tof3_max_mm": _mm(tof_hist["tof3"], max),
            "tof4_min_mm": _mm(tof_hist["tof4"], min),
            "tof4_max_mm": _mm(tof_hist["tof4"], max),
            "status": status,
        }


class MockImuReader:
    """Deterministic in-memory IMU simulator for --dry-run and unit tests."""

    def __init__(self, *, invert_turn_sign: bool = False) -> None:
        self.yaw_deg = 0.0
        self.gyro_z_dps = 0.0
        self.acc_mps2 = (-0.35, -3.35, 9.20)
        self.sample_count = 0
        self.invert_turn_sign = invert_turn_sign

    def start(self) -> None:
        return

    def close(self) -> None:
        return

    def calibrate(self, _duration_s: float = 0.6) -> tuple[float, float, int]:
        self.yaw_deg = 0.0
        return (0.01, 0.02, 120)

    def step_motion(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int, dt: float) -> None:
        v1 = (1 if m1_dir == 1 else -1) * (m1_code - 10) * 0.02
        v2 = (1 if m2_dir == 1 else -1) * (m2_code - 10) * 0.02
        # M1 = right, M2 = left -> CCW rate proportional to (v1 - v2)
        rate = (v1 - v2) * 180.0
        if self.invert_turn_sign:
            rate = -rate
        self.gyro_z_dps = rate
        self.yaw_deg = wrap_deg(self.yaw_deg + rate * dt)
        rad = math.radians(self.yaw_deg)
        # Facing -90 (uphill) => acc_x = +3.35; facing +90 (downhill) => acc_x = -3.35
        g_slope = 3.35
        ax = -g_slope * math.sin(rad)
        ay = -g_slope * math.cos(rad)
        self.acc_mps2 = (ax, ay, 9.20)
        self.sample_count += 20

    def adjust_yaw_deg(self, delta_deg: float) -> float:
        if not math.isfinite(delta_deg):
            return self.yaw_deg
        self.yaw_deg = wrap_deg(self.yaw_deg + delta_deg)
        return self.yaw_deg

    def snapshot(self) -> ImuSnapshot:
        return ImuSnapshot(
            yaw_deg=self.yaw_deg,
            gyro_z_dps=self.gyro_z_dps,
            acc_mps2=self.acc_mps2,
            sample_count=self.sample_count,
            age_s=0.005,
        )


class MockAiCr02Controller:
    """Deterministic in-memory AI-CR02 motor/ToF simulator for --dry-run and unit tests."""

    def __init__(self, imu: MockImuReader, counts_per_step: int = 300_000) -> None:
        self.imu = imu
        self.counts_per_step = counts_per_step
        self.pos1 = 0
        self.pos2 = 0
        self.m1_dir = 1
        self.m1_code = 0
        self.m2_dir = 1
        self.m2_code = 0
        self.enabled = False
        self.roller_level = 0
        self.stopped_cleanly = False
        self.tof_values = {"tof1": 600, "tof2": 80, "tof3": 120, "tof4": 98}
        self.enable_tof_calls: list[tuple[int, tuple[str, ...]]] = []
        self.refresh_count = 0
        self.keepalive_stop_count = 0

    def close(self) -> None:
        return

    def drain(self, wait_s: float = 0.05) -> None:
        return

    def enable_tofs(
        self,
        mode: int = 0,
        channels: Sequence[str] = ACTIVE_TOFS,
    ) -> bool:
        self.enable_tof_calls.append((mode, tuple(channels)))
        return True

    def stop_rear_tof(self) -> bool:
        return True

    def prepare_drive(self) -> None:
        self.enabled = False
        self.roller_level = 0

    def release_brake(self) -> None:
        self.enabled = False

    def start_roller(self) -> None:
        self.roller_level = CLEANING_ROLLER_LEVEL

    def send_stop(self, disable: bool = False, *, stop_roller: bool | None = None) -> None:
        should_stop_roller = disable if stop_roller is None else stop_roller
        if should_stop_roller:
            self.roller_level = 0
        self.m1_code = 0
        self.m2_code = 0
        self.imu.gyro_z_dps = 0.0
        if disable:
            self.enabled = False
            self.stopped_cleanly = True

    def keepalive_stop(self) -> None:
        self.keepalive_stop_count += 1

    def refresh_tracks(self) -> None:
        if self.enabled:
            self.refresh_count += 1

    def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
        self.enabled = True
        self.m1_dir = m1_dir
        self.m1_code = m1_code
        self.m2_dir = m2_dir
        self.m2_code = m2_code
        if m1_dir != m2_dir:
            self.imu.step_motion(m1_dir, m1_code, m2_dir, m2_code, 0.1)
        else:
            s1 = 1 if m1_dir == 1 else -1
            s2 = 1 if m2_dir == 1 else -1
            step1 = round(self.counts_per_step * max(1, m1_code - 10) / 4.0)
            step2 = round(self.counts_per_step * max(1, m2_code - 10) / 4.0)
            self.pos1 += s1 * step1
            self.pos2 -= s2 * step2
            if m1_code != m2_code:
                self.imu.step_motion(m1_dir, m1_code, m2_dir, m2_code, 0.04)
            else:
                self.imu.gyro_z_dps = 0.0

    def query_driver(self, bus_cmd: int, timeout_s: float = 0.45) -> DriverStatus:
        pos = self.pos1 if bus_cmd == CMD_DRIVER_BUS4 else self.pos2
        return DriverStatus(
            bus_cmd=bus_cmd,
            pos=pos,
            voltage_v=24,
            current_ma=100 if self.enabled else 0,
            speed_erpm=0,
            fault=0,
            ack=True,
        )

    def query_tof(self, ch_name: str, timeout_s: float = 0.22) -> int | None:
        return self.tof_values.get(ch_name)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-only", action="store_true", help="Read sensors/drivers only and exit")
    parser.add_argument("--dry-run", action="store_true", help="Simulate full route without hardware")
    parser.add_argument("--dock-exit-m", type=float, default=DEFAULT_DOCK_EXIT_M)
    parser.add_argument("--dock-y-offset-m", type=float, default=DEFAULT_DOCK_Y_OFFSET_M)
    parser.add_argument("--width-x-m", type=float, default=3.0)
    parser.add_argument("--length-y-m", type=float, default=2.0)
    parser.add_argument("--brush-width-m", type=float, default=0.50)
    parser.add_argument("--counts-per-meter", type=float, default=DEFAULT_COUNTS_PER_METER)
    parser.add_argument("--uphill-scale", type=float, default=DEFAULT_UPHILL_SCALE)
    parser.add_argument("--downhill-scale", type=float, default=DEFAULT_DOWNHILL_SCALE)
    parser.add_argument("--horizontal-scale", type=float, default=DEFAULT_HORIZONTAL_SCALE)
    parser.add_argument("--cruise-code", type=int, default=DEFAULT_CRUISE_CODE)
    parser.add_argument("--slow-code", type=int, default=DEFAULT_SLOW_CODE)
    parser.add_argument("--downhill-code", type=int, default=DEFAULT_DOWNHILL_CODE)
    parser.add_argument("--turn-code", type=int, default=DEFAULT_TURN_CODE)
    parser.add_argument("--x-uphill-wheel-ratio", type=float, default=0.988)
    parser.add_argument("--exit-dock-uphill-bonus", type=float, default=0.05)
    parser.add_argument("--x-uphill-yaw-bias-deg", type=float, default=0.0)
    parser.add_argument("--no-reverse-arc-turn", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--tof-edge-mm", type=int, default=175)
    parser.add_argument("--tof-edge-hold-s", type=float, default=DEFAULT_TOF_EDGE_HOLD_S)
    parser.add_argument("--no-safe-stop-align-x", action="store_true")
    parser.add_argument("--max-lanes", type=int, default=None)
    parser.add_argument("--no-side-tof-guard", action="store_true", help="Disable ToF2/ToF3 side-edge inward steering")
    parser.add_argument("--vision-lane-mode", choices=("off", "shadow", "assist"), default="assist")
    parser.add_argument("--vision-ref-csv", default=str(DEFAULT_VISION_REF_CSV))
    parser.add_argument("--vision-max-trim-deg", type=float, default=2.5)
    parser.add_argument("--vision-seam-cooldown-s", type=float, default=1.5)
    parser.add_argument("--vision-check", action="store_true", help="Verify live dual-camera vision lane tracking without motor motion and exit")
    parser.add_argument("--serial-port", default="/dev/ttyS5")
    parser.add_argument("--imu-port", default="/dev/imu760")
    parser.add_argument(
        "--out-dir",
        default="/userdata/solar_panel_cleaner_ws/trial_routes/runs",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if args.vision_check:
        info = run_stationary_vision_check(args.vision_ref_csv)
        print(json.dumps(info, indent=2), flush=True)
        return 0
    if args.dry_run:
        imu: Any = MockImuReader()
        ctrl: Any = MockAiCr02Controller(imu)
        fake_t = [0.0]

        def _fake_sleep(dt: float) -> None:
            fake_t[0] += dt

        def _fake_clock() -> float:
            fake_t[0] += 0.05
            return fake_t[0]

        sleep_fn = _fake_sleep
        clock_fn = _fake_clock
        settle_s = 0.05
    else:
        imu = Imu760Reader(port=args.imu_port)
        ctrl = AiCr02Controller(port=args.serial_port)
        imu.start()
        sleep_fn = time.sleep
        clock_fn = time.monotonic
        settle_s = 0.5

    try:
        runner = VerticalTrialRunner(
            ctrl,
            imu,
            dock_exit_m=args.dock_exit_m,
            dock_y_offset_m=args.dock_y_offset_m,
            width_x_m=args.width_x_m,
            length_y_m=args.length_y_m,
            brush_width_m=args.brush_width_m,
            counts_per_meter=args.counts_per_meter,
            uphill_scale=args.uphill_scale,
            downhill_scale=args.downhill_scale,
            horizontal_scale=args.horizontal_scale,
            cruise_code=args.cruise_code,
            slow_code=args.slow_code,
            downhill_code=args.downhill_code,
            turn_code=args.turn_code,
            x_uphill_wheel_ratio=args.x_uphill_wheel_ratio,
            exit_dock_uphill_bonus=args.exit_dock_uphill_bonus,
            x_uphill_yaw_bias_deg=args.x_uphill_yaw_bias_deg,
            tof_edge_mm=args.tof_edge_mm,
            tof_edge_hold_s=args.tof_edge_hold_s,
            safe_stop_align_x=not args.no_safe_stop_align_x,
            max_lanes=args.max_lanes,
            side_tof_guard=not args.no_side_tof_guard,
            vision_lane_mode=args.vision_lane_mode,
            vision_ref_csv=args.vision_ref_csv,
            vision_max_trim_deg=args.vision_max_trim_deg,
            vision_seam_cooldown_s=args.vision_seam_cooldown_s,
            out_dir=args.out_dir,
            sleep_fn=sleep_fn,
            clock_fn=clock_fn,
            settle_s=settle_s,
        )
        if args.check_only:
            info = runner.preflight()
            print(json.dumps(info, indent=2), flush=True)
            return 0
        summary = runner.run(record_video=not args.dry_run)
        print(
            f"SUMMARY status={summary['status']} reason={summary['abort_reason']} "
            f"legs={summary['legs_completed']}/{summary['legs_total']} "
            f"csv={summary['files']['legs_csv']}",
            flush=True,
        )
        return 0 if summary["status"] == "COMPLETED" else 1
    finally:
        try:
            if not args.check_only:
                ctrl.send_stop(disable=True)
        except Exception:
            pass
        ctrl.close()
        imu.close()


if __name__ == "__main__":
    raise SystemExit(main())
