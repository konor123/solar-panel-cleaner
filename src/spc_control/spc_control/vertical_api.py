"""Isolated HTTP API server for the vertical N-shape panel cleaning controller."""

from __future__ import annotations

import argparse
import csv
import hashlib
import http.client
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.parse
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Sequence

try:
    import fcntl  # type: ignore
except ImportError:  # pragma: no cover - optional on non-POSIX hosts
    fcntl = None  # type: ignore

_HERE = Path(__file__).resolve()
if str(_HERE.parent.parent) not in sys.path:
    sys.path.insert(0, str(_HERE.parent.parent))

from spc_control.dock_return import valid_rear_range
from spc_control.run_video import CameraPreview
from spc_control.vertical_route import DEFAULT_DOCK_EXIT_M, Leg, compute_even_lane_count, vertical_route
from spc_control.vertical_runner import (
    ACTIVE_TOFS,
    AiCr02Controller,
    DEFAULT_DOCK_Y_OFFSET_M,
    DEFAULT_DOWNHILL_SCALE,
    DEFAULT_HORIZONTAL_SCALE,
    DEFAULT_SERIAL_LOCK_PATH,
    DEFAULT_TOF_EDGE_HOLD_S,
    DEFAULT_UPHILL_SCALE,
)

DEFAULT_RUNNER_PATH = Path("/userdata/solar_panel_cleaner_ws/trial_routes/vertical_runner.py")
DEFAULT_RUNS_DIR = Path("/userdata/solar_panel_cleaner_ws/trial_routes/runs")
DEFAULT_STOP_FILE = Path("/tmp/spc_vertical_stop")
DEFAULT_UNIT_NAME = "spc-vertical-trial"
TRIAL_BUILD_TAG = "spc-vertical-v2"

_PROXY_GET_PREFIXES = (
    "/api/v1/device/info",
    "/api/v1/firmware/version",
    "/api/v1/camera/",
    "/api/v1/vision/",
    "/api/v1/multisensor/maps",
    "/api/v1/logs",
)

_COVERAGE_PREFIXES = (
    "/api/v1/multisensor/area-coverage-v63r2/",
    "/api/v1/multisensor/area-coverage-v63r3/",
)


def _sample_attitude(sample: dict[str, Any], now: float) -> dict[str, float] | None:
    """Sensor-axis inclination from specific force, positive toward raised +Y / +X."""
    stamp = sample.get("acc_mono_s")
    acc = sample.get("acc")
    if not isinstance(stamp, (int, float)) or not 0 <= now - stamp <= 2.5:
        return None
    if not isinstance(acc, list) or len(acc) != 3:
        return None
    if not all(type(v) in (int, float) and math.isfinite(v) for v in acc):
        return None
    ax, ay, az = acc
    if math.hypot(ax, ay, az) < 0.1:
        return None
    return {
        "roll_deg": round(math.degrees(math.atan2(ay, az)), 2),
        "pitch_deg": round(math.degrees(math.atan2(ax, math.hypot(ay, az))), 2),
        "age_s": round(now - stamp, 3),
    }


def resolve_board_id(explicit: str | None = None) -> str:
    """Return the board identifier from *explicit* or device-tree serial."""
    if explicit and explicit.strip():
        return explicit.strip()
    dt_serial = Path("/proc/device-tree/serial-number")
    if dt_serial.exists():
        try:
            raw = dt_serial.read_bytes().replace(b"\x00", b"").decode("utf-8", errors="ignore").strip()
            if raw:
                return f"aio3576q-{raw}"
        except OSError:
            pass
    return "aio3576q-unknown"


def _is_hex(value: Any, length: int) -> bool:
    if not isinstance(value, str) or len(value) != length:
        return False
    return all(ch in "0123456789abcdef" for ch in value)


def _finite_float(value: Any, name: str, lo: float, hi: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    fval = float(value)
    if not math.isfinite(fval) or fval < lo or fval > hi:
        raise ValueError(f"{name} must be within {lo}..{hi}")
    return fval


def _finite_int(value: Any, name: str, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an integer")
    if value < lo or value > hi:
        raise ValueError(f"{name} must be within {lo}..{hi}")
    return value


def _strict_bool(value: Any, name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be a boolean")
    return value


@dataclass
class VerticalDefaults:
    """Default physical calibration and route geometry parameters."""

    dock_exit_m: float = DEFAULT_DOCK_EXIT_M
    dock_y_offset_m: float = DEFAULT_DOCK_Y_OFFSET_M
    brush_width_m: float = 0.50
    counts_per_meter: float = 9_000_000.0
    uphill_scale: float = DEFAULT_UPHILL_SCALE
    downhill_scale: float = DEFAULT_DOWNHILL_SCALE
    horizontal_scale: float = DEFAULT_HORIZONTAL_SCALE
    x_uphill_wheel_ratio: float = 0.988
    exit_dock_uphill_bonus: float = 0.05
    x_uphill_yaw_bias_deg: float = 0.0
    reverse_arc_turn: bool = False
    cruise_code: int = 15
    slow_code: int = 14
    downhill_code: int = 14
    turn_code: int = 14
    tof_edge_mm: int = 175
    tof_edge_hold_s: float = DEFAULT_TOF_EDGE_HOLD_S
    safe_stop_align_x: bool = True
    side_tof_guard: bool = True
    vision_lane_mode: str = "assist"
    vision_ref_csv: str = "/userdata/solar_panel_cleaner_ws/trial_routes/vision_ref/grid-points.csv"
    vision_max_trim_deg: float = 2.5
    vision_seam_cooldown_s: float = 1.5


@dataclass
class StoredPlan:
    plan_id: str
    length_m: float
    width_m: float
    rows: int
    lane_spacing_m: float
    brush_width_m: float
    dock_exit_m: float
    uphill_scale: float
    downhill_scale: float
    horizontal_scale: float
    x_uphill_wheel_ratio: float
    exit_dock_uphill_bonus: float
    x_uphill_yaw_bias_deg: float
    reverse_arc_turn: bool
    counts_per_meter: float
    cruise_code: int
    slow_code: int
    downhill_code: int
    turn_code: int
    tof_edge_mm: int
    vision_lane_mode: str
    vision_ref_csv: str
    vision_max_trim_deg: float
    vision_seam_cooldown_s: float
    route: list[Leg]
    segments: list[dict[str, Any]]
    created_at: float
    tof_edge_hold_s: float = DEFAULT_TOF_EDGE_HOLD_S
    safe_stop_align_x: bool = True
    side_tof_guard: bool = True
    dock_y_offset_m: float = DEFAULT_DOCK_Y_OFFSET_M


@dataclass
class JobRecord:
    job_id: str
    request_id: str
    plan: StoredPlan
    run_dir: Path
    log_path: Path
    started_at: float
    stop_requested: bool = False
    return_requested: bool = False
    estop_triggered: bool = False
    finished_state: str | None = None
    finished_error: str | None = None
    finished_coverage_status: str | None = None
    finished_outcome: str | None = None


def build_plan_segments(route: Sequence[Leg]) -> list[dict[str, Any]]:
    """Convert non-zero straight legs of *route* into coverage-plan segments."""
    segments: list[dict[str, Any]] = []
    px, py = 0.0, 0.0
    lane_row = 0
    for leg in route:
        if leg.action in ("uphill", "downhill"):
            lane_row += 1
        dx = leg.x_m - px
        dy = leg.y_m - py
        if leg.turn_deg == 0 and (abs(dx) > 1e-6 or abs(dy) > 1e-6):
            segments.append(
                {
                    "a": {"x": round(px, 4), "y": round(py, 4), "yaw": round(math.radians(leg.yaw_deg), 4)},
                    "b": {"x": round(leg.x_m, 4), "y": round(leg.y_m, 4), "yaw": round(math.radians(leg.yaw_deg), 4)},
                    "kind": leg.action,
                    "row": lane_row if leg.action in ("uphill", "downhill") else None,
                    "reverse": leg.reverse,
                }
            )
        px, py = leg.x_m, leg.y_m
    return segments


def _leg_start_positions(route: Sequence[Leg]) -> list[tuple[float, float]]:
    starts: list[tuple[float, float]] = []
    px, py = 0.0, 0.0
    for leg in route:
        starts.append((px, py))
        px, py = leg.x_m, leg.y_m
    return starts


def _systemd_run_launcher(
    job_id: str,
    plan: StoredPlan,
    run_dir: Path,
    log_path: Path,
    runner_path: Path,
    unit_name: str,
) -> None:
    core_active = subprocess.run(
        ["systemctl", "is-active", "--quiet", "sc-robot-core.service"],
        check=False,
    )
    if core_active.returncode == 0:
        subprocess.run(["systemctl", "stop", "sc-robot-core.service"], check=False)
    subprocess.run(["systemctl", "stop", f"{unit_name}.service"], check=False)
    subprocess.run(["systemctl", "reset-failed", f"{unit_name}.service"], check=False)
    cmd = [
        "systemd-run",
        f"--unit={unit_name}",
        "--remain-after-exit",
        f"--property=StandardOutput=truncate:{log_path}",
        "--property=StandardError=inherit",
        "/usr/bin/python3",
        "-u",
        str(runner_path),
        "--dock-exit-m",
        str(plan.dock_exit_m),
        "--dock-y-offset-m",
        str(plan.dock_y_offset_m),
        "--width-x-m",
        str(plan.width_m),
        "--length-y-m",
        str(plan.length_m),
        "--brush-width-m",
        str(plan.brush_width_m),
        "--counts-per-meter",
        str(plan.counts_per_meter),
        "--uphill-scale",
        str(plan.uphill_scale),
        "--downhill-scale",
        str(plan.downhill_scale),
        "--horizontal-scale",
        str(plan.horizontal_scale),
        "--cruise-code",
        str(plan.cruise_code),
        "--slow-code",
        str(plan.slow_code),
        "--downhill-code",
        str(plan.downhill_code),
        "--turn-code",
        str(plan.turn_code),
        "--x-uphill-wheel-ratio",
        str(plan.x_uphill_wheel_ratio),
        "--exit-dock-uphill-bonus",
        str(plan.exit_dock_uphill_bonus),
        "--x-uphill-yaw-bias-deg",
        str(plan.x_uphill_yaw_bias_deg),
        "--tof-edge-mm",
        str(plan.tof_edge_mm),
        "--tof-edge-hold-s",
        str(plan.tof_edge_hold_s),
        "--vision-lane-mode",
        plan.vision_lane_mode,
        "--vision-ref-csv",
        plan.vision_ref_csv,
        "--vision-max-trim-deg",
        str(plan.vision_max_trim_deg),
        "--vision-seam-cooldown-s",
        str(plan.vision_seam_cooldown_s),
        "--out-dir",
        str(run_dir),
    ]
    cmd.append("--no-reverse-arc-turn")
    if not plan.safe_stop_align_x:
        cmd.append("--no-safe-stop-align-x")
    if not plan.side_tof_guard:
        cmd.append("--no-side-tof-guard")
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"systemd-run failed ({proc.returncode}): {proc.stderr.strip() or proc.stdout.strip()}")


def _systemd_unit_active(unit_name: str) -> bool:
    proc = subprocess.run(
        ["systemctl", "show", f"{unit_name}.service", "-p", "ActiveState,SubState", "--value"],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        return False
    lines = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
    if not lines:
        return False
    return lines[0] in ("active", "activating", "deactivating") and (len(lines) < 2 or lines[1] not in ("dead", "failed"))


def _systemd_unit_stopper(unit_name: str) -> None:
    subprocess.run(["systemctl", "stop", "--no-block", f"{unit_name}.service"], check=False)


class SerialTofKeeper:
    """Keep downward ToF2, ToF3, and ToF4 ranging while idle (rear ToF1 stopped)."""

    _SIDE_FAIL_THRESHOLD = 6
    _SIDE_BACKOFF_S = 15.0

    def __init__(
        self,
        serial_port: str = "/dev/ttyS5",
        baud: int = 115200,
        poll_interval_s: float = 2.0,
        fail_backoff_s: float = 10.0,
        tof_query_timeout_s: float = 1.25,
        tof_mode: int = 0,
        lock_path: Path | None = DEFAULT_SERIAL_LOCK_PATH,
        clock: Callable[[], float] | None = None,
    ) -> None:
        self.serial_port = serial_port
        self.baud = baud
        self.poll_interval_s = max(0.5, float(poll_interval_s))
        self.fail_backoff_s = max(self.poll_interval_s, float(fail_backoff_s))
        self.tof_query_timeout_s = max(0.2, float(tof_query_timeout_s))
        self.tof_mode = int(tof_mode)
        self.lock_path = lock_path
        self._clock = clock or time.monotonic
        self._distances: dict[str, int | None] = dict.fromkeys("1234")
        self._updated_at: dict[str, float | None] = dict.fromkeys("1234")
        self._side_fail_counts: dict[str, int] = {}
        self._side_backoff_until: dict[str, float] = {}
        self._enabled_count = 0
        self._rear_stop_pending = True
        self._paused = False
        self._state_lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        """Start the background ToF keep-alive thread."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="spc-tof-keeper", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop the background ToF keep-alive thread cleanly."""
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)

    def pause_and_wait(self, timeout_s: float = 3.0) -> None:
        """Pause background ToF polling and wait until /dev/ttyS5 is released."""
        with self._state_lock:
            self._paused = True
        acquired = self._io_lock.acquire(timeout=max(0.0, timeout_s))
        if acquired:
            self._io_lock.release()

    def resume(self) -> None:
        """Allow background ToF polling to resume while idle."""
        with self._state_lock:
            if self._paused:
                self._rear_stop_pending = True
            self._paused = False

    def snapshot(self) -> tuple[dict[str, int | None], dict[str, float | None]]:
        """Return latest idle ToF distances (mm) and channel ages (seconds)."""
        now = self._clock()
        with self._state_lock:
            distances = dict(self._distances)
            ages = {
                key: (
                    round(max(0.0, now - ts), 2)
                    if (distances[key] is not None and ts is not None)
                    else None
                )
                for key, ts in self._updated_at.items()
            }
        return distances, ages

    def _acquire_flock(self, wait_s: float) -> tuple[bool, int | None]:
        if fcntl is None or self.lock_path is None:
            return True, None
        self.lock_path.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(str(self.lock_path), os.O_CREAT | os.O_RDWR, 0o666)
        deadline = time.monotonic() + max(0.0, wait_s)
        while True:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return True, fd
            except BlockingIOError:
                if time.monotonic() >= deadline or self._stop.is_set():
                    os.close(fd)
                    return False, None
                self._stop.wait(0.05)

    @staticmethod
    def _release_flock(fd: int | None) -> None:
        if fd is None:
            return
        if fcntl is not None:
            try:
                fcntl.flock(fd, fcntl.LOCK_UN)
            except OSError:
                pass
        try:
            os.close(fd)
        except OSError:
            pass

    def _probe_once(self, *, force_enable: bool) -> bool:
        with self._io_lock:
            with self._state_lock:
                if self._paused or self._stop.is_set():
                    return False
            acquired, lock_fd = self._acquire_flock(2.0 if force_enable else 0.0)
            if not acquired:
                return False
            ctrl: AiCr02Controller | None = None
            all_ok = False
            try:
                ctrl = AiCr02Controller(port=self.serial_port, baud=self.baud, lock_path=None)
                if self._rear_stop_pending:
                    self._rear_stop_pending = not ctrl.stop_rear_tof()
                readings: dict[str, int | None] = {}
                probe_start = self._clock()
                poll_channels = tuple(
                    ch for ch in ACTIVE_TOFS
                    if ch == "tof4" or force_enable or probe_start >= self._side_backoff_until.get(ch, 0.0)
                )
                failed_channels: tuple[str, ...] = ()
                for attempt in range(2):
                    if force_enable or attempt:
                        enable_targets = ACTIVE_TOFS if force_enable else (failed_channels or poll_channels)
                        ctrl.enable_tofs(mode=self.tof_mode, channels=enable_targets)
                        self._stop.wait(0.25)
                        with self._state_lock:
                            self._enabled_count += 1
                    readings = {
                        ch: ctrl.query_tof(ch, timeout_s=self.tof_query_timeout_s)
                        for ch in poll_channels
                    }
                    failed_channels = tuple(
                        ch for ch in poll_channels
                        if not (isinstance(readings.get(ch), int) and 0 < readings[ch] < 0xFFFF)
                    )
                    all_ok = not failed_channels
                    if all_ok or force_enable:
                        break
                now = self._clock()
                with self._state_lock:
                    for ch, key in (("tof2", "2"), ("tof3", "3"), ("tof4", "4")):
                        if ch not in poll_channels:
                            continue
                        val = readings.get(ch)
                        valid = isinstance(val, int) and 0 < val < 0xFFFF
                        self._distances[key] = val if valid else None
                        self._updated_at[key] = now
                        if ch != "tof4":
                            if valid:
                                self._side_fail_counts[ch] = 0
                                self._side_backoff_until.pop(ch, None)
                            else:
                                count = self._side_fail_counts.get(ch, 0) + 1
                                self._side_fail_counts[ch] = count
                                if count >= self._SIDE_FAIL_THRESHOLD:
                                    self._side_backoff_until[ch] = now + self._SIDE_BACKOFF_S
            except Exception:
                all_ok = False
            finally:
                if ctrl is not None:
                    try:
                        ctrl.drain(0.05)
                    except Exception:
                        pass
                    ctrl.close()
                self._release_flock(lock_fd)
            return all_ok

    def _run(self) -> None:
        healthy = self._probe_once(force_enable=True)
        while not self._stop.wait(self.poll_interval_s if healthy else self.fail_backoff_s):
            healthy = self._probe_once(force_enable=False)


class VerticalApiController:
    """Thread-safe coordinator bridging HTTP endpoints with vertical_runner."""

    def __init__(
        self,
        *,
        board_id: str | None = None,
        runner_path: Path = DEFAULT_RUNNER_PATH,
        runs_dir: Path = DEFAULT_RUNS_DIR,
        stop_file: Path = DEFAULT_STOP_FILE,
        unit_name: str = DEFAULT_UNIT_NAME,
        defaults: VerticalDefaults | None = None,
        launcher: Callable[[str, StoredPlan, Path, Path], None] | None = None,
        is_unit_active: Callable[[], bool] | None = None,
        stopper: Callable[[], None] | None = None,
        clock: Callable[[], float] | None = None,
        tof_keeper: Any | None = None,
    ) -> None:
        self.board_id = resolve_board_id(board_id)
        self.runner_path = runner_path
        self.runs_dir = runs_dir
        self.stop_file = stop_file
        self.unit_name = unit_name
        self.defaults = defaults or VerticalDefaults()
        self._clock = clock or time.monotonic
        self._tof_keeper = tof_keeper
        self._lock = threading.RLock()
        self._plans: dict[str, StoredPlan] = {}
        self._receipts: dict[str, str] = {}
        self._current_job: JobRecord | None = None
        self.preview = CameraPreview()
        self._starting = False
        self._estop_latched = False

        if launcher is not None:
            self._launcher = launcher
        else:
            self._launcher = lambda jid, pl, rd, lp: _systemd_run_launcher(
                jid, pl, rd, lp, self.runner_path, self.unit_name
            )
        self._is_unit_active = is_unit_active or (lambda: _systemd_unit_active(self.unit_name))
        self._stopper = stopper or (lambda: _systemd_unit_stopper(self.unit_name))

    def create_plan(self, body: dict[str, Any]) -> dict[str, Any]:
        length_m = _finite_float(body.get("length_m"), "length_m", 0.5, 20.0)
        width_m = _finite_float(body.get("width_m"), "width_m", 0.5, 20.0)
        d = self.defaults
        dock_exit_m = _finite_float(body.get("dock_exit_m", d.dock_exit_m), "dock_exit_m", 0.1, 3.0)
        dock_y_offset_m = _finite_float(
            body.get("dock_y_offset_m", d.dock_y_offset_m), "dock_y_offset_m", -0.50, 0.50
        )
        brush_width_m = _finite_float(body.get("brush_width_m", d.brush_width_m), "brush_width_m", 0.1, 2.0)
        uphill_scale = _finite_float(body.get("uphill_scale", d.uphill_scale), "uphill_scale", 0.1, 3.0)
        downhill_scale = _finite_float(body.get("downhill_scale", d.downhill_scale), "downhill_scale", 0.1, 3.0)
        horizontal_scale = _finite_float(
            body.get("horizontal_scale", d.horizontal_scale), "horizontal_scale", 0.1, 3.0
        )
        x_ratio = _finite_float(
            body.get("x_uphill_wheel_ratio", d.x_uphill_wheel_ratio), "x_uphill_wheel_ratio", 0.5, 1.0
        )
        exit_dock_uphill_bonus = _finite_float(
            body.get("exit_dock_uphill_bonus", d.exit_dock_uphill_bonus), "exit_dock_uphill_bonus", 0.0, 0.30
        )
        x_yaw_bias = _finite_float(
            body.get("x_uphill_yaw_bias_deg", d.x_uphill_yaw_bias_deg), "x_uphill_yaw_bias_deg", -5.0, 5.0
        )
        reverse_arc_turn = _strict_bool(
            body.get("reverse_arc_turn", d.reverse_arc_turn), "reverse_arc_turn"
        )
        if reverse_arc_turn:
            raise ValueError("reverse_arc_turn is no longer supported")
        counts_per_meter = _finite_float(
            body.get("counts_per_meter", d.counts_per_meter), "counts_per_meter", 100_000.0, 50_000_000.0
        )
        cruise_code = _finite_int(body.get("cruise_code", d.cruise_code), "cruise_code", 13, 16)
        slow_code = _finite_int(body.get("slow_code", d.slow_code), "slow_code", 13, 16)
        downhill_code = _finite_int(body.get("downhill_code", d.downhill_code), "downhill_code", 13, 16)
        turn_code = _finite_int(body.get("turn_code", d.turn_code), "turn_code", 13, 16)
        tof_edge_mm = _finite_int(body.get("tof_edge_mm", d.tof_edge_mm), "tof_edge_mm", 80, 600)
        tof_edge_hold_s = _finite_float(
            body.get("tof_edge_hold_s", d.tof_edge_hold_s), "tof_edge_hold_s", 0.0, 10.0
        )
        safe_stop_align_x = _strict_bool(
            body.get("safe_stop_align_x", d.safe_stop_align_x), "safe_stop_align_x"
        )
        side_tof_guard = _strict_bool(
            body.get("side_tof_guard", d.side_tof_guard), "side_tof_guard"
        )
        vision_lane_mode = body.get("vision_lane_mode", d.vision_lane_mode)
        if not isinstance(vision_lane_mode, str) or vision_lane_mode not in ("off", "shadow", "assist"):
            raise ValueError("vision_lane_mode must be off, shadow, or assist")
        vision_ref_csv = body.get("vision_ref_csv", d.vision_ref_csv)
        if not isinstance(vision_ref_csv, str) or not vision_ref_csv.strip():
            raise ValueError("vision_ref_csv must be a non-empty string")
        vision_ref_csv = vision_ref_csv.strip()
        vision_max_trim_deg = _finite_float(
            body.get("vision_max_trim_deg", d.vision_max_trim_deg), "vision_max_trim_deg", 0.0, 5.0
        )
        vision_seam_cooldown_s = _finite_float(
            body.get("vision_seam_cooldown_s", d.vision_seam_cooldown_s), "vision_seam_cooldown_s", 0.0, 10.0
        )

        route = vertical_route(
            dock_exit_m=dock_exit_m,
            width_x_m=width_m,
            length_y_m=length_m,
            brush_width_m=brush_width_m,
        )
        rows = compute_even_lane_count(width_m, brush_width_m)
        spacing = max(0.0, width_m - brush_width_m) / (rows - 1)
        segments = build_plan_segments(route)

        canonical = json.dumps(
            {
                "mode": "vertical_n",
                "length_m": length_m,
                "width_m": width_m,
                "dock_exit_m": dock_exit_m,
                "dock_y_offset_m": dock_y_offset_m,
                "brush_width_m": brush_width_m,
                "uphill_scale": uphill_scale,
                "downhill_scale": downhill_scale,
                "horizontal_scale": horizontal_scale,
                "x_uphill_wheel_ratio": x_ratio,
                "exit_dock_uphill_bonus": exit_dock_uphill_bonus,
                "x_uphill_yaw_bias_deg": x_yaw_bias,
                "reverse_arc_turn": reverse_arc_turn,
                "counts_per_meter": counts_per_meter,
                "cruise_code": cruise_code,
                "slow_code": slow_code,
                "downhill_code": downhill_code,
                "turn_code": turn_code,
                "tof_edge_mm": tof_edge_mm,
                "tof_edge_hold_s": tof_edge_hold_s,
                "safe_stop_align_x": safe_stop_align_x,
                "side_tof_guard": side_tof_guard,
                "vision_lane_mode": vision_lane_mode,
                "vision_ref_csv": vision_ref_csv,
                "vision_max_trim_deg": vision_max_trim_deg,
                "vision_seam_cooldown_s": vision_seam_cooldown_s,
            },
            sort_keys=True,
        )
        plan_id = hashlib.sha256(canonical.encode("utf-8")).hexdigest()
        stored = StoredPlan(
            plan_id=plan_id,
            length_m=length_m,
            width_m=width_m,
            rows=rows,
            lane_spacing_m=round(spacing, 6),
            brush_width_m=brush_width_m,
            dock_exit_m=dock_exit_m,
            dock_y_offset_m=dock_y_offset_m,
            uphill_scale=uphill_scale,
            downhill_scale=downhill_scale,
            horizontal_scale=horizontal_scale,
            x_uphill_wheel_ratio=x_ratio,
            exit_dock_uphill_bonus=exit_dock_uphill_bonus,
            x_uphill_yaw_bias_deg=x_yaw_bias,
            reverse_arc_turn=reverse_arc_turn,
            counts_per_meter=counts_per_meter,
            cruise_code=cruise_code,
            slow_code=slow_code,
            downhill_code=downhill_code,
            turn_code=turn_code,
            tof_edge_mm=tof_edge_mm,
            tof_edge_hold_s=tof_edge_hold_s,
            safe_stop_align_x=safe_stop_align_x,
            side_tof_guard=side_tof_guard,
            vision_lane_mode=vision_lane_mode,
            vision_ref_csv=vision_ref_csv,
            vision_max_trim_deg=vision_max_trim_deg,
            vision_seam_cooldown_s=vision_seam_cooldown_s,
            route=route,
            segments=segments,
            created_at=self._clock(),
        )
        with self._lock:
            self._plans[plan_id] = stored
            if len(self._plans) > 64:
                oldest = next(iter(self._plans))
                self._plans.pop(oldest, None)

        return {
            "ok": True,
            "plan": {
                "plan_id": plan_id,
                "length_m": length_m,
                "width_m": width_m,
                "rows": rows,
                "lane_spacing_m": stored.lane_spacing_m,
                "tool_width_m": brush_width_m,
                "overlap_min_m": 0.0,
                "nominal_full_coverage": True,
                "physical_coverage_verified": False,
                "observed_free_space": True,
                "route_mode": "vertical_n",
                "vertical_params": {
                    "dock_exit_m": dock_exit_m,
                    "dock_y_offset_m": dock_y_offset_m,
                    "uphill_scale": uphill_scale,
                    "downhill_scale": downhill_scale,
                    "horizontal_scale": horizontal_scale,
                    "x_uphill_wheel_ratio": x_ratio,
                    "exit_dock_uphill_bonus": exit_dock_uphill_bonus,
                    "x_uphill_yaw_bias_deg": x_yaw_bias,
                    "reverse_arc_turn": reverse_arc_turn,
                    "cruise_code": cruise_code,
                    "slow_code": slow_code,
                    "downhill_code": downhill_code,
                    "turn_code": turn_code,
                    "tof_edge_mm": tof_edge_mm,
                    "tof_edge_hold_s": tof_edge_hold_s,
                    "safe_stop_align_x": safe_stop_align_x,
                    "side_tof_guard": side_tof_guard,
                    "vision_lane_mode": vision_lane_mode,
                    "vision_max_trim_deg": vision_max_trim_deg,
                    "vision_seam_cooldown_s": vision_seam_cooldown_s,
                },
                "segments": segments,
            },
        }

    def camera_frame(self, side: str) -> bytes | None:
        with self._lock:
            job = self._current_job
            if job is not None and job.finished_state is None:
                return self.preview.snapshot(side, job.job_id)
            return self.preview.snapshot(side, None)

    def start_job(self, body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        plan_id = body.get("plan_id")
        if not _is_hex(plan_id, 64):
            return 400, {"ok": False, "start_rejected": True, "error": "INVALID_PLAN_ID"}
        request_id = body.get("request_id")
        if request_id is None:
            request_id = uuid.uuid4().hex
        elif not _is_hex(request_id, 32):
            return 400, {"ok": False, "start_rejected": True, "error": "INVALID_REQUEST_ID"}

        with self._lock:
            if request_id in self._receipts:
                return 200, {
                    "ok": True,
                    "request_id": request_id,
                    "job_id": self._receipts[request_id],
                    "execution_owner": "spc_vertical",
                    "build": TRIAL_BUILD_TAG,
                    "recovered_submission": True,
                }
            plan = self._plans.get(plan_id)
            if plan is None:
                return 400, {"ok": False, "start_rejected": True, "error": "UNKNOWN_PLAN_ID"}
            if self._estop_latched:
                return 409, {"ok": False, "start_rejected": True, "error": "ESTOP_LATCHED"}
            if self._starting or self._is_active_locked():
                return 409, {"ok": False, "start_rejected": True, "error": "JOB_ALREADY_ACTIVE"}

            job_id = f"vert_{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}_{request_id[:8]}"
            run_dir = self.runs_dir / job_id
            run_dir.mkdir(parents=True, exist_ok=True)
            log_path = run_dir / "runner.log"
            if self.stop_file.exists():
                self.stop_file.unlink()

            self._starting = True

        try:
            if self._tof_keeper is not None:
                self._tof_keeper.pause_and_wait(timeout_s=8.0)
        except Exception as exc:
            with self._lock:
                self._starting = False
                self._tof_keeper.resume()
            return 500, {"ok": False, "start_rejected": True, "error": f"LAUNCH_FAILED:{exc}"}

        with self._lock:
            self._starting = False
            if self._estop_latched or self.stop_file.exists():
                if self._tof_keeper is not None:
                    self._tof_keeper.resume()
                error = "ESTOP_LATCHED" if self._estop_latched else "STOP_REQUESTED"
                return 409, {"ok": False, "start_rejected": True, "error": error}
            try:
                self.preview.stop()
                self._launcher(job_id, plan, run_dir, log_path)
            except Exception as exc:
                if self._tof_keeper is not None:
                    self._tof_keeper.resume()
                return 500, {"ok": False, "start_rejected": True, "error": f"LAUNCH_FAILED:{exc}"}

            self._receipts[request_id] = job_id
            if len(self._receipts) > 128:
                oldest = next(iter(self._receipts))
                self._receipts.pop(oldest, None)
            self._current_job = JobRecord(
                job_id=job_id,
                request_id=request_id,
                plan=plan,
                run_dir=run_dir,
                log_path=log_path,
                started_at=self._clock(),
            )
            return 200, {
                "ok": True,
                "request_id": request_id,
                "job_id": job_id,
                "execution_owner": "spc_vertical",
                "build": TRIAL_BUILD_TAG,
                "recovered_submission": False,
            }

    def get_receipt(self, request_id: str) -> tuple[int, dict[str, Any]]:
        if not _is_hex(request_id, 32):
            return 400, {"ok": False, "error": "INVALID_REQUEST_ID"}
        with self._lock:
            job_id = self._receipts.get(request_id)
        return 200, {
            "ok": True,
            "request_id": request_id,
            "found": job_id is not None,
            "job_id": job_id,
        }

    def stop_job(self, *, early_return: bool = False) -> dict[str, Any]:
        with self._lock:
            job = self._current_job
            if job is not None:
                job.stop_requested = True
                if early_return:
                    job.return_requested = True
            self._trigger_stop()
        out: dict[str, Any] = {"ok": True, "stopped": True}
        if early_return:
            out["return_requested"] = True
        return out

    def trigger_estop(self) -> dict[str, Any]:
        with self._lock:
            job = self._current_job
            already_stopping = self._estop_latched or (
                job is not None and job.finished_state is None and (job.estop_triggered or job.stop_requested)
            )
            self._estop_latched = True
            if job is not None:
                job.estop_triggered = True
                job.stop_requested = True
            self._trigger_stop(hard=already_stopping)
        return {"ok": True, "estop": True, "hard_stop": already_stopping}

    def reset_estop(self) -> tuple[int, dict[str, Any]]:
        with self._lock:
            if self._starting or self._is_active_locked():
                return 409, {"ok": False, "error": "JOB_ACTIVE"}
            self._estop_latched = False
            if self.stop_file.exists():
                self.stop_file.unlink()
            if self._current_job is not None and not self._is_active_locked():
                self._current_job.finished_state = "STOPPED"
                self._current_job.finished_error = None
                self._current_job.finished_coverage_status = "STOPPED"
                self._current_job.finished_outcome = "STOPPED"
        return 200, {"ok": True, "reset": True}

    def _trigger_stop(self, *, hard: bool = False) -> None:
        self.stop_file.parent.mkdir(parents=True, exist_ok=True)
        if hard:
            self.stop_file.write_text("HARD_STOP\n", encoding="utf-8")
        else:
            try:
                with self.stop_file.open("x", encoding="utf-8") as stream:
                    stream.write("STOP\n")
            except FileExistsError:
                pass
        try:
            self._stopper()
        except Exception:
            pass

    def _is_active_locked(self) -> bool:
        job = self._current_job
        if job is None:
            return False
        if job.finished_state is not None:
            return False
        summary_file = self._latest_file(job.run_dir, "vertical_*_summary.json")
        if summary_file is not None:
            return False
        return self._is_unit_active()

    @staticmethod
    def _latest_file(directory: Path, pattern: str) -> Path | None:
        if not directory.is_dir():
            return None
        matches = sorted(directory.glob(pattern))
        return matches[-1] if matches else None

    def _inspect_job_locked(self) -> dict[str, Any]:
        d = self.defaults
        job = self._current_job
        if job is None:
            tof: dict[str, int | None] = {"2": None, "3": None, "4": None}
            tof_ages: dict[str, float | None] = {"2": None, "3": None, "4": None}
            if self._tof_keeper is not None:
                if not self._starting:
                    self._tof_keeper.resume()
                tof, tof_ages = self._tof_keeper.snapshot()
            return {
                "active": False,
                "state": "STOPPED_FAULT" if self._estop_latched else "IDLE",
                "job_id": None,
                "error": "ESTOP_LATCHED" if self._estop_latched else None,
                "plan": None,
                "row": None,
                "rows": None,
                "completed_rows": 0,
                "scanned_m": 0.0,
                "kind": None,
                "heading_error_deg": 0.0,
                "returning": False,
                "return_stage": None,
                "pos": {"x_m": 0.0, "y_m": 0.0, "yaw_deg": 180.0, "leg_idx": None, "leg_count": None},
                "tof": tof,
                "tof_ages": tof_ages,
                "outcome": None,
                "coverage_status": None,
                "points": [],
                "session_id": None,
                "lane_spacing_m": max(0.0, 3.0 - d.brush_width_m) / (compute_even_lane_count(3.0, d.brush_width_m) - 1),
            }

        plan = job.plan
        summary_path = self._latest_file(job.run_dir, "vertical_*_summary.json")
        summary_data: dict[str, Any] | None = None
        if summary_path is not None:
            try:
                summary_data = json.loads(summary_path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                summary_data = None

        unit_running = False if summary_data is not None else self._is_unit_active()
        active = summary_data is None and unit_running and job.finished_state is None

        csv_path = self._latest_file(job.run_dir, "vertical_*_legs.csv")
        csv_rows: list[dict[str, str]] = []
        if csv_path is not None:
            try:
                with open(csv_path, encoding="utf-8", newline="") as f:
                    csv_rows = list(csv.DictReader(f))
            except OSError:
                csv_rows = []

        jsonl_path = self._latest_file(job.run_dir, "vertical_*.jsonl")
        samples: list[dict[str, Any]] = []
        if jsonl_path is not None:
            try:
                for line in jsonl_path.read_text(encoding="utf-8").splitlines():
                    line = line.strip()
                    if line:
                        samples.append(json.loads(line))
            except (OSError, ValueError):
                samples = []

        starts = _leg_start_positions(plan.route)
        completed_scan_rows = sum(
            1 for r in csv_rows if r.get("action") in ("uphill", "downhill") and r.get("status") == "OK"
        )
        scanned_m = 0.0
        for r in csv_rows:
            if r.get("action") in ("uphill", "downhill"):
                try:
                    scanned_m += float(r.get("cmd_dist_cm") or 0.0) / 100.0
                except ValueError:
                    pass

        cur_row = completed_scan_rows + 1 if active and completed_scan_rows < plan.rows else (completed_scan_rows or None)
        cur_kind: str | None = None
        heading_err = 0.0
        returning = False
        return_stage: str | None = None
        x_m, y_m, yaw_deg = 0.0, 0.0, 180.0
        leg_idx: int | None = None
        last_vis: dict[str, Any] | None = None
        tof: dict[str, int | None] = {"2": None, "3": None, "4": None}

        if samples:
            last = samples[-1]
            if isinstance(last.get("vis"), dict):
                last_vis = last["vis"]
            leg_idx = int(last.get("leg_idx", 0))
            if last.get("action") in ("safe_stop_align_x", "front_retreat"):
                cur_kind = last["action"]
                imu_yaw = float(last.get("yaw_deg", 0.0))
                target_imu_yaw = float(last.get("target_yaw_deg", 0.0))
                heading_err = round(math.remainder(target_imu_yaw - imu_yaw, 360.0), 2)
                yaw_deg = round(math.remainder(imu_yaw + 180.0, 360.0), 2)
                for prev_s in reversed(samples[:-1]):
                    p_idx = int(prev_s.get("leg_idx", -1))
                    if prev_s.get("action") not in ("safe_stop_align_x", "front_retreat") and 0 <= p_idx < len(plan.route):
                        plg = plan.route[p_idx]
                        psx, psy = starts[p_idx]
                        pfwd = prev_s.get("fwd_counts")
                        ptgt = prev_s.get("target_counts")
                        if isinstance(pfwd, list) and len(pfwd) >= 3 and isinstance(ptgt, (int, float)) and abs(ptgt) > 0:
                            pfrac = max(0.0, min(1.0, abs(float(pfwd[2])) / abs(float(ptgt))))
                            x_m = round(psx + pfrac * (plg.x_m - psx), 4)
                            y_m = round(psy + pfrac * (plg.y_m - psy), 4)
                        else:
                            x_m, y_m = round(psx, 4), round(psy, 4)
                        break
            elif 0 <= leg_idx < len(plan.route):
                leg = plan.route[leg_idx]
                px, py = starts[leg_idx]
                cur_kind = leg.action
                imu_yaw = float(last.get("yaw_deg", 0.0))
                target_imu_yaw = float(last.get("target_yaw_deg", 0.0))
                heading_err = round(math.remainder(target_imu_yaw - imu_yaw, 360.0), 2)
                yaw_deg = round(math.remainder(imu_yaw + 180.0, 360.0), 2)
                returning = leg.action in ("turn_for_reverse", "reverse_to_dock") or job.return_requested
                if returning:
                    return_stage = leg.action
                fwd = last.get("fwd_counts")
                tgt = last.get("target_counts")
                if isinstance(fwd, list) and len(fwd) >= 3 and isinstance(tgt, (int, float)) and abs(tgt) > 0:
                    frac = max(0.0, min(1.0, abs(float(fwd[2])) / abs(float(tgt))))
                    x_m = round(px + frac * (leg.x_m - px), 4)
                    y_m = round(py + frac * (leg.y_m - py), 4)
                    if leg.action in ("uphill", "downhill"):
                        scanned_m += frac * math.hypot(leg.x_m - px, leg.y_m - py)
                else:
                    x_m, y_m = round(px, 4), round(py, 4)

            seen_tof_keys: set[str] = set()
            for sample in reversed(samples[-16:]):
                tmm = sample.get("tof_mm")
                if not isinstance(tmm, dict):
                    continue
                for ch, key in (("tof2", "2"), ("tof3", "3"), ("tof4", "4")):
                    if key in seen_tof_keys or ch not in tmm:
                        continue
                    seen_tof_keys.add(key)
                    val = tmm[ch]
                    if isinstance(val, int) and 0 < val < 0xFFFF:
                        tof[key] = val
                if len(seen_tof_keys) == 3:
                    break

        trace_points: list[dict[str, Any]] = []
        stride = max(1, len(samples) // 120) if len(samples) > 120 else 1
        for raw_idx in range(0, len(samples), stride):
            s = samples[raw_idx]
            li = int(s.get("leg_idx", 0))
            if s.get("action") in ("safe_stop_align_x", "front_retreat") or not (0 <= li < len(plan.route)):
                continue
            lg = plan.route[li]
            sx, sy = starts[li]
            fwd = s.get("fwd_counts")
            tgt = s.get("target_counts")
            if isinstance(fwd, list) and len(fwd) >= 3 and isinstance(tgt, (int, float)) and abs(tgt) > 0:
                frac = max(0.0, min(1.0, abs(float(fwd[2])) / abs(float(tgt))))
                tx = sx + frac * (lg.x_m - sx)
                ty = sy + frac * (lg.y_m - sy)
            else:
                tx, ty = sx, sy
            trace_points.append(
                {
                    "x": round(tx, 4),
                    "y": round(ty, 4),
                    "seq": raw_idx + 1,
                    "yaw": round(math.radians(math.remainder(float(s.get("yaw_deg", 0.0)) + 180.0, 360.0)), 4),
                }
            )

        state = "RUNNING"
        error: str | None = None
        outcome: str | None = None
        coverage_status: str | None = None

        if not active:
            if job.finished_state is not None:
                state = job.finished_state
                error = job.finished_error
                coverage_status = job.finished_coverage_status
                outcome = job.finished_outcome
            elif summary_data is not None:
                s_status = summary_data.get("status")
                abort_reason = summary_data.get("abort_reason")
                if s_status == "COMPLETED":
                    state = "COMPLETED"
                    coverage_status = "COMPLETED"
                    dock_result = summary_data.get("dock_return")
                    if not isinstance(dock_result, dict):
                        dock_result = {}
                    verified = dock_result.get("stop_verified") is not False and (
                        bool(dock_result.get("tof1_confirmed"))
                        or (
                            dock_result.get("completion_basis") == "vision"
                            and bool(dock_result.get("visual_pose_verified"))
                        )
                    )
                    outcome = "RETURNED" if verified else "RETURN_UNVERIFIED"
                elif job.estop_triggered or self._estop_latched:
                    state = "STOPPED_FAULT"
                    error = "ESTOP_LATCHED"
                    coverage_status = "ABORTED"
                    outcome = "ABORTED"
                elif job.stop_requested or str(abort_reason or "").startswith(("STOP_FILE", "SIGNAL_")):
                    state = "STOPPED"
                    coverage_status = "STOPPED"
                    outcome = "STOPPED"
                else:
                    state = "STOPPED_FAULT"
                    error = str(abort_reason or "ABORTED")
                    coverage_status = "ABORTED"
                    outcome = "ABORTED"
            else:
                if job.estop_triggered or self._estop_latched:
                    state = "STOPPED_FAULT"
                    error = "ESTOP_LATCHED"
                elif job.stop_requested:
                    state = "STOPPED"
                    coverage_status = "STOPPED"
                    outcome = "STOPPED"
                else:
                    # Wait briefly if systemd hasn't written summary yet, otherwise mark exited
                    if self._clock() - job.started_at < 2.0:
                        active = True
                        state = "PREPARING"
                    else:
                        state = "STOPPED_FAULT"
                        error = "RUNNER_EXITED_WITHOUT_SUMMARY"
            if not active and job.finished_state is None:
                job.finished_state = state
                job.finished_error = error
                job.finished_coverage_status = coverage_status
                job.finished_outcome = outcome

        if not active and self._tof_keeper is not None:
            if not self._starting:
                self._tof_keeper.resume()
            tof, tof_ages = self._tof_keeper.snapshot()
        else:
            tof_ages = {k: (0.2 if tof[k] is not None else None) for k in ("2", "3", "4")}

            if active and samples:
                latest = samples[-1]
                mm = latest.get("tof_mm", {}).get("tof1")
                stamp = latest.get("tof1_mono_s")
                if latest.get("tof1_active") and isinstance(stamp, (int, float)):
                    tof["1"] = mm
                    tof_ages["1"] = self._clock() - stamp

        return {
            "attitude": _sample_attitude(samples[-1], time.monotonic()) if active and samples else None,
            "active": active,
            "state": state,
            "job_id": job.job_id,
            "error": error,
            "plan": plan,
            "row": cur_row,
            "rows": plan.rows,
            "completed_rows": completed_scan_rows,
            "scanned_m": round(scanned_m, 3),
            "kind": cur_kind if active else state,
            "heading_error_deg": heading_err,
            "returning": returning if active else False,
            "return_stage": return_stage if active else None,
            "pos": {
                "x_m": x_m,
                "y_m": y_m,
                "yaw_deg": yaw_deg,
                "leg_idx": leg_idx,
                "leg_count": len(plan.route),
            },
            "tof": tof,
            "tof_ages": tof_ages,
            "outcome": outcome,
            "coverage_status": coverage_status,
            "points": trace_points,
            "session_id": job.request_id,
            "lane_spacing_m": plan.lane_spacing_m,
            "vision": last_vis,
            "dock_return": summary_data.get("dock_return") if summary_data else None,
            "front_recoveries": summary_data.get("front_recoveries", []) if summary_data else [],
            "side_recoveries": summary_data.get("side_recoveries", []) if summary_data else [],
            "side_steer": samples[-1].get("side_steer") if active and samples else None,
            "safe_stop_align_x": summary_data.get("safe_stop_align_x") if summary_data else None,
            "dock_observation": samples[-1].get("dock") if active and samples else None,
        }

    def coverage_status(self) -> dict[str, Any]:
        with self._lock:
            snap = self._inspect_job_locked()
            plan = snap["plan"]
            tof = snap["tof"]
            ages = snap.get("tof_ages") or {k: (0.2 if tof[k] is not None else None) for k in ("2", "3", "4")}
            rear_active = bool(snap["active"] and snap["return_stage"] == "reverse_to_dock" and "1" in ages)
            rear_age = ages.get("1") if rear_active else None
            rear = tof.get("1") if rear_active else None
            rear_valid = valid_rear_range(rear) and rear_age is not None and 0 <= rear_age <= 5
            error = str(snap["error"] or "")
            side_enabled = plan.side_tof_guard if plan is not None else self.defaults.side_tof_guard
            edge_mm = plan.tof_edge_mm if plan is not None else self.defaults.tof_edge_mm
            side_steer = snap.get("side_steer")
            active_side_ch = side_steer.get("channel") if isinstance(side_steer, dict) else None

            def _side_state(ch: str, key: str) -> str:
                if not side_enabled:
                    return "DISABLED"
                val = tof.get(key)
                if (
                    active_side_ch == ch
                    or (isinstance(val, int) and 0 < val < 0xFFFF and val > edge_mm)
                    or error.startswith(f"TOF_EDGE:{ch.upper()}")
                ):
                    return "EDGE"
                if val is not None:
                    return "OK"
                return "UNKNOWN"

            left_edge = _side_state("tof2", "2")
            right_edge = _side_state("tof3", "3")
            front_edge = "OK" if tof.get("4") is not None else "UNKNOWN"
            if error.startswith("TOF_EDGE:TOF4"):
                front_edge = "EDGE"
            elif error.startswith(("TOF_INVALID:TOF4", "TOF_TIMEOUT:TOF4", "DOCK_DEPARTURE_DOWNWARD_TOF")):
                front_edge = "INVALID"

            coverage_plan_doc: dict[str, Any] = {}
            vertical_cfg: dict[str, Any] = {}
            if plan is not None:
                coverage_plan_doc = {
                    "plan_id": plan.plan_id,
                    "length_m": plan.length_m,
                    "width_m": plan.width_m,
                    "rows": plan.rows,
                    "lane_spacing_m": plan.lane_spacing_m,
                    "segments": plan.segments,
                }
                vertical_cfg = {
                    "dock_exit_m": plan.dock_exit_m,
                    "dock_y_offset_m": plan.dock_y_offset_m,
                    "brush_width_m": plan.brush_width_m,
                    "uphill_scale": plan.uphill_scale,
                    "downhill_scale": plan.downhill_scale,
                    "horizontal_scale": plan.horizontal_scale,
                    "x_uphill_wheel_ratio": plan.x_uphill_wheel_ratio,
                    "exit_dock_uphill_bonus": plan.exit_dock_uphill_bonus,
                    "x_uphill_yaw_bias_deg": plan.x_uphill_yaw_bias_deg,
                    "reverse_arc_turn": plan.reverse_arc_turn,
                    "cruise_code": plan.cruise_code,
                    "slow_code": plan.slow_code,
                    "downhill_code": plan.downhill_code,
                    "turn_code": plan.turn_code,
                    "tof_edge_mm": plan.tof_edge_mm,
                    "tof_edge_hold_s": plan.tof_edge_hold_s,
                    "safe_stop_align_x": plan.safe_stop_align_x,
                    "side_tof_guard": plan.side_tof_guard,
                    "vision_lane_mode": plan.vision_lane_mode,
                    "vision_max_trim_deg": plan.vision_max_trim_deg,
                    "vision_seam_cooldown_s": plan.vision_seam_cooldown_s,
                }
            else:
                d = self.defaults
                vertical_cfg = {
                    "dock_exit_m": d.dock_exit_m,
                    "dock_y_offset_m": d.dock_y_offset_m,
                    "brush_width_m": d.brush_width_m,
                    "uphill_scale": d.uphill_scale,
                    "downhill_scale": d.downhill_scale,
                    "horizontal_scale": d.horizontal_scale,
                    "x_uphill_wheel_ratio": d.x_uphill_wheel_ratio,
                    "exit_dock_uphill_bonus": d.exit_dock_uphill_bonus,
                    "x_uphill_yaw_bias_deg": d.x_uphill_yaw_bias_deg,
                    "reverse_arc_turn": d.reverse_arc_turn,
                    "cruise_code": d.cruise_code,
                    "slow_code": d.slow_code,
                    "downhill_code": d.downhill_code,
                    "turn_code": d.turn_code,
                    "tof_edge_mm": d.tof_edge_mm,
                    "tof_edge_hold_s": d.tof_edge_hold_s,
                    "safe_stop_align_x": d.safe_stop_align_x,
                    "side_tof_guard": d.side_tof_guard,
                    "vision_lane_mode": d.vision_lane_mode,
                    "vision_max_trim_deg": d.vision_max_trim_deg,
                    "vision_seam_cooldown_s": d.vision_seam_cooldown_s,
                }

            return {
                "ok": True,
                "revision": TRIAL_BUILD_TAG,
                "build": TRIAL_BUILD_TAG,
                "is_this_version": True,
                "software": {"firmware_patch": TRIAL_BUILD_TAG},
                "recipe": {
                    "lane_spacing_m": snap["lane_spacing_m"],
                    "max_row_length_m": 20.0,
                    "distance_reference": {"board_id": self.board_id},
                },
                "startup": {
                    "encoder_ready": True,
                    "encoder_age_sec": 0.1,
                    "encoder_reasons": [],
                },
                "tof": {
                    "distances_mm": {
                        "2": tof.get("2") if side_enabled else None,
                        "3": tof.get("3") if side_enabled else None,
                        "4": tof.get("4"),
                    },
                    "channel_ages_sec": {
                        "2": ages.get("2") if side_enabled else None,
                        "3": ages.get("3") if side_enabled else None,
                        "4": ages.get("4"),
                    },
                },
                "rear_tof": {
                    "range_mm": rear if rear_valid else None,
                    "valid": rear_valid,
                    "age_sec": rear_age,
                    "clearance_m": None,
                },
                "fusion": {
                    "states": {"left": left_edge, "right": right_edge, "front": front_edge,
                               "rear": ("OK" if rear_valid else "UNKNOWN") if rear_active else "DISABLED"},
                },
                "vertical_config": vertical_cfg,
                "square_job": {
                    "active": snap["active"],
                    "state": snap["state"],
                    "job_id": snap["job_id"],
                    "error": snap["error"],
                    "coverage_plan": coverage_plan_doc,
                    "mapping": {"state": "WAITING"},
                    "progress": {
                        "row": snap["row"],
                        "row_limit": snap["rows"],
                        "completed_scan_rows": snap["completed_rows"],
                        "scanned_m": snap["scanned_m"],
                        "kind": snap["kind"],
                        "heading_error_deg": snap["heading_error_deg"],
                        "returning": snap["returning"],
                        "return_stage": snap["return_stage"],
                        "lane_length_m": plan.length_m if plan else None,
                        "vertical_pos": snap["pos"],
                        "vision": snap.get("vision"),
                        "dock_observation": snap.get("dock_observation"),
                        "side_steer": side_steer,
                    },
                    "result": {
                        "completed_scan_rows": snap["completed_rows"],
                        "scanned_m": snap["scanned_m"],
                        "dock_return": snap.get("dock_return"),
                        "front_recoveries": snap.get("front_recoveries", []),
                        "side_recoveries": snap.get("side_recoveries", []),
                        "safe_stop_align_x": snap.get("safe_stop_align_x"),
                        "coverage_status": snap["coverage_status"],
                        "outcome": snap["outcome"],
                    },
                },
            }

    def live_state(self, *, after: int = 0) -> dict[str, Any]:
        with self._lock:
            snap = self._inspect_job_locked()
            plan = snap["plan"]
            pos = snap["pos"]
            points = [pt for pt in snap["points"] if pt["seq"] > after]
            return {
                "ok": True,
                "state": snap["state"],
                "session_id": snap["session_id"],
                "frame_id": "panel_map",
                "trace_epoch": 1,
                "reset": False,
                "pose_is_live": snap["active"],
                "pose_age_sec": 0.1 if snap["active"] else None,
                "pose": {
                    "x": pos["x_m"],
                    "y": pos["y_m"],
                    "yaw": round(math.radians(pos["yaw_deg"]), 4),
                },
                "vehicle": {
                    "distance_m": snap["scanned_m"],
                    "heading_deg": pos["yaw_deg"],
                },
                "motion": {
                    "valid": snap["active"],
                    "age_sec": 0.1 if snap["active"] else None,
                    "linear_mps": 0.0,
                },
                "grid": {"image_sequence": 0, "width": 0, "height": 0},
                "planning": {"segments": plan.segments if plan else []},
                "points": points,
            }

    def device_telemetry(self) -> dict[str, Any]:
        with self._lock:
            snap = self._inspect_job_locked()
            pos = snap["pos"]
            estop = self._estop_latched
            active = snap["active"]
            issues: list[str] = []
            if estop:
                issues.append("ESTOP_LATCHED")
            elif snap["state"] == "STOPPED_FAULT" and snap["error"]:
                issues.append(str(snap["error"]))

            if estop:
                safety_state = "ESTOP"
                base_state = "ESTOP"
                task_state = "ESTOP"
                diag_state = "FAULT"
                locked = True
                output_enabled = False
                motion_enabled = False
            elif active:
                safety_state = "RUNNING"
                base_state = "ACTIVE"
                task_state = "RUNNING"
                diag_state = "OK"
                locked = False
                output_enabled = True
                motion_enabled = True
            else:
                safety_state = "STOPPED"
                base_state = "LOCKED"
                task_state = "IDLE"
                diag_state = "FAULT" if issues else "OK"
                locked = True
                output_enabled = False
                motion_enabled = False

            total_rows = snap["rows"] or 6
            done_rows = snap["completed_rows"]
            pct = round(min(100.0, (done_rows / total_rows) * 100.0), 1) if total_rows > 0 else 0.0

            return {
                "ok": True,
                "ros_online": True,
                "timestamp_ms": int(time.time() * 1000),
                "ages_sec": {"safety": 0.1, "base": 0.1, "diagnostics": 0.1},
                "telemetry": {
                    "safety": {"state": safety_state, "motion_enabled": motion_enabled},
                    "base": {"state": base_state, "locked": locked, "output_enabled": output_enabled},
                    "task": {"state": task_state, "task_id": snap["job_id"], "progress": pct},
                    "diagnostics": {"state": diag_state, "issues": issues},
                    "battery": {},
                    "localization": {
                        "state": "LOCALIZED",
                        "x": pos["x_m"],
                        "y": pos["y_m"],
                        "yaw": round(math.radians(pos["yaw_deg"]), 4),
                    },
                    "attitude": snap.get("attitude"),
                    "coverage": {"done": done_rows, "total": total_rows, "percent": pct},
                    "dirt_front": {"decision_valid": False},
                    "dirt_rear": {"decision_valid": False},
                },
            }

    def device_status(self) -> dict[str, Any]:
        with self._lock:
            snap = self._inspect_job_locked()
            return {
                "ok": True,
                "ros_online": True,
                "build": TRIAL_BUILD_TAG,
                "active": snap["active"],
                "state": snap["state"],
            }


def _forward_get(upstream_url: str, path_with_query: str, timeout_s: float = 5.0) -> tuple[int, str, bytes]:
    parsed = urllib.parse.urlparse(upstream_url)
    host = parsed.hostname or "127.0.0.1"
    port = parsed.port or (443 if parsed.scheme == "https" else 80)
    conn_cls = http.client.HTTPSConnection if parsed.scheme == "https" else http.client.HTTPConnection
    conn = conn_cls(host, port, timeout=timeout_s)
    try:
        conn.request("GET", path_with_query, headers={"Cache-Control": "no-store"})
        resp = conn.getresponse()
        data = resp.read()
        ctype = resp.getheader("Content-Type", "application/json; charset=utf-8")
        return resp.status, ctype, data
    except Exception:
        payload = json.dumps({"ok": False, "error": "UPSTREAM_UNAVAILABLE"}).encode("utf-8")
        return 503, "application/json; charset=utf-8", payload
    finally:
        conn.close()


def make_handler(
    controller: VerticalApiController,
    upstream_url: str,
) -> type[BaseHTTPRequestHandler]:
    """Build an HTTP handler bound to *controller* and *upstream_url*."""

    class VerticalApiHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_bytes(self, code: int, content_type: str, data: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            if code != 204:
                self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(data)
            except ConnectionError:
                pass

        def _send_json(self, code: int, payload: dict[str, Any]) -> None:
            raw = json.dumps(payload, allow_nan=False).encode("utf-8")
            self._send_bytes(code, "application/json; charset=utf-8", raw)

        def _read_json_body(self) -> dict[str, Any]:
            raw_len = self.headers.get("Content-Length", "0").strip()
            length = int(raw_len) if raw_len else 0
            if length < 0 or length > 65536:
                raise ValueError("invalid Content-Length")
            if length == 0:
                return {}
            data = self.rfile.read(length)
            if not data.strip():
                return {}
            decoded = json.loads(data.decode("utf-8"))
            if not isinstance(decoded, dict):
                raise ValueError("JSON body must be an object")
            return decoded

        @staticmethod
        def _coverage_action(path: str) -> str | None:
            for prefix in _COVERAGE_PREFIXES:
                if path.startswith(prefix):
                    return path[len(prefix) :]
            return None

        def do_GET(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            if path in ("/api/v1/preview/front.jpg", "/api/v1/preview/rear.jpg"):
                jpeg = controller.camera_frame(Path(path).stem)
                self._send_bytes(200 if jpeg else 204, "image/jpeg", jpeg or b"")
                return
            if path == "/api/v1/lidar-c1" or path.startswith("/api/v1/lidar-c1/"):
                self._send_json(200, {"ok": True, "enabled": False, "state": "DISABLED", "points": []})
                return
            for prefix in _PROXY_GET_PREFIXES:
                if path == prefix.rstrip("/") or path.startswith(prefix):
                    code, ctype, data = _forward_get(upstream_url, self.path)
                    self._send_bytes(code, ctype, data)
                    return

            if path == "/api/v1/device/telemetry":
                self._send_json(200, controller.device_telemetry())
                return
            if path == "/api/v1/device/status":
                self._send_json(200, controller.device_status())
                return

            action = self._coverage_action(path)
            if action == "status":
                self._send_json(200, controller.coverage_status())
                return
            if action == "live-state":
                qs = urllib.parse.parse_qs(parsed.query)
                try:
                    after = max(0, int((qs.get("after") or ["0"])[0]))
                except ValueError:
                    after = 0
                self._send_json(200, controller.live_state(after=after))
                return
            if action == "local-scan":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "state": "DISABLED",
                        "fresh": False,
                        "frame_id": "c1_base",
                        "points": [],
                    },
                )
                return
            if action == "start-receipt":
                qs = urllib.parse.parse_qs(parsed.query)
                req_id = (qs.get("request_id") or [""])[0]
                code, res = controller.get_receipt(req_id)
                self._send_json(code, res)
                return

            self._send_json(404, {"ok": False, "error": "NOT_FOUND"})

        def do_POST(self) -> None:  # noqa: N802
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path
            try:
                body = self._read_json_body()
            except (ValueError, json.JSONDecodeError) as exc:
                self._send_json(400, {"ok": False, "error": str(exc)})
                return

            if path == "/api/v1/safety/estop":
                self._send_json(200, controller.trigger_estop())
                return
            if path == "/api/v1/safety/reset":
                code, res = controller.reset_estop()
                self._send_json(code, res)
                return

            action = self._coverage_action(path)
            if action == "coverage-plan":
                try:
                    self._send_json(200, controller.create_plan(body))
                except ValueError as exc:
                    self._send_json(400, {"ok": False, "error": str(exc)})
                return
            if action == "coverage-start":
                code, res = controller.start_job(body)
                self._send_json(code, res)
                return
            if action == "stop":
                self._send_json(200, controller.stop_job(early_return=False))
                return
            if action == "return":
                self._send_json(200, controller.stop_job(early_return=True))
                return

            self._send_json(404, {"ok": False, "error": "NOT_FOUND"})

    return VerticalApiHandler


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--upstream", default="http://127.0.0.1:8090")
    parser.add_argument("--board-id", default=None)
    parser.add_argument("--runner-path", type=Path, default=DEFAULT_RUNNER_PATH)
    parser.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS_DIR)
    parser.add_argument("--stop-file", type=Path, default=DEFAULT_STOP_FILE)
    parser.add_argument("--unit-name", default=DEFAULT_UNIT_NAME)
    parser.add_argument("--serial-port", default="/dev/ttyS5")
    parser.add_argument("--tof-poll-sec", type=float, default=2.0)
    parser.add_argument("--tof-fail-backoff-sec", type=float, default=10.0)
    parser.add_argument("--tof-mode", type=int, default=0)
    parser.add_argument("--no-tof-keeper", action="store_true")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    tof_keeper: SerialTofKeeper | None = None
    if not args.no_tof_keeper:
        tof_keeper = SerialTofKeeper(
            serial_port=args.serial_port,
            poll_interval_s=args.tof_poll_sec,
            fail_backoff_s=args.tof_fail_backoff_sec,
            tof_mode=args.tof_mode,
        )
        tof_keeper.start()
    controller = VerticalApiController(
        board_id=args.board_id,
        runner_path=args.runner_path,
        runs_dir=args.runs_dir,
        stop_file=args.stop_file,
        unit_name=args.unit_name,
        tof_keeper=tof_keeper,
    )
    server = ThreadingHTTPServer((args.host, args.port), make_handler(controller, args.upstream))
    print(
        f"vertical_api listening on http://{args.host}:{args.port} upstream={args.upstream} board={controller.board_id}",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if tof_keeper is not None:
            tof_keeper.stop()
        controller.preview.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
