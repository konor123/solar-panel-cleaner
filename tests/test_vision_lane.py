import io
import json
import math
import types
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from spc_control.run_video import RunVideo, iter_mjpeg_frames
from spc_control.vertical_runner import (
    MockAiCr02Controller,
    MockImuReader,
    VerticalTrialRunner,
)
from spc_control.vision_lane import (
    LaneObservation,
    SeamGuardedLaneDetector,
    VisionLaneController,
    load_grid_marks,
)


def _synth_marks_and_grid(shape: tuple[int, int] = (720, 1280), rows: int = 4) -> np.ndarray:
    """Create exact projective reference marks for rows 0..rows-1 on panel plane."""
    h, w = shape
    cx = (w - 1) / 2.0
    marks = np.zeros((rows, 2, 2), dtype=np.float64)
    for r in range(rows):
        y = r * 160.0
        denom = 1.0 + 0.0006 * y
        v = 620.0 - 0.85 * y / denom
        for c, x in ((0, -80.0), (1, 80.0)):
            u = cx + 1.5 * x / denom
            marks[r, c, 0] = u
            marks[r, c, 1] = v
    return marks


def _render_panel_frame(
    shape: tuple[int, int] = (720, 1280),
    *,
    offset_mm: float = 0.0,
    angle_deg: float = 0.0,
    transverse_seam_ranges_mm: tuple[tuple[float, float], ...] = (),
    longitudinal_seam_x_range_mm: tuple[float, float] | None = None,
    washout: bool = False,
    thin_transverse_mm: float | None = None,
    glare_y_range_mm: tuple[float, float] | None = None,
    drop_left_in_y_range_mm: tuple[float, float] | None = None,
    specular_patch_xy: tuple[float, float, float, float] | None = None,
) -> np.ndarray:
    """Render a synthetic 1280x720 uint8 panel image via exact projective inverse."""
    h, w = shape
    if washout:
        return np.full((h, w), 230, dtype=np.uint8)

    cx = (w - 1) / 2.0
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    dv = 620.0 - vv
    denom = np.maximum(0.05, 0.85 - 0.0006 * dv)
    y_cam = dv / denom
    x_cam = (uu - cx) * (1.0 + 0.0006 * y_cam) / 1.5

    ang = math.radians(angle_deg)
    ca = math.cos(ang)
    sa = math.sin(ang)
    x_shifted = x_cam + offset_mm
    x_panel = x_shifted * ca + y_cam * sa
    y_panel = -x_shifted * sa + y_cam * ca

    img = np.full((h, w), 45.0, dtype=np.float64)
    cell_phase = np.abs(((x_panel + 160.0) % 160.0) - 80.0)
    vert_line = cell_phase <= 2.2
    if drop_left_in_y_range_mm is not None:
        dy0, dy1 = drop_left_in_y_range_mm
        vert_line &= ~((y_cam >= dy0) & (y_cam <= dy1) & (x_cam < 0.0))
    img[vert_line] = 230.0

    if thin_transverse_mm is not None:
        img[np.abs(y_panel - thin_transverse_mm) <= 2.0] = 230.0

    if glare_y_range_mm is not None:
        gy0, gy1 = glare_y_range_mm
        glare_mask = (y_cam >= gy0) & (y_cam <= gy1) & (x_cam >= -95.0) & (x_cam <= 95.0)
        img[glare_mask] = 75.0

    for sy0, sy1 in transverse_seam_ranges_mm:
        img[(y_cam >= sy0) & (y_cam <= sy1)] = 235.0

    if longitudinal_seam_x_range_mm is not None:
        sx0, sx1 = longitudinal_seam_x_range_mm
        img[(x_cam >= sx0) & (x_cam <= sx1)] = 235.0

    if specular_patch_xy is not None:
        py0, py1, px0, px1 = specular_patch_xy
        img[(y_cam >= py0) & (y_cam <= py1) & (x_cam >= px0) & (x_cam <= px1)] = 235.0

    return np.clip(img, 0, 255).astype(np.uint8)


def test_load_grid_marks_csv_parsing_and_validation(tmp_path: Path):
    marks = _synth_marks_and_grid()
    csv_path = tmp_path / "grid-points.csv"
    lines = ["camera,frame,row_index,boundary_index,u_px,v_px"]
    for cam in ("front", "rear"):
        for r in range(marks.shape[0]):
            for b in (0, 1):
                lines.append(f"{cam},1,{r},{b},{marks[r, b, 0]:.3f},{marks[r, b, 1]:.3f}")
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    loaded_front = load_grid_marks(csv_path, "front", frame=1)
    assert loaded_front.shape == (4, 2, 2)
    assert np.allclose(loaded_front, marks, atol=1e-2)

    dup_csv = tmp_path / "dup.csv"
    dup_csv.write_text("\n".join(lines + [lines[1]]) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate"):
        load_grid_marks(dup_csv, "front", frame=1)

    short_csv = tmp_path / "short.csv"
    short_csv.write_text("\n".join(lines[:5]) + "\n", encoding="utf-8")
    with pytest.raises(ValueError, match="at least three"):
        load_grid_marks(short_csv, "front", frame=1)


@pytest.mark.parametrize(
    ("offset_mm", "angle_deg"),
    [
        (0.0, 0.0),
        (-25.0, -1.5),
        (55.0, 1.8),
        (-75.0, 0.5),
    ],
)
def test_seam_guarded_detector_full_phase_tracking(offset_mm: float, angle_deg: float):
    marks = _synth_marks_and_grid()
    det = SeamGuardedLaneDetector("front", marks)
    img = _render_panel_frame(offset_mm=offset_mm, angle_deg=angle_deg, thin_transverse_mm=200.0)
    obs = det.observe(img, timestamp_s=1.0)
    assert obs.valid is True
    assert obs.seam_detected is False
    assert obs.reason is None
    assert obs.offset_mm is not None and abs(obs.offset_mm - offset_mm) < 2.5
    assert obs.angle_deg is not None and abs(obs.angle_deg - angle_deg) < 0.35


def test_seam_guarded_detector_glare_corroboration_and_seam_classes():
    marks = _synth_marks_and_grid()
    det = SeamGuardedLaneDetector("front", marks)

    # Partial missing/glare zone (roughly middle band) still tracks via single-line corroboration + remaining pairs
    glare_img = _render_panel_frame(
        offset_mm=15.0,
        angle_deg=-1.2,
        drop_left_in_y_range_mm=(160.0, 290.0),
    )
    obs_glare = det.observe(glare_img, expected_mid_mm=-15.0, timestamp_s=2.0)
    assert obs_glare.valid is True
    assert obs_glare.seam_detected is False
    assert abs(float(obs_glare.offset_mm) - 15.0) < 3.0
    assert abs(float(obs_glare.angle_deg) + 1.2) < 0.4

    # Bright washout
    obs_wash = det.observe(_render_panel_frame(washout=True), timestamp_s=2.1)
    assert obs_wash.valid is False
    assert obs_wash.seam_detected is True
    assert obs_wash.reason == "bright_washout"

    # Solid 50 mm transverse bezel seam
    obs_solid = det.observe(
        _render_panel_frame(transverse_seam_ranges_mm=((200.0, 250.0),)),
        timestamp_s=2.2,
    )
    assert obs_solid.valid is False
    assert obs_solid.seam_detected is True
    assert obs_solid.reason == "transverse_seam"

    # Double-bezel transverse seam (20 mm + 10 mm dark gap + 20 mm)
    obs_double = det.observe(
        _render_panel_frame(transverse_seam_ranges_mm=((200.0, 220.0), (230.0, 250.0))),
        timestamp_s=2.3,
    )
    assert obs_double.valid is False
    assert obs_double.seam_detected is True
    assert obs_double.reason == "transverse_seam"

    # Longitudinal seam inside active corridor (45 mm wide at +20 mm)
    obs_long_in = det.observe(
        _render_panel_frame(longitudinal_seam_x_range_mm=(-2.5, 42.5)),
        expected_mid_mm=0.0,
        timestamp_s=2.4,
    )
    assert obs_long_in.valid is False
    assert obs_long_in.seam_detected is True
    assert obs_long_in.reason == "longitudinal_seam"

    # Adjacent longitudinal seam outside active corridor (+155 mm) stays valid when tracking center cell
    obs_long_out = det.observe(
        _render_panel_frame(offset_mm=0.0, angle_deg=0.0, longitudinal_seam_x_range_mm=(135.0, 175.0)),
        expected_mid_mm=0.0,
        timestamp_s=2.5,
    )
    assert obs_long_out.valid is True
    assert obs_long_out.seam_detected is False

    # Localized ceiling-lamp specular glare blotch (~15% of rows near a cell border) + thin horizontal line stays valid
    obs_spec = det.observe(
        _render_panel_frame(
            offset_mm=0.0,
            angle_deg=0.0,
            thin_transverse_mm=160.0,
            specular_patch_xy=(40.0, 110.0, 68.0, 92.0),
        ),
        expected_mid_mm=0.0,
        timestamp_s=2.6,
    )
    assert obs_spec.valid is True
    assert obs_spec.seam_detected is False


def _obs(
    cam: str,
    ts: float,
    *,
    offset_mm: float = 0.0,
    angle_deg: float = 0.0,
    cell_mid_mm: float | None = None,
    valid: bool = True,
    seam: bool = False,
    reason: str | None = None,
) -> LaneObservation:
    if cell_mid_mm is None:
        cell_mid_mm = -offset_mm
    return LaneObservation(
        camera=cam,
        valid=valid,
        seam_detected=seam,
        reason=reason,
        support=40 if valid else 0,
        offset_mm=offset_mm if valid else None,
        angle_deg=angle_deg if valid else None,
        cell_mid_mm=cell_mid_mm if valid else None,
        timestamp_s=ts,
        processing_ms=5.0,
    )


@pytest.mark.parametrize(
    ("cam", "reverse", "angle_err", "offset_drift", "expected_sign"),
    [
        ("front", False, 1.5, 0.0, 1),
        ("front", False, 0.0, 20.0, 1),
        ("front", True, 1.5, 0.0, 1),
        ("front", True, 0.0, 20.0, -1),
        ("rear", False, 1.5, 0.0, 1),
        ("rear", False, 0.0, 20.0, -1),
        ("rear", True, 1.5, 0.0, 1),
        ("rear", True, 0.0, 20.0, 1),
    ],
)
def test_vision_lane_controller_sign_truth_table(
    cam: str, reverse: bool, angle_err: float, offset_drift: float, expected_sign: int
):
    ctrl = VisionLaneController(mode="assist", mount_angle_deg={"front": 0.0, "rear": 0.0}, min_clean_frames=2)
    leg_action = "reverse_to_dock" if reverse else "uphill"
    remaining_m = 2.0 if (cam == "rear" and reverse) or (not reverse) else 0.3

    # Lock on 2 frames at initial angle_err=0, offset=10
    for i, ts in enumerate((1.0, 1.1)):
        o = _obs(cam, ts, offset_mm=10.0, angle_deg=0.0)
        d = ctrl.update(
            {cam: o},
            leg_action=leg_action,
            reverse=reverse,
            remaining_m=remaining_m,
            dock_exit_m=0.5,
            yaw_deg=-90.0,
            target_yaw_deg=-90.0,
            now_s=ts,
        )
        if i == 0:
            assert d.active is False

    # Inject perturbation
    o_pert = _obs(cam, 1.2, offset_mm=10.0 + offset_drift, angle_deg=angle_err)
    d = ctrl.update(
        {cam: o_pert},
        leg_action=leg_action,
        reverse=reverse,
        remaining_m=remaining_m,
        dock_exit_m=0.5,
        yaw_deg=-90.0,
        target_yaw_deg=-90.0,
        now_s=1.2,
    )
    assert d.active is True
    assert (1 if d.trim_deg > 0 else -1) == expected_sign


def test_vision_lane_controller_modes_clamp_fallback_and_seam_cooldown():
    # off & turn suppression
    ctrl_off = VisionLaneController(mode="off")
    d_off = ctrl_off.update(
        {"front": _obs("front", 1.0, angle_deg=2.0)},
        leg_action="uphill",
        reverse=False,
        remaining_m=2.0,
        dock_exit_m=0.5,
        yaw_deg=-90.0,
        target_yaw_deg=-90.0,
        now_s=1.0,
    )
    assert d_off.active is False and d_off.trim_deg == 0.0 and d_off.reason == "disabled_for_leg"

    # shadow & exit_dock forced shadow
    ctrl_sh = VisionLaneController(mode="shadow", mount_angle_deg={"front": 0.0, "rear": 0.0}, min_clean_frames=1)
    d_sh = ctrl_sh.update(
        {"front": _obs("front", 1.0, angle_deg=2.0)},
        leg_action="uphill",
        reverse=False,
        remaining_m=2.0,
        dock_exit_m=0.5,
        yaw_deg=-90.0,
        target_yaw_deg=-90.0,
        now_s=1.0,
    )
    assert d_sh.active is False and d_sh.trim_deg == 0.0 and d_sh.raw_trim_deg != 0.0

    # Clamp + exit_dock forced shadow + fallback mount calibration
    ctrl = VisionLaneController(
        mode="assist",
        max_trim_deg=2.5,
        seam_cooldown_s=1.5,
        min_clean_frames=3,
        ema_alpha=1.0,
    )
    d_exit = ctrl.update(
        {"front": _obs("front", 0.5, offset_mm=5.0, angle_deg=1.0)},
        leg_action="exit_dock",
        reverse=False,
        remaining_m=0.4,
        dock_exit_m=0.5,
        yaw_deg=0.0,
        target_yaw_deg=0.0,
        now_s=0.5,
    )
    assert d_exit.active is False and d_exit.mode == "shadow" and d_exit.trim_deg == 0.0
    assert d_exit.reason == "exit_dock_shadow"

    ctrl.reset_leg("uphill")
    # Fallback mount angle auto-calibrated from 3 frames when yaw == target_yaw - 1 deg and obs.angle_deg == 1.5
    # mount = 1.5 - (target_yaw - yaw) = 1.5 - 1.0 = 0.5 deg
    for ts in (1.0, 1.1, 1.2):
        d = ctrl.update(
            {"front": _obs("front", ts, offset_mm=35.0, angle_deg=1.5)},
            leg_action="uphill",
            reverse=False,
            remaining_m=1.8,
            dock_exit_m=0.5,
            yaw_deg=-91.0,
            target_yaw_deg=-90.0,
            now_s=ts,
        )
    assert abs(float(ctrl.mount_angle_deg["front"]) - 0.5) < 1e-6
    assert d.active is True
    assert d.trim_deg > 0.0

    # Clamp at +/- 2.5 deg
    d_huge = ctrl.update(
        {"front": _obs("front", 1.3, offset_mm=35.0, angle_deg=12.0)},
        leg_action="uphill",
        reverse=False,
        remaining_m=1.7,
        dock_exit_m=0.5,
        yaw_deg=-90.0,
        target_yaw_deg=-90.0,
        now_s=1.3,
    )
    assert d_huge.active is True
    assert d_huge.trim_deg == 2.5

    # Seam triggers immediate zero trim & cooldown, then 3-frame relock with 20 mm phase jump
    d_seam = ctrl.update(
        {
            "front": _obs("front", 1.5, valid=False, seam=True, reason="transverse_seam"),
            "rear": _obs("rear", 1.5, offset_mm=0.0, angle_deg=0.0),
        },
        leg_action="uphill",
        reverse=False,
        remaining_m=1.5,
        dock_exit_m=0.5,
        yaw_deg=-90.0,
        target_yaw_deg=-90.0,
        now_s=1.5,
    )
    assert d_seam.active is False and d_seam.seam_hold is True and d_seam.trim_deg == 0.0
    assert d_seam.reason == "transverse_seam"

    # During 1.5 s cooldown (until 3.0 s) trim stays 0.0 even when front frame looks clean
    for ts in (2.0, 2.9):
        d_cd = ctrl.update(
            {"front": _obs("front", ts, offset_mm=55.0, angle_deg=1.5)},
            leg_action="uphill",
            reverse=False,
            remaining_m=1.4,
            dock_exit_m=0.5,
            yaw_deg=-90.0,
            target_yaw_deg=-90.0,
            now_s=ts,
        )
        assert d_cd.active is False and d_cd.seam_hold is True and d_cd.trim_deg == 0.0
        assert d_cd.reason == "seam_cooldown"

    # Post-seam relock with 20 mm phase jump (35 mm -> 55 mm): first 2 clean frames stay trim=0 ("locking"), 3rd locks zero lat jump
    for idx, ts in enumerate((3.1, 3.2, 3.3)):
        d_re = ctrl.update(
            {"front": _obs("front", ts, offset_mm=55.0, angle_deg=0.5)},
            leg_action="uphill",
            reverse=False,
            remaining_m=1.2,
            dock_exit_m=0.5,
            yaw_deg=-90.0,
            target_yaw_deg=-90.0,
            now_s=ts,
        )
        if idx < 2:
            assert d_re.active is False and d_re.trim_deg == 0.0 and d_re.reason == "locking"
        else:
            assert d_re.active is True
            assert d_re.lat_err_mm == 0.0
            assert abs(d_re.trim_deg) < 1e-6


def test_iter_mjpeg_frames_and_run_video_dual_output(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    f1 = b"\xff\xd8\xff\xe0AAAA\xff\xd9"
    f2 = b"\xff\xd8\xff\xe0BBBBBBBB\xff\xd9"

    class ChunkedStream:
        def __init__(self, data: bytes, chunk: int = 3) -> None:
            self._data = data
            self._pos = 0
            self._chunk = chunk

        def read1(self, n: int) -> bytes:
            if self._pos >= len(self._data):
                return b""
            take = min(self._chunk, n, len(self._data) - self._pos)
            out = self._data[self._pos : self._pos + take]
            self._pos += take
            return out

        def read(self, n: int = -1) -> bytes:
            return self.read1(n if n > 0 else len(self._data))

    frames = list(iter_mjpeg_frames(ChunkedStream(b"junk" + f1 + b"mid" + f2 + b"tail")))
    assert frames == [f1, f2]

    # Mock shutil.which, camera discovery, and subprocess.Popen/run to verify RunVideo dual output
    monkeypatch.setattr("spc_control.run_video.shutil.which", lambda name: f"/usr/bin/{name}")
    orig_glob = Path.glob

    def fake_glob(self: Path, pattern: str):
        if self == Path("/dev/v4l/by-id"):
            if "RYS" in pattern:
                return [Path("/dev/video0")]
            if "DECXIN" in pattern:
                return [Path("/dev/video2")]
            return []
        return orig_glob(self, pattern)

    monkeypatch.setattr(Path, "glob", fake_glob)

    spawned_cmds: list[list[str]] = []

    class FakeProc:
        def __init__(self, cmd: list[str], **_kwargs: Any) -> None:
            spawned_cmds.append(list(cmd))
            self.pid = 12340 + len(spawned_cmds)
            self.returncode: int | None = None
            self.stdin = io.BytesIO()
            out_idx = cmd.index("-fs") + 2
            Path(cmd[out_idx]).write_bytes(b"\x00" * 5000)
            has_pipe = "pipe:1" in cmd
            self.stdout = io.BytesIO(f1 + f2) if has_pipe else None

        def poll(self) -> int | None:
            return self.returncode

        def send_signal(self, _sig: int) -> None:
            self.returncode = 0

        def wait(self, timeout: float | None = None) -> int:
            del timeout
            if self.returncode is None:
                self.returncode = 0
            return self.returncode

        def terminate(self) -> None:
            self.returncode = 0

        def kill(self) -> None:
            self.returncode = -9

    monkeypatch.setattr("spc_control.run_video.subprocess.Popen", FakeProc)
    monkeypatch.setattr(
        "spc_control.run_video.subprocess.run",
        lambda *_a, **_kw: types.SimpleNamespace(
            stdout=json.dumps({"packets": [{"pts_time": "0.05"}], "format": {"size": "5000", "duration": "2.0"}}).encode()
        ),
    )

    # 1. Without callback: legacy single output only
    with RunVideo(tmp_path, "run_no_cb", 0.0):
        pass
    assert len(spawned_cmds) == 2
    assert all("pipe:1" not in cmd for cmd in spawned_cmds)

    # 2. With callback: appends -map 0:v -c:v copy -f mjpeg pipe:1 and invokes callback
    spawned_cmds.clear()
    received: list[tuple[str, bytes, float]] = []

    def on_frame(side: str, jpeg: bytes, ts: float) -> None:
        received.append((side, jpeg, ts))

    with RunVideo(tmp_path, "run_with_cb", 0.0, frame_callback=on_frame):
        import time

        deadline = time.monotonic() + 1.0
        while len(received) < 4 and time.monotonic() < deadline:
            time.sleep(0.01)

    assert len(spawned_cmds) == 2
    for cmd in spawned_cmds:
        assert cmd[-7:] == ["-map", "0:v", "-c:v", "copy", "-f", "mjpeg", "pipe:1"]
    front_frames = [j for s, j, _ in received if s == "front"]
    rear_frames = [j for s, j, _ in received if s == "rear"]
    assert front_frames == [f1, f2]
    assert rear_frames == [f1, f2]


def test_vertical_runner_closed_loop_with_vision_source(tmp_path: Path):
    t = [100.0]

    def fake_clock() -> float:
        t[0] += 0.05
        return t[0]

    def fake_sleep(dt: float) -> None:
        t[0] += max(dt, 0.05)

    class ScriptedVisionSource:
        def __init__(self) -> None:
            self.phase = 0

        def latest_observations(self) -> dict[str, LaneObservation | None]:
            now_s = t[0]
            self.phase += 1
            if self.phase == 1:
                return {
                    "front": _obs("front", now_s, offset_mm=0.0, angle_deg=0.0),
                    "rear": _obs("rear", now_s, offset_mm=0.0, angle_deg=0.0),
                }
            if 20 <= self.phase <= 24:
                return {
                    "front": _obs("front", now_s, valid=False, seam=True, reason="transverse_seam"),
                    "rear": _obs("rear", now_s, offset_mm=0.0, angle_deg=0.0),
                }
            return {
                "front": _obs("front", now_s, offset_mm=18.0, angle_deg=1.6),
                "rear": _obs("rear", now_s, offset_mm=0.0, angle_deg=0.0),
            }

    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=120_000)
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        vision_lane_mode="assist",
        vision_max_trim_deg=2.5,
        vision_seam_cooldown_s=0.5,
        vision_source=ScriptedVisionSource(),
        out_dir=tmp_path,
        stop_file=tmp_path / "STOP",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.02,
    )
    summary = runner.run(record_video=False)
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == 25
    assert summary["legs_total"] == 25
    vs = summary["vision_stats"]
    assert vs["mode"] == "assist"
    assert vs["enabled"] is True
    assert vs["samples"] > 0
    assert vs["valid_obs"] > 0
    assert vs["seam_holds"] > 0
    assert vs["active_trims"] > 0
    assert 0.0 < vs["max_abs_trim_deg"] <= 2.5

    jsonl_files = list(tmp_path.glob("vertical_*.jsonl"))
    assert len(jsonl_files) == 1
    samples = [json.loads(line) for line in jsonl_files[0].read_text(encoding="utf-8").splitlines() if line.strip()]
    vis_samples = [s for s in samples if "vis" in s]
    assert len(vis_samples) > 0
    seam_samples = [s for s in vis_samples if s["vis"]["seam"]]
    assert len(seam_samples) > 0
    assert all(s["vis"]["trim_deg"] == 0.0 for s in seam_samples)
    exit_samples = [s for s in vis_samples if s["action"] == "exit_dock"]
    assert len(exit_samples) > 0
    assert all(s["vis"]["trim_deg"] == 0.0 for s in exit_samples)


@pytest.mark.parametrize("bad", [None, _obs("front", 1.1, valid=False), _obs("front", 0.)])
def test_invalid_frame_discards_partial_lock_samples(bad):
    ctrl = VisionLaneController(mode="assist", min_clean_frames=3)
    ctrl.reset_leg("uphill")

    def update(obs, now):
        return ctrl.update({"front": obs}, leg_action="uphill", reverse=False, remaining_m=1.8,
                           dock_exit_m=.5, yaw_deg=-90., target_yaw_deg=-90., now_s=now)

    update(_obs("front", 1., offset_mm=5., angle_deg=2.), 1.)
    assert ctrl._lock_offsets["front"] and ctrl._lock_mount_ests["front"]
    update(bad, 1.1)
    assert ctrl._clean_streak["front"] == 0
    assert not ctrl._lock_offsets["front"] and not ctrl._lock_mount_ests["front"]


def test_lane_keeping_snaps_target_yaw_to_90_and_corrects_imu_drift(tmp_path: Path):
    from spc_control.vertical_route import Leg

    t = [100.0]

    def fake_clock() -> float:
        t[0] += 0.4
        return t[0]

    def fake_sleep(dt: float) -> None:
        t[0] += max(dt, 0.2)

    class ConstantAlignedVision:
        def latest_observations(self) -> dict[str, LaneObservation | None]:
            now_s = t[0]
            return {
                "front": _obs("front", now_s, offset_mm=0.0, angle_deg=0.0),
                "rear": _obs("rear", now_s, offset_mm=0.0, angle_deg=0.0),
            }

    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=80_000)
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        vision_lane_mode="assist",
        vision_source=ConstantAlignedVision(),
        out_dir=tmp_path,
        stop_file=tmp_path / "STOP",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.02,
        counts_per_meter=1_000_000,
    )
    runner._vision_stats = {
        "mode": "assist",
        "enabled": True,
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
    vision_ctrl = VisionLaneController(mode="assist", mount_angle_deg={"front": 0.0, "rear": 0.0})
    runner._active_vision_ctrl = vision_ctrl
    runner._active_vision_source = ConstantAlignedVision()
    imu.yaw_deg = -92.5
    imu.gyro_z_dps = 0.0
    log = tmp_path / "lane.jsonl"
    with log.open("w", encoding="utf-8") as jf:
        _, status, reason = runner._execute_straight_leg(
            0, Leg("uphill", -0.20, 2.0, 90), -90.0, (-0.20, 0.0), t[0], jf,
        )
    assert status == "OK", reason
    samples = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert samples
    assert all(s["target_yaw_deg"] == -90.0 for s in samples)
    assert runner._vision_stats["imu_yaw_snaps"] > 0
    assert runner._vision_stats["imu_yaw_snap_total_deg"] > 0.0
    assert abs(imu.yaw_deg - (-90.0)) < 1.5
