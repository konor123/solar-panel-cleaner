import csv
import http.client
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import pytest

from spc_control.vertical_api import (
    StoredPlan,
    _sample_attitude,
    _systemd_run_launcher,
    _systemd_unit_stopper,
    SerialTofKeeper,
    VerticalApiController,
    build_plan_segments,
    make_handler,
)
from spc_control.vertical_route import vertical_route
from tests.vertical_defaults_contract import EXPECTED_VERTICAL_DEFAULTS


def _http_json(port: int, method: str, path: str, body: dict[str, Any] | None = None) -> tuple[int, dict[str, Any]]:
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    try:
        payload = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if payload is not None else {}
        conn.request(method, path, body=payload, headers=headers)
        resp = conn.getresponse()
        raw = resp.read().decode("utf-8")
        return resp.status, json.loads(raw)
    finally:
        conn.close()


def test_live_tilt_requires_recent_accelerometer_sample():
    sample = {"acc": [0, -4.9, 8.487], "acc_mono_s": 10.0}
    assert _sample_attitude(sample, 11.0) == {"roll_deg": -30.0, "pitch_deg": 0.0, "age_s": 1.0}
    assert _sample_attitude({**sample, "acc": [4.9, 0, 8.487]}, 10.0)["pitch_deg"] == 30.0
    for invalid in ({"acc": [1, 2, 3]}, {**sample, "acc": [0, 0, 0]}, {**sample, "acc": [None, 0, 9]}):
        assert _sample_attitude(invalid, 10.0) is None
    assert _sample_attitude(sample, 12.6) is None


def test_build_plan_segments_tracks_vertical_n_route():
    route = vertical_route(dock_exit_m=0.50, width_x_m=3.0, length_y_m=2.0, brush_width_m=0.50)
    segments = build_plan_segments(route)
    assert segments[0]["kind"] == "exit_dock"
    assert segments[0]["a"] == {"x": 0.0, "y": 0.0, "yaw": round(3.141592653589793, 4)}
    assert segments[0]["b"] == {"x": -0.5, "y": 0.0, "yaw": round(3.141592653589793, 4)}
    assert [s["row"] for s in segments if s["row"] is not None] == [1, 2, 3, 4, 5, 6]
    assert segments[-1]["kind"] == "reverse_to_dock"
    assert segments[-1]["reverse"] is True
    assert segments[-1]["a"]["x"] == -3.0
    assert segments[-1]["b"]["x"] == 0.6


def test_vertical_api_plan_start_receipt_live_progress_and_stop(tmp_path: Path):
    launched: list[tuple[str, dict[str, Any]]] = []
    active_flag = {"running": False}
    stopped_calls = {"count": 0}

    def fake_launcher(job_id: str, plan: Any, run_dir: Path, _log: Path) -> None:
        launched.append((job_id, {"length_m": plan.length_m, "width_m": plan.width_m, "scale_dn": plan.downhill_scale}))
        active_flag["running"] = True
        jsonl = run_dir / "vertical_20261218T010000Z.jsonl"
        jsonl.write_text(
            json.dumps(
                {
                    "t_s": 5.0,
                    "acc": [0.0, -4.9, 8.487],
                    "acc_mono_s": time.monotonic(),
                    "leg_idx": 2,
                    "action": "uphill",
                    "yaw_deg": -90.0,
                    "target_yaw_deg": -90.0,
                    "fwd_counts": [9_000_000, 9_000_000, 9_000_000.0],
                    "target_counts": 18_000_000,
                    "tof_mm": {"tof2": 80, "tof3": 120, "tof4": 95},
                    "vis": {
                        "cam": "front",
                        "valid": True,
                        "seam": False,
                        "reason": None,
                        "off_mm": 12.4,
                        "ang_deg": -0.6,
                        "trim_deg": 0.42,
                        "raw_trim_deg": 0.58,
                        "age_ms": 18.0,
                    },
                }
            )
            + "\n",
            encoding="utf-8",
        )
        csv_path = run_dir / "vertical_20261218T010000Z_legs.csv"
        with open(csv_path, "w", encoding="utf-8", newline="") as cf:
            writer = csv.DictWriter(cf, fieldnames=["leg_idx", "action", "cmd_dist_cm", "status"])
            writer.writeheader()
            writer.writerow({"leg_idx": 0, "action": "exit_dock", "cmd_dist_cm": "50.0", "status": "OK"})

    def fake_stop() -> None:
        stopped_calls["count"] += 1
        active_flag["running"] = False

    # Spin up a tiny mock upstream for read-only /device/info proxy check
    class MockUpstream(BaseHTTPRequestHandler):
        def log_message(self, *_args: Any) -> None:
            return

        def do_GET(self) -> None:
            if self.path == "/api/v1/device/info":
                data = json.dumps({"ok": True, "model": "AIO-3576Q", "device_id": "aio3576q-test"}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_response(404)
                self.end_headers()

    upstream = HTTPServer(("127.0.0.1", 0), MockUpstream)
    up_thread = threading.Thread(target=upstream.serve_forever, daemon=True)
    up_thread.start()

    ctrl = VerticalApiController(
        board_id="aio3576q-testboard",
        runs_dir=tmp_path / "runs",
        stop_file=tmp_path / "stop_flag",
        launcher=fake_launcher,
        is_unit_active=lambda: active_flag["running"],
        stopper=fake_stop,
    )
    api = HTTPServer(("127.0.0.1", 0), make_handler(ctrl, f"http://127.0.0.1:{upstream.server_port}"))
    api_thread = threading.Thread(target=api.serve_forever, daemon=True)
    api_thread.start()
    port = api.server_port

    try:
        # 1. Proxy /device/info
        code, info = _http_json(port, "GET", "/api/v1/device/info")
        assert code == 200
        assert info["model"] == "AIO-3576Q"

        # 2. Idle telemetry compatible with webUI allowed() and Android _coverageVehicleReady
        code, tel = _http_json(port, "GET", "/api/v1/device/telemetry")
        assert code == 200
        assert tel["ros_online"] is True
        t = tel["telemetry"]
        assert t["safety"]["state"] == "STOPPED"
        assert t["safety"]["motion_enabled"] is False
        assert t["base"]["state"] == "LOCKED"
        assert t["base"]["locked"] is True
        assert t["base"]["output_enabled"] is False
        assert t["attitude"] is None
        assert t["task"]["state"] == "IDLE"
        assert t["diagnostics"]["state"] == "OK"

        # 3. Coverage status v63r2 and v63r3
        for rev in ("v63r2", "v63r3"):
            code, st = _http_json(port, "GET", f"/api/v1/multisensor/area-coverage-{rev}/status")
            assert code == 200
            assert st["ok"] is True
            assert st["is_this_version"] is True
            assert st["recipe"]["distance_reference"]["board_id"] == "aio3576q-testboard"
            assert st["vertical_config"]["dock_y_offset_m"] == EXPECTED_VERTICAL_DEFAULTS["dock_y_offset_m"]
            assert st["vertical_config"]["x_uphill_wheel_ratio"] == EXPECTED_VERTICAL_DEFAULTS["x_uphill_wheel_ratio"]
            assert st["vertical_config"]["exit_dock_uphill_bonus"] == EXPECTED_VERTICAL_DEFAULTS["exit_dock_uphill_bonus"]
            assert st["vertical_config"]["uphill_scale"] == EXPECTED_VERTICAL_DEFAULTS["uphill_scale"]
            assert st["vertical_config"]["downhill_scale"] == EXPECTED_VERTICAL_DEFAULTS["downhill_scale"]
            assert st["vertical_config"]["horizontal_scale"] == EXPECTED_VERTICAL_DEFAULTS["horizontal_scale"]
            assert st["vertical_config"]["reverse_arc_turn"] is False
            assert st["vertical_config"]["vision_lane_mode"] == "assist"
            assert st["vertical_config"]["vision_max_trim_deg"] == 2.5
            assert st["vertical_config"]["vision_seam_cooldown_s"] == 1.5
            assert st["vertical_config"]["tof_edge_hold_s"] == EXPECTED_VERTICAL_DEFAULTS["tof_edge_hold_s"]
            assert st["vertical_config"]["safe_stop_align_x"] is True
            assert st["square_job"]["active"] is False
            assert st["square_job"]["state"] == "IDLE"

        # 4. Plan 3.0 x 2.0 vertical route
        code, plan_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-plan",
            {"length_m": 2.0, "width_m": 3.0},
        )
        assert code == 200
        plan = plan_res["plan"]
        assert len(plan["plan_id"]) == 64
        assert plan["rows"] == 6
        assert plan["length_m"] == 2.0
        assert plan["width_m"] == 3.0
        vp = plan["vertical_params"]
        for key, expected in EXPECTED_VERTICAL_DEFAULTS.items():
            if key in vp:
                assert vp[key] == expected, f"{key}: {vp[key]} != {expected}"
        assert vp["reverse_arc_turn"] is False
        assert vp["vision_lane_mode"] == "assist"
        assert vp["vision_max_trim_deg"] == 2.5
        assert vp["vision_seam_cooldown_s"] == 1.5
        assert vp["safe_stop_align_x"] is True
        assert plan["segments"][-1]["kind"] == "reverse_to_dock"

        # 4a. Explicit calibration overrides remain accepted
        code, override_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-plan",
            {"length_m": 2.0, "width_m": 3.0, "downhill_scale": 0.40, "reverse_arc_turn": False},
        )
        assert code == 200
        override = override_res["plan"]["vertical_params"]
        assert override["downhill_scale"] == 0.40
        assert override["horizontal_scale"] == EXPECTED_VERTICAL_DEFAULTS["horizontal_scale"]
        assert override["reverse_arc_turn"] is False

        # 4b. Reject speed codes below MIN_DRIVE_CODE=13 and invalid vision/safety parameters
        for bad_payload in (
            *({f: 12} for f in ("cruise_code", "slow_code", "downhill_code", "turn_code")),
            {"vision_lane_mode": "invalid_mode"},
            {"vision_max_trim_deg": 6.0},
            {"vision_seam_cooldown_s": -0.5},
            {"tof_edge_hold_s": -0.1},
            {"tof_edge_hold_s": 12.0},
            {"safe_stop_align_x": "yes"},
            {"reverse_arc_turn": True},
        ):
            bad_code, bad_res = _http_json(
                port,
                "POST",
                "/api/v1/multisensor/area-coverage-v63r2/coverage-plan",
                {"length_m": 2.0, "width_m": 3.0, **bad_payload},
            )
            assert bad_code == 400 and bad_res["ok"] is False

        # 5. Start + idempotency + receipt
        req_id = "0123456789abcdef0123456789abcdef"
        code, start_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-start",
            {"plan_id": plan["plan_id"], "request_id": req_id, "length_m": 2.0, "width_m": 3.0},
        )
        assert code == 200
        assert start_res["execution_owner"] == "spc_vertical"
        assert start_res["recovered_submission"] is False
        assert len(launched) == 1

        code, replay_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-start",
            {"plan_id": plan["plan_id"], "request_id": req_id},
        )
        assert code == 200
        assert replay_res["job_id"] == start_res["job_id"]
        assert replay_res["recovered_submission"] is True
        assert len(launched) == 1

        code, rec = _http_json(port, "GET", f"/api/v1/multisensor/area-coverage-v63r2/start-receipt?request_id={req_id}")
        assert code == 200 and rec["found"] is True and rec["job_id"] == start_res["job_id"]

        code, tel = _http_json(port, "GET", "/api/v1/device/telemetry")
        assert code == 200
        assert tel["telemetry"]["attitude"]["roll_deg"] == -30.0
        assert tel["telemetry"]["attitude"]["pitch_deg"] == 0.0

        # 6. Running progress mapped from JSONL
        code, live_st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r3/status")
        assert code == 200
        assert live_st["vertical_config"]["x_uphill_wheel_ratio"] == EXPECTED_VERTICAL_DEFAULTS["x_uphill_wheel_ratio"]
        assert live_st["vertical_config"]["exit_dock_uphill_bonus"] == EXPECTED_VERTICAL_DEFAULTS["exit_dock_uphill_bonus"]
        assert live_st["vertical_config"]["uphill_scale"] == EXPECTED_VERTICAL_DEFAULTS["uphill_scale"]
        assert live_st["vertical_config"]["downhill_scale"] == EXPECTED_VERTICAL_DEFAULTS["downhill_scale"]
        assert live_st["vertical_config"]["horizontal_scale"] == EXPECTED_VERTICAL_DEFAULTS["horizontal_scale"]
        assert live_st["vertical_config"]["reverse_arc_turn"] is False
        assert live_st["vertical_config"]["vision_lane_mode"] == "assist"
        assert live_st["vertical_config"]["vision_max_trim_deg"] == 2.5
        assert live_st["vertical_config"]["vision_seam_cooldown_s"] == 1.5
        assert live_st["square_job"]["active"] is True
        assert live_st["square_job"]["state"] == "RUNNING"
        prog = live_st["square_job"]["progress"]
        assert prog["kind"] == "uphill"
        assert prog["vertical_pos"]["x_m"] == -0.2
        assert prog["vertical_pos"]["y_m"] == 1.0
        assert prog["vision"] == {
            "cam": "front",
            "valid": True,
            "seam": False,
            "reason": None,
            "off_mm": 12.4,
            "ang_deg": -0.6,
            "trim_deg": 0.42,
            "raw_trim_deg": 0.58,
            "age_ms": 18.0,
        }
        assert live_st["tof"]["distances_mm"] == {"2": 80, "3": 120, "4": 95}

        code, ls = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/live-state")
        assert code == 200
        assert ls["pose"]["x"] == -0.2 and ls["pose"]["y"] == 1.0
        assert len(ls["points"]) == 1 and ls["points"][0]["seq"] == 1
        code, ls_after = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/live-state?after=1")
        assert code == 200 and ls_after["points"] == []
        code, scan = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/local-scan")
        assert code == 200 and scan["state"] == "DISABLED"
        code, lidar = _http_json(port, "GET", "/api/v1/lidar-c1/status")
        assert code == 200 and lidar["enabled"] is False
        assert live_st["fusion"]["states"]["left"] == live_st["fusion"]["states"]["right"] == "OK"

        # 7. Return endpoint includes return_requested=True and stops cleanly
        code, ret = _http_json(port, "POST", "/api/v1/multisensor/area-coverage-v63r2/return", {})
        assert code == 200 and ret["return_requested"] is True
        assert stopped_calls["count"] == 1
        assert (tmp_path / "stop_flag").exists()

        code, after_st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/status")
        assert code == 200 and after_st["square_job"]["active"] is False
        assert after_st["square_job"]["state"] == "STOPPED"

        # 8. E-Stop latches (first writes STOP, second writes HARD_STOP) and Reset clears cleanly
        code, estop = _http_json(port, "POST", "/api/v1/safety/estop", {})
        assert code == 200 and estop["ok"] is True and estop["hard_stop"] is False
        assert (tmp_path / "stop_flag").read_text(encoding="utf-8") == "STOP\n"
        code, estop2 = _http_json(port, "POST", "/api/v1/safety/estop", {})
        assert code == 200 and estop2["ok"] is True and estop2["hard_stop"] is True
        assert (tmp_path / "stop_flag").read_text(encoding="utf-8") == "HARD_STOP\n"
        code, etel = _http_json(port, "GET", "/api/v1/device/telemetry")
        assert etel["telemetry"]["safety"]["state"] == "ESTOP"

        code, rej = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-start",
            {"plan_id": plan["plan_id"], "request_id": "fedcba9876543210fedcba9876543210"},
        )
        assert rej["start_rejected"] is True and code == 409

        code, rst = _http_json(port, "POST", "/api/v1/safety/reset", {})
        assert code == 200 and rst["ok"] is True
    finally:
        api.shutdown()
        api.server_close()
        upstream.shutdown()
        upstream.server_close()


def test_vertical_api_always_on_tof_keeper_lifecycle_and_fault_reset(tmp_path):
    events: list[str] = []
    running = {"flag": False}

    class FakeTofKeeper:
        def __init__(self) -> None:
            self.paused = False

        def pause_and_wait(self, timeout_s: float = 3.0) -> None:
            self.paused = True
            events.append("pause")

        def resume(self) -> None:
            self.paused = False
            events.append("resume")

        def snapshot(self):
            return {"1": 113, "2": 72, "3": 126, "4": 85}, dict.fromkeys("1234", 0.4)

    class UpstreamHandler(BaseHTTPRequestHandler):
        def log_message(self, *_args: Any) -> None:
            return

        def do_GET(self) -> None:
            data = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    upstream = ThreadingHTTPServer(("127.0.0.1", 0), UpstreamHandler)
    up_port = upstream.server_address[1]
    threading.Thread(target=upstream.serve_forever, daemon=True).start()

    keeper = FakeTofKeeper()
    job_runs: dict[str, Path] = {}

    def launcher(job_id: str, plan, run_dir: Path, log_path: Path) -> None:
        events.append("launch")
        running["flag"] = True
        job_runs["dir"] = run_dir
        (run_dir / "vertical_20261218T000000Z.jsonl").write_text(
            json.dumps({"leg_idx": 0, "yaw_deg": 0.0, "target_yaw_deg": 0.0, "fwd_counts": [0, 0, 0], "target_counts": 4500000, "tof_mm": {"tof4": 99}}) + "\n",
            encoding="utf-8",
        )

    controller = VerticalApiController(
        board_id="aio3576q-test",
        runs_dir=tmp_path / "runs",
        stop_file=tmp_path / "stop_flag",
        launcher=launcher,
        is_unit_active=lambda: running["flag"],
        stopper=lambda: running.__setitem__("flag", False),
        tof_keeper=keeper,
    )
    api = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(controller, f"http://127.0.0.1:{up_port}"))
    port = api.server_address[1]
    threading.Thread(target=api.serve_forever, daemon=True).start()

    try:
        # 1. Idle status must mask even a cached rear range
        code, st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/status")
        assert code == 200
        assert st["rear_tof"] == {"range_mm": None, "valid": False, "age_sec": None, "clearance_m": None}
        assert st["fusion"]["states"]["rear"] == "DISABLED"
        assert st["tof"]["distances_mm"] == {"2": 72, "3": 126, "4": 85}
        assert st["tof"]["channel_ages_sec"] == {"2": 0.4, "3": 0.4, "4": 0.4}

        # 2. coverage-start pauses keeper BEFORE launching job
        code, pl = _http_json(port, "POST", "/api/v1/multisensor/area-coverage-v63r2/coverage-plan", {"length_m": 2.0, "width_m": 3.0})
        assert code == 200
        code, st_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-start",
            {"plan_id": pl["plan"]["plan_id"], "request_id": "11111111222222223333333344444444"},
        )
        assert code == 200
        assert events[-2:] == ["pause", "launch"]
        assert keeper.paused is True

        # 3. While job aborts with summary JSON, idle status resumes keeper & reset clears STOPPED_FAULT
        running["flag"] = False
        (job_runs["dir"] / "vertical_20261218T000000Z_summary.json").write_text(
            json.dumps({"status": "ABORTED", "abort_reason": "NO_ENCODER_MOTION:m1=0,m2=0"}),
            encoding="utf-8",
        )
        code, aborted_st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/status")
        assert code == 200
        assert aborted_st["square_job"]["state"] == "STOPPED_FAULT"
        assert keeper.paused is False
        assert aborted_st["tof"]["distances_mm"] == {"2": 72, "3": 126, "4": 85}

        code, rst = _http_json(port, "POST", "/api/v1/safety/reset", {})
        assert code == 200 and rst["ok"] is True
        code, cleared = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/status")
        assert code == 200 and cleared["square_job"]["state"] == "STOPPED"
    finally:
        api.shutdown()
        api.server_close()
        upstream.shutdown()
        upstream.server_close()


def test_serial_tof_keeper_defaults_cover_mcu_fail_latency():
    keeper = SerialTofKeeper()
    assert keeper.tof_query_timeout_s >= 1.2
    assert keeper.fail_backoff_s == 10.0
    assert keeper.poll_interval_s == 2.0


def test_vertical_api_side_tof_state_and_opt_out_launcher(tmp_path, monkeypatch):
    from spc_control import vertical_api as va

    runs_dir = tmp_path / "runs"
    running = {"flag": True}
    job_runs: dict[str, Path] = {}

    def launcher(_job_id: str, _plan, run_dir: Path, _log_path: Path) -> None:
        job_runs["dir"] = run_dir
        (run_dir / "vertical_20261221T000000Z.jsonl").write_text(
            json.dumps({
                "leg_idx": 2,
                "yaw_deg": -90.0,
                "target_yaw_deg": -90.0,
                "fwd_counts": [1000, 1000, 1000.0],
                "target_counts": 4500000,
                "tof_mm": {"tof2": 320, "tof3": 115, "tof4": 95},
                "side_steer": {"channel": "tof2", "wheel": "m2", "edge_mm": 320, "clear_count": 0},
            }) + "\n",
            encoding="utf-8",
        )

    controller = VerticalApiController(
        board_id="aio3576q-test",
        runs_dir=runs_dir,
        stop_file=tmp_path / "stop_flag",
        launcher=launcher,
        is_unit_active=lambda: running["flag"],
        stopper=lambda: running.__setitem__("flag", False),
    )
    pl = controller.create_plan({"length_m": 2.0, "width_m": 3.0})
    assert pl["plan"]["vertical_params"]["side_tof_guard"] is True
    code, _ = controller.start_job({"plan_id": pl["plan"]["plan_id"], "request_id": "12345678123456781234567812345678"})
    assert code == 200
    st = controller.coverage_status()
    assert st["vertical_config"]["side_tof_guard"] is True
    assert st["tof"]["distances_mm"] == {"2": 320, "3": 115, "4": 95}
    assert st["fusion"]["states"]["left"] == "EDGE"
    assert st["fusion"]["states"]["right"] == "OK"
    assert st["square_job"]["progress"]["side_steer"]["channel"] == "tof2"

    # Opt-out plan masks side channels as DISABLED and passes --no-side-tof-guard
    controller.stop_job()
    running["flag"] = False
    pl_off = controller.create_plan({"length_m": 2.0, "width_m": 3.0, "side_tof_guard": False})
    assert pl_off["plan"]["vertical_params"]["side_tof_guard"] is False
    stored_off = controller._plans[pl_off["plan"]["plan_id"]]
    captured_cmds: list[list[str]] = []

    class FakeProc:
        returncode = 0
        stderr = ""
        stdout = ""

    monkeypatch.setattr(va.subprocess, "run", lambda cmd, **kw: captured_cmds.append(cmd) or FakeProc())
    va._systemd_run_launcher("j1", stored_off, tmp_path, tmp_path / "l.log", tmp_path / "r.py", "u")
    launch_cmd = captured_cmds[-1]
    assert "--no-side-tof-guard" in launch_cmd

    captured_cmds.clear()
    stored_on = controller._plans[pl["plan"]["plan_id"]]
    va._systemd_run_launcher("j2", stored_on, tmp_path, tmp_path / "l.log", tmp_path / "r.py", "u")
    assert "--no-side-tof-guard" not in captured_cmds[-1]

    controller.start_job({"plan_id": pl_off["plan"]["plan_id"], "request_id": "87654321876543218765432187654321"})
    st_off = controller.coverage_status()
    assert st_off["tof"]["distances_mm"] == {"2": None, "3": None, "4": 95}
    assert st_off["fusion"]["states"]["left"] == st_off["fusion"]["states"]["right"] == "DISABLED"


@pytest.mark.parametrize(
    "dock_return,expected_outcome",
    [
        ({"completion_basis": "vision", "visual_pose_verified": True}, "RETURNED"),
        ({"completion_basis": "vision", "visual_pose_verified": True, "tof1_confirmed": False}, "RETURNED"),
        ({"completion_basis": "vision", "visual_pose_verified": False}, "RETURN_UNVERIFIED"),
        ({"completion_basis": "encoder"}, "RETURN_UNVERIFIED"),
        ({"completion_basis": "tof1", "tof1_confirmed": True}, "RETURNED"),
        ({"completion_basis": "tof1", "tof1_confirmed": True, "stop_verified": False}, "RETURN_UNVERIFIED"),
        ({"completion_basis": "vision", "visual_pose_verified": True, "stop_verified": False}, "RETURN_UNVERIFIED"),
        ({"completion_basis": "tof1", "tof1_confirmed": False}, "RETURN_UNVERIFIED"),
        ({}, "RETURN_UNVERIFIED"),
        (None, "RETURN_UNVERIFIED"),
    ],
)
def test_vertical_api_preserves_terminal_coverage_status_across_polls(tmp_path, dock_return, expected_outcome):
    class UpstreamHandler(BaseHTTPRequestHandler):
        def log_message(self, *_args: Any) -> None:
            return

        def do_GET(self) -> None:
            data = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    upstream = ThreadingHTTPServer(("127.0.0.1", 0), UpstreamHandler)
    up_port = upstream.server_address[1]
    threading.Thread(target=upstream.serve_forever, daemon=True).start()

    running = {"flag": True}
    job_runs: dict[str, Path] = {}

    def launcher(_job_id: str, _plan, run_dir: Path, _log_path: Path) -> None:
        job_runs["dir"] = run_dir
        (run_dir / "vertical_20261218T000000Z.jsonl").write_text(
            json.dumps(
                {
                    "leg_idx": 24,
                    "dock": {"phase": "guide", "trim_deg": 1.2},
                    "yaw_deg": 0.5,
                    "target_yaw_deg": 0.0,
                    "fwd_counts": [-27000000, -27000000, -27000000.0],
                    "target_counts": -27000000,
                    "tof_mm": {"tof4": 90},
                }
            )
            + "\n",
            encoding="utf-8",
        )

    controller = VerticalApiController(
        board_id="aio3576q-test",
        runs_dir=tmp_path / "runs",
        stop_file=tmp_path / "stop_flag",
        launcher=launcher,
        is_unit_active=lambda: running["flag"],
        stopper=lambda: running.__setitem__("flag", False),
    )
    api = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(controller, f"http://127.0.0.1:{up_port}"))
    port = api.server_address[1]
    threading.Thread(target=api.serve_forever, daemon=True).start()

    try:
        code, pl = _http_json(
            port, "POST", "/api/v1/multisensor/area-coverage-v63r3/coverage-plan", {"length_m": 2.0, "width_m": 3.0}
        )
        assert code == 200
        code, _ = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r3/coverage-start",
            {"plan_id": pl["plan"]["plan_id"], "request_id": "aaaaaaaabbbbbbbbccccccccdddddddd"},
        )
        assert code == 200

        code, st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r3/status")
        assert code == 200 and st["square_job"]["progress"]["dock_observation"]["phase"] == "guide"
        assert st["fusion"]["states"]["rear"] == "DISABLED"
        log = next(job_runs["dir"].glob("vertical_*.jsonl"))
        row = json.loads(log.read_text())
        row.update(tof1_active=True, tof1_mono_s=time.monotonic(), tof_mm={"tof4": 90, "tof1": 450})
        log.write_text(json.dumps(row) + "\n")
        near = controller.coverage_status()
        assert near["rear_tof"]["range_mm"] == 450 and near["fusion"]["states"]["rear"] == "OK"
        row["tof_mm"]["tof1"] = 8191
        log.write_text(json.dumps(row) + "\n")
        assert controller.coverage_status()["fusion"]["states"]["rear"] == "UNKNOWN"
        running["flag"] = False
        summary_doc: dict[str, Any] = {"status": "COMPLETED", "abort_reason": None}
        if dock_return is not None:
            summary_doc["dock_return"] = dock_return
        (job_runs["dir"] / "vertical_20261218T000000Z_summary.json").write_text(
            json.dumps(summary_doc),
            encoding="utf-8",
        )

        expected_visual = bool(dock_return and dock_return.get("visual_pose_verified"))
        for _poll in range(2):
            code, st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r3/status")
            assert code == 200
            assert st["square_job"]["active"] is False
            assert st["square_job"]["state"] == "COMPLETED"
            assert st["square_job"]["result"]["coverage_status"] == "COMPLETED"
            assert st["square_job"]["result"]["outcome"] == expected_outcome
            if dock_return is not None:
                assert bool(st["square_job"]["result"]["dock_return"].get("visual_pose_verified")) is expected_visual
    finally:
        api.shutdown()
        api.server_close()
        upstream.shutdown()
        upstream.server_close()


def test_systemd_run_launcher_forwards_vision_flags(monkeypatch, tmp_path: Path):
    import subprocess

    calls: list[list[str]] = []

    class _Res:
        def __init__(self, rc: int = 0) -> None:
            self.returncode = rc

    def fake_run(cmd: list[str], **_kwargs: Any) -> _Res:
        calls.append(list(cmd))
        return _Res(rc=1 if "is-active" in cmd else 0)

    monkeypatch.setattr(subprocess, "run", fake_run)
    plan = StoredPlan(
        plan_id="p" * 64,
        length_m=2.0,
        width_m=3.0,
        dock_exit_m=0.5,
        brush_width_m=0.5,
        rows=6,
        lane_spacing_m=0.48,
        uphill_scale=0.9,
        downhill_scale=0.4,
        horizontal_scale=1.0,
        x_uphill_wheel_ratio=0.988,
        exit_dock_uphill_bonus=0.05,
        x_uphill_yaw_bias_deg=0.0,
        reverse_arc_turn=False,
        cruise_code=14,
        slow_code=13,
        downhill_code=13,
        turn_code=13,
        counts_per_meter=9_000_000.0,
        tof_edge_mm=175,
        vision_lane_mode="shadow",
        vision_ref_csv="/tmp/ref.csv",
        vision_max_trim_deg=1.8,
        vision_seam_cooldown_s=2.0,
        route=[],
        segments=[],
        created_at=1.0,
        tof_edge_hold_s=2.5,
        safe_stop_align_x=False,
    )
    _systemd_run_launcher(
        "job-1",
        plan,
        tmp_path / "run",
        tmp_path / "run.log",
        tmp_path / "vertical_runner.py",
        "spc-vertical-job",
    )
    systemd_cmd = next(c for c in calls if c and c[0] == "systemd-run")
    assert "--vision-lane-mode" in systemd_cmd
    idx_mode = systemd_cmd.index("--vision-lane-mode")
    assert systemd_cmd[idx_mode : idx_mode + 8] == [
        "--vision-lane-mode",
        "shadow",
        "--vision-ref-csv",
        "/tmp/ref.csv",
        "--vision-max-trim-deg",
        "1.8",
        "--vision-seam-cooldown-s",
        "2.0",
    ]
    idx_tof = systemd_cmd.index("--tof-edge-hold-s")
    assert systemd_cmd[idx_tof : idx_tof + 2] == ["--tof-edge-hold-s", "2.5"]
    assert systemd_cmd[systemd_cmd.index("--horizontal-scale") + 1] == "1.0"
    assert systemd_cmd[systemd_cmd.index("--downhill-scale") + 1] == "0.4"
    assert "--no-reverse-arc-turn" in systemd_cmd
    assert "--no-safe-stop-align-x" in systemd_cmd

    calls.clear()
    _systemd_unit_stopper("spc-vertical-job")
    assert calls == [["systemctl", "stop", "--no-block", "spc-vertical-job.service"]]


@pytest.mark.parametrize("action", ["safe_stop_align_x", "front_retreat"])
def test_vertical_api_interruption_progress_and_summary(tmp_path: Path, action):
    def launcher(_job_id: str, _plan: Any, run_dir: Path, _log: Path) -> None:
        (run_dir / "vertical_20261218T020000Z.jsonl").write_text(
            "\n".join(
                [
                    json.dumps(
                        {
                            "t_s": 50.0,
                            "leg_idx": 10,
                            "action": "uphill",
                            "yaw_deg": -89.0,
                            "target_yaw_deg": -90.0,
                            "fwd_counts": [3_240_000, 3_240_000, 3_240_000.0],
                            "target_counts": 16_200_000,
                            "tof_mm": {"tof4": 65535},
                        }
                    ),
                    json.dumps(
                        {
                            "t_s": 55.0,
                            "leg_idx": 11,
                            "action": action,
                            "yaw_deg": -12.0,
                            "target_yaw_deg": 0.0,
                            "tof_mm": {},
                        }
                    ),
                ]
            )
            + "\n",
            encoding="utf-8",
        )
        (run_dir / "vertical_20261218T020000Z_summary.json").write_text(
            json.dumps(
                {
                    "status": "ABORTED",
                    "abort_reason": "TOF_EDGE:TOF4=65535",
                    "front_recoveries": [{"leg_idx": 10}] if action == "front_retreat" else [],
                    "safe_stop_align_x": {"attempted": True, "performed": True, "status": "OK", "end_yaw_deg": -3.1},
                }
            ),
            encoding="utf-8",
        )

    ctrl = VerticalApiController(
        board_id="aio3576q-test",
        runs_dir=tmp_path / "runs",
        stop_file=tmp_path / "stop_flag",
        launcher=launcher,
        is_unit_active=lambda: False,
        stopper=lambda: None,
    )
    plan_res = ctrl.create_plan({"length_m": 2.0, "width_m": 3.0})
    code, _ = ctrl.start_job({"plan_id": plan_res["plan"]["plan_id"], "request_id": "abcd" * 8})
    assert code == 200
    st = ctrl.coverage_status()
    assert st["square_job"]["progress"]["kind"] == "STOPPED_FAULT"
    assert st["square_job"]["progress"]["vertical_pos"]["x_m"] == -1.2
    assert st["square_job"]["progress"]["vertical_pos"]["y_m"] == pytest.approx(0.4)
    assert st["square_job"]["result"]["front_recoveries"] == ([{"leg_idx": 10}] if action == "front_retreat" else [])
    assert st["square_job"]["result"]["safe_stop_align_x"] == {
        "attempted": True,
        "performed": True,
        "status": "OK",
        "end_yaw_deg": -3.1,
    }


def test_stop_does_not_downgrade_hard_stop(tmp_path):
    controller = VerticalApiController(board_id="test", stop_file=tmp_path / "stop", stopper=lambda: None)
    controller.trigger_estop()
    controller.trigger_estop()
    controller.stop_job()
    assert controller.stop_file.read_text() == "HARD_STOP\n"


@pytest.mark.parametrize("state,substate,expected", [
    ("activating", "start-pre", True), ("deactivating", "stop-sigterm", True),
    ("active", "running", True), ("active", "dead", False), ("activating", "failed", False),
])
def test_systemd_transitions_count_as_active(monkeypatch, state, substate, expected):
    from types import SimpleNamespace
    from spc_control import vertical_api as api

    reply = SimpleNamespace(returncode=0, stdout=f"{state}\n{substate}\n")
    monkeypatch.setattr(api.subprocess, "run", lambda *a, **kw: reply)
    assert api._systemd_unit_active("test") is expected


@pytest.mark.parametrize("estop", [True, False])
def test_stop_cancels_start_while_keeper_is_pausing(tmp_path, estop):
    paused, release = threading.Event(), threading.Event()
    launched, results = [], []

    class Keeper:
        def pause_and_wait(self, timeout_s):
            assert timeout_s == 8.
            paused.set()
            assert release.wait(2.)

        def resume(self):
            pass

    controller = VerticalApiController(
        board_id="test", runs_dir=tmp_path, stop_file=tmp_path / "stop", tof_keeper=Keeper(),
        launcher=lambda *args: launched.append(args), stopper=lambda: None,
    )
    request = controller.create_plan({"length_m": 2., "width_m": 3.})["plan"]
    thread = threading.Thread(target=lambda: results.append(controller.start_job(request)))
    thread.start()
    try:
        assert paused.wait(1.)
        assert controller.start_job(request)[1]["error"] == "JOB_ALREADY_ACTIVE"
        if estop:
            assert controller.trigger_estop()["estop"]
        else:
            assert controller.stop_job()["stopped"]
        assert thread.is_alive() and controller.stop_file.exists()
    finally:
        release.set()
        thread.join(2.)
    assert not launched and not controller._starting
    assert results[0][0] == 409
    assert results[0][1]["error"] == ("ESTOP_LATCHED" if estop else "STOP_REQUESTED")
