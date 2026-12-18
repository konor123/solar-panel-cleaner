import csv
import http.client
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from typing import Any

from spc_control.vertical_api import VerticalApiController, build_plan_segments, make_handler
from spc_control.vertical_route import vertical_route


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
    assert segments[-1]["b"]["x"] == 0.0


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
                    "leg_idx": 2,
                    "action": "uphill",
                    "yaw_deg": -90.0,
                    "target_yaw_deg": -90.0,
                    "fwd_counts": [9_000_000, 9_000_000, 9_000_000.0],
                    "target_counts": 18_000_000,
                    "tof_mm": {"tof2": 80, "tof3": 120, "tof4": 95},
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
        assert t["task"]["state"] == "IDLE"
        assert t["diagnostics"]["state"] == "OK"

        # 3. Coverage status v63r2 and v63r3
        for rev in ("v63r2", "v63r3"):
            code, st = _http_json(port, "GET", f"/api/v1/multisensor/area-coverage-{rev}/status")
            assert code == 200
            assert st["ok"] is True
            assert st["is_this_version"] is True
            assert st["recipe"]["distance_reference"]["board_id"] == "aio3576q-testboard"
            assert st["square_job"]["active"] is False
            assert st["square_job"]["state"] == "IDLE"

        # 4. Plan 3.0 x 2.0 vertical route
        code, plan_res = _http_json(
            port,
            "POST",
            "/api/v1/multisensor/area-coverage-v63r2/coverage-plan",
            {"length_m": 2.0, "width_m": 3.0, "downhill_scale": 0.4},
        )
        assert code == 200
        plan = plan_res["plan"]
        assert len(plan["plan_id"]) == 64
        assert plan["rows"] == 6
        assert plan["length_m"] == 2.0
        assert plan["width_m"] == 3.0
        vp = plan["vertical_params"]
        assert vp["uphill_scale"] == 0.9
        assert vp["downhill_scale"] == 0.4
        assert vp["x_uphill_wheel_ratio"] == 0.99
        assert vp["x_uphill_yaw_bias_deg"] == 0.0
        assert vp["cruise_code"] == 14
        assert vp["slow_code"] == 13
        assert vp["downhill_code"] == 13
        assert vp["turn_code"] == 13
        assert plan["segments"][-1]["kind"] == "reverse_to_dock"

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

        # 6. Running progress mapped from JSONL
        code, live_st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r3/status")
        assert code == 200
        assert live_st["square_job"]["active"] is True
        assert live_st["square_job"]["state"] == "RUNNING"
        prog = live_st["square_job"]["progress"]
        assert prog["kind"] == "uphill"
        assert prog["vertical_pos"]["x_m"] == -0.5
        assert prog["vertical_pos"]["y_m"] == 1.0
        assert live_st["tof"]["distances_mm"] == {"2": 80, "3": 120, "4": 95}

        code, ls = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/live-state")
        assert code == 200
        assert ls["pose"]["x"] == -0.5 and ls["pose"]["y"] == 1.0
        assert len(ls["points"]) == 1 and ls["points"][0]["seq"] == 1
        code, ls_after = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/live-state?after=1")
        assert code == 200 and ls_after["points"] == []
        code, scan = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/local-scan")
        assert code == 200 and scan["state"] == "NO_LOCAL_RETURNS"

        # 7. Return endpoint includes return_requested=True and stops cleanly
        code, ret = _http_json(port, "POST", "/api/v1/multisensor/area-coverage-v63r2/return", {})
        assert code == 200 and ret["return_requested"] is True
        assert stopped_calls["count"] == 1
        assert (tmp_path / "stop_flag").exists()

        code, after_st = _http_json(port, "GET", "/api/v1/multisensor/area-coverage-v63r2/status")
        assert code == 200 and after_st["square_job"]["active"] is False
        assert after_st["square_job"]["state"] == "STOPPED"

        # 8. E-Stop latches and Reset clears cleanly
        code, estop = _http_json(port, "POST", "/api/v1/safety/estop", {})
        assert code == 200 and estop["ok"] is True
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
