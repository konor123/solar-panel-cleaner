import http.client
import importlib.util
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from spc_control.run_video import CameraPreview, RecordingPreview
from spc_control.vertical_api import VerticalApiController, make_handler

JPEG = b"\xff\xd8camera\xff\xd9"


def test_recorded_preview_is_fresh_complete_and_job_specific(tmp_path):
    reader = CameraPreview(tmp_path)
    writer = RecordingPreview("job-a", tmp_path)
    now = time.monotonic()
    writer("front", JPEG, now)
    writer("front", b"partial", now + 0.01)
    writer("rear", JPEG, now - 1)
    assert reader.snapshot("front", "job-a") == JPEG
    assert reader.snapshot("front", "job-b") is None
    assert reader.snapshot("rear", "job-a") is None
    assert reader.snapshot("other", "job-a") is None
    writer("rear", b"partial", now)
    assert reader.snapshot("rear", "job-a") is None
    RecordingPreview("job-b", tmp_path / "missing")("front", JPEG, now)


def test_idle_stream_reuse_and_handoff(tmp_path, monkeypatch):
    ctrl = VerticalApiController(runs_dir=tmp_path, stop_file=tmp_path / "stop")
    ctrl.preview = CameraPreview(tmp_path)
    proc = Mock()
    proc.poll.return_value = None
    spawn = Mock(return_value=proc)
    monkeypatch.setattr("spc_control.run_video.camera_device", lambda side: Path("/dev/mock"))
    monkeypatch.setattr("spc_control.run_video.subprocess.Popen", spawn)
    (tmp_path / "front.jpg").write_bytes(JPEG)
    assert ctrl.camera_frame("front") is None
    (tmp_path / "front.jpg").write_bytes(JPEG)
    assert ctrl.camera_frame("front") == JPEG
    spawn.assert_called_once()

    def launch(*args):
        proc.kill.assert_called_once()
        proc.wait.assert_called_once()

    ctrl._launcher = launch
    ctrl._plans["a" * 64] = Mock()
    code, result = ctrl.start_job({"plan_id": "a" * 64})
    assert code == 200
    assert ctrl.camera_frame("front") is None
    RecordingPreview(result["job_id"], tmp_path)("front", JPEG, time.monotonic())
    assert ctrl.camera_frame("front") == JPEG
    spawn.assert_called_once()


@pytest.fixture
def feed(monkeypatch):
    path = Path(__file__).parents[1] / "dashboard" / "camera_feed.py"
    spec = importlib.util.spec_from_file_location("camera_feed", path)
    mod = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, "robot", SimpleNamespace(PORT=8091))
    spec.loader.exec_module(mod)
    return mod


def test_dashboard_receives_live_preview_without_vendor_metadata(feed, monkeypatch):
    ctrl = VerticalApiController()
    ctrl.camera_frame = Mock(side_effect=[JPEG, None])
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(ctrl, "http://127.0.0.1:1"))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        feed.robot.PORT = server.server_port
        metadata = Mock(return_value={"image_available": False})
        monkeypatch.setattr(feed, "_metadata", metadata)
        frame = feed.camera("127.0.0.1", "front")
        assert frame.data == JPEG and frame.via == "Wi-Fi"
        metadata.assert_not_called()
        assert isinstance(feed.camera("127.0.0.1", "rear"), feed.Unchanged)
        assert feed.camera("127.0.0.1", "../other") is None
        conn = http.client.HTTPConnection("127.0.0.1", server.server_port)
        conn.request("GET", "/api/v1/preview/other.jpg")
        assert conn.getresponse().status == 404
        conn.close()
        assert ctrl.camera_frame.call_count == 2
    finally:
        server.shutdown()
        server.server_close()


def test_usb_preview_and_vendor_fallback(feed, monkeypatch):
    usb = Mock(side_effect=[JPEG, b"", JPEG])
    monkeypatch.setattr(feed, "_usb", usb)
    monkeypatch.setattr(feed, "_metadata", lambda *_: {"image_available": True, "image_age_sec": 0.1})
    assert feed.camera("USB", "front").data == JPEG
    assert feed.camera("USB", "rear").data == JPEG
    usb.assert_called_with("rear", 8090, "camera")
