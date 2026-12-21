import io
import json
from pathlib import Path

import pytest

from spc_control.vertical_api import SerialTofKeeper
from spc_control.vertical_runner import (
    ACTIVE_TOFS, AiCr02Controller, AiCr02StreamParser, MockAiCr02Controller,
    MockImuReader, VerticalTrialRunner, encode_frame, tof_edge_triggered,
)


@pytest.mark.parametrize("raw,expected,result", [
    (b"TOF4: FAIL\n", 65535, "sensor_fail"),
    (encode_frame(b"\xff\xff"), 65535, "binary_invalid"),
    (b"TOF4: 95 mm\n" + encode_frame(b"\x00\x5f"), 95, "label"),
    (b"TOF4: 95 mm\n" + encode_frame(b"\x00\xfa"), 65535, "conflicting_distance"),
    (b"TOF2: 90 mm\n" + encode_frame(b"\x00\x5a"), 65535, "uncorrelated_frame"),
    (b"", None, "timeout"),
])
def test_tof_wire_diagnostics(raw, expected, result):
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl.tof_log = io.StringIO()
    rx = bytearray()

    class Serial:
        @property
        def in_waiting(self):
            return len(rx)

        def read(self, size):
            data = bytes(rx[:size])
            del rx[:size]
            return data

    ctrl._ser = Serial()
    ctrl._send = lambda payload, pace_s: rx.extend(b"RX flag, len=1, cmd=0x72\n" + raw)
    assert ctrl.query_tof("tof4", timeout_s=.015) == expected
    row = json.loads(ctrl.tof_log.getvalue())
    assert row["result"] == result and row["value_mm"] == expected
    assert row["ack"] and row["elapsed_ms"] > 0
    assert bytes.fromhex(row["rx_hex"]).endswith(raw)
    assert row["tx_hex"] == encode_frame(b"\x72").hex()


def test_side_stop_only_and_idle_recovery(monkeypatch):
    events = []
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl._drain_into_parser = lambda wait: []
    ctrl._send = lambda payload, **kw: events.append(payload)
    ctrl.close = lambda: None
    ctrl.query_tof = lambda channel, **kw: events.append(channel) or (115 if channel == "tof1" else None)
    monkeypatch.setattr("spc_control.vertical_api.AiCr02Controller", lambda **kw: ctrl)
    keeper = SerialTofKeeper(lock_path=None)
    monkeypatch.setattr(keeper._stop, "wait", lambda dt: False)
    assert not keeper._probe_once(force_enable=True)
    assert not keeper._probe_once(force_enable=False)
    assert events[:2] == [b"\x21", b"\x31"]
    assert [x for x in events if isinstance(x, str)] == ["tof4", "tof4", "tof4"]
    assert {x[0] for x in events[2:] if isinstance(x, bytes)} == {0x11, 0x40, 0x42}


@pytest.mark.parametrize("bad", [None, 65535, 310])
def test_retry_front_without_side_queries(tmp_path, bad):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=10000)
    now = [0.]
    queries = []

    def query(channel, **kw):
        queries.append(channel)
        return ctrl.tof_values[channel] if len(queries) <= 2 else bad

    ctrl.query_tof = query
    runner = VerticalTrialRunner(
        ctrl, imu, out_dir=tmp_path, stop_file=tmp_path/"stop", clock_fn=lambda: now[0],
        sleep_fn=lambda delay: now.__setitem__(0, now[0]+delay), tof_edge_hold_s=0.,
    )
    runner_leg = runner._build_route()[0]
    runner._build_route = lambda: [runner_leg]
    summary = runner.run()
    assert ctrl.stopped_cleanly
    assert queries[:4] == ["tof4"] * 4
    if bad != 310:
        assert summary["status"] == "COMPLETED" and summary["tof_invalid_count"] > 0
        return
    reason = "TOF_EDGE:TOF4=310"
    assert summary["abort_reason"] == reason
    assert set(queries) == set(ACTIVE_TOFS)
    lines = Path(summary["files"]["jsonl"]).read_text().splitlines()
    assert json.loads(lines[-1])["abort_reason"] == reason
    assert json.loads(lines[-1])["tof_mm"] == {"tof4": bad}


def test_interleaved_missing_sensor_cannot_extend_guard():
    counts, since = {}, {}

    def check(t, sample):
        return tof_edge_triggered(sample, 175, counts, 3, first_trigger_s=since, now_s=t, hold_s=2.)

    assert check(0, {"tof2": None}) is None
    assert check(.5, {"tof4": 90}) is None
    assert check(1, {"tof2": None}) is None
    assert check(2, {"tof2": None}) == "TOF_TIMEOUT:TOF2"


@pytest.mark.parametrize("first,last,blocked", [
    (None, 260, False), (0, 0, False), (65535, 65535, False), (8190, 8191, False),
    (260, 90, False), (260, None, False), (260, 250, True),
])
def test_departure_requires_consecutive_finite_edges(tmp_path, first, last, blocked):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu)
    samples = iter((first, last))
    ctrl.query_tof = lambda *a, **kw: next(samples)
    armed = []
    ctrl.prepare_drive = lambda: armed.append(True)
    runner = VerticalTrialRunner(ctrl, imu, out_dir=tmp_path, stop_file=tmp_path/"stop", sleep_fn=lambda _: None)
    runner._build_route = lambda: []
    summary = runner.run()
    assert bool(armed) != blocked
    if blocked:
        assert summary["abort_reason"] == "TOF_EDGE:TOF4=250"
    elif first in (None, 0, 65535, 8190) or last is None:
        assert "tof_warning" in summary["preflight"]


@pytest.mark.parametrize("first,last,edge,refreshed,stopped", [
    (None, 400, None, 1, False),
    (65535, 90, None, 1, False),
    (400, 0, None, 0, True),
    (400, 90, None, 0, True),
    (400, 401, "TOF_EDGE:TOF4=401", 0, True),
])
def test_front_confirmation_refreshes_tracks(tmp_path, first, last, edge, refreshed, stopped):
    ctrl = MockAiCr02Controller(MockImuReader())
    samples = iter((first, last))
    ctrl.query_tof = lambda channel: next(samples)
    ctrl.set_tracks(1, 13, 1, 13)
    runner = VerticalTrialRunner(ctrl, ctrl.imu, out_dir=tmp_path, stop_file=tmp_path/"stop")
    assert runner._sample_front() == (last, edge)
    assert ctrl.refresh_count == refreshed
    assert ctrl.enabled is True
    assert (ctrl.m1_code == 0 and ctrl.m2_code == 0) is stopped


def test_clear_text_discards_partial_ascii_preserving_binary():
    parser = AiCr02StreamParser(capture_text=True)
    packet = encode_frame(b"\x01\x02")
    parser.feed(b"cmd=0x66\nTOF4: 9" + packet[:4])
    parser.clear_text()
    frames = parser.feed(packet[4:] + b"5 mm\n")
    assert list(parser.text_lines) == ["5 mm"]
    assert frames[0].payload == b"\x01\x02"


def test_rear_stop_start_require_fresh_matching_ack():
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl._drain_into_parser = lambda wait: []
    writes = []

    def send(payload, **kw):
        writes.append(payload)
        ctrl._parser.feed(f"RX flag, len=1, cmd=0x{payload[0]:02X}\r\n".encode())

    ctrl._send = send
    assert ctrl.stop_rear_tof()
    assert ctrl.enable_tofs(channels=("tof1",))
    assert writes == [b"\x11", b"\x10\x00", b"\x12"]
    ctrl._send = lambda *a, **kw: ctrl._parser.feed(b"cmd=0x42\r\n")
    assert not ctrl.stop_rear_tof()
    assert not ctrl.enable_tofs(channels=("tof1",))
