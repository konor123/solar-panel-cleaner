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


@pytest.mark.parametrize("bad,reason", [
    (None, "TOF_TIMEOUT:TOF4"), (65535, "TOF_INVALID:TOF4=65535"), (310, "TOF_EDGE:TOF4=310"),
])
def test_stopping_sample_recorded_without_side_queries(tmp_path, bad, reason):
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
    summary = runner.run()
    assert summary["abort_reason"] == reason and ctrl.stopped_cleanly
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


@pytest.mark.parametrize("bad,prefix", [(None, "TOF_TIMEOUT"), (65535, "TOF_INVALID"), (260, "TOF_EDGE")])
def test_departure_fault_before_arming(tmp_path, bad, prefix):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu)
    ctrl.tof_values["tof4"] = bad
    ctrl.prepare_drive = lambda: pytest.fail("armed with bad front reading")
    runner = VerticalTrialRunner(ctrl, imu, out_dir=tmp_path, stop_file=tmp_path/"stop", sleep_fn=lambda _: None)
    assert runner.run()["abort_reason"].startswith(prefix + ":TOF4")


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
