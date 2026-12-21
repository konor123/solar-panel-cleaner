import json
from types import SimpleNamespace

import pytest

from spc_control import vertical_runner as vr


class RollerSerial:
    def __init__(self):
        self.writes = []
        self.rx = bytearray()
        self.reply = b"PPM: 10\xb5\xb5 (CCR=16)\r\nRX flag, len=2, cmd=0x65\r\n"
        self.off_reply = b"BDC Enable: 0\r\nRX flag, len=2, cmd=0x64\r\n"
        self.fail_payload = None

    def write(self, frame):
        self.writes.append(frame)
        payload = frame[3:-3]
        if payload == self.fail_payload:
            raise OSError("write failed")
        if payload == b"\x65\x0a":
            self.rx.extend(self.reply)
        elif payload == b"\x64\x00":
            self.rx.extend(self.off_reply)
        return len(frame)

    def reset_input_buffer(self):
        self.rx.clear()

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        chunk = bytes(self.rx[:n])
        del self.rx[:n]
        return chunk

    def flush(self):
        pass


@pytest.fixture
def serial_controller(monkeypatch):
    wire = RollerSerial()
    monkeypatch.setattr(vr, "serial", SimpleNamespace(Serial=lambda *a, **kw: wire))
    monkeypatch.setattr(vr.time, "sleep", lambda dt: None)
    ctrl = vr.AiCr02Controller(lock_path=None)
    ctrl.prepare_drive()
    return ctrl, wire


def test_roller_frames_and_intermediate_stop(serial_controller, capsys):
    ctrl, wire = serial_controller
    off = [bytes.fromhex(s) for s in ("a5 5a 02 65 00 fb 50 3c", "a5 5a 02 64 00 fa c0 3c")]
    assert wire.writes[:2] == off
    ctrl.set_tracks(0, 13, 0, 14)
    ctrl.start_roller()
    assert wire.writes[-2:] == [
        bytes.fromhex("a5 5a 02 64 01 3b 00 3c"),
        bytes.fromhex("a5 5a 02 65 0a 7b 57 3c"),
    ]
    count = len(wire.writes)
    ctrl.send_stop()
    ctrl.start_roller()
    assert wire.writes[count:] == [bytes.fromhex("a5 5a 01 61 c1 c8 3c")]
    assert ctrl._roller_running and ctrl._roller_stop_pending
    ctrl.send_stop(disable=True)
    assert [f[3:-3].hex() for f in wire.writes[-6:]] == ["61", "6500", "6400", "ff", "5200", "5500"]
    assert not ctrl._roller_running and not ctrl._roller_stop_pending
    assert "ROLLER_NOT_ACKNOWLEDGED" not in capsys.readouterr().out


@pytest.mark.parametrize("reply", [b"", b"PPM: 11\ncmd=0x65\n", b"PPM: 10\ncmd=0x64\n"])
def test_unconfirmed_roller_feedback_warns_and_allows_next_leg(serial_controller, reply, capsys):
    ctrl, wire = serial_controller
    ctrl.set_tracks(1, 13, 1, 13)
    wire.rx.extend(wire.reply)
    wire.reply = reply
    ctrl.start_roller()
    assert "WARN ROLLER_NOT_ACKNOWLEDGED:0x65" in capsys.readouterr().out
    ctrl.set_tracks(1, 14, 1, 14)
    wire.off_reply = b""
    ctrl.send_stop(stop_roller=True)
    assert "WARN ROLLER_NOT_ACKNOWLEDGED:0x64" in capsys.readouterr().out
    assert [f[3:-3].hex() for f in wire.writes[-3:]] == ["61", "6500", "6400"]
    ctrl.set_tracks(1, 13, 0, 13)
    assert [f[3:-3].hex() for f in wire.writes[-2:]] == ["5201", "5501"]


def test_failed_level_write_does_not_skip_power_cut_or_brake(serial_controller):
    ctrl, wire = serial_controller
    wire.fail_payload = b"\x65\x00"
    with pytest.raises(OSError, match="write failed"):
        ctrl.send_stop(disable=True)
    assert [f[3:-3].hex() for f in wire.writes[-6:]] == ["61", "6500", "6400", "ff", "5200", "5500"]


def make_runner(tmp_path, controller):
    now = [0.0]

    def tick(dt=.05):
        now[0] += dt
        return now[0]

    return vr.VerticalTrialRunner(
        controller, controller.imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        clock_fn=tick, sleep_fn=tick, settle_s=.05,
    )


def test_roller_runs_from_first_lane_through_turn_shift_and_reverse(tmp_path):
    class Trace(vr.MockAiCr02Controller):
        starts = 0

        def start_roller(self):
            assert self.roller_level == 0
            super().start_roller()
            self.starts += 1

        def send_stop(self, disable=False):
            levels.append(self.roller_level)
            super().send_stop(disable)
            assert self.roller_level == (0 if disable else levels[-1])

    levels = []
    ctrl = Trace(vr.MockImuReader())
    summary = make_runner(tmp_path, ctrl).run()
    assert summary["status"] == "COMPLETED"
    assert ctrl.starts == 1
    first = next(i for i, leg in enumerate(summary["legs"]) if leg["action"] == "uphill")
    expected_levels = []
    roller_on = False
    for i, leg in enumerate(summary["legs"]):
        if not leg["action"].startswith("turn_"):
            expected_levels.append(10 if roller_on else 0)
        if i == first:
            roller_on = True
        expected_levels.append(10 if roller_on else 0)
        if leg["action"] == "reverse_to_dock":
            roller_on = False
    expected_levels.append(0)
    assert levels == expected_levels
    active = set()
    with open(summary["files"]["jsonl"], encoding="utf-8") as f:
        for sample in map(json.loads, f):
            assert sample["roller_level_cmd"] == (10 if sample["leg_idx"] >= first else 0)
            if sample["roller_level_cmd"]:
                active.add(sample["action"])
    assert {"uphill", "downhill", "turn_for_reverse", "shift_lane", "reverse_to_dock"} <= active


@pytest.mark.parametrize("failure", ["stop", "exception", "edge"])
def test_cleaning_interruption_stops_roller_before_any_other_motion(tmp_path, failure):
    class Interrupted(vr.MockAiCr02Controller):
        started = False

        def start_roller(self):
            super().start_roller()
            self.started = True
            if failure == "exception":
                raise OSError("serial write failed")
            if failure == "stop":
                (tmp_path / "stop").touch()
            if failure == "edge":
                self.tof_values["tof4"] = 500
                self.tof_values["tof1"] = 120

        def send_stop(self, disable=False, *, stop_roller=None):
            before = self.roller_level
            super().send_stop(disable, stop_roller=stop_roller)
            if before and not self.roller_level:
                assert before == 10 and (disable or stop_roller is True)
                stopped.append(True)

    stopped = []
    ctrl = Interrupted(vr.MockImuReader(), counts_per_step=50_000)
    runner = make_runner(tmp_path, ctrl)
    runner._build_route = lambda: [vr.Leg("uphill", 0., 2., 180)]
    if failure == "exception":
        with pytest.raises(OSError, match="serial write failed"):
            runner.run()
    else:
        result = runner.run()
        assert stopped
        if failure == "edge":
            assert result["status"] == "COMPLETED"
            assert result["front_recoveries"][0]["status"] == "EARLY_FINISH"
            assert result["front_recoveries"][0]["tof4_ignored"] is True
        else:
            assert result["status"] == "ABORTED"
            assert result["abort_reason"].startswith("STOP_FILE")
    assert ctrl.started and stopped == [True]
    assert ctrl.roller_level == 0 and ctrl.stopped_cleanly


def test_resolved_cleaning_edge_pauses_roller_then_restarts_next_lane(tmp_path):
    class ClearOnReverse(vr.MockAiCr02Controller):
        starts = 0

        def start_roller(self):
            self.starts += 1
            super().start_roller()

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 1 and self.pos1 >= 80_000:
                self.tof_values["tof4"] = 500
            elif d1 == d2 == 0:
                assert self.roller_level == 0
                self.tof_values["tof4"] = 95
            super().set_tracks(d1, c1, d2, c2)

    ctrl = ClearOnReverse(vr.MockImuReader(), counts_per_step=40_000)
    runner = make_runner(tmp_path, ctrl)
    runner._build_route = lambda: [
        vr.Leg("uphill", 0., 2., 180),
        vr.Leg("downhill", 0., 0., 0),
    ]
    result = runner.run()
    assert result["status"] == "COMPLETED"
    assert result["front_recoveries"][0]["status"] == "EARLY_FINISH"
    assert ctrl.starts == 2
    assert ctrl.roller_level == 0 and ctrl.stopped_cleanly
