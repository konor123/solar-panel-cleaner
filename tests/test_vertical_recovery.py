import io
import json
from dataclasses import replace
from pathlib import Path

import pytest

from spc_control import vertical_runner as vr


class EdgePlant(vr.MockAiCr02Controller):
    def __init__(self, stop, failure=None):
        super().__init__(vr.MockImuReader(), counts_per_step=20_000)
        self.now = 0.
        self.stop = stop
        self.failure = failure
        self.motion = []
        self.reversals = 0
        self.starts = 0
        self.edge = False
        self.detected_at = None
        self.rear_on = False

    def enable_tofs(self, mode=0, channels=("tof4",)):
        assert self.m1_code == self.m2_code == 0
        self.rear_on = True
        return self.failure != "start_ack"

    def stop_rear_tof(self):
        self.rear_on = False
        return not (self.reversals and self.failure == "stop_ack")

    def start_roller(self):
        self.starts += 1
        super().start_roller()

    def query_tof(self, ch_name, timeout_s=.22):
        if ch_name == "tof1":
            assert self.rear_on and self.m1_code == self.m2_code == 0
            if self.failure == "stop":
                self.stop.touch()
            return {"blocked": 140, "no_range": 8190, "timeout": None}.get(self.failure, 650)
        if ch_name == "tof4" and self.edge and self.failure == "surface" and self.m1_code == 0:
            self.failure = None
            return None
        if ch_name == "tof4" and self.edge:
            if self.detected_at is None:
                self.detected_at = len(self.motion)
            return 919
        return super().query_tof(ch_name, timeout_s)

    def query_driver(self, bus_cmd, timeout_s=.45):
        sample = super().query_driver(bus_cmd, timeout_s)
        if self.edge and self.failure == "ack":
            self.failure = None
            return replace(sample, ack=False)
        if self.edge and self.failure == "rolling":
            return replace(sample, speed_erpm=40)
        return sample

    def set_tracks(self, d1, c1, d2, c2):
        assert not self.stop.exists()
        self.motion.append((d1, d2))
        if d1 == d2 == 0:
            assert self.rear_on and c1 == c2 == vr.MIN_DRIVE_CODE
            self.reversals += 1
            self.edge = self.failure == "persistent"
            if self.failure == "mid_stop":
                self.stop.touch()
            if self.failure == "overrun":
                self.pos1 -= 70000
                self.pos2 += 70000
            if self.failure == "stalled":
                return
        else:
            assert not self.rear_on
            if d1 != d2 and self.roller_level:
                self.edge = False
            elif len(self.motion) == 4 or (self.failure == "repeated" and self.reversals):
                self.edge = True
        super().set_tracks(d1, c1, d2, c2)


def run_edge(tmp_path, turn=False, failure=None):
    ctrl = EdgePlant(tmp_path / "stop", failure)
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    first = vr.Leg("turn_across", 0., 0., 270, turn_deg=90) if turn else vr.Leg("uphill", 0., .6, 180)
    runner._build_route = lambda: [first, vr.Leg("turn_into_lane", 0., .6, 90, turn_deg=-90)]
    result = runner.run()
    assert ctrl.stopped_cleanly and not ctrl.rear_on
    assert ctrl.roller_level == ctrl.m1_code == ctrl.m2_code == 0
    return ctrl, result


@pytest.mark.parametrize("turn", [False, True])
def test_edge_stops_retreats_and_finishes_same_leg_once(tmp_path, turn):
    ctrl, summary = run_edge(tmp_path, turn)
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 2
    assert [r["leg_idx"] for r in summary["legs"]] == [0, 1]
    recovery, = summary["front_recoveries"]
    assert recovery["status"] == "RESUMED" and recovery["reverse_counts"] == [15000, 15000]
    assert recovery["end_s"] - recovery["start_s"] >= 2.
    assert ctrl.reversals == 1
    i = ctrl.detected_at
    assert ctrl.motion[i-1] == ctrl.motion[i+1] and ctrl.motion[i] == (0, 0)
    assert ctrl.starts == (0 if turn else 1)
    first = summary["legs"][0]
    if turn:
        assert first["yaw_end_deg"] == pytest.approx(90, abs=2.5)
    else:
        assert first["target_counts"] == 540000
        assert 54 <= first["enc_dist_avg_cm"] < 59
    samples = [json.loads(line) for line in Path(summary["files"]["jsonl"]).read_text().splitlines()]
    pulse, = [s for s in samples if s["action"] == "front_retreat"]
    assert pulse["leg_idx"] == 0 and pulse["roller_level_cmd"] == (0 if turn else 10)


@pytest.mark.parametrize("failure,pulses", [
    ("rolling", 0), ("stop", 0), ("stalled", 1), ("mid_stop", 1), ("overrun", 1),
])
def test_unsafe_motion_or_stop_never_pivots_or_retries(tmp_path, failure, pulses):
    ctrl, summary = run_edge(tmp_path, failure=failure)
    assert summary["status"] == "ABORTED" and summary["legs_completed"] == 0
    assert summary["abort_reason"].startswith("RETREAT_")
    assert not summary["safe_stop_align_x"]["attempted"]
    assert ctrl.reversals == pulses and all(a == b for a, b in ctrl.motion)
    assert len(ctrl.motion) == ctrl.detected_at + pulses


@pytest.mark.parametrize("failure,warning", [
    ("start_ack", "RETREAT_REAR_START_FAILED"), ("no_range", "RETREAT_REAR_OPEN"),
    ("timeout", "RETREAT_REAR_UNVERIFIED"), ("stop_ack", "RETREAT_REAR_STOP_FAILED"),
    ("ack", None), ("surface", None),
])
def test_recovery_retries_and_warns(tmp_path, failure, warning):
    ctrl, result = run_edge(tmp_path, failure=failure)
    assert result["status"] == "COMPLETED" and ctrl.reversals == 1
    event, = result["front_recoveries"]
    assert event["status"] == "RESUMED"
    if warning:
        assert warning in event["warnings"]


@pytest.mark.parametrize("failure,pulses", [("blocked", 0), ("repeated", 1), ("persistent", 3)])
def test_unresolved_cleaning_edge_finishes_and_turns(tmp_path, failure, pulses):
    ctrl, result = run_edge(tmp_path, failure=failure)
    assert result["status"] == "COMPLETED" and result["legs_completed"] == 2
    assert result["front_recoveries"][-1]["status"] == "EARLY_FINISH"
    assert ctrl.reversals == pulses and any(a != b for a, b in ctrl.motion)


def test_unresolved_turn_edge_cannot_skip_turn(tmp_path):
    _, result = run_edge(tmp_path, turn=True, failure="blocked")
    assert result["status"] == "ABORTED" and result["abort_reason"] == "RETREAT_REAR_OBSTACLE"


@pytest.mark.parametrize("mm", [None, 0, 8190, 8191, 65535])
def test_bad_front_feedback_never_authorizes_retreat(mm):
    reason = vr.front_hazard({"tof4": mm}, 175)
    assert reason.startswith(("TOF_TIMEOUT:", "TOF_INVALID:"))
    assert not vr.should_align_x_on_abort(reason)


@pytest.mark.parametrize("yaw,rate,expected", [(3., 0., (13, 14)), (-3., 0., (14, 13)),
                                               (0., 9., (13, 14)), (0., -9., (14, 13))])
def test_shift_corrects_heading_and_rate_before_ratio(tmp_path, yaw, rate, expected):
    imu = vr.MockImuReader()
    ctrl = vr.MockAiCr02Controller(imu, counts_per_step=20_000)
    runner = vr.VerticalTrialRunner(ctrl, imu, counts_per_meter=1_000_000, stop_file=tmp_path / "stop",
                                    sleep_fn=lambda _: None, vision_lane_mode="off")
    imu.yaw_deg, imu.gyro_z_dps = yaw, rate
    log = io.StringIO()
    runner._execute_straight_leg(4, vr.Leg("shift_lane", -.5, 0, 180), 0., (0., 0.), 0., log)
    first = json.loads(log.getvalue().splitlines()[0])
    assert tuple(first["cmd"][1::2]) == expected


def test_shift_accounts_for_measured_coast_without_changing_target(tmp_path):
    class Coasting(vr.MockAiCr02Controller):
        def set_tracks(self, d1, c1, d2, c2):
            self.pos1 += 5000
            self.pos2 -= 5000

        def send_stop(self, disable=False):
            self.pos1 += 30000
            self.pos2 -= 30000
            super().send_stop(disable)

    ctrl = Coasting(vr.MockImuReader())
    runner = vr.VerticalTrialRunner(ctrl, ctrl.imu, counts_per_meter=1_000_000,
                                    stop_file=tmp_path / "stop", sleep_fn=lambda _: None)
    def shift():
        row, status, _ = runner._execute_straight_leg(
            4, vr.Leg("shift_lane", -.5, 0, 180), 0., (0., 0.), 0., io.StringIO(),
        )
        assert status == "OK" and row["target_counts"] == 350000
        return abs(row["enc_dist_avg_cm"] - 35.)
    initial = shift()
    assert shift() < initial


@pytest.mark.parametrize("mode,reason", [
    ("restored", None),
    ("persistent", "DOCK_REAR_RANGE_UNAVAILABLE"),
    ("stop_ack", "DOCK_REAR_STOP_FAILED"),
    ("start_ack", "DOCK_REAR_START_FAILED"),
    ("rolling", "DOCK_REAR_TRANSITION_UNVERIFIED"),
    ("fault", "DRIVER_FAULT:m1=7"),
])
def test_rear_sentinel_restart_once_while_stopped(tmp_path, mode, reason):
    events = []

    class Rear(vr.MockAiCr02Controller):
        def stop_rear_tof(self):
            events.append("stop")
            return mode != "stop_ack"

        def enable_tofs(self, mode=0, channels=vr.ACTIVE_TOFS):
            assert channels == ("tof1",) and self.m1_code == self.m2_code == 0
            events.append("start")
            return super().enable_tofs(mode, channels) and allow_start

        def query_driver(self, bus_cmd, timeout_s=.45):
            sample = super().query_driver(bus_cmd, timeout_s)
            if mode == "fault":
                return replace(sample, fault=7)
            return replace(sample, speed_erpm=1) if mode == "rolling" else sample

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1" and (not self.enable_tof_calls or mode == "persistent"):
                return 8190
            return super().query_tof(ch_name, timeout_s)

    allow_start = mode != "start_ack"
    ctrl = Rear(vr.MockImuReader())
    now = [0.]
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), clock_fn=lambda: now[0],
    )
    positions, error = runner._verify_dock_transition()
    assert error == reason and positions == ((0, 0) if reason is None else None)
    assert events == ([] if mode in ("rolling", "fault") else ["stop"] if mode == "stop_ack" else ["stop", "start"])
    assert runner._dock_stats["tof1_sentinel_count"] >= 3
    assert not ctrl.enabled
