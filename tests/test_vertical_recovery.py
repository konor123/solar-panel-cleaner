import io
import json
from dataclasses import replace
from pathlib import Path

import pytest

from spc_control import vertical_runner as vr


class EdgePlant(vr.MockAiCr02Controller):
    def __init__(self, stop, failure=None, *, turn=False, action="uphill"):
        super().__init__(vr.MockImuReader(), counts_per_step=20_000)
        self.now = 0.
        self.stop = stop
        self.failure = failure
        self.turn = turn
        self.action = action
        self.motion = []
        self.reverse_cmds = []
        self.stop_calls = []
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

    def send_stop(self, disable=False, *, stop_roller=None):
        self.stop_calls.append((disable, stop_roller))
        super().send_stop(disable, stop_roller=stop_roller)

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
            elif not self.turn and self.failure == "stop":
                self.stop.touch()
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
            if self.turn:
                assert self.rear_on
            else:
                assert not self.rear_on
            assert self.roller_level == 0
            self.reverse_cmds.append((c1, c2))
            self.reversals += 1
            if self.failure == "mid_stop":
                self.stop.touch()
            if self.failure == "escalate" and c1 == vr.MIN_DRIVE_CODE and self.edge:
                return
            if self.failure == "stalled":
                return
            if self.failure != "persistent":
                self.edge = False
        else:
            assert not self.rear_on
            if d1 != d2 and self.roller_level:
                self.edge = False
            elif len(self.motion) == 4 or (self.failure == "repeated" and self.reversals):
                self.edge = True
        super().set_tracks(d1, c1, d2, c2)


def run_edge(tmp_path, turn=False, failure=None, action="uphill"):
    ctrl = EdgePlant(tmp_path / "stop", failure, turn=turn, action=action)
    if action == "downhill":
        ctrl.imu.yaw_deg = 90.0
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    if turn:
        first = vr.Leg("turn_across", 0., 0., 270, turn_deg=90)
        second = vr.Leg("turn_into_lane", 0., .6, 90, turn_deg=-90)
    elif action == "downhill":
        first = vr.Leg("downhill", 0., 0., 90)
        prev = (0., 1.5)
        runner._build_route = lambda: [first]
        # Execute directly with prev_xy so downhill moves 1.5m
        log = io.StringIO()
        row, status, reason = runner._execute_straight_leg(0, first, 90., prev, 0., log)
        return ctrl, {"status": "COMPLETED" if status == "OK" else "ABORTED", "abort_reason": reason,
                      "legs": [row], "front_recoveries": runner._recoveries,
                      "jsonl_lines": log.getvalue().splitlines()}
    else:
        first = vr.Leg("uphill", 0., .6, 180)
        second = vr.Leg("turn_into_lane", 0., .6, 90, turn_deg=-90)
    runner._build_route = lambda: [first, second]
    result = runner.run()
    assert ctrl.stopped_cleanly and not ctrl.rear_on
    assert ctrl.roller_level == ctrl.m1_code == ctrl.m2_code == 0
    return ctrl, result


@pytest.mark.parametrize("turn", [False, True])
def test_edge_stops_retreats_and_finishes_cleaning_or_resumes_turn(tmp_path, turn):
    ctrl, summary = run_edge(tmp_path, turn)
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 2
    assert [r["leg_idx"] for r in summary["legs"]] == [0, 1]
    recovery, = summary["front_recoveries"]
    assert recovery["status"] == ("RESUMED" if turn else "EARLY_FINISH")
    assert recovery["end_s"] - recovery["start_s"] < 2.0
    assert ctrl.reversals >= 1
    assert (False, True) in ctrl.stop_calls
    if not turn:
        assert recovery["rear_check"] == "skipped_traversed_path"
        assert ctrl.motion[ctrl.detected_at] == (0, 0)
        assert (1, 1) not in ctrl.motion[ctrl.detected_at:]
        assert ctrl.starts == 1
    else:
        assert summary["legs"][0]["yaw_end_deg"] == pytest.approx(90, abs=2.5)
        assert ctrl.starts == 0
    samples = [json.loads(line) for line in Path(summary["files"]["jsonl"]).read_text().splitlines()]
    pulses = [s for s in samples if s["action"] == "front_retreat"]
    assert pulses and all(p["leg_idx"] == 0 and p["roller_level_cmd"] == 0 for p in pulses)


def test_rolling_driver_does_not_block_retreat(tmp_path):
    ctrl, summary = run_edge(tmp_path, failure="rolling")
    assert summary["status"] == "COMPLETED"
    assert summary["front_recoveries"][0]["status"] == "EARLY_FINISH"
    assert ctrl.reversals >= 1


def test_downhill_stall_escalates_once_then_drops_back(tmp_path):
    ctrl, summary = run_edge(tmp_path, action="downhill", failure="escalate")
    assert summary["status"] == "COMPLETED"
    event, = summary["front_recoveries"]
    assert event["status"] == "EARLY_FINISH"
    assert event["escalated_code"] == 14
    assert (14, 14) in ctrl.reverse_cmds
    assert ctrl.reverse_cmds[-1] == (13, 13)


@pytest.mark.parametrize("failure", ["stop", "mid_stop", "stalled"])
def test_unresolved_or_unsafe_edge_aborts_without_pivot_or_false_ok(tmp_path, failure):
    ctrl, summary = run_edge(tmp_path, failure=failure)
    assert summary["status"] == "ABORTED" and summary["legs_completed"] == 0
    assert not summary["safe_stop_align_x"]["attempted"]
    assert all(a == b for a, b in ctrl.motion)
    if failure == "stalled":
        assert summary["abort_reason"] == "RETREAT_TIMEOUT"
    else:
        assert "STOP_FILE" in summary["abort_reason"]


@pytest.mark.parametrize("failure,warning", [
    ("start_ack", "RETREAT_REAR_START_FAILED"), ("no_range", "RETREAT_REAR_OPEN"),
    ("timeout", "RETREAT_REAR_UNVERIFIED"), ("stop_ack", "RETREAT_REAR_STOP_FAILED"),
])
def test_turn_recovery_warns_and_resumes(tmp_path, failure, warning):
    ctrl, result = run_edge(tmp_path, turn=True, failure=failure)
    assert result["status"] == "COMPLETED" and ctrl.reversals >= 1
    event, = result["front_recoveries"]
    assert event["status"] == "RESUMED"
    assert warning in event["warnings"]


def test_unresolved_turn_edge_warns_and_resumes_past_rear_obstacle(tmp_path):
    ctrl, result = run_edge(tmp_path, turn=True, failure="blocked")
    assert result["status"] == "COMPLETED" and ctrl.reversals >= 1
    event, = result["front_recoveries"]
    assert event["status"] == "RESUMED"
    assert "RETREAT_REAR_OBSTACLE" in event["warnings"]


@pytest.mark.parametrize("mm", [None, 0, 65535])
def test_bad_front_feedback_never_authorizes_retreat(mm):
    reason = vr.front_hazard({"tof4": mm}, 175)
    assert reason.startswith(("TOF_TIMEOUT:", "TOF_INVALID:"))
    assert not vr.should_align_x_on_abort(reason)


@pytest.mark.parametrize("yaw,rate,expected", [(3., 0., (13, 14)), (-3., 0., (14, 13)),
                                               (0., 9., (13, 14)), (0., -9., (14, 13))])
def test_shift_corrects_heading_and_rate_before_ratio(tmp_path, yaw, rate, expected):
    class HoldGyroCtrl(vr.MockAiCr02Controller):
        def send_stop(self, disable=False, *, stop_roller=None):
            saved_rate = self.imu.gyro_z_dps
            super().send_stop(disable=disable, stop_roller=stop_roller)
            if not disable:
                self.imu.gyro_z_dps = saved_rate

    imu = vr.MockImuReader()
    ctrl = HoldGyroCtrl(imu, counts_per_step=20_000)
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
    runner = vr.VerticalTrialRunner(ctrl, ctrl.imu, counts_per_meter=1_000_000, horizontal_scale=0.78,
                                    stop_file=tmp_path / "stop", sleep_fn=lambda _: None)
    def shift():
        row, status, _ = runner._execute_straight_leg(
            4, vr.Leg("shift_lane", -.5, 0, 180), 0., (0., 0.), 0., io.StringIO(),
        )
        assert status == "OK" and row["target_counts"] == 390000
        return abs(row["enc_dist_avg_cm"] - 39.0)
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


def test_downhill_turn_recovery_skips_tof1_and_escalates_to_14(tmp_path):
    class DownhillTurnPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="turn_across")
            self.imu.yaw_deg = 85.0
            self.imu.acc_mps2 = (-4.0, 0.0, 8.9)
            self.imu.calibrate = lambda _duration_s=0.6: (0.01, 0.02, 120)
            self.slipped = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            raise AssertionError("ToF1 must not be enabled for downhill-facing turn recovery")

        def set_tracks(self, d1, c1, d2, c2):
            assert not self.stop.exists()
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                assert not self.rear_on
                assert self.roller_level == 0
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                if c1 == vr.MIN_DRIVE_CODE and not self.slipped:
                    self.slipped = True
                    # Simulate 2 cm downhill slip while commanded reverse at code 13.
                    self.pos1 += 20_000
                    self.pos2 -= 20_000
                    return
                if c1 == vr.MIN_DRIVE_CODE + 1:
                    self.edge = False
            else:
                assert not self.rear_on
                if len(self.motion) == 4:
                    self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = DownhillTurnPlant(tmp_path / "stop")
    assert ctrl.imu.snapshot().acc_mps2[0] <= vr.RETREAT_DOWNHILL_ACC_X_THRESHOLD
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    first = vr.Leg("turn_across", 0.0, 0.0, 0.0, turn_deg=-90)
    second = vr.Leg("shift_lane", -0.5, 0.0, 0.0)
    runner._build_route = lambda: [first, second]
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    event, = summary["front_recoveries"]
    assert event["status"] == "RESUMED"
    assert event["rear_check"] == "skipped_downhill_slope"
    assert event["escalated_code"] == 14
    assert (14, 14) in ctrl.reverse_cmds
    assert ctrl.reverse_cmds[-1] == (13, 13)
    assert not ctrl.rear_on


def test_cleaning_straight_retreat_reverses_30cm_ignoring_tof4(tmp_path):
    class LongDownhillPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="downhill")
            self.imu.yaw_deg = 90.0
            self.in_retreat = False
            self.tof4_during_retreat = 0

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof4" and self.in_retreat:
                self.tof4_during_retreat += 1
            return super().query_tof(ch_name, timeout_s)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.in_retreat = True
                assert not self.rear_on
                assert self.roller_level == 0
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                # Keep ToF4 > 175 throughout retreat to prove it is ignored.
            else:
                if self.in_retreat and d1 != d2:
                    self.in_retreat = False
                    self.edge = False
                elif self.pos1 >= 500_000:
                    self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = LongDownhillPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    first = vr.Leg("downhill", 0.0, 0.0, 90.0)
    second = vr.Leg("turn_across", 0.0, 0.0, 0.0, turn_deg=-90.0)
    log = io.StringIO()
    row0, st0, r0 = runner._execute_straight_leg(0, first, 90.0, (0.0, 2.5), 0.0, log)
    assert st0 == "OK" and r0 is None
    row1, st1, r1 = runner._execute_turn_leg(1, second, 0.0, 0.0, log)
    assert st1 == "OK" and r1 is None
    event, = runner._recoveries
    assert event["status"] == "EARLY_FINISH"
    assert event["tof4_ignored"] is True
    assert event["max_reverse_counts"] == 200_000
    assert min(event["reverse_counts"]) >= 200_000
    assert ctrl.tof4_during_retreat == 0
    assert row0["status"] == "OK"
    assert row1["action"] == "turn_across" and row1["status"] == "OK"


def test_uphill_inertia_overshoot_completes_without_retreat_stalled(tmp_path):
    class InertiaUphillPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="uphill")
            self.imu.yaw_deg = -90.0
            self.rev_calls = 0

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.rev_calls += 1
                self.reversals += 1
                # Simulate >2.5 s uphill inertia overshoot (-5.6 cm) before climbing back.
                if self.rev_calls <= 36:
                    self.pos1 += 1500
                    self.pos2 -= 1500
                    return
                self.pos1 -= 30_000
                self.pos2 += 30_000
                return
            if self.pos1 >= 500_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = InertiaUphillPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    row, status, reason = runner._execute_straight_leg(
        0, vr.Leg("uphill", 0.0, 2.5, 180.0), -90.0, (0.0, 0.0), 0.0, io.StringIO()
    )
    assert status == "OK" and reason is None
    assert row["status"] == "OK"
    event, = runner._recoveries
    assert event["status"] == "EARLY_FINISH"
    assert event["end_s"] - event["start_s"] > 2.5
    assert min(event["reverse_counts"]) >= 200_000


def test_downhill_retreat_re_escalates_and_holds_code_14_if_code_13_stalls_after_dropback(tmp_path):
    class ReEscalateDownhillPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="downhill")
            self.imu.yaw_deg = 90.0
            self.imu.acc_mps2 = (-3.35, 0.0, 9.20)
            self.slipped = False

        def set_tracks(self, d1, c1, d2, c2):
            assert not self.stop.exists()
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                assert not self.rear_on
                assert self.roller_level == 0
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                if c1 == vr.MIN_DRIVE_CODE and not self.slipped:
                    self.slipped = True
                    # Initial -1.5 cm downhill slip at code 13 triggers first escalation to 14.
                    self.pos1 += 15_000
                    self.pos2 -= 15_000
                    return
                if c1 >= vr.MIN_DRIVE_CODE + 1:
                    self.edge = False
                    self.pos1 -= 30_000
                    self.pos2 += 30_000
                # After dropback to code 13, simulate zero progress until re-escalation.
                return
            if self.pos1 >= 600_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = ReEscalateDownhillPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    first = vr.Leg("downhill", 0.0, -2.0, 180)
    second = vr.Leg("turn_across", 0.0, -2.0, 90, turn_deg=-90)
    runner._build_route = lambda: [first, second]
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    event, = summary["front_recoveries"]
    assert event["status"] == "EARLY_FINISH"
    assert event["escalated_code"] == 14
    assert event["escalations"] == 2
    assert ctrl.reverse_cmds[-1] == (14, 14)
    assert min(event["reverse_counts"]) >= 200_000


@pytest.mark.parametrize("drift_deg,expect_warn", [(9.0, False), (16.0, True)])
def test_retreat_heading_warns_above_15deg_without_aborting(tmp_path, drift_deg, expect_warn):
    class DriftPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="uphill")
            self.imu.yaw_deg = -90.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 0:
                self.imu.yaw_deg = vr.wrap_deg(-90.0 + drift_deg)
                self.pos1 -= 30_000
                self.pos2 += 30_000
                return
            if self.pos1 >= 500_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = DriftPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    _, status, reason = runner._execute_straight_leg(
        0, vr.Leg("uphill", 0.0, 2.5, 90), -90.0, (0.0, 0.0), 0.0, io.StringIO()
    )
    event, = runner._recoveries
    assert status == "OK" and reason is None
    assert event["status"] == "EARLY_FINISH"
    if expect_warn:
        assert "RETREAT_HEADING_DRIFT" in event["warnings"]
        assert event["max_heading_drift_deg"] >= 15.0
    else:
        assert "warnings" not in event


def test_uphill_turn_recovery_skips_tof1_and_holds_watchdog_and_logs_raw_driver(tmp_path):
    class TrackingStringIO(io.StringIO):
        def __init__(self):
            super().__init__()
            self.flush_count = 0

        def flush(self):
            self.flush_count += 1
            super().flush()

    class UphillTurnPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="turn_across")
            self.imu.yaw_deg = -89.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)
            self.events = []
            self.in_recovery_poll = False
            self.tof1_called = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                self.tof1_called = True
            return super().enable_tofs(mode, channels=channels)

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof1":
                self.tof1_called = True
            return super().query_tof(ch_name, timeout_s=timeout_s)

        def send_stop(self, disable=False, *, stop_roller=None):
            if not disable and stop_roller is True:
                self.in_recovery_poll = True
            if self.in_recovery_poll:
                self.events.append(("send_stop", disable))
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def query_driver(self, bus_cmd, timeout_s=0.45):
            if self.in_recovery_poll:
                self.events.append(("query_driver", bus_cmd, timeout_s))
            return super().query_driver(bus_cmd, timeout_s=timeout_s)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.in_recovery_poll = False
                assert not self.rear_on
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                self.edge = False
                self.pos1 -= 30_000
                self.pos2 += 30_000
                return
            if len(self.motion) == 2:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = UphillTurnPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    log = TrackingStringIO()
    leg = vr.Leg("turn_across", -0.35, 2.5, 180, turn_deg=90)
    _, status, reason = runner._execute_turn_leg(3, leg, 0.0, 0.0, log)
    assert status == "OK" and reason is None
    assert not ctrl.tof1_called
    event, = runner._recoveries
    assert event["status"] == "RESUMED"
    assert event["rear_check"] == "skipped_uphill_slope"
    assert event["max_reverse_counts"] == 100_000
    assert ctrl.events[:4] == [
        ("send_stop", False),
        ("query_driver", vr.CMD_DRIVER_BUS4, 0.18),
        ("send_stop", False),
        ("query_driver", vr.CMD_DRIVER_BUS5, 0.18),
    ]
    assert log.flush_count >= 1
    retreat_samples = [
        json.loads(line) for line in log.getvalue().splitlines()
        if json.loads(line).get("action") == "front_retreat"
    ]
    assert retreat_samples
    first_ret = retreat_samples[0]
    assert "origin" in first_ret and "pos" in first_ret
    assert set(first_ret["drv"].keys()) == {"m1", "m2"}
    assert len(first_ret["drv"]["m1"]) == 4 and first_ret["drv"]["m1"][0] is True


def test_retreat_ignores_single_track_threshold_while_other_track_has_negative_inertia(tmp_path):
    class InertiaTurnPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="turn_across")
            self.imu.yaw_deg = -89.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)
            self.origin = None
            self.seq = [
                (-252_000, -118_440),
                (-522_000, -83_835),
                (-177_165, 369_000),
                (-177_165, 950_000),
                (120_000, 1_100_000),
                (750_000, 1_150_000),
            ]
            self.seq_idx = 0

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                if self.origin is None:
                    self.origin = (self.pos1, self.pos2)
                m1_rev, m2_rev = self.seq[min(self.seq_idx, len(self.seq) - 1)]
                self.seq_idx += 1
                self.pos1 = self.origin[0] - m1_rev
                self.pos2 = self.origin[1] + m2_rev
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                self.edge = False
                return
            if len(self.motion) == 2:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = InertiaTurnPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=9_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    leg = vr.Leg("turn_across", -0.35, 2.5, 180, turn_deg=90)
    _, status, reason = runner._execute_turn_leg(35, leg, 0.0, 0.0, io.StringIO())
    assert status == "OK" and reason is None
    event, = runner._recoveries
    assert event["status"] == "RESUMED"
    assert event["max_reverse_counts"] == 900_000
    assert ctrl.reversals == len(ctrl.seq)
    assert event["reverse_counts"] == [750_000, 1_150_000]
    assert min(event["reverse_counts"]) > 0


def test_repeated_turn_edge_continues_reversing_up_to_limit(tmp_path):
    class RepeatedEdgeTurnPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="turn_across")
            self.imu.yaw_deg = -89.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)
            self.entries = 0

        def send_stop(self, disable=False, *, stop_roller=None):
            if not disable and stop_roller is True:
                self.entries += 1
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof4" and self.entries < 3:
                return 930
            return vr.MockAiCr02Controller.query_tof(self, ch_name, timeout_s)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                self.pos1 -= 50_000
                self.pos2 += 50_000
                return
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = RepeatedEdgeTurnPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    leg = vr.Leg("turn_across", -0.35, 2.5, 180, turn_deg=90)
    _, status, reason = runner._execute_turn_leg(35, leg, 0.0, 0.0, io.StringIO())
    assert status == "OK" and reason is None
    assert len(runner._recoveries) == 3
    assert [e["attempt"] for e in runner._recoveries] == [1, 2, 3]
    assert [e["status"] for e in runner._recoveries] == ["RESUMED", "RESUMED", "RESUMED"]
    assert [e["max_reverse_counts"] for e in runner._recoveries] == [100_000, 200_000, 200_000]


def test_retreat_partial_progress_on_timeout_completes_without_abort(tmp_path):
    class SlowPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="uphill")
            self.imu.yaw_deg = -90.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)
            self.moved_once = False

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 0:
                self.reversals += 1
                if not self.moved_once:
                    self.moved_once = True
                    self.pos1 -= 60_000
                    self.pos2 += 60_000
                return
            if self.pos1 >= 500_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = SlowPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + (5.0 if dt == 0.08 else dt)),
    )
    _, status, reason = runner._execute_straight_leg(
        0, vr.Leg("uphill", 0.0, 2.5, 90), -90.0, (0.0, 0.0), 0.0, io.StringIO()
    )
    event, = runner._recoveries
    assert status == "OK" and reason is None
    assert event["status"] == "EARLY_FINISH"
    assert "RETREAT_PARTIAL_TIMEOUT" in event["warnings"]
    assert event["reverse_counts"] == [60_000, 60_000]


def test_retreat_timed_fallback_when_driver_positions_unavailable(tmp_path):
    class NoPosTurnPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="turn_across")
            self.imu.yaw_deg = -89.0
            self.imu.acc_mps2 = (3.35, 0.0, 9.20)
            self.in_recovery = False

        def send_stop(self, disable=False, *, stop_roller=None):
            if not disable and stop_roller is True:
                self.in_recovery = True
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def query_driver(self, bus_cmd, timeout_s=0.45):
            sample = super().query_driver(bus_cmd, timeout_s)
            if self.in_recovery:
                return replace(sample, pos=None)
            return sample

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.edge = False
                self.reversals += 1
                return
            if len(self.motion) == 2:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = NoPosTurnPlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + (0.5 if dt == 0.08 else dt)),
    )
    leg = vr.Leg("turn_across", -0.35, 2.5, 180, turn_deg=90)
    _, status, reason = runner._execute_turn_leg(3, leg, 0.0, 0.0, io.StringIO())
    assert status == "OK" and reason is None
    event, = runner._recoveries
    assert event["status"] == "RESUMED"
    assert "RETREAT_DRIVE_UNVERIFIED_TIMED" in event["warnings"]
    assert ctrl.reversals >= 1


def test_straight_leg_normal_exit_keeps_watchdog_alive_between_driver_queries(tmp_path):
    events = []

    class ExitWatchdogPlant(vr.MockAiCr02Controller):
        def __init__(self):
            super().__init__(vr.MockImuReader(), counts_per_step=100_000)
            self.exited_loop = False

        def send_stop(self, disable=False, *, stop_roller=None):
            if not disable and self.pos1 > 0:
                self.exited_loop = True
                events.append(("send_stop", disable))
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def keepalive_stop(self):
            if self.exited_loop:
                events.append(("keepalive_stop",))
            super().keepalive_stop()

        def query_driver(self, bus_cmd, timeout_s=0.45):
            if self.exited_loop:
                events.append(("query_driver", bus_cmd, timeout_s))
            return super().query_driver(bus_cmd, timeout_s)

    ctrl = ExitWatchdogPlant()
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        vision_lane_mode="off", counts_per_meter=1_000_000, sleep_fn=lambda _: None,
    )
    _, status, reason = runner._execute_straight_leg(
        0, vr.Leg("uphill", 0.0, 0.2, 90), -90.0, (0.0, 0.0), 0.0, io.StringIO()
    )
    assert status == "OK" and reason is None
    assert events == [
        ("send_stop", False),
        ("query_driver", vr.CMD_DRIVER_BUS4, 0.18),
        ("keepalive_stop",),
        ("query_driver", vr.CMD_DRIVER_BUS5, 0.18),
    ]


def test_shift_lane_edge_reverses_and_immediately_turns_into_vertical_lane(tmp_path):
    class ShiftEdgePlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="shift_lane")
            self.in_retreat = False
            self.tof4_during_retreat = 0
            self.shift_fwd_after_retreat = False
            self.turn_started = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                raise AssertionError("ToF1 must not be enabled for shift_lane traversed-path recovery")
            return super().enable_tofs(mode, channels)

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof4" and self.in_retreat:
                self.tof4_during_retreat += 1
            if ch_name == "tof4" and self.edge:
                if self.detected_at is None:
                    self.detected_at = len(self.motion)
                return 900
            return super().query_tof(ch_name, timeout_s)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                self.in_retreat = True
                assert not self.rear_on
                assert self.roller_level == 0
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)
                return
            if self.in_retreat and d1 != d2:
                self.in_retreat = False
                self.turn_started = True
                self.edge = False
            elif self.in_retreat and d1 == d2 == 1 and not self.turn_started:
                self.shift_fwd_after_retreat = True
            elif not self.turn_started and self.pos1 >= 250_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    ctrl = ShiftEdgePlant(tmp_path / "stop")
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, out_dir=tmp_path, stop_file=ctrl.stop, vision_lane_mode="off",
        counts_per_meter=1_000_000, clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    route = [
        vr.Leg("shift_lane", -0.8, 2.5, 180),
        vr.Leg("turn_into_lane", -0.8, 2.5, -90, turn_deg=90),
        vr.Leg("downhill", -0.8, 0.0, -90),
    ]
    runner._build_route = lambda: route
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 3
    assert [r["action"] for r in summary["legs"]] == ["shift_lane", "turn_into_lane", "downhill"]
    assert all(r["status"] == "OK" for r in summary["legs"])
    event, = summary["front_recoveries"]
    assert event["action"] == "shift_lane"
    assert event["status"] == "EARLY_FINISH"
    assert event["rear_check"] == "skipped_traversed_path"
    assert event["tof4_ignored"] is True
    assert event["max_reverse_counts"] == 200_000
    assert min(event["reverse_counts"]) >= 200_000
    assert ctrl.tof4_during_retreat == 0
    assert not ctrl.shift_fwd_after_retreat
    assert ctrl.turn_started
    assert ctrl.starts == 1
    assert runner._shift_coast == 0.0
    assert ctrl.stopped_cleanly and not ctrl.rear_on


def test_shift_lane_edge_clamps_reverse_to_forward_progress_and_keeps_exit_dock_resumed(tmp_path):
    class ShortShiftPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, action="shift_lane")
            self.turned = False
            self.max_fwd = 0

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                raise AssertionError("ToF1 must not be enabled for shift_lane traversed-path recovery")
            return super().enable_tofs(mode, channels)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                if not self.reversals:
                    self.max_fwd = min(self.pos1, -self.pos2)
                assert not self.rear_on
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)
                return
            if d1 != d2:
                self.turned = True
                self.edge = False
            elif not self.turned and self.pos1 >= 100_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    shift_ctrl = ShortShiftPlant(tmp_path / "stop_shift")
    shift_runner = vr.VerticalTrialRunner(
        shift_ctrl, shift_ctrl.imu, out_dir=tmp_path / "shift", stop_file=shift_ctrl.stop,
        vision_lane_mode="off", counts_per_meter=1_000_000, clock_fn=lambda: shift_ctrl.now,
        sleep_fn=lambda dt: setattr(shift_ctrl, "now", shift_ctrl.now + dt),
    )
    shift_runner._build_route = lambda: [
        vr.Leg("shift_lane", -0.8, 0.0, 180),
        vr.Leg("turn_into_lane", -0.8, 0.0, 90, turn_deg=-90),
        vr.Leg("uphill", -0.8, 2.0, 90),
    ]
    shift_summary = shift_runner.run()
    assert shift_summary["status"] == "COMPLETED"
    assert shift_summary["legs_completed"] == shift_summary["legs_total"] == 3
    assert all(r["status"] == "OK" for r in shift_summary["legs"])
    shift_event, = shift_summary["front_recoveries"]
    assert shift_event["status"] == "EARLY_FINISH"
    assert shift_event["rear_check"] == "skipped_traversed_path"
    assert 100_000 <= shift_event["max_reverse_counts"] < 200_000
    assert shift_event["max_reverse_counts"] == shift_ctrl.max_fwd

    class ExitDockPlant(EdgePlant):
        def __init__(self, stop):
            super().__init__(stop, turn=True, action="exit_dock")
            self.tof1_enabled = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                self.tof1_enabled = True
            return super().enable_tofs(mode, channels)

        def set_tracks(self, d1, c1, d2, c2):
            self.motion.append((d1, d2))
            if d1 == d2 == 0:
                assert self.rear_on
                self.reverse_cmds.append((c1, c2))
                self.reversals += 1
                self.edge = False
                vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)
                return
            if not self.reversals and self.pos1 >= 80_000:
                self.edge = True
            vr.MockAiCr02Controller.set_tracks(self, d1, c1, d2, c2)

    exit_ctrl = ExitDockPlant(tmp_path / "stop_exit")
    exit_runner = vr.VerticalTrialRunner(
        exit_ctrl, exit_ctrl.imu, out_dir=tmp_path / "exit", stop_file=exit_ctrl.stop,
        vision_lane_mode="off", counts_per_meter=1_000_000, clock_fn=lambda: exit_ctrl.now,
        sleep_fn=lambda dt: setattr(exit_ctrl, "now", exit_ctrl.now + dt),
    )
    exit_runner._build_route = lambda: [vr.Leg("exit_dock", -0.2, 0.0, 180)]
    exit_summary = exit_runner.run()
    assert exit_summary["status"] == "COMPLETED"
    assert exit_ctrl.tof1_enabled
    exit_event, = exit_summary["front_recoveries"]
    assert exit_event["action"] == "exit_dock"
    assert exit_event["status"] == "RESUMED"
    assert exit_event["max_reverse_counts"] == 40_000


def test_tof4_oor_sentinels_trigger_front_recovery_and_ignore_single_spike(tmp_path):
    class OorEdgePlant(EdgePlant):
        def __init__(self, stop, readings, *, turn=False, action="uphill"):
            super().__init__(stop, turn=turn, action=action)
            self._readings = iter(readings)
            self._last_oor = None

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof4" and self.edge:
                if self.detected_at is None:
                    self.detected_at = len(self.motion)
                val = next(self._readings, 8191)
                self._last_oor = val
                return val
            return super().query_tof(ch_name, timeout_s)

    # (a) Uphill consecutive 8190/8191 triggers immediate active reverse and EARLY_FINISH.
    up_ctrl = OorEdgePlant(tmp_path / "stop_up", (8190, 8191), turn=False, action="uphill")
    up_ctrl.imu.yaw_deg = -90.0
    up_runner = vr.VerticalTrialRunner(
        up_ctrl, up_ctrl.imu, out_dir=tmp_path / "up", stop_file=up_ctrl.stop,
        vision_lane_mode="off", counts_per_meter=1_000_000, clock_fn=lambda: up_ctrl.now,
        sleep_fn=lambda dt: setattr(up_ctrl, "now", up_ctrl.now + dt),
    )
    up_runner._build_route = lambda: [vr.Leg("uphill", 0.0, 1.5, 270)]
    up_summary = up_runner.run()
    assert up_summary["status"] == "COMPLETED"
    assert up_ctrl.reversals >= 1
    up_event, = up_summary["front_recoveries"]
    assert up_event["status"] == "EARLY_FINISH"
    assert up_event["first_mm"] in (8190, 8191)

    # (b) turn_across consecutive 8190/8191 triggers active reverse and RESUMED.
    turn_ctrl = OorEdgePlant(tmp_path / "stop_turn", (8190, 8191), turn=True, action="turn_across")
    turn_runner = vr.VerticalTrialRunner(
        turn_ctrl, turn_ctrl.imu, out_dir=tmp_path / "turn", stop_file=turn_ctrl.stop,
        vision_lane_mode="off", counts_per_meter=1_000_000, clock_fn=lambda: turn_ctrl.now,
        sleep_fn=lambda dt: setattr(turn_ctrl, "now", turn_ctrl.now + dt),
    )
    turn_runner._build_route = lambda: [vr.Leg("turn_across", 0.0, 0.0, 270, turn_deg=90)]
    turn_summary = turn_runner.run()
    assert turn_summary["status"] == "COMPLETED"
    assert turn_ctrl.reversals >= 1
    turn_event, = turn_summary["front_recoveries"]
    assert turn_event["status"] == "RESUMED"
    assert turn_event["first_mm"] in (8190, 8191)

    # (c) Single 8190 followed by 90 must NOT trigger retreat.
    class SpikeOnlyPlant(OorEdgePlant):
        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof4" and self.edge:
                val = next(self._readings, 90)
                if val == 90:
                    self.edge = False
                return val
            return super().query_tof(ch_name, timeout_s)

    spike_ctrl = SpikeOnlyPlant(tmp_path / "stop_spike", (8190, 90), turn=False, action="uphill")
    spike_ctrl.imu.yaw_deg = -90.0
    spike_runner = vr.VerticalTrialRunner(
        spike_ctrl, spike_ctrl.imu, out_dir=tmp_path / "spike", stop_file=spike_ctrl.stop,
        vision_lane_mode="off", counts_per_meter=1_000_000, clock_fn=lambda: spike_ctrl.now,
        sleep_fn=lambda dt: setattr(spike_ctrl, "now", spike_ctrl.now + dt),
    )
    spike_runner._build_route = lambda: [vr.Leg("uphill", 0.0, 1.5, 270)]
    spike_summary = spike_runner.run()
    assert spike_summary["status"] == "COMPLETED"
    assert spike_ctrl.reversals == 0
    assert spike_summary["front_recoveries"] == []
