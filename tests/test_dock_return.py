import json
import math
from dataclasses import replace

import numpy as np
import pytest

from spc_control.dock_return import DockReturnGuide, DockView, RearDockFeed
from spc_control.vertical_route import Leg
from spc_control.vertical_runner import MockAiCr02Controller, MockImuReader, VerticalTrialRunner


def test_rear_jpeg_and_missing_contact():
    cv = pytest.importorskip("cv2")
    feed = RearDockFeed()
    frame = np.full((250, 360, 3), 160, np.uint8)
    frame[65:153, 80:281] = 32
    for x in (164, 197):
        cv.ellipse(frame, (x, 121), (11, 7), 0, 0, 360, (55, 110, 149), -1)
    def deliver(side, stamp):
        ok, jpg = cv.imencode(".jpg", frame)
        assert ok
        feed.on_jpeg(side, jpg.tobytes(), stamp)
    deliver("front", 1)
    assert feed.latest() is None
    deliver("rear", 2)
    assert feed.latest().span == pytest.approx(33/360, abs=.004)
    frame[110:132, 180:215] = 32
    deliver("rear", 3)
    assert feed.latest() is None


def test_acquisition_and_observation_time():
    ref = DockView(0., .55, .68, .12, 0.)
    guide = DockReturnGuide(ref, 0, .35, 465)
    sample = DockView(1., .55, .63, .06, 0.)
    assert guide.update(None, 1., 1.5, 1., 0.).phase == "search"
    assert guide.update(sample, 1., .8, 1., 0.).phase == "acquire"
    assert guide.update(sample, 1.05, .8, 1., 0.).phase == "acquire"
    sample = replace(sample, stamp=1.1)
    decision = guide.update(sample, 1.1, .8, 1., 0.)
    assert decision.phase == "guide" and -3 <= decision.trim_deg < 0
    lost = guide.update(sample, 1.5, .7, 1., 0.)
    assert lost.phase == "search" and lost.trim_deg == 0 and lost.fault is None
    assert guide.update(replace(sample, stamp=2.), 1.6, .7, 1., 0.).phase == "search"
    fresh = replace(sample, stamp=2.)
    assert guide.update(fresh, 2., .6, 1., 0.).phase == "acquire"
    assert guide.update(fresh, 2.03, .6, 1., 0.).phase == "acquire"
    assert guide.update(replace(fresh, stamp=2.07), 2.08, .6, 1., 0.).phase == "guide"
    jump = replace(fresh, u=.38, stamp=2.15)
    assert guide.update(jump, 2.15, .6, 1., 0.).phase == "search"
    assert guide.update(replace(fresh, stamp=2.2), 2.2, .6, 1., 0.).phase == "acquire"


class ReturnPlant(MockAiCr02Controller):
    """Pinhole rear camera and differential tracks, sampled by the actual runner."""
    depth_at_dock = .30
    travel = .80

    def __init__(self, imu, offset, fault):
        super().__init__(imu)
        self.offset = offset
        self.fault_mode = fault
        self.time = 0.
        self.depth = self.depth_at_dock
        self.returning = False
        self.commands = []
        self.final_stop = False

        self.forward = 0.
        self.outbound_legs = 0
        self.exit_observations = 0
        self.exit_moving_reports = 0
        self.return_moving_reports = 0

    def route(self, exit_distance):
        return [Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("shift_lane", -self.travel, 0., 180.),
                Leg("reverse_to_dock", exit_distance, 0., 180., reverse=True)]

    def sleep(self, seconds):
        self.time += seconds

    def set_tracks(self, d1, c1, d2, c2):
        if d1 == d2 == 1:
            endpoint = .35 if self.outbound_legs == 0 else self.travel
            step = min(.005, max(0., endpoint - self.forward))
            self.forward += step
            self.depth += step
            self.pos1 += round(step * 1_000_000)
            self.pos2 -= round(step * 1_000_000)
            return
        assert d1 == d2 == 0
        self.commands.append((c1, c2))
        step = .005
        # M1 is right; faster reverse on M1 rotates clockwise.
        self.imu.yaw_deg += .25 * (c2 - c1)
        yaw = math.radians(self.imu.yaw_deg)
        self.depth -= step * math.cos(yaw)
        self.offset += step * math.sin(yaw)
        self.pos1 -= 5000
        self.pos2 += 5000
        self.enabled = True

    def send_stop(self, disable=False):
        super().send_stop(disable)
        self.final_stop = self.returning
        if not self.returning and self.forward:
            self.outbound_legs += 1
            if self.outbound_legs == 2:
                self.returning = True
                if self.fault_mode == "late_dock":
                    self.depth += .2

    def query_driver(self, bus_cmd, timeout_s=.45):
        report = super().query_driver(bus_cmd, timeout_s)
        if self.outbound_legs == 1 and self.forward == pytest.approx(.35) and self.exit_observations == 0:
            if self.fault_mode == "rolling" or (self.fault_mode == "settling" and self.exit_moving_reports < 2):
                self.exit_moving_reports += 1
                return replace(report, speed_erpm=4)
        if self.final_stop and self.fault_mode == "return_settling" and self.return_moving_reports < 2:
            self.return_moving_reports += 1
            return replace(report, speed_erpm=-4)
        return report

    def query_tof(self, ch_name, timeout_s=.22):
        if ch_name != "tof1":
            return super().query_tof(ch_name, timeout_s)
        if self.returning:
            if self.fault_mode == "open":
                return 0xffff
            if self.fault_mode == "far":
                return 600
            if self.fault_mode == "early_range":
                return 112
            if self.fault_mode == "short":
                return 60 if self.commands else 600
            if self.fault_mode == "unstable" and self.final_stop:
                return None
        return round(112 + 1000 * (self.depth - self.depth_at_dock))

    def latest(self):
        if not self.returning:
            assert self.outbound_legs == 1 and self.forward == pytest.approx(.35)
            self.exit_observations += 1
        if self.fault_mode == "no_reference":
            return None
        offset = self.offset if self.returning else 0.
        stamp = self.time
        if self.returning and self.depth < .95:
            if self.fault_mode in ("occluded", "open", "far") or (self.fault_mode == "temporary" and self.depth > .8):
                return None
            if self.fault_mode == "edge":
                self.tof_values["tof4"] = 400
                return None
            if self.fault_mode == "stale":
                stamp -= .5
        if self.final_stop and self.fault_mode == "coast":
            offset += .035
        depth = self.depth + (.55 if self.final_stop and self.fault_mode == "undershoot" else 0.)
        if self.returning and self.fault_mode == "early_face":
            depth = self.depth_at_dock
        return DockView(stamp, .5 + .65 * (offset / depth + math.tan(math.radians(self.imu.yaw_deg))),
                        .68, .12 * self.depth_at_dock / depth, 0.)


def run_approach(tmp_path, offset, fault=None):
    imu = MockImuReader()
    plant = ReturnPlant(imu, offset, fault)
    runner = VerticalTrialRunner(plant, imu, dock_source=plant, vision_lane_mode="off",
                                 out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    return plant, summary


@pytest.mark.parametrize("offset", [-.016, .016])
def test_closed_loop_return_from_both_sides(tmp_path, offset):
    plant, summary = run_approach(tmp_path, offset)
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.exit_observations >= 3
    assert summary["dock_return"]["reference_stage"] == "after_exit"
    assert summary["dock_return"]["visual_pose_verified"]
    assert abs(plant.offset) < abs(offset) / 2
    assert abs(plant.depth - plant.depth_at_dock) < .016
    assert plant.stopped_cleanly and summary["dock_return"]["guided_samples"] > 5
    with open(summary["files"]["jsonl"]) as stream:
        samples = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    first = next(s for s in samples if s["dock"]["phase"] == "guide")
    assert (first["cmd"][1] - first["cmd"][3]) * offset > 0
    assert all(abs(s["dock"]["trim_deg"]) <= 3. for s in samples)


def test_braked_reference_waits_for_zero_speed(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "settling")
    assert summary["status"] == "COMPLETED" and plant.exit_moving_reports == 2
    assert summary["dock_return"]["exit_stop_speed_erpm"] == [0, 0]


def test_return_stop_waits_for_zero_speed(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "return_settling")
    assert summary["status"] == "COMPLETED" and plant.return_moving_reports == 2
    assert summary["dock_return"]["return_stop_speed_erpm"] == [0, 0]
    assert summary["dock_return"]["tof1_confirmed"]


def test_no_reference_or_turn_while_rolling(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "rolling")
    assert summary["abort_reason"] == "DOCK_STOP_UNVERIFIED"
    assert plant.exit_observations == 0 and not plant.commands


@pytest.mark.parametrize("fault,reason", [
    ("no_reference", "DOCK_EXIT_REFERENCE_MISSING"), ("coast", "DOCK_FINAL_POSE_UNVERIFIED"),
    ("undershoot", "DOCK_FINAL_POSE_UNVERIFIED"), ("early_face", "DOCK_ENCODER_DISAGREEMENT"),
])
def test_failed_return_is_stopped_and_unverified(tmp_path, fault, reason):
    plant, summary = run_approach(tmp_path, 0., fault)
    assert summary["status"] == "ABORTED" and summary["abort_reason"] == reason
    assert not summary["dock_return"]["visual_pose_verified"] and plant.stopped_cleanly
    if fault in ("no_reference", "early_face"):
        assert plant.commands == []
    if fault == "no_reference":
        assert plant.forward == pytest.approx(.35)
    if fault == "undershoot":
        assert 158 <= len(plant.commands) <= 160


@pytest.mark.parametrize("fault", ["occluded", "stale", "temporary"])
def test_tracking_loss_continues_route_and_reacquires(tmp_path, fault):
    plant, summary = run_approach(tmp_path, .012, fault)
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    with open(summary["files"]["jsonl"]) as stream:
        rows = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    phases = [row["dock"]["phase"] for row in rows]
    first_loss = phases.index("search", phases.index("guide"))
    fallback = rows[first_loss]
    assert fallback["dock"]["trim_deg"] == 0
    assert fallback["dock"]["target_yaw_deg"] == fallback["target_yaw_deg"]
    assert plant.stopped_cleanly
    result = summary["dock_return"]
    assert result["tof1_confirmed"] and result["completion_basis"] == "tof1"
    if fault == "temporary":
        first_lock = phases.index("acquire", first_loss)
        assert phases[first_lock + 1] == "guide"
        assert result["visual_pose_verified"]
    else:
        assert all(phase == "search" for phase in phases[first_loss:])
        assert rows[-1]["target_counts"] == -1150000
        assert abs(rows[-1]["fwd_counts"][2]) < abs(rows[-1]["target_counts"])
        assert not result["visual_pose_verified"]
        assert len(result["stopped_tof1_mm"]) == 3


@pytest.mark.parametrize("fault,reason", [
    ("open", "DOCK_REAR_RANGE_UNAVAILABLE"), ("early_range", "DOCK_REAR_OBSTACLE"),
    ("short", "DOCK_REAR_OBSTACLE"), ("unstable", "DOCK_REAR_UNCONFIRMED"),
])
def test_invalid_range_never_confirms_docking(tmp_path, fault, reason):
    plant, summary = run_approach(tmp_path, 0., fault)
    assert summary["abort_reason"] == reason
    assert not summary["dock_return"]["tof1_confirmed"]
    assert plant.stopped_cleanly and len(plant.commands) <= 161


def test_dock_beyond_nominal_origin_stops_inside_extra_distance(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "late_dock")
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED" and result["tof1_confirmed"]
    assert result["stop_threshold_mm"] == 112
    assert result["stopped_tof1_mm"] == [112, 112, 112]
    assert plant.travel < .005 * len(plant.commands) < plant.travel + result["extra_reverse_m"]


def test_far_range_with_no_image_reaches_extended_limit(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "far")
    assert summary["status"] == "COMPLETED"
    assert summary["dock_return"]["completion_basis"] == "encoder"
    assert not summary["dock_return"]["tof1_confirmed"]
    assert len(plant.commands) == 230 and plant.stopped_cleanly


def test_tof_edge_still_aborts_during_fallback(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "edge")
    assert summary["status"] == "ABORTED" and summary["abort_reason"].startswith("TOF_EDGE")
    assert plant.stopped_cleanly and len(plant.commands) < 160


def test_recording_callback_reaches_return_interlock(tmp_path, monkeypatch):
    cv = pytest.importorskip("cv2")
    image = np.full((250, 360, 3), 160, np.uint8)
    image[65:153, 80:281] = 32
    for x in (164, 197):
        cv.ellipse(image, (x, 121), (11, 7), 0, 0, 360, (55, 110, 149), -1)
    ok, jpg = cv.imencode(".jpg", image)
    assert ok
    payload = jpg.tobytes()
    callbacks = []

    class Recording:
        def __init__(self, directory, run_id, epoch, *, frame_callback):
            callbacks.append(frame_callback)
            self.results = {}

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

    monkeypatch.setattr("spc_control.vertical_runner.RunVideo", Recording)
    imu = MockImuReader()
    plant = ReturnPlant(imu, 0., None)
    def sleep(dt):
        plant.sleep(dt)
        callbacks[0]("rear", payload if plant.forward >= .35 else b"", plant.time)

    runner = VerticalTrialRunner(plant, imu, vision_lane_mode="off", out_dir=tmp_path,
                                 counts_per_meter=1_000_000, stop_file=tmp_path / "stop",
                                 clock_fn=lambda: plant.time, sleep_fn=sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    result = runner.run(record_video=True)
    assert "reference" in result["dock_return"]
    assert result["abort_reason"] == "DOCK_ENCODER_DISAGREEMENT"
    assert plant.stopped_cleanly and not plant.commands
