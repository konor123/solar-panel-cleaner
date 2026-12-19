import json
import math
import threading
import time
from dataclasses import replace

import numpy as np
import pytest

from spc_control.dock_return import DockFrames, DockReturnGuide, DockView, RearDockFeed
from spc_control.vertical_route import Leg
from spc_control.vertical_runner import MockAiCr02Controller, MockImuReader, VerticalTrialRunner


def wait_frame(feed, stamp):
    deadline = time.monotonic() + 2
    while feed.snapshot().stamp != stamp:
        assert time.monotonic() < deadline
        time.sleep(.001)


@pytest.fixture
def camera():
    pytest.importorskip("cv2")
    feed = RearDockFeed()
    yield feed
    feed.close()


def test_rear_jpeg_and_missing_contact(camera):
    cv = pytest.importorskip("cv2")
    feed = camera
    feed.start()
    frame = np.full((250, 360, 3), 160, np.uint8)
    frame[65:153, 80:281] = 32
    for x in (164, 197):
        cv.ellipse(frame, (x, 121), (11, 7), 0, 0, 360, (55, 110, 149), -1)
    def deliver(side, stamp):
        ok, jpg = cv.imencode(".jpg", frame)
        assert ok
        feed.on_jpeg(side, jpg.tobytes(), stamp)
        if side == "rear":
            wait_frame(feed, stamp)
    deliver("front", 1)
    assert feed.latest() is None
    deliver("rear", 2)
    assert feed.latest().span == pytest.approx(33/360, abs=.004)
    frame[110:132, 180:215] = 32
    deliver("rear", 3)
    assert feed.latest() is None
    assert feed.snapshot().error is None

    def boom(_image):
        raise RuntimeError("boom")

    feed._detect = boom
    deliver("rear", 4)
    assert feed.latest() is None
    assert feed.snapshot().error == "DOCK_VISION_ERROR:RuntimeError"
    feed.on_jpeg("rear", b"not-a-jpeg", 5)
    wait_frame(feed, 5)
    assert feed.latest() is None
    assert feed.snapshot().error == "DOCK_VISION_ERROR:InvalidImage"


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


def test_dock_guide_reference_optional_and_non_blocking_vision_faults():
    guide = DockReturnGuide(None, 0., .35)
    assert guide.update(None, 1., 1.0, 1., 0.).phase == "search"
    s1 = DockView(1., .54, .63, .06, 0.)
    d1 = guide.update(s1, 1., .8, 1., 0.)
    assert d1.phase == "acquire" and d1.span_ratio is None
    d2 = guide.update(replace(s1, stamp=1.05), 1.05, .8, 1., 0.)
    assert d2.phase == "guide" and d2.span_ratio is None and -3. <= d2.trim_deg < 0.
    d3 = guide.update(DockView(1.10, .46, .63, .06, 0.), 1.10, .8, 1., 0.)
    assert d3.phase == "guide" and 0. < d3.trim_deg <= 3.

    mis = DockReturnGuide(None, 0., .35)
    bad = DockView(1., .72, .63, .06, 0.)
    assert mis.update(bad, 1., .8, 1., 0.).phase == "acquire"
    mis_dec = mis.update(replace(bad, stamp=1.05), 1.05, .8, 1., 0.)
    assert mis_dec.phase == "search" and mis_dec.trim_deg == 0.
    assert mis_dec.fault == "DOCK_ALIGNMENT_LIMIT" and not mis.locked

    ref = DockView(0., .5, .68, .12, 0.)
    guide_ref = DockReturnGuide(ref, 0., .35, 465)
    enc_bad = guide_ref.update(DockView(1., .5, .68, .12, 0.), 1., .80, 1., 0., 900)
    assert enc_bad.phase == "search" and enc_bad.trim_deg == 0.
    assert enc_bad.fault == "DOCK_ENCODER_DISAGREEMENT" and not guide_ref.locked
    rng_bad = guide_ref.update(DockView(1.05, .5, .68, .12, 0.), 1.05, .20, 1., 0., 900)
    assert rng_bad.phase == "search" and rng_bad.trim_deg == 0.
    assert rng_bad.fault == "DOCK_RANGE_DISAGREEMENT" and not guide_ref.locked

    stop_dec = guide.update(DockView(1.2, .46, .63, .06, 0.), 1.2, .7, 1., float("nan"))
    assert stop_dec.phase == "stop" and stop_dec.fault == "DOCK_INVALID_HEADING"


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
        self.pre_return_observations = 0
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
        if self.final_stop and (
            self.fault_mode == "return_rolling"
            or (self.fault_mode == "return_settling" and self.return_moving_reports < 2)
        ):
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
            self.pre_return_observations += 1
        if self.fault_mode == "vision_crash":
            raise RuntimeError("detector crash")
        if self.fault_mode == "no_reference":
            return None
        if self.returning and self.fault_mode == "misaligned":
            return DockView(self.time, .72, .68, .12 * self.depth_at_dock / self.depth, 0.)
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
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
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
    assert plant.pre_return_observations == 0
    assert summary["dock_return"]["reference_stage"] == "return_only"
    assert "reference" not in summary["dock_return"]
    assert summary["dock_return"]["visual_pose_verified"]
    assert abs(plant.offset) < abs(offset) / 2
    assert abs(plant.depth - plant.depth_at_dock) < .016
    assert plant.stopped_cleanly and summary["dock_return"]["guided_samples"] > 5
    with open(summary["files"]["jsonl"]) as stream:
        samples = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    first = next(s for s in samples if s["dock"]["phase"] == "guide")
    assert (first["cmd"][1] - first["cmd"][3]) * offset > 0
    assert all(abs(s["dock"]["trim_deg"]) <= 3. for s in samples)


def test_exit_dock_never_queries_dock_camera_even_if_blind(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "no_reference")
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.pre_return_observations == 0
    assert result["reference_stage"] == "return_only"
    assert result["tof1_confirmed"] and not result["visual_pose_verified"]
    assert result["guided_samples"] == 0
    assert result["final_vision_fault"] == "DOCK_FINAL_VIEW_MISSING"


def test_return_stop_waits_for_zero_speed(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "return_settling")
    assert summary["status"] == "COMPLETED" and plant.return_moving_reports == 2
    assert summary["dock_return"]["return_stop_speed_erpm"] == [0, 0]
    assert summary["dock_return"]["tof1_confirmed"]


def test_return_stop_unverified_while_rolling(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "return_rolling")
    assert summary["status"] == "ABORTED" and summary["abort_reason"] == "DOCK_STOP_UNVERIFIED"
    assert not summary["dock_return"]["visual_pose_verified"]


@pytest.mark.parametrize("fault,expected_fault", [
    ("coast", "DOCK_FINAL_POSE_UNVERIFIED"),
    ("undershoot", "DOCK_FINAL_POSE_UNVERIFIED"),
    ("misaligned", "DOCK_ALIGNMENT_LIMIT"),
    ("vision_crash", "DOCK_VISION_ERROR:RuntimeError"),
])
def test_dock_vision_errors_never_stop_driving(tmp_path, fault, expected_fault):
    plant, summary = run_approach(tmp_path, 0., fault)
    result = summary["dock_return"]
    assert plant.pre_return_observations == 0
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.stopped_cleanly
    assert result["tof1_confirmed"] and not result["visual_pose_verified"]
    assert expected_fault in result["vision_faults"]
    if fault == "undershoot":
        assert 158 <= len(plant.commands) <= 160
    if fault in ("misaligned", "vision_crash"):
        assert result["guided_samples"] == 0


def test_missing_dock_camera_still_completes_route(tmp_path, monkeypatch):
    class Recording:
        def __init__(self, *_, **__):
            self.results = {}

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

    def fail_feed():
        raise ImportError("no cv2")

    monkeypatch.setattr("spc_control.vertical_runner.RunVideo", Recording)
    monkeypatch.setattr("spc_control.vertical_runner.RearDockFeed", fail_feed)
    imu = MockImuReader()
    plant = ReturnPlant(imu, 0., None)
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1.0, vision_lane_mode="off", out_dir=tmp_path,
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 stop_file=tmp_path / "stop", clock_fn=lambda: plant.time,
                                 sleep_fn=plant.sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run(record_video=True)
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert "DOCK_CAMERA_REQUIRED" in result["vision_faults"]
    assert result["reference_stage"] == "vision_unavailable"
    assert result["tof1_confirmed"] and not result["visual_pose_verified"]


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
    assert fallback["dock"]["steering"] == "route"
    assert plant.stopped_cleanly
    result = summary["dock_return"]
    assert result["route_samples"] == sum(row["dock"]["steering"] == "route" for row in rows)
    assert result["route_samples"] + result["guided_samples"] == len(plant.commands)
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
    assert result["stop_threshold_mm"] == 113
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


def test_recording_callback_reaches_return_interlock(tmp_path, monkeypatch, camera):
    monkeypatch.setattr("spc_control.vertical_runner.RearDockFeed", lambda: camera)
    cv = pytest.importorskip("cv2")
    image = np.full((250, 360, 3), 160, np.uint8)
    image[65:153, 145:346] = 32
    for x in (229, 262):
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
        callbacks[0]("rear", payload, plant.time)
        if camera.stats()["received"] and not camera._closed:
            wait_frame(camera, plant.time)

    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1.0, vision_lane_mode="off", out_dir=tmp_path,
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 stop_file=tmp_path / "stop", clock_fn=lambda: plant.time,
                                 sleep_fn=sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    result = runner.run(record_video=True)
    dock_res = result["dock_return"]
    assert result["status"] == "COMPLETED", result["abort_reason"]
    assert "reference" not in dock_res and dock_res["reference_stage"] == "return_only"
    assert "DOCK_ALIGNMENT_LIMIT" in dock_res["vision_faults"]
    assert dock_res["guided_samples"] == 0
    assert dock_res["tof1_confirmed"] and not dock_res["visual_pose_verified"]
    assert plant.stopped_cleanly and len(plant.commands) >= 158


@pytest.mark.parametrize("fault", [None, "start", "obstacle", "exception", "stop"])
def test_rear_ranging_only_during_final_metre(tmp_path, fault):
    events = []

    class Approach(ReturnPlant):
        travel = 1.4

        def stop_rear_tof(self):
            events.append(("off", len(self.commands), self.stopped_cleanly))
            return fault != "stop"

        def enable_tofs(self, mode, channels):
            assert self.returning and channels == ("tof1",)
            assert self.m1_code == self.m2_code == 0
            events.append(("on", len(self.commands)))
            return fault != "start"

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                assert self.returning and events[-1][0] in ("on", "read")
                events.append(("read", len(self.commands)))
                if fault == "exception":
                    raise OSError("range read")
                if fault == "obstacle":
                    return 44
            return super().query_tof(ch_name, timeout_s)

    imu = MockImuReader()
    plant = Approach(imu, 0., None)
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
                                 out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    if fault == "exception":
        with pytest.raises(OSError, match="range read"):
            runner.run()
    else:
        summary = runner.run()
        if fault == "stop":
            assert summary["abort_reason"] == "DOCK_REAR_STOP_FAILED"
            assert not plant.commands and len(events) == 1
            return
        assert summary["dock_return"]["tof1_started_at_m"] == 1.
        if fault:
            assert summary["abort_reason"] == ("DOCK_REAR_START_FAILED" if fault == "start"
                                               else "DOCK_REAR_OBSTACLE")
        else:
            assert summary["dock_return"]["tof1_confirmed"]
            with open(summary["files"]["jsonl"]) as stream:
                rows = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
            assert len(rows) > 80
            for i, row in enumerate(rows):
                assert row["tof1_active"] == (i >= 80)
                assert ("tof1" in row["tof_mm"]) == ("tof1_mono_s" in row) == (i >= 80)
                assert "tof4" in row["tof_mm"]
    assert events[0][0] == "off" and events[1] == ("on", 80)
    assert sum(e[0] == "on" for e in events) == 1
    assert events[-1] == ("off", len(plant.commands), True)
    if fault:
        assert len(plant.commands) == 80

def test_expiry_before_command_uses_route_without_skipping_cycle(tmp_path, monkeypatch):
    original = DockReturnGuide.update
    expired = []

    def expire(self, sample, *args):
        decision = original(self, sample, *args)
        if decision.phase == "guide" and not expired:
            expired.append(len(plant.commands))
            plant.sleep(.36)
        return decision

    monkeypatch.setattr(DockReturnGuide, "update", expire)
    imu = MockImuReader()
    plant = ReturnPlant(imu, .012, None)
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1., dock_source=plant,
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    with open(summary["files"]["jsonl"]) as stream:
        rows = [row for row in map(json.loads, stream) if row["action"] == "reverse_to_dock"]
    fallback = rows[expired[0]]
    assert fallback["dock"]["steering"] == "route" and fallback["dock"]["trim_deg"] == 0
    assert fallback["cmd"] == [0, 13, 0, 13]
    assert rows[expired[0] + 1]["dock"]["phase"] == "acquire"
    assert rows[expired[0] + 2]["dock"]["steering"] == "guide"


@pytest.mark.parametrize("failure,expected", [
    ("delayed", None),
    ("no_range", "DOCK_REAR_RANGE_UNAVAILABLE"),
    ("no_driver", "DOCK_REAR_TRANSITION_UNVERIFIED"),
    ("fault", "DRIVER_FAULT:m1=7,m2=0"),
    ("stop", "STOP_FILE_TRIGGERED"),
    ("in_motion", "DOCK_ENCODER_UNAVAILABLE"),
])
def test_route_fallback_waits_for_stationary_sensor_handover(tmp_path, failure, expected):
    stop = tmp_path / "stop"

    class Handover(ReturnPlant):
        travel = 1.4
        rear_reads = front_reads = driver_reads = 0

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.rear_reads += 1
                if failure == "stop":
                    stop.touch()
                if self.rear_reads == 1 or failure == "no_range":
                    return None
            elif ch_name == "tof4" and self.rear_reads:
                self.front_reads += 1
                if self.front_reads == 1:
                    return None
            return super().query_tof(ch_name, timeout_s)

        def query_driver(self, bus_cmd, timeout_s=.45):
            d = super().query_driver(bus_cmd, timeout_s)
            if self.front_reads >= 2:
                self.driver_reads += 1
                if failure == "fault" and self.driver_reads == 1:
                    return replace(d, fault=7)
                if failure == "no_driver" or self.driver_reads == 1:
                    return replace(d, pos=None)
                if failure == "in_motion" and len(self.commands) > 80:
                    return replace(d, fault=None)
            return d

        def set_tracks(self, d1, c1, d2, c2):
            if self.returning and len(self.commands) == 80:
                assert self.driver_reads >= 4 and self.front_reads >= 2
            super().set_tracks(d1, c1, d2, c2)

    imu = MockImuReader()
    plant = Handover(imu, 0., "vision_crash")
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1., dock_source=plant,
                                 out_dir=tmp_path, stop_file=stop, counts_per_meter=1_000_000,
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    result = summary["dock_return"]
    assert summary["abort_reason"] == expected and plant.stopped_cleanly
    assert result["guided_samples"] == 0
    if failure == "delayed":
        assert result["tof1_ready_attempts"] == 4
        assert result["tof1_confirmed"] and result["route_samples"] == 280
    elif failure == "in_motion":
        assert len(plant.commands) == 81
        assert result["missing_driver_fields"] == ["m1.fault", "m2.fault"]
    else:
        assert len(plant.commands) == 80


def test_camera_cadence_is_independent_of_serial_cycle(camera):
    guide = DockReturnGuide(None, 0., .35)
    camera._decode = lambda stamp, jpg: (DockView(stamp, .53, .65, .08, 0.) if jpg else None, None)
    camera.on_jpeg("rear", b"x", .9)
    assert camera.stats()["received"] == 0
    camera.start()
    for step in range(16):
        stamp = 1. + step * .07
        camera.on_jpeg("rear", b"x", stamp)
        wait_frame(camera, stamp)
        if step in (1, 8, 15):
            pair = camera.snapshot()
            decision = guide.update_frames(pair, stamp + .03, .8, 1., 0.)
            assert decision.phase == "guide" and -3 <= decision.trim_deg < 0
    camera.on_jpeg("rear", b"", 2.12)
    wait_frame(camera, 2.12)
    assert guide.update_frames(camera.snapshot(), 2.15, .8, 1., 0.).phase == "search"
    camera.on_jpeg("rear", b"x", 2.19)
    wait_frame(camera, 2.19)
    assert guide.update_frames(camera.snapshot(), 2.2, .8, 1., 0.).phase == "acquire"
    camera.close()
    camera.on_jpeg("rear", b"x", 3.)
    assert camera.stats() == dict(received=18, processed=18, detected=17, errors=0)


def test_decode_backlog_replaced_by_latest_frame(camera):
    entered, release = threading.Event(), threading.Event()
    calls = []

    def slow(stamp, jpeg):
        calls.append(stamp)
        entered.set()
        release.wait(2)
        return DockView(stamp, .51, .65, .08, 0.), None

    camera._decode = slow
    camera.start()
    camera.on_jpeg("rear", b"x", 1.)
    assert entered.wait(1)
    try:
        for stamp in (1.1, 1.2, 1.3, 1.4):
            camera.on_jpeg("rear", b"x", stamp)
        assert camera.latest() is None
    finally:
        release.set()
    wait_frame(camera, 1.4)
    assert calls == [1., 1.4]
    guide = DockReturnGuide(None, 0., .35)
    assert guide.update_frames(camera.snapshot(), 1.41, .8, .5, 0.).phase == "acquire"


def test_frame_pair_rejects_expired_duplicate_jumping_or_pre_return_samples():
    guide = DockReturnGuide(None, 0., .35)
    v = DockView(1., .52, .65, .08, 0.)
    def phase(first, last, now=1.2):
        return guide.update_frames(DockFrames(last.stamp, first, last), now, .5, .95, 0.).phase
    assert phase(v, replace(v, stamp=1.1)) == "guide"
    assert phase(v, v) == "acquire"
    assert phase(v, replace(v, stamp=1.1), 1.4) == "acquire"
    assert phase(v, replace(v, stamp=1.1), 1.5) == "search"
    assert phase(replace(v, stamp=.91), v) == "acquire"
    assert phase(v, replace(v, stamp=1.1, u=.64)) == "search"
    assert phase(v, replace(v, stamp=1.1, span=.22)) == "search"
    assert phase(v, replace(v, stamp=1.1), 1.05) == "search"
    bad = DockFrames(1., error="DOCK_VISION_ERROR:InvalidImage")
    assert guide.update_frames(bad, 1.1, .5, .95, float("nan")).fault == "DOCK_INVALID_HEADING"


@pytest.mark.parametrize("persistent", [False, True])
def test_rear_loss_after_handover_stops_before_reacquisition(tmp_path, persistent):
    class LostRange(ReturnPlant):
        loss_at = None
        waiting = False
        restart = False

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1" and len(self.commands) >= 4:
                if self.loss_at is None:
                    self.loss_at = len(self.commands)
                    self.waiting = True
                    return 8190
                if self.waiting:
                    assert self.final_stop and len(self.commands) == self.loss_at
                    if persistent or not self.restart:
                        return 8190
                    self.waiting = False
            return super().query_tof(ch_name, timeout_s)

        def enable_tofs(self, mode, channels):
            if self.waiting:
                assert self.final_stop and not self.restart
                self.restart = True
            return super().enable_tofs(mode, channels)

    imu = MockImuReader()
    plant = LostRange(imu, 0., None)
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1., dock_source=plant,
                                 out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 counts_per_meter=1_000_000, vision_lane_mode="off",
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    assert plant.restart and plant.stopped_cleanly
    if persistent:
        assert summary["abort_reason"] == "DOCK_REAR_RANGE_UNAVAILABLE"
        assert len(plant.commands) == plant.loss_at
    else:
        assert summary["dock_return"]["tof1_confirmed"]
        assert len(plant.commands) > plant.loss_at
