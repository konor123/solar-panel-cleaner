import io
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
    assert feed.latest().span == pytest.approx(33 / 360, abs=.004)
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
    # First fresh observation immediately starts guidance without a 2-frame acquire wait.
    decision = guide.update(sample, 1., .8, 1., 0.)
    assert decision.phase == "guide" and decision.trim_deg < -3.
    lost = guide.update(sample, 1.5, .7, 1., 0.)
    assert lost.phase == "search" and lost.trim_deg == 0 and lost.fault is None
    assert guide.update(replace(sample, stamp=2.), 1.6, .7, 1., 0.).phase == "search"
    fresh = replace(sample, stamp=2.)
    assert guide.update(fresh, 2., .6, 1., 0.).phase == "guide"
    jump = replace(fresh, u=.38, stamp=2.15)
    assert guide.update(jump, 2.15, .6, 1., 0.).phase == "search"
    assert guide.update(replace(fresh, stamp=2.2), 2.2, .6, 1., 0.).phase == "guide"


def test_dock_guide_reference_optional_and_non_blocking_vision_faults():
    guide = DockReturnGuide(None, 0., .35)
    assert guide.update(None, 1., 1.0, 1., 0.).phase == "search"
    s1 = DockView(1., .54, .63, .06, 0.)
    d1 = guide.update(s1, 1., .8, 1., 0.)
    assert d1.phase == "guide" and d1.span_ratio is None and d1.trim_deg < -3.
    d2 = guide.update(DockView(1.10, .46, .63, .06, 0.), 1.10, .8, 1., 0.)
    assert d2.phase == "guide" and d2.trim_deg > 3.
    tapered = guide.update(DockView(1.15, .46, .63, .06, 0.), 1.15, .07, 1., 0.)
    assert tapered.phase == "guide" and tapered.trim_deg == 0.

    # Large lateral offset (> 16%) guides immediately with no alignment-limit rejection.
    wide = DockReturnGuide(None, 0., .35)
    off = DockView(1., .72, .63, .06, 0.)
    wide_dec = wide.update(off, 1., .8, 1., 0.)
    assert wide_dec.phase == "guide" and wide_dec.fault is None and wide_dec.trim_deg < -15.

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
                Leg("reverse_to_dock", 0.0, 0., 180., reverse=True)]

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
        self.final_stop = self.returning and disable
        if not self.returning and self.forward:
            self.outbound_legs += 1
            if self.outbound_legs == 2:
                self.returning = True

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
        if ch_name == "tof1":
            return round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))
        return super().query_tof(ch_name, timeout_s)

    def latest(self):
        if not self.returning:
            self.pre_return_observations += 1
        if self.fault_mode == "vision_crash":
            raise RuntimeError("detector crash")
        if self.fault_mode == "no_reference":
            return None
        offset = self.offset if self.returning else 0.
        stamp = self.time
        if self.returning and self.depth < .95:
            if self.fault_mode == "occluded" or (self.fault_mode == "temporary" and self.depth > .8):
                return None
            if self.fault_mode == "edge":
                self.tof_values["tof4"] = 400
                return None
            if self.fault_mode == "stale":
                stamp -= .5
        if self.final_stop and self.fault_mode == "coast":
            offset += .035
        depth = self.depth + (.55 if self.final_stop and self.fault_mode == "undershoot" else 0.)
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
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.pre_return_observations == 0
    assert result["reference_stage"] == "return_only"
    assert "reference" not in result
    assert result["rear_tof_enabled"] is True
    assert result["tof1_trigger"] == "vision_proximity"
    assert result["tof1_started_span"] >= 0.075
    assert result["tof1_confirmed"] is True
    assert result["visual_pose_verified"] is True
    assert result["completion_basis"] == "tof1"
    assert result["guided_samples"] == len(plant.commands)
    assert abs(plant.offset) < abs(offset) / 2
    assert abs(plant.depth - plant.depth_at_dock) < .016
    assert plant.stopped_cleanly
    with open(summary["files"]["jsonl"]) as stream:
        samples = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    assert samples[0]["dock"]["phase"] == "guide"
    assert samples[0]["tof1_active"] is False
    assert "tof1" not in samples[0]["tof_mm"]
    assert any(s["tof1_active"] and "tof1" in s["tof_mm"] for s in samples)
    assert (samples[0]["cmd"][1] - samples[0]["cmd"][3]) * offset > 0
    final_zone = [
        s for s in samples
        if s["dock"]["phase"] == "guide" and s.get("tof_mm", {}).get("tof1") is not None and s["tof_mm"]["tof1"] <= 193
    ]
    assert final_zone and all(s["dock"]["trim_deg"] == 0.0 for s in final_zone)


def test_exit_dock_never_queries_dock_camera_even_if_blind(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "no_reference")
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.pre_return_observations == 0
    assert result["reference_stage"] == "return_only"
    assert result["rear_tof_enabled"] is False
    assert result["tof1_confirmed"] is False
    assert result["completion_basis"] == "encoder"
    assert not result["visual_pose_verified"]
    assert result["guided_samples"] == 0
    assert result["final_vision_fault"] == "DOCK_FINAL_VIEW_MISSING"


def test_return_stop_waits_for_zero_speed(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "return_settling")
    assert summary["status"] == "COMPLETED" and plant.return_moving_reports == 2
    assert summary["dock_return"]["return_stop_speed_erpm"] == [0, 0]
    assert summary["dock_return"]["tof1_confirmed"] is True
    assert summary["dock_return"]["visual_pose_verified"] is True
    assert summary["dock_return"]["completion_basis"] == "tof1"


def test_return_stop_unverified_while_rolling(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "return_rolling")
    assert summary["status"] == "ABORTED" and summary["abort_reason"] == "DOCK_STOP_UNVERIFIED"
    assert not summary["dock_return"]["visual_pose_verified"]


@pytest.mark.parametrize("fault,expected_fault", [
    ("coast", "DOCK_FINAL_POSE_UNVERIFIED"),
    ("undershoot", "DOCK_FINAL_POSE_UNVERIFIED"),
    ("vision_crash", "DOCK_VISION_ERROR:RuntimeError"),
])
def test_dock_vision_errors_never_stop_driving(tmp_path, fault, expected_fault):
    plant, summary = run_approach(tmp_path, 0., fault)
    result = summary["dock_return"]
    assert plant.pre_return_observations == 0
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert plant.stopped_cleanly
    assert not result["visual_pose_verified"]
    assert expected_fault in result["vision_faults"]
    if fault == "vision_crash":
        assert result["rear_tof_enabled"] is False
        assert result["tof1_confirmed"] is False
        assert result["completion_basis"] == "encoder"
        assert result["guided_samples"] == 0
    else:
        assert result["tof1_confirmed"] is True
        assert result["completion_basis"] == "tof1"
    if fault == "undershoot":
        assert 158 <= len(plant.commands) <= 160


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
    assert not result["tof1_confirmed"] and not result["visual_pose_verified"]
    assert result["completion_basis"] == "encoder"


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
    assert "acquire" not in phases
    assert plant.stopped_cleanly
    result = summary["dock_return"]
    assert result["route_samples"] == sum(row["dock"]["steering"] == "route" for row in rows)
    assert result["route_samples"] + result["guided_samples"] == len(plant.commands)
    if fault == "temporary":
        reacquired = phases.index("guide", first_loss)
        assert reacquired > first_loss
        assert result["rear_tof_enabled"] is True
        assert result["tof1_confirmed"] is True
        assert result["visual_pose_verified"] is True
        assert result["completion_basis"] == "tof1"
    else:
        assert all(phase == "search" for phase in phases[first_loss:])
        assert rows[-1]["target_counts"] == -800000
        assert result["rear_tof_enabled"] is False
        assert result["tof1_confirmed"] is False
        assert not result["visual_pose_verified"]
        assert result["completion_basis"] == "encoder"


def test_tof_edge_still_aborts_during_fallback(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "edge")
    assert summary["status"] == "ABORTED" and summary["abort_reason"].startswith("TOF_EDGE")
    assert plant.stopped_cleanly and len(plant.commands) < 160


def test_tof1_activates_only_after_vision_proximity_and_stops_extended_reverse(tmp_path):
    events = []

    class ExtendedPlant(ReturnPlant):
        def __init__(self, imu):
            super().__init__(imu, 0., None)
            self.tof1_queries = 0

        def route(self, exit_distance):
            return [
                Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("shift_lane", -self.travel, 0., 180.),
                Leg("reverse_to_dock", exit_distance, 0., 180., reverse=True),
            ]

        def stop_rear_tof(self):
            events.append(("off", len(self.commands)))
            return True

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                assert self.m1_code == self.m2_code == 0
                events.append(("on", len(self.commands)))
            return super().enable_tofs(mode, channels)

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                assert events and events[-1][0] == "on"
                self.tof1_queries += 1
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            # Simulate contacts leaving the camera view very close to the dock after ToF1 takes over.
            if self.returning and self.depth < 0.40:
                return None
            return super().latest()

    imu = MockImuReader()
    plant = ExtendedPlant(imu)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert result["rear_tof_enabled"] is True
    assert result["tof1_trigger"] == "vision_proximity"
    assert result["tof1_started_span"] >= 0.075
    assert result["tof1_confirmed"] is True
    assert result["completion_basis"] == "tof1"
    assert events[0][0] == "off" and events[1][0] == "on" and events[1][1] > 0
    assert events[-1] == ("off", len(plant.commands))
    assert plant.tof1_queries > 0
    assert len(plant.commands) < 230
    with open(summary["files"]["jsonl"]) as stream:
        rows = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    assert rows[0]["tof1_active"] is False and "tof1" not in rows[0]["tof_mm"]
    assert any(r["tof1_active"] and "tof1" in r["tof_mm"] for r in rows)


@pytest.mark.parametrize("mode,expected_mm", [
    ("tight_contact", 95),
    ("already_at_dock", 112),
    ("early_origin", 110),
])
def test_tof1_accepts_close_range_and_jumps_without_obstacle_rejection(tmp_path, mode, expected_mm):
    class CloseRangePlant(ReturnPlant):
        def __init__(self, imu):
            super().__init__(imu, 0., None)
            self.tof1_reads = 0

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.tof1_reads += 1
                if mode == "tight_contact":
                    return 300 if self.tof1_reads == 1 else expected_mm
                return expected_mm
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            if mode == "early_origin" and self.returning:
                return DockView(self.time, 0.5, 0.68, 0.08, 0.0)
            return super().latest()

    imu = MockImuReader()
    plant = CloseRangePlant(imu)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    result = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert result["tof1_confirmed"] is True
    assert result["completion_basis"] == "tof1"
    assert result["stopped_tof1_mm"] == [expected_mm, expected_mm, expected_mm]


@pytest.mark.parametrize("case", ["blind_no_tof1", "far_span_no_tof1", "sentinel_restored", "sentinel_persistent", "stop_unconfirmed"])
def test_tof1_blind_vision_never_enables_rear_tof_and_reacquires_on_8190_when_active(tmp_path, case):
    class SentinelPlant(ReturnPlant):
        def __init__(self, imu):
            super().__init__(imu, 0., "no_reference" if case == "blind_no_tof1" else None)
            self.tof1_queries = 0
            self.loss_at = None
            self.waiting = False
            self.restarted = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                if case in ("blind_no_tof1", "far_span_no_tof1"):
                    raise AssertionError("tof1 must stay disabled until vision confirms proximity")
                if self.waiting:
                    assert self.m1_code == self.m2_code == 0 and not self.restarted
                    self.restarted = True
            return super().enable_tofs(mode, channels)

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.tof1_queries += 1
                if case in ("blind_no_tof1", "far_span_no_tof1"):
                    return 44
                if case == "stop_unconfirmed" and self.final_stop:
                    return None
                if case in ("sentinel_restored", "sentinel_persistent") and self.commands:
                    if self.loss_at is None:
                        self.loss_at = len(self.commands)
                        self.waiting = True
                        return 8190
                    if self.waiting:
                        if case == "sentinel_persistent" or not self.restarted:
                            return 8190
                        self.waiting = False
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            if case == "far_span_no_tof1" and self.returning:
                return DockView(self.time, 0.5, 0.65, 0.04, 0.0)
            return super().latest()

    imu = MockImuReader()
    plant = SentinelPlant(imu)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1,
    )
    runner._build_route = lambda: (
        [
            Leg("exit_dock", -runner.dock_exit_m, 0., 180.),
            Leg("shift_lane", -plant.travel, 0., 180.),
            Leg("reverse_to_dock", runner.dock_exit_m, 0., 180., reverse=True),
        ]
        if case == "stop_unconfirmed"
        else plant.route(runner.dock_exit_m)
    )
    summary = runner.run()
    result = summary["dock_return"]
    if case in ("blind_no_tof1", "far_span_no_tof1"):
        assert summary["status"] == "COMPLETED", summary["abort_reason"]
        assert plant.tof1_queries == 0
        assert result["rear_tof_enabled"] is False
        assert result["tof1_confirmed"] is False
        assert result["completion_basis"] == "encoder"
    elif case == "sentinel_restored":
        assert summary["status"] == "COMPLETED", summary["abort_reason"]
        assert plant.restarted and result["tof1_confirmed"] is True
        assert result["completion_basis"] == "tof1"
    elif case == "sentinel_persistent":
        assert summary["abort_reason"] == "DOCK_REAR_RANGE_UNAVAILABLE"
        assert plant.restarted and not result["tof1_confirmed"]
        assert len(plant.commands) == plant.loss_at
    else:
        assert summary["abort_reason"] == "DOCK_REAR_UNCONFIRMED"
        assert not result["tof1_confirmed"]


def test_preflight_rear_tof_stop_failure_still_aborts(tmp_path):
    class BadStopPlant(ReturnPlant):
        def stop_rear_tof(self):
            return False

    imu = MockImuReader()
    plant = BadStopPlant(imu, 0., None)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    assert summary["status"] == "ABORTED"
    assert summary["abort_reason"] == "DOCK_REAR_STOP_FAILED"
    assert not plant.commands


def test_dock_vision_warms_up_during_turn_for_reverse_and_guides_immediately(tmp_path, monkeypatch, camera):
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
    seen_during_exit = []
    seen_during_turn = []

    class Recording:
        def __init__(self, directory, run_id, epoch, *, frame_callback):
            callbacks.append(frame_callback)
            self.results = {}

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

    monkeypatch.setattr("spc_control.vertical_runner.RunVideo", Recording)

    class WarmupPlant(ReturnPlant):
        def route(self, exit_distance):
            return [
                Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("turn_for_reverse", -exit_distance, 0., 180., turn_deg=-90),
                Leg("reverse_to_dock", 0.0, 0., 180., reverse=True),
            ]

        def set_tracks(self, d1, c1, d2, c2):
            if d1 != d2:
                seen_during_turn.append(camera._worker is not None)
                self.imu.step_motion(d1, c1, d2, c2, 0.1)
                self.enabled = True
                return
            if d1 == d2 == 1:
                seen_during_exit.append(camera._worker is not None)
                self.forward += 0.05
                self.depth += 0.05
                self.pos1 += 50_000
                self.pos2 -= 50_000
                self.enabled = True
                return
            super().set_tracks(d1, c1, d2, c2)

        def send_stop(self, disable=False):
            MockAiCr02Controller.send_stop(self, disable)
            self.final_stop = self.returning
            if self.forward and not self.returning:
                if not seen_during_turn:
                    self.imu.yaw_deg = 90.0
                else:
                    self.returning = True

    imu = MockImuReader()
    plant = WarmupPlant(imu, 0., None)
    imu.yaw_deg = 0.0

    def sleep(dt):
        plant.sleep(dt)
        if seen_during_turn:
            callbacks[0]("rear", payload, plant.time)
            if camera.stats()["received"] and not camera._closed:
                wait_frame(camera, plant.time)

    # Start turn_for_reverse from +90 deg heading so the -90 turn ends near 0 deg.
    orig_cal = imu.calibrate
    imu.calibrate = lambda d=0.6: orig_cal(d)

    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, vision_lane_mode="off", out_dir=tmp_path,
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
        stop_file=tmp_path / "stop", clock_fn=lambda: plant.time,
        sleep_fn=sleep, settle_s=.1,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    result = runner.run(record_video=True)
    assert result["status"] == "ABORTED"
    assert result["abort_reason"] == "DOCK_FINAL_HEADING"
    assert seen_during_exit and not any(seen_during_exit)
    assert seen_during_turn and all(seen_during_turn)
    with open(result["files"]["jsonl"]) as stream:
        rev_rows = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    assert rev_rows and rev_rows[0]["dock"]["phase"] == "guide"
    assert rev_rows[0]["dock"]["steering"] == "guide"
    assert rev_rows[0]["cmd"] == [0, 14, 0, 13]
    dock_res = result["dock_return"]
    assert dock_res["guided_samples"] == len(rev_rows)
    assert "DOCK_ALIGNMENT_LIMIT" not in dock_res["vision_faults"]
    assert dock_res["rear_tof_enabled"] is True
    assert dock_res["tof1_confirmed"] is False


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
    assert result["status"] == "ABORTED"
    assert result["abort_reason"] == "DOCK_FINAL_HEADING"
    assert "reference" not in dock_res and dock_res["reference_stage"] == "return_only"
    assert "DOCK_ALIGNMENT_LIMIT" not in dock_res["vision_faults"]
    assert dock_res["guided_samples"] > 0
    assert dock_res["rear_tof_enabled"] is True
    assert dock_res["tof1_confirmed"] is False
    with open(result["files"]["jsonl"]) as stream:
        rev_rows = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    first_guide = next(r for r in rev_rows if r["dock"]["phase"] == "guide")
    assert rev_rows[0]["dock"]["phase"] == "search"
    assert first_guide["cmd"] == [0, 14, 0, 13]
    assert plant.stopped_cleanly and len(plant.commands) >= 158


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
    assert rows[expired[0] + 1]["dock"]["steering"] == "guide"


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
            assert decision.phase == "guide" and decision.trim_deg < -3.
    camera.on_jpeg("rear", b"", 2.12)
    wait_frame(camera, 2.12)
    assert guide.update_frames(camera.snapshot(), 2.15, .8, 1., 0.).phase == "search"
    camera.on_jpeg("rear", b"x", 2.19)
    wait_frame(camera, 2.19)
    assert guide.update_frames(camera.snapshot(), 2.2, .8, 1., 0.).phase == "guide"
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
    assert guide.update_frames(camera.snapshot(), 1.41, .8, .5, 0.).phase == "guide"


def test_frame_pair_rejects_expired_duplicate_jumping_or_pre_return_samples():
    guide = DockReturnGuide(None, 0., .35)
    v = DockView(1., .52, .65, .08, 0.)

    def phase(first, last, now=1.2):
        return guide.update_frames(DockFrames(last.stamp, first, last), now, .5, .95, 0.).phase

    assert phase(v, replace(v, stamp=1.1)) == "guide"
    assert phase(v, v) == "guide"
    assert phase(v, replace(v, stamp=1.1), 1.4) == "guide"
    assert phase(v, replace(v, stamp=1.1), 1.5) == "search"
    assert phase(replace(v, stamp=.91), v) == "guide"
    assert phase(v, replace(v, stamp=1.1, u=.64)) == "search"
    assert phase(v, replace(v, stamp=1.1, span=.22)) == "search"
    assert phase(v, replace(v, stamp=1.1), 1.05) == "search"
    bad = DockFrames(1., error="DOCK_VISION_ERROR:InvalidImage")
    assert guide.update_frames(bad, 1.1, .5, .95, float("nan")).fault == "DOCK_INVALID_HEADING"


def test_unclamped_vision_guidance_converges_from_large_offset(tmp_path):
    imu = MockImuReader()

    class LagPlant(ReturnPlant):
        travel = 1.5

        def __init__(self):
            super().__init__(imu, -0.18, None)
            self.depth = 1.80
            self.w_cmd_mag = 6.0
            self.tau = 0.35

        def route(self, exit_distance):
            return [Leg("reverse_to_dock", 0.0, 0., 180., reverse=True)]

        def set_tracks(self, d1, c1, d2, c2):
            assert d1 == d2 == 0
            self.commands.append((c1, c2))
            dt = 0.33
            w_target = self.w_cmd_mag * (c2 - c1) + 0.2
            for _ in range(33):
                self.imu.gyro_z_dps += (w_target - self.imu.gyro_z_dps) * (0.01 / self.tau)
                self.imu.yaw_deg += self.imu.gyro_z_dps * 0.01
                rad = math.radians(self.imu.yaw_deg)
                self.depth -= 0.10 * math.cos(rad) * 0.01
                self.offset += 0.10 * math.sin(rad) * 0.01
            self.pos1 -= 33000
            self.pos2 += 33000
            self.time += dt
            self.enabled = True

        def latest(self):
            d_cam = max(0.25, self.depth + 0.05)
            f = 658.5226 / 1280.0
            return DockView(
                self.time,
                0.5 + f * (self.offset / d_cam + math.tan(math.radians(self.imu.yaw_deg))),
                0.68,
                0.12 * self.depth_at_dock / max(0.2, self.depth),
                0.0,
            )

    plant = LagPlant()
    plant.returning = True
    imu.yaw_deg = -5.0
    runner = VerticalTrialRunner(
        plant,
        imu,
        horizontal_scale=1.0,
        dock_source=plant,
        vision_lane_mode="off",
        out_dir=tmp_path,
        stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000,
        x_uphill_wheel_ratio=0.988,
        clock_fn=lambda: plant.time,
        sleep_fn=plant.sleep,
        settle_s=0.1,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    runner._dock_stats = {
        "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
        "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
    }
    runner._dock_guide = DockReturnGuide(None, 0.0, runner.dock_exit_m, None)
    jsonl_path = tmp_path / "rev.jsonl"
    with open(jsonl_path, "w", encoding="utf-8") as jf:
        _row, status, reason = runner._execute_straight_leg(
            0,
            Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True),
            0.0,
            (-1.5, 0.0),
            0.0,
            jf,
            dock_source=plant,
        )
    assert status == "OK", reason
    rows = [json.loads(line) for line in jsonl_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert rows[0]["dock"]["phase"] == "guide"
    trims = [abs(r["dock"]["trim_deg"]) for r in rows if r.get("dock", {}).get("phase") == "guide"]
    assert trims and max(trims) > 3.0
    assert abs(plant.offset) < 0.020
    assert abs(imu.yaw_deg) <= 1.0
    assert runner._dock_stats["rear_tof_enabled"] is True
    assert runner._dock_stats["tof1_confirmed"] is True
    assert runner._dock_stats["visual_pose_verified"] is True
    assert runner._dock_stats["completion_basis"] == "tof1"


def test_dock_guide_rejects_v_and_roll_jumps_and_supports_center_u():
    guide = DockReturnGuide(None, 0.0, 0.35, center_u=0.52)
    base = DockView(1.0, 0.52, 0.65, 0.08, 0.0)
    centered = guide.update(base, 1.0, 0.8, 0.9, 0.0)
    assert centered.phase == "guide" and centered.error_u == pytest.approx(0.0) and centered.trim_deg == pytest.approx(0.0)
    v_jump = guide.update(replace(base, stamp=1.10, v=0.75), 1.10, 0.8, 0.9, 0.0)
    assert v_jump.phase == "search" and not guide.locked

    assert guide.update(base, 1.2, 0.8, 0.9, 0.0).phase == "guide"
    roll_jump = guide.update(replace(base, stamp=1.30, roll=9.0), 1.30, 0.8, 0.9, 0.0)
    assert roll_jump.phase == "search" and not guide.locked

    shifted = DockReturnGuide(None, 0.0, 0.35, center_u=0.55)
    assert shifted.update(DockView(2.0, 0.50, 0.65, 0.08, 0.0), 2.0, 0.8, 1.9, 0.0).error_u == pytest.approx(-0.05)
    with pytest.raises(ValueError, match="center_u"):
        DockReturnGuide(None, 0.0, 0.35, center_u=1.0)


@pytest.mark.parametrize(
    "mode,expected_prefix",
    [
        ("driver_fault", "DRIVER_FAULT:m1=7,m2=0"),
        ("missing_ack", "DOCK_ENCODER_UNAVAILABLE"),
        ("front_timeout", "TOF_TIMEOUT:TOF4"),
        ("front_edge", "TOF_EDGE:TOF4=400"),
    ],
)
def test_return_pre_motion_interlocks_abort_before_first_command(tmp_path, mode, expected_prefix):
    imu = MockImuReader()

    class InterlockProbe(MockAiCr02Controller):
        commands: list[tuple[int, int]] = []

        def query_driver(self, bus_cmd, timeout_s=0.45):
            d = super().query_driver(bus_cmd, timeout_s)
            if mode == "driver_fault" and bus_cmd == 0x66:
                return replace(d, fault=7)
            if mode == "missing_ack" and bus_cmd == 0x67:
                return replace(d, ack=False)
            return d

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof4":
                if mode == "front_timeout":
                    return None
                if mode == "front_edge":
                    return 400
            return super().query_tof(ch_name, timeout_s)

        def set_tracks(self, d1, c1, d2, c2):
            self.commands.append((c1, c2))
            super().set_tracks(d1, c1, d2, c2)

    ctrl = InterlockProbe(imu)
    ctrl.commands = []
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        counts_per_meter=1_000_000,
        horizontal_scale=1.0,
        stop_file=tmp_path / "stop",
        out_dir=tmp_path,
    )
    runner._dock_stats = {"required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0}
    _row, status, reason = runner._execute_straight_leg(
        0,
        Leg("reverse_to_dock", 0.35, 0.0, 180.0, reverse=True),
        0.0,
        (-1.5, 0.0),
        0.0,
        io.StringIO(),
    )
    assert status == "ABORTED"
    assert reason == expected_prefix
    assert ctrl.commands == []


def test_return_watchdog_refresh_keeps_enable_gap_below_500ms(tmp_path):
    imu = MockImuReader()

    class TimingProbe(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=20_000)
            self.now = 0.0
            self.driving = False
            self.enable_events: list[float] = []
            self.max_gap = 0.0
            self.reversing_steps = 0
            self.tof1_reads = 0

        def latest(self):
            return DockView(self.now, 0.5, 0.68, 0.08, 0.0)

        def set_tracks(self, d1, c1, d2, c2):
            if self.driving and self.enable_events:
                self.max_gap = max(self.max_gap, self.now - self.enable_events[-1])
            self.driving = True
            self.enable_events.append(self.now)
            self.reversing_steps += 1
            super().set_tracks(d1, c1, d2, c2)

        def refresh_tracks(self):
            if self.driving and self.enable_events:
                self.max_gap = max(self.max_gap, self.now - self.enable_events[-1])
            self.enable_events.append(self.now)

        def send_stop(self, disable=False):
            if self.driving and self.enable_events:
                self.max_gap = max(self.max_gap, self.now - self.enable_events[-1])
            self.driving = False
            super().send_stop(disable)

        def query_driver(self, bus_cmd, timeout_s=0.45):
            if self.driving:
                self.now += min(timeout_s, 0.17)
            return super().query_driver(bus_cmd, timeout_s)

        def query_tof(self, ch_name, timeout_s=0.22):
            if self.driving:
                self.now += min(timeout_s, 0.21)
            if ch_name == "tof1":
                self.tof1_reads += 1
                return (300, 280, 220, 160, 112)[min(self.tof1_reads - 1, 4)]
            return 90

    ctrl = TimingProbe()
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        counts_per_meter=1_000_000,
        horizontal_scale=1.0,
        dock_source=ctrl,
        stop_file=tmp_path / "stop",
        out_dir=tmp_path,
        clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    runner._dock_stats = {
        "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
        "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
    }
    runner._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
    _row, status, reason = runner._execute_straight_leg(
        0,
        Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True),
        0.0,
        (-0.165, 0.0),
        0.0,
        io.StringIO(),
        dock_source=ctrl,
    )
    assert status == "OK", reason
    assert runner._dock_stats["rear_tof_enabled"] is True
    assert runner._dock_stats["tof1_confirmed"] is True
    assert ctrl.reversing_steps >= 3
    assert ctrl.max_gap < 0.50


def test_return_route_fallback_steers_within_final_heading_gate_with_default_x_ratio(tmp_path):
    imu = MockImuReader()
    plant = ReturnPlant(imu, 0.0, "no_reference")
    runner = VerticalTrialRunner(
        plant,
        imu,
        horizontal_scale=1.0,
        dock_source=plant,
        vision_lane_mode="off",
        out_dir=tmp_path,
        stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000,
        x_uphill_wheel_ratio=0.988,
        clock_fn=lambda: plant.time,
        sleep_fn=plant.sleep,
        settle_s=0.1,
    )
    orig_stop = plant.send_stop

    def stop_with_yaw_offset(disable=False):
        was_returning = plant.returning
        orig_stop(disable)
        if not was_returning and plant.returning:
            imu.yaw_deg = 2.8

    plant.send_stop = stop_with_yaw_offset
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert summary["dock_return"]["completion_basis"] == "encoder"
    assert summary["dock_return"]["tof1_confirmed"] is False
    assert any(c1 != c2 for c1, c2 in plant.commands)
    assert abs(imu.yaw_deg) <= 1.0


@pytest.mark.parametrize(
    "mode,expected_reason",
    [
        ("missing_final_ack", "DOCK_STOP_UNVERIFIED"),
        ("stale_imu", "IMU_TIMEOUT:0.60s"),
    ],
)
def test_return_rejects_missing_final_ack_and_stale_final_imu(tmp_path, mode, expected_reason):
    imu = MockImuReader()

    class ConfirmProbe(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=20_000)
            self.now = 0.0
            self.final = False

        def send_stop(self, disable=False):
            super().send_stop(disable)
            if disable:
                self.final = True
                if mode == "stale_imu":
                    orig = self.imu.snapshot
                    self.imu.snapshot = lambda: replace(orig(), age_s=0.60)

        def query_driver(self, bus_cmd, timeout_s=0.45):
            d = super().query_driver(bus_cmd, timeout_s)
            if self.final and mode == "missing_final_ack" and bus_cmd == 0x66:
                return replace(d, ack=False)
            return d

        def query_tof(self, ch_name, timeout_s=0.22):
            return 90

    ctrl = ConfirmProbe()
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        counts_per_meter=1_000_000,
        horizontal_scale=1.0,
        stop_file=tmp_path / "stop",
        out_dir=tmp_path,
        clock_fn=lambda: ctrl.now,
        sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
    )
    runner._dock_stats = {"required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0}
    _row, status, reason = runner._execute_straight_leg(
        0,
        Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True),
        0.0,
        (-0.165, 0.0),
        0.0,
        io.StringIO(),
    )
    assert status == "ABORTED"
    assert reason == expected_reason
    assert not runner._dock_stats.get("tof1_confirmed")
