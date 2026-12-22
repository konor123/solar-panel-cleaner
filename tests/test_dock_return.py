import io
import json
import math
import threading
import time
from dataclasses import replace

import numpy as np
import pytest

from spc_control.dock_return import (
    DOCK_RANGE_MAX_MM,
    DOCK_STOP_MM,
    DockFrames,
    DockReturnGuide,
    DockView,
    RearDockFeed,
)
from spc_control.vertical_route import Leg
from spc_control.vertical_runner import (
    MockAiCr02Controller,
    MockImuReader,
    VerticalTrialRunner,
)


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
            endpoint = .20 if self.outbound_legs == 0 else self.travel
            step = min(.005, max(0., endpoint - self.forward))
            self.forward += step
            self.depth += step
            self.pos1 += round(step * 1_000_000)
            self.pos2 -= round(step * 1_000_000)
            return
        assert d1 == d2 == 0
        assert c1 > 0 and c2 > 0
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


def run_approach(tmp_path, offset, fault=None, *, dock_y_offset_m: float = 0.0):
    imu = MockImuReader()
    plant = ReturnPlant(imu, offset, fault)
    runner = VerticalTrialRunner(plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
                                 dock_y_offset_m=dock_y_offset_m,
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
    assert result["rear_tof_enabled"] is True
    assert result["tof1_trigger"] == "encoder_proximity"
    assert result["tof1_confirmed"] is True
    assert result["completion_basis"] == "tof1"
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
    assert summary["status"] == "COMPLETED" and plant.return_moving_reports > 2
    assert summary["dock_return"]["stop_verified"] is False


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
        assert result["rear_tof_enabled"] is True
        assert result["tof1_trigger"] == "encoder_proximity"
        assert result["tof1_confirmed"] is True
        assert result["completion_basis"] == "tof1"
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
    assert result["rear_tof_enabled"] is True
    assert result["tof1_trigger"] == "encoder_proximity"
    assert result["tof1_confirmed"] is True and not result["visual_pose_verified"]
    assert result["completion_basis"] == "tof1"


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
        assert result["rear_tof_enabled"] is True
        assert result["tof1_trigger"] == "vision_lost"
        assert result["tof1_confirmed"] is True
        assert not result["visual_pose_verified"]
        assert result["completion_basis"] == "tof1"


def test_reverse_front_telemetry_does_not_abort_fallback(tmp_path):
    plant, summary = run_approach(tmp_path, 0., "edge")
    assert summary["status"] == "COMPLETED"
    assert plant.stopped_cleanly and len(plant.commands) == 159
    with open(summary["files"]["jsonl"]) as stream:
        assert any(s["tof_mm"].get("tof4") == 400 for s in map(json.loads, stream))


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


@pytest.mark.parametrize("case", ["blind_encoder_proximity", "low_span_encoder_proximity", "sentinel_restored", "sentinel_persistent", "stop_unconfirmed"])
def test_tof1_encoder_proximity_fallback_and_reacquires_on_8190_when_active(tmp_path, case):
    class SentinelPlant(ReturnPlant):
        def __init__(self, imu):
            super().__init__(imu, 0., "no_reference" if case == "blind_encoder_proximity" else None)
            self.tof1_queries = 0
            self.loss_at = None
            self.waiting = False
            self.restarted = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                if self.waiting:
                    assert self.m1_code == self.m2_code == 0 and not self.restarted
                    self.restarted = True
            return super().enable_tofs(mode, channels)

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.tof1_queries += 1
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
            if case == "low_span_encoder_proximity" and self.returning:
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
    if case in ("blind_encoder_proximity", "low_span_encoder_proximity"):
        assert summary["status"] == "COMPLETED", summary["abort_reason"]
        assert plant.tof1_queries > 0
        assert result["rear_tof_enabled"] is True
        assert result["tof1_trigger"] == "encoder_proximity"
        assert result["tof1_started_at_m"] <= (0.60 if case == "blind_encoder_proximity" else 0.15)
        assert result["tof1_confirmed"] is True
        assert result["completion_basis"] == "tof1"
    elif case == "sentinel_restored":
        assert summary["status"] == "COMPLETED", summary["abort_reason"]
        assert plant.restarted and result["tof1_confirmed"] is True
        assert result["completion_basis"] == "tof1"
    elif case == "sentinel_persistent":
        assert summary["status"] == "COMPLETED"
        assert result["tof1_fallback_reason"] == "DOCK_REAR_RANGE_UNAVAILABLE"
        assert plant.restarted and not result["tof1_confirmed"]
        assert len(plant.commands) > plant.loss_at
    else:
        assert summary["status"] == "COMPLETED" and result["rear_unconfirmed"]
        assert not result["tof1_confirmed"]


def test_preflight_rear_tof_stop_failure_warns(tmp_path):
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
    assert summary["status"] == "COMPLETED" and plant.commands
    assert not summary["preflight"]["rear_stop_ack"]
    assert summary["dock_return"]["rear_stop_warn"]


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
    assert result["status"] == "COMPLETED"
    assert not result["dock_return"]["final_heading_ok"]
    assert abs(result["dock_return"]["final_heading_err_deg"]) > 1.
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
    assert dock_res["tof1_confirmed"] is True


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
    assert result["status"] == "COMPLETED"
    assert not result["dock_return"]["final_heading_ok"]
    assert abs(result["dock_return"]["final_heading_err_deg"]) > 1.
    assert "reference" not in dock_res and dock_res["reference_stage"] == "return_only"
    assert "DOCK_ALIGNMENT_LIMIT" not in dock_res["vision_faults"]
    assert dock_res["guided_samples"] > 0
    assert dock_res["rear_tof_enabled"] is True
    assert dock_res["tof1_confirmed"] is True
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
    assert fallback["cmd"] == [0, runner.slow_code, 0, runner.slow_code]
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
            assert c1 > 0 and c2 > 0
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
        ("driver_fault", "DRIVER_FAULT:m1=7"),
        ("missing_pos", "DOCK_ENCODER_UNAVAILABLE"),
        ("missing_ack", None), ("missing_fault", None), ("transient_fault", None), ("transient_pos", None),
        ("front_timeout", None), ("front_edge", None),
    ],
)
def test_return_requires_position_and_rechecks_fault_before_first_command(tmp_path, mode, expected_prefix):
    imu = MockImuReader()

    class InterlockProbe(MockAiCr02Controller):
        commands: list[tuple[int, int]] = []
        initial_reads = 0

        def query_driver(self, bus_cmd, timeout_s=0.45):
            d = super().query_driver(bus_cmd, timeout_s)
            if bus_cmd == 0x66 and not self.commands:
                self.initial_reads += 1
                if mode == "transient_fault" and self.initial_reads == 1:
                    return replace(d, fault=7)
                if mode == "transient_pos" and self.initial_reads <= 2:
                    return replace(d, pos=None)
            if mode == "driver_fault" and bus_cmd == 0x66:
                return replace(d, fault=7)
            if mode == "missing_pos" and bus_cmd == 0x67:
                return replace(d, pos=None)
            if mode == "missing_fault" and bus_cmd == 0x67:
                return replace(d, fault=None)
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
    ctrl.now = 0.
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        counts_per_meter=1_000_000,
        horizontal_scale=1.0,
        stop_file=tmp_path / "stop",
        out_dir=tmp_path,
        clock_fn=lambda: ctrl.now, sleep_fn=lambda dt: setattr(ctrl, "now", ctrl.now + dt),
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
    assert status == ("ABORTED" if expected_prefix else "OK")
    assert reason == expected_prefix
    assert bool(ctrl.commands) == (expected_prefix is None)
    if mode in ("transient_fault", "transient_pos"):
        assert ctrl.initial_reads == (2 if mode == "transient_fault" else 3)
    if mode in ("missing_ack", "missing_fault"):
        assert runner._dock_stats["missing_driver_fields"] == ["m2." + mode.split("_")[1]]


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
                return (300, 280, 260, 240, 220, 180, 160, 112)[min(self.tof1_reads - 1, 7)]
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
    assert summary["dock_return"]["completion_basis"] == "tof1"
    assert summary["dock_return"]["tof1_confirmed"] is True
    assert any(c1 != c2 for c1, c2 in plant.commands)
    assert abs(imu.yaw_deg) <= 1.0


@pytest.mark.parametrize("mode", ["missing_final_ack", "stale_imu", "late_imu", "persistent_fault", "stop"])
def test_return_final_diagnostics_preserve_real_faults_and_stop(tmp_path, mode):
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
                if mode in ("stale_imu", "late_imu"):
                    orig = self.imu.snapshot
                    self.imu.snapshot = lambda: replace(orig(), age_s=2.1 if mode == "late_imu" else .6)
                if mode == "stop":
                    (tmp_path / "stop").touch()

        def query_driver(self, bus_cmd, timeout_s=0.45):
            d = super().query_driver(bus_cmd, timeout_s)
            if self.final and mode == "persistent_fault":
                return replace(d, fault=7)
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
    runner._dock_stats = {"required": False, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0}
    _row, status, reason = runner._execute_straight_leg(
        0,
        Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True),
        0.0,
        (-0.165, 0.0),
        0.0,
        io.StringIO(),
    )
    if mode == "persistent_fault":
        assert status == "ABORTED" and reason.startswith("DRIVER_FAULT:")
    elif mode == "stop":
        assert (status, reason) == ("ABORTED", "STOP_FILE_TRIGGERED")
    else:
        assert status == "OK" and reason is None
        assert runner._dock_stats["stop_verified"] == (mode != "missing_final_ack")
        assert bool(runner._dock_stats.get("final_imu_stale")) == (mode == "late_imu")
    assert not runner._dock_stats.get("tof1_confirmed")


def test_rejected_jump_stays_rejected_after_previous_frame_expires():
    guide = DockReturnGuide(None, 0., .35)
    previous = DockView(1., .5, .6, .06, 0.)
    jumped = replace(previous, stamp=1.15, u=.8)
    frames = DockFrames(jumped.stamp, previous, jumped)
    assert guide.update_frames(frames, 1.32, .5, .95, 0.).phase == "search"
    assert guide.update_frames(frames, 1.38, .5, .95, 0.).phase == "search"
    fresh = replace(previous, stamp=1.39)
    assert guide.update_frames(DockFrames(fresh.stamp, jumped, fresh), 1.4, .5, .95, 0.).phase == "guide"


@pytest.mark.parametrize("paired", [False, True])
def test_return_steering_tapers_at_origin_before_extra_reverse(tmp_path, paired):
    class Camera:
        def latest(self):
            return DockView(now[0], .54, .65, .04, 0.)

    source = Camera()
    now = [0.]
    if paired:
        source.snapshot = lambda: DockFrames(now[0], None, source.latest())
    ctrl = MockAiCr02Controller(MockImuReader(), counts_per_step=20_000)
    runner = VerticalTrialRunner(
        ctrl, ctrl.imu, stop_file=tmp_path / "stop", horizontal_scale=1., counts_per_meter=1_000_000,
        clock_fn=lambda: now[0], sleep_fn=lambda dt: now.__setitem__(0, now[0]+dt),
    )
    runner._dock_guide = DockReturnGuide(None, 0., .35)
    runner._dock_stats = {"guided_samples": 0, "route_samples": 0}
    log = io.StringIO()
    _, status, _ = runner._execute_straight_leg(
        0, Leg("reverse_to_dock", .77, 0., 180., reverse=True), 0., (-.3, 0.), 0., log, dock_source=source,
    )
    samples = list(map(json.loads, log.getvalue().splitlines()))
    assert status == "OK" and samples[0]["dock"]["trim_deg"] < 0
    past = [s for s in samples if s["fwd_counts"][2] < -300_000]
    assert past and all(s["dock"]["trim_deg"] == 0 for s in past)


@pytest.mark.parametrize("loss,cycles,aborted", [("both", 1, False), ("right", 10, False),
                                                 ("both", 9, False), ("both", 10, True)])
def test_return_encoder_loss_requires_ten_consecutive_paired_misses(tmp_path, loss, cycles, aborted):
    class Probe(MockAiCr02Controller):
        steps = 0

        def set_tracks(self, *args):
            self.steps += 1
            super().set_tracks(*args)

        def query_driver(self, bus_cmd, timeout_s=.45):
            sample = super().query_driver(bus_cmd, timeout_s)
            if self.enabled and self.steps <= cycles and (loss == "both" or bus_cmd == 0x66):
                return replace(sample, pos=None)
            return sample

    ctrl = Probe(MockImuReader(), counts_per_step=10_000)
    runner = VerticalTrialRunner(ctrl, ctrl.imu, stop_file=tmp_path / "stop", horizontal_scale=1.,
                                 counts_per_meter=1_000_000, sleep_fn=lambda _: None)
    runner._dock_stats = {"guided_samples": 0, "route_samples": 0}
    _, status, reason = runner._execute_straight_leg(
        0, Leg("reverse_to_dock", 0., 0., 180., reverse=True), 0., (-.2, 0.), 0., io.StringIO(),
    )
    assert runner._dock_stats["encoder_miss_count"] == cycles
    assert (status, reason) == (("ABORTED", "DOCK_ENCODER_UNAVAILABLE") if aborted else ("OK", None))


@pytest.mark.parametrize("mode", ["start_failed", "second_loss", "stop"])
def test_return_rear_fallback_does_not_loop_or_ignore_stop(tmp_path, mode):
    class Probe(ReturnPlant):
        attempts = 0
        readings = 0

        def enable_tofs(self, mode=0, channels=("tof4",)):
            self.attempts += 1
            if scenario == "stop":
                (tmp_path / "stop").touch()
            return scenario == "second_loss"

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.readings += 1
                if self.readings in (2, 3, 4, 6, 7, 8):
                    return None
            return super().query_tof(ch_name, timeout_s)

    scenario = mode
    plant = Probe(MockImuReader(), 0., None)
    runner = VerticalTrialRunner(plant, plant.imu, horizontal_scale=1., dock_source=plant,
                                 vision_lane_mode="off", out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.,
                                 clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=.1)
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    if mode == "start_failed":
        assert 1 <= plant.attempts <= 8
    else:
        assert plant.attempts == 1
    if scenario == "stop":
        assert summary["abort_reason"] == "STOP_FILE_TRIGGERED"
    else:
        dock = summary["dock_return"]
        assert summary["status"] == "COMPLETED" and dock["completion_basis"] == "vision"
        expected = "DOCK_REAR_START_FAILED" if mode == "start_failed" else "DOCK_REAR_RANGE_UNAVAILABLE"
        assert dock["tof1_fallback_reason"] == expected
        assert len(plant.commands) == (159 if mode == "second_loss" else 160) and not dock["tof1_confirmed"]
        if mode == "second_loss":
            assert dock.get("close_tof1_fallback_clamped") is True


def test_vision_lost_enables_tof1_survives_far_sentinel_and_completes_close_range(tmp_path):
    class ShortfallPlant(ReturnPlant):
        travel = 1.60

        def __init__(self, imu):
            super().__init__(imu, 0.0, None)
            # ReturnPlant.set_tracks adds outbound travel (1.60 m), so return starts at 2.60 m.
            self.depth = 1.00
            self.out_of_range_hits = 0

        def route(self, exit_distance):
            return [
                Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("shift_lane", -self.travel, 0., 180.),
                Leg("reverse_to_dock", 0.0, 0., 180., reverse=True),
            ]

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 1:
                super().set_tracks(d1, c1, d2, c2)
                return
            assert d1 == d2 == 0
            self.commands.append((c1, c2))
            step = 0.01
            self.imu.yaw_deg += 0.1 * (c2 - c1)
            yaw = math.radians(self.imu.yaw_deg)
            self.depth -= step * math.cos(yaw)
            self.offset += step * math.sin(yaw)
            self.pos1 -= 10_000
            self.pos2 += 10_000
            self.enabled = True

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                dist_mm = round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))
                if dist_mm > 2000:
                    self.out_of_range_hits += 1
                    return 8190
                return dist_mm
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            if not self.returning:
                return None
            # Initially visible from afar, then lost before entering 2 m ToF1 range.
            if self.depth > 2.50:
                return DockView(self.time, 0.50, 0.65, 0.04, 0.0)
            return None

    imu = MockImuReader()
    plant = ShortfallPlant(imu)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=0.05,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    dock = summary["dock_return"]
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    assert dock["rear_tof_enabled"] is True
    assert dock["tof1_trigger"] == "vision_lost"
    assert dock["tof1_out_of_range_count"] > 0
    assert "tof1_fallback_reason" not in dock
    assert dock["tof1_extended_counts"] > 0
    assert dock["tof1_confirmed"] is True
    assert dock["completion_basis"] == "tof1"
    with open(summary["files"]["jsonl"]) as stream:
        rev = [r for r in map(json.loads, stream) if r["action"] == "reverse_to_dock"]
    assert rev
    assert any(r["dock"]["span"] == pytest.approx(0.04) for r in rev)
    lost_rows = [r for r in rev if r["dock"]["steering"] == "route"]
    assert lost_rows and all(r["dock"]["target_yaw_deg"] == 0.0 for r in lost_rows)


def test_far_single_frame_vision_glare_does_not_trigger_vision_lost_tof1(tmp_path):
    class GlarePlant(ReturnPlant):
        travel = 3.40

        def __init__(self, imu, case):
            super().__init__(imu, 0.0, None)
            self.depth = 3.60
            self.case = case
            self.tof1_enabled_at_depth = None

        def route(self, exit_distance):
            return [
                Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("shift_lane", -self.travel, 0., 180.),
                Leg("reverse_to_dock", 0.0, 0., 180., reverse=True),
            ]

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels and self.tof1_enabled_at_depth is None:
                self.tof1_enabled_at_depth = self.depth
            return super().enable_tofs(mode, channels)

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 1:
                super().set_tracks(d1, c1, d2, c2)
                return
            self.commands.append((c1, c2))
            self.depth -= 0.02
            self.pos1 -= 20_000
            self.pos2 += 20_000
            self.enabled = True

        def latest(self):
            if not self.returning:
                return None
            if self.case == "single_glare" and len(self.commands) == 10:
                return DockView(self.time, 0.56, 0.65, 0.0133, 0.0)
            if self.case == "multi_far_deferred" and 5 <= len(self.commands) <= 7:
                return DockView(self.time, 0.50, 0.65, 0.04, 0.0)
            return None

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                dist_mm = round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))
                return 8191 if dist_mm > 2000 else dist_mm
            return super().query_tof(ch_name, timeout_s)

    # (a) Single tiny glare frame at far range never enables ToF1.
    imu_a = MockImuReader()
    plant_a = GlarePlant(imu_a, "single_glare")
    runner_a = VerticalTrialRunner(
        plant_a, imu_a, horizontal_scale=1.0, dock_source=plant_a, vision_lane_mode="off",
        out_dir=tmp_path / "a", stop_file=tmp_path / "stop_a",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant_a.time, sleep_fn=plant_a.sleep, settle_s=0.05,
    )
    runner_a._build_route = lambda: plant_a.route(runner_a.dock_exit_m)
    res_a = runner_a.run()
    assert res_a["status"] == "COMPLETED"
    assert res_a["dock_return"]["tof1_trigger"] == "encoder_proximity"
    assert res_a["dock_return"]["tof1_started_at_m"] <= 0.85
    assert plant_a.tof1_enabled_at_depth is not None and plant_a.tof1_enabled_at_depth < 6.50

    # (b) Multi-frame far loss waits until to_origin <= 1.5 m before enabling ToF1.
    imu_b = MockImuReader()
    plant_b = GlarePlant(imu_b, "multi_far_deferred")
    runner_b = VerticalTrialRunner(
        plant_b, imu_b, horizontal_scale=1.0, dock_source=plant_b, vision_lane_mode="off",
        out_dir=tmp_path / "b", stop_file=tmp_path / "stop_b",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant_b.time, sleep_fn=plant_b.sleep, settle_s=0.05,
    )
    runner_b._build_route = lambda: plant_b.route(runner_b.dock_exit_m)
    res_b = runner_b.run()
    dock_b = res_b["dock_return"]
    assert res_b["status"] == "COMPLETED"
    assert dock_b["rear_tof_enabled"] is True
    assert dock_b["tof1_trigger"] == "vision_lost"
    assert dock_b["tof1_started_at_m"] <= 1.5


def test_tof1_warmup_none_and_transient_sunlight_dropouts_do_not_trigger_fallback(tmp_path):
    class DropoutPlant(ReturnPlant):
        travel = 2.30

        def __init__(self, imu):
            super().__init__(imu, 0.0, None)
            self.tof1_calls = 0
            self.in_range_calls = 0

        def route(self, exit_distance):
            return [
                Leg("exit_dock", -exit_distance, 0., 180.),
                Leg("shift_lane", -self.travel, 0., 180.),
                Leg("reverse_to_dock", 0.0, 0., 180., reverse=True),
            ]

        def set_tracks(self, d1, c1, d2, c2):
            if d1 == d2 == 1:
                super().set_tracks(d1, c1, d2, c2)
                return
            self.commands.append((c1, c2))
            self.depth -= 0.01
            self.pos1 -= 10_000
            self.pos2 += 10_000
            self.enabled = True

        def latest(self):
            if not self.returning:
                return None
            if self.depth > 2.50:
                return DockView(self.time, 0.50, 0.65, 0.04, 0.0)
            return None

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                self.tof1_calls += 1
                if self.tof1_calls in (1, 2):
                    return None
                dist_mm = round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))
                if dist_mm > 2000:
                    return 8191
                self.in_range_calls += 1
                if self.in_range_calls in (5, 10, 11):
                    return 8191 if self.in_range_calls == 5 else None
                return dist_mm
            return super().query_tof(ch_name, timeout_s)

    imu = MockImuReader()
    plant = DropoutPlant(imu)
    runner = VerticalTrialRunner(
        plant, imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
        out_dir=tmp_path, stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant.time, sleep_fn=plant.sleep, settle_s=0.05,
    )
    runner._build_route = lambda: plant.route(runner.dock_exit_m)
    summary = runner.run()
    dock = summary["dock_return"]
    assert summary["status"] == "COMPLETED"
    assert dock["tof1_warmup_miss_count"] == 2
    assert dock["tof1_transient_miss_count"] >= 2
    assert dock.get("tof1_reacquire_attempted") is not True
    assert "tof1_fallback_reason" not in dock
    assert dock["tof1_confirmed"] is True
    assert dock["completion_basis"] == "tof1"


def test_tof1_120mm_overrides_extra_reverse_and_stops_immediately_without_seating(tmp_path):
    assert DOCK_STOP_MM == 120
    assert DOCK_RANGE_MAX_MM == 125

    class ImmediateStopPlant(ReturnPlant):
        def __init__(self, imu, readings, *, ready_mm=None):
            super().__init__(imu, 0.0, None)
            self.depth = self.depth_at_dock + 0.15
            self.readings = list(readings)
            self.ready_mm = ready_mm
            self.tof1_reads = 0
            self.stop_read_cmd_count: int | None = None
            self.cmds_after_enable: int | None = None
            self.stopped_mode = False
            self.tof1_enabled = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                self.tof1_enabled = True
                self.cmds_after_enable = 0
            return super().enable_tofs(mode, channels)

        def set_tracks(self, d1, c1, d2, c2):
            if self.tof1_enabled and self.cmds_after_enable is not None:
                self.cmds_after_enable += 1
            super().set_tracks(d1, c1, d2, c2)

        def send_stop(self, disable=False):
            super().send_stop(disable)
            if self.returning and disable:
                self.stopped_mode = True

        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name == "tof1":
                if self.stopped_mode:
                    return 120
                if self.ready_mm is not None and self.tof1_reads == 0:
                    self.tof1_reads += 1
                    return self.ready_mm
                idx = self.tof1_reads
                self.tof1_reads += 1
                val = self.readings[min(idx, len(self.readings) - 1)]
                if val == 120 and self.stop_read_cmd_count is None:
                    self.stop_read_cmd_count = len(self.commands)
                return val
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            return DockView(self.time, 0.5, 0.68, 0.08, 0.0)

    # (a) Approach through <= 150 mm keeps both tracks active, ignores invalid values,
    #     and stops on the very first valid ToF1 <= 120 mm reading with zero extra commands.
    imu_a = MockImuReader()
    plant_a = ImmediateStopPlant(
        imu_a,
        [160, 145, None, 0, 8190, 8191, 65535, 130, 120],
    )
    plant_a.returning = True
    runner_a = VerticalTrialRunner(
        plant_a, imu_a, horizontal_scale=1.0, dock_source=plant_a, vision_lane_mode="off",
        out_dir=tmp_path / "a", stop_file=tmp_path / "stop_a",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant_a.time, sleep_fn=plant_a.sleep, settle_s=0.05,
    )
    runner_a._dock_stats = {
        "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
        "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
        "stop_threshold_mm": DOCK_STOP_MM,
    }
    runner_a._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
    log_a = tmp_path / "a.jsonl"
    with open(log_a, "w", encoding="utf-8") as jf:
        _row, status_a, reason_a = runner_a._execute_straight_leg(
            0, Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True), 0.0, (-0.25, 0.0), 0.0, jf,
            dock_source=plant_a,
        )
    assert status_a == "OK", reason_a
    assert plant_a.stopped_cleanly is True
    assert plant_a.stop_read_cmd_count is not None
    assert len(plant_a.commands) == plant_a.stop_read_cmd_count
    assert all(c1 > 0 and c2 > 0 for c1, c2 in plant_a.commands)
    assert not any(k.startswith("dock_seat") or k == "seat_threshold_mm" for k in runner_a._dock_stats)
    assert "tof1_extended_counts" not in runner_a._dock_stats
    assert runner_a._dock_stats["tof1_confirmed"] is True
    assert runner_a._dock_stats["completion_basis"] == "tof1"
    rows_a = [json.loads(line) for line in log_a.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert rows_a and all("seating" not in r["dock"] and "seat_wheel" not in r["dock"] for r in rows_a)

    # (b) First ready reading <= 120 mm right after prox_trigger stops with 0 further drive cycles.
    imu_b = MockImuReader()
    plant_b = ImmediateStopPlant(imu_b, [120], ready_mm=120)
    plant_b.returning = True
    runner_b = VerticalTrialRunner(
        plant_b, imu_b, horizontal_scale=1.0, dock_source=plant_b, vision_lane_mode="off",
        out_dir=tmp_path / "b", stop_file=tmp_path / "stop_b",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant_b.time, sleep_fn=plant_b.sleep, settle_s=0.05,
    )
    runner_b._dock_stats = {
        "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
        "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
        "stop_threshold_mm": DOCK_STOP_MM,
    }
    runner_b._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
    _row, status_b, reason_b = runner_b._execute_straight_leg(
        0, Leg("reverse_to_dock", 0.0, 0.0, 180.0, reverse=True), 0.0, (-0.25, 0.0), 0.0, io.StringIO(),
        dock_source=plant_b,
    )
    assert status_b == "OK", reason_b
    assert plant_b.tof1_enabled is True
    assert plant_b.cmds_after_enable == 0
    assert plant_b.stopped_cleanly is True
    assert runner_b._dock_stats["tof1_confirmed"] is True
    assert runner_b._dock_stats["completion_basis"] == "tof1"

    # (c) ToF1 <= 120 mm strictly supersedes remaining 20% extra reverse past the dock origin.
    imu_c = MockImuReader()
    plant_c = ImmediateStopPlant(imu_c, [160, 145, 130, 120])
    plant_c.returning = True
    runner_c = VerticalTrialRunner(
        plant_c, imu_c, horizontal_scale=1.0, dock_source=plant_c, vision_lane_mode="off",
        out_dir=tmp_path / "c", stop_file=tmp_path / "stop_c",
        counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant_c.time, sleep_fn=plant_c.sleep, settle_s=0.05,
    )
    runner_c._dock_stats = {
        "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
        "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
        "stop_threshold_mm": DOCK_STOP_MM,
    }
    runner_c._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
    row_c, status_c, reason_c = runner_c._execute_straight_leg(
        0, Leg("reverse_to_dock", 0.54, 0.0, 180.0, reverse=True), 0.0, (-0.25, 0.0), 0.0, io.StringIO(),
        dock_source=plant_c,
    )
    assert status_c == "OK", reason_c
    assert plant_c.stopped_cleanly is True
    assert plant_c.stop_read_cmd_count is not None
    assert len(plant_c.commands) == plant_c.stop_read_cmd_count
    assert abs(row_c["enc_dist_avg_cm"]) < 70.0
    assert runner_c._dock_stats["extra_reverse_m"] == pytest.approx(0.54)
    assert runner_c._dock_stats["tof1_confirmed"] is True
    assert runner_c._dock_stats["completion_basis"] == "tof1"


def test_problem1_heavy_slip_and_problem3_blind_and_double_blind_safety(tmp_path):
    class DockScenarioPlant(MockAiCr02Controller):
        def __init__(
            self,
            imu,
            *,
            start_dist_m: float,
            slip: float = 0.0,
            blind: bool = False,
            low_span: bool = False,
            tof1_fail_start: bool = False,
            tof1_fixed_mm: int | None = None,
            dropout_at_mm: int | None = None,
            step_m: float = 0.02,
        ):
            super().__init__(imu, counts_per_step=20_000)
            self.depth_at_dock = 0.30
            self.depth = self.depth_at_dock + start_dist_m
            self.slip = slip
            self.blind = blind
            self.low_span = low_span
            self.tof1_fail_start = tof1_fail_start
            self.tof1_fixed_mm = tof1_fixed_mm
            self.dropout_at_mm = dropout_at_mm
            self.dropout_active = False
            self.step_m = step_m
            self.now = 0.0
            self.cmds = 0
            self.stop_read_cmd = None
            self.stopped_m = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels and self.tof1_fail_start:
                return False
            return super().enable_tofs(mode, channels)

        def set_tracks(self, d1, c1, d2, c2):
            self.cmds += 1
            enc_counts = round(self.step_m * (1.0 + self.slip) * 1_000_000)
            self.depth -= self.step_m
            self.pos1 -= enc_counts
            self.pos2 += enc_counts
            self.enabled = True
            self.now += 0.02

        def send_stop(self, disable=False, *, stop_roller=None):
            super().send_stop(disable=disable, stop_roller=stop_roller)
            if disable:
                self.stopped_m = True

        def _mm(self):
            if self.tof1_fixed_mm is not None:
                return self.tof1_fixed_mm
            return round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))

        def query_tof(self, ch, timeout_s=0.22):
            self.now += 0.01
            if ch == "tof1":
                mm = self._mm()
                if self.stopped_m:
                    return mm
                if self.dropout_at_mm is not None and mm <= self.dropout_at_mm:
                    self.dropout_active = True
                if self.dropout_active:
                    return None
                if mm > 2000:
                    return 8191
                if mm <= DOCK_STOP_MM and self.stop_read_cmd is None:
                    self.stop_read_cmd = self.cmds
                return mm
            return 90

        def latest(self):
            if self.blind:
                return None
            span = 0.06 if self.low_span else min(0.20, 0.12 * self.depth_at_dock / max(0.25, self.depth))
            return DockView(self.now, 0.5, 0.68, span, 0.0)

    def _run_case(name, plant, extra_m, origin_m):
        runner = VerticalTrialRunner(
            plant, plant.imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
            out_dir=tmp_path / name, stop_file=tmp_path / f"stop_{name}",
            counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
            clock_fn=lambda: plant.now, sleep_fn=lambda dt: setattr(plant, "now", plant.now + dt), settle_s=0.0,
        )
        runner._dock_stats = {
            "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
            "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
            "stop_threshold_mm": DOCK_STOP_MM,
        }
        runner._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
        row, status, reason = runner._execute_straight_leg(
            0, Leg("reverse_to_dock", extra_m, 0.0, 180.0, reverse=True),
            0.0, (-origin_m, 0.0), 0.0, io.StringIO(), dock_source=plant,
        )
        return runner._dock_stats, row, status, reason

    # (a) Heavy slip (+28% on 4.2m panel, low span < 0.075): encoder_proximity + laser close finish.
    pa = DockScenarioPlant(MockImuReader(), start_dist_m=4.20, slip=0.28, low_span=True)
    da, _ra, sa, _ = _run_case("a_slip28", pa, 0.84, 4.20)
    assert sa == "OK" and da["tof1_trigger"] == "encoder_proximity"
    assert da["tof1_extended_counts"] > 0
    assert da["tof1_confirmed"] is True and da["completion_basis"] == "tof1"
    assert pa.stop_read_cmd == pa.cmds

    # (b) No extension beyond +20% when ToF1 > 1000 mm at target limit.
    pb = DockScenarioPlant(MockImuReader(), start_dist_m=2.0, tof1_fixed_mm=1200)
    db, _rb, sb, _ = _run_case("b_far_no_ext", pb, 0.20, 0.80)
    assert sb == "OK" and "tof1_extended_counts" not in db

    # (c) Blind camera with healthy ToF1 stops near x=0.0 instead of driving +20% extra reverse.
    pc = DockScenarioPlant(MockImuReader(), start_dist_m=1.00, blind=True)
    dc, rc, sc, _ = _run_case("c_blind_tof1", pc, 0.20, 1.00)
    assert sc == "OK" and dc["tof1_trigger"] == "encoder_proximity"
    assert dc["tof1_confirmed"] is True and dc["completion_basis"] == "tof1"
    assert abs(rc["enc_dist_avg_cm"]) < 105.0

    # (d) Double-blind (blind camera + ToF1 start fails) continues along the existing +20% path.
    pd = DockScenarioPlant(MockImuReader(), start_dist_m=1.00, blind=True, tof1_fail_start=True)
    dd, rd, sd, _ = _run_case("d_double_blind", pd, 0.20, 1.00)
    assert sd == "OK" and "extra_reverse_clamped_blind" not in dd
    assert dd["tof1_fallback_reason"] == "DOCK_REAR_START_FAILED"
    assert abs(rd["enc_dist_avg_cm"]) >= 118.0

    # (e) Close ToF1 dropout (131 mm -> None x3) clamps remaining extra reverse to ~5 cm.
    pe = DockScenarioPlant(MockImuReader(), start_dist_m=1.00, dropout_at_mm=131)
    de, re_row, se, _ = _run_case("e_close_dropout", pe, 0.50, 1.00)
    assert se == "OK" and de["close_tof1_fallback_clamped"] is True
    assert abs(re_row["enc_dist_avg_cm"]) < 116.0


def test_dock_return_close_fast_poll_boundary_retry_and_fallback_clamp(tmp_path):
    class ClosePollPlant(MockAiCr02Controller):
        def __init__(
            self,
            imu,
            *,
            start_dist_m: float,
            slip: float = 0.0,
            blind: bool = False,
            low_span: bool = False,
            dropout_at_mm: int | None = None,
            drop_once_at_rem_le: int | None = None,
            step_m: float = 0.02,
        ):
            super().__init__(imu, counts_per_step=20_000)
            self.depth_at_dock = 0.30
            self.depth = self.depth_at_dock + start_dist_m
            self.slip = slip
            self.blind = blind
            self.low_span = low_span
            self.dropout_at_mm = dropout_at_mm
            self.dropout_active = False
            self.drop_once_at_rem_le = drop_once_at_rem_le
            self.drop_once_done = False
            self.target_counts = round((start_dist_m + round(start_dist_m * 0.20, 6)) * 1_000_000)
            self.step_m = step_m
            self.now = 0.0
            self.cmds: list[tuple[int, int]] = []
            self.stopped_m = False
            self.tof_queries_close: list[str] = []
            self.drv_queries_close: list[int] = []
            self.close_mode = False

        def set_tracks(self, d1, c1, d2, c2):
            self.cmds.append((c1, c2))
            self.m1_code, self.m2_code = c1, c2
            enc_counts = round(self.step_m * (1.0 + self.slip) * 1_000_000)
            self.depth = max(self.depth_at_dock, self.depth - self.step_m)
            self.pos1 -= enc_counts
            self.pos2 += enc_counts
            self.enabled = True
            self.now += 0.02

        def send_stop(self, disable=False, *, stop_roller=None):
            super().send_stop(disable=disable, stop_roller=stop_roller)
            if disable:
                self.stopped_m = True

        def _mm(self):
            return round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))

        def query_driver(self, bus_cmd, timeout_s=0.45):
            if self.close_mode and not self.stopped_m:
                self.drv_queries_close.append(bus_cmd)
            return super().query_driver(bus_cmd, timeout_s)

        def query_tof(self, ch, timeout_s=0.22):
            self.now += 0.01
            if self.close_mode and self.m1_code > 0 and self.m2_code > 0 and not self.stopped_m:
                self.tof_queries_close.append(ch)
            if ch == "tof1":
                mm = self._mm()
                if self.stopped_m:
                    return mm
                if self.drop_once_at_rem_le is not None and not self.drop_once_done:
                    rem = self.target_counts - (-0.5 * (self.pos1 - self.pos2))
                    if rem <= self.drop_once_at_rem_le:
                        self.drop_once_done = True
                        return None
                if self.dropout_active:
                    return None
                if self.dropout_at_mm is not None and mm <= self.dropout_at_mm:
                    self.dropout_active = True
                    return mm
                if mm <= 350:
                    self.close_mode = True
                return 8191 if mm > 2000 else mm
            return 90

        def latest(self):
            if self.blind:
                return None
            span = 0.06 if self.low_span else min(0.20, 0.12 * self.depth_at_dock / max(0.25, self.depth))
            return DockView(self.now, 0.5, 0.68, span, 0.0)

    def _run(name, plant, extra_m, origin_m):
        runner = VerticalTrialRunner(
            plant, plant.imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
            out_dir=tmp_path / name, stop_file=tmp_path / f"stop_{name}",
            counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
            clock_fn=lambda: plant.now, sleep_fn=lambda dt: setattr(plant, "now", plant.now + dt), settle_s=0.0,
        )
        runner._dock_stats = {
            "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
            "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
            "stop_threshold_mm": DOCK_STOP_MM,
        }
        runner._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
        jf = io.StringIO()
        row, status, reason = runner._execute_straight_leg(
            0, Leg("reverse_to_dock", extra_m, 0.0, 180.0, reverse=True),
            0.0, (-origin_m, 0.0), 0.0, jf, dock_source=plant,
        )
        rows = [json.loads(line) for line in jf.getvalue().splitlines() if line.strip()]
        return runner._dock_stats, row, status, reason, rows

    # (a) UR2: single transient None at +20% boundary retries once and extends to <= 120 mm.
    pa = ClosePollPlant(MockImuReader(), start_dist_m=4.20, slip=0.28, low_span=True, drop_once_at_rem_le=30_000)
    da, _ra, sa, _rsna, _rowsa = _run("ur2_retry", pa, 0.84, 4.20)
    assert sa == "OK" and pa.drop_once_done is True
    assert da["tof1_extended_counts"] > 0
    assert da["tof1_confirmed"] is True and da["completion_basis"] == "tof1"

    # (b) OT2c: permanent dropout at 212 mm (<= 350 mm) clamps to reference progress and drives at code 13.
    pb = ClosePollPlant(MockImuReader(), start_dist_m=1.00, dropout_at_mm=212, step_m=0.02)
    db, rb, sb, _rsnb, rowsb = _run("ot2c_clamp", pb, 0.50, 1.00)
    assert sb == "OK" and db.get("close_tof1_fallback_clamped") is True
    assert abs(rb["enc_dist_avg_cm"]) < 105.0
    after_clamp_cmds = [r["cmd"] for r in rowsb if r["tof1_active"] is False and r["fwd_counts"][2] < -920_000]
    assert after_clamp_cmds and all(c[1] == 13 and c[3] == 13 for c in after_clamp_cmds)

    # (c) close_tof1_approach skips tof4/tof3, alternates 0x66/0x67, and breaks cleanly on mid-cycle ToF1 <= 120.
    pc = ClosePollPlant(MockImuReader(), start_dist_m=0.60, step_m=0.015)
    dc, _rc, sc, _rsnc, rowsc = _run("fast_poll", pc, 0.12, 0.60)
    assert sc == "OK" and dc["tof1_confirmed"] is True
    assert "tof4" not in pc.tof_queries_close
    assert "tof3" not in pc.tof_queries_close
    assert "tof1" in pc.tof_queries_close
    assert len(pc.drv_queries_close) >= 2
    assert all(a != b for a, b in zip(pc.drv_queries_close, pc.drv_queries_close[1:]))
    assert dc["guided_samples"] + dc["route_samples"] == len(rowsc) == len(pc.cmds)

    # (d) 4.20 m panel encoder_proximity thresholds: blind <= 1.00 m (> 0.60 m), low-span <= 0.60 m (> 0.15 m).
    pd_blind = ClosePollPlant(MockImuReader(), start_dist_m=4.20, blind=True)
    dd_blind, _r, sd1, _rsn, _rows = _run("blind_4p2", pd_blind, 0.84, 4.20)
    assert sd1 == "OK" and dd_blind["tof1_trigger"] == "encoder_proximity"
    assert 0.60 < dd_blind["tof1_started_at_m"] <= 1.00

    pd_low = ClosePollPlant(MockImuReader(), start_dist_m=4.20, low_span=True)
    dd_low, _r, sd2, _rsn, _rows = _run("lowspan_4p2", pd_low, 0.84, 4.20)
    assert sd2 == "OK" and dd_low["tof1_trigger"] == "encoder_proximity"
    assert 0.15 < dd_low["tof1_started_at_m"] <= 0.60


def test_tof1_cooldown_start_retry_and_probe_auto_recovery(tmp_path):
    class RecoveryPlant(MockAiCr02Controller):
        def __init__(
            self,
            imu,
            *,
            start_dist_m: float = 1.50,
            fail_starts: int = 0,
            glare_between_mm: tuple[int, int] | None = None,
            warmup_nones: int = 0,
            probe_immediate_mm: int | None = None,
            step_m: float = 0.02,
            dt_per_cmd: float = 0.40,
        ):
            super().__init__(imu, counts_per_step=20_000)
            self.depth_at_dock = 0.30
            self.depth = self.depth_at_dock + start_dist_m
            self.fail_starts = fail_starts
            self.glare_between_mm = glare_between_mm
            self.warmup_nones_left = warmup_nones
            self.probe_immediate_mm = probe_immediate_mm
            self.step_m = step_m
            self.dt_per_cmd = dt_per_cmd
            self.now = 0.0
            self.start_attempts = 0
            self.stop_rear_calls = 0
            self.cmds: list[tuple[int, int]] = []
            self.stop_read_cmd: int | None = None
            self.stopped_m = False
            self.in_probe_hit = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                self.start_attempts += 1
                if self.start_attempts <= self.fail_starts:
                    return False
            return super().enable_tofs(mode, channels)

        def stop_rear_tof(self):
            self.stop_rear_calls += 1
            return True

        def set_tracks(self, d1, c1, d2, c2):
            self.cmds.append((c1, c2))
            self.m1_code, self.m2_code = c1, c2
            self.depth = max(self.depth_at_dock, self.depth - self.step_m)
            enc = round(self.step_m * 1_000_000)
            self.pos1 -= enc
            self.pos2 += enc
            self.enabled = True
            self.now += self.dt_per_cmd

        def send_stop(self, disable=False, *, stop_roller=None):
            super().send_stop(disable=disable, stop_roller=stop_roller)
            if disable:
                self.stopped_m = True

        def _mm(self):
            return round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))

        def query_tof(self, ch, timeout_s=0.22):
            self.now += 0.02
            if ch != "tof1":
                return 90
            mm = self._mm()
            if self.stopped_m:
                return self.probe_immediate_mm if self.probe_immediate_mm is not None and self.in_probe_hit else mm
            if self.warmup_nones_left > 0:
                self.warmup_nones_left -= 1
                return None
            if self.glare_between_mm is not None:
                lo, hi = self.glare_between_mm
                if lo < mm <= hi:
                    return None
                if self.probe_immediate_mm is not None and mm <= lo:
                    self.in_probe_hit = True
                    self.stop_read_cmd = len(self.cmds)
                    return self.probe_immediate_mm
            if mm <= DOCK_STOP_MM and self.stop_read_cmd is None:
                self.stop_read_cmd = len(self.cmds)
            return mm

        def latest(self):
            return None

    def _run(name, plant, origin_m=1.50, extra_m=0.30):
        runner = VerticalTrialRunner(
            plant, plant.imu, horizontal_scale=1.0, dock_source=plant, vision_lane_mode="off",
            out_dir=tmp_path / name, stop_file=tmp_path / f"stop_{name}",
            counts_per_meter=1_000_000, x_uphill_wheel_ratio=1.0,
            clock_fn=lambda: plant.now, sleep_fn=lambda dt: setattr(plant, "now", plant.now + dt), settle_s=0.0,
        )
        runner._dock_stats = {
            "required": True, "docked_yaw_deg": 0.0, "guided_samples": 0, "route_samples": 0,
            "rear_tof_enabled": False, "tof1_confirmed": False, "visual_pose_verified": False,
            "stop_threshold_mm": DOCK_STOP_MM,
        }
        runner._dock_guide = DockReturnGuide(None, 0.0, 0.35, None)
        row, status, reason = runner._execute_straight_leg(
            0, Leg("reverse_to_dock", extra_m, 0.0, 180.0, reverse=True),
            0.0, (-origin_m, 0.0), 0.0, io.StringIO(), dock_source=plant,
        )
        return runner._dock_stats, row, status, reason

    # (a) ToF1 start fails 4 times then recovers on attempt 5 (past old cap of 3) after cooldowns.
    pa = RecoveryPlant(MockImuReader(), start_dist_m=4.00, fail_starts=4, step_m=0.04, dt_per_cmd=0.45)
    da, _ra, sa, _ = _run("retry_5th", pa, origin_m=4.00, extra_m=0.80)
    assert sa == "OK" and pa.start_attempts == 5
    assert da["tof1_start_attempts"] == 5
    assert da["tof1_recovered_count"] == 1
    assert "tof1_fallback_reason" not in da
    assert da["tof1_confirmed"] is True and da["completion_basis"] == "tof1"
    assert pa.stop_read_cmd == len(pa.cmds)

    # (b) Persistent ToF1 start failure caps strictly at 8 attempts without looping indefinitely.
    pb = RecoveryPlant(MockImuReader(), start_dist_m=4.00, fail_starts=99, step_m=0.02, dt_per_cmd=0.60)
    db, _rb, sb, _ = _run("retry_cap", pb, origin_m=4.00, extra_m=0.80)
    assert sb == "OK" and pb.start_attempts == 8
    assert db["tof1_start_attempts"] == 8
    assert db["tof1_fallback_reason"] == "DOCK_REAR_START_FAILED"

    # (c1) Mid/far glare dropout (> 350 mm) keeps ToF1 ranging, probes every 2.0 s, and recovers.
    pc1 = RecoveryPlant(
        MockImuReader(), start_dist_m=4.00, glare_between_mm=(260, 750), step_m=0.02, dt_per_cmd=0.35
    )
    dc1, _rc1, sc1, _ = _run("probe_recover", pc1, origin_m=4.00, extra_m=0.80)
    assert sc1 == "OK" and pc1.stop_rear_calls == 0
    assert dc1["tof1_probe_count"] >= 1
    assert dc1["tof1_recovered_count"] == 1
    assert "tof1_fallback_reason" not in dc1
    assert dc1["tof1_confirmed"] is True and dc1["completion_basis"] == "tof1"
    assert pc1.stop_read_cmd == len(pc1.cmds)

    # (c2) Probe returning <= 120 mm stops immediately with zero extra drive commands.
    pc2 = RecoveryPlant(
        MockImuReader(), start_dist_m=4.00, glare_between_mm=(260, 750),
        probe_immediate_mm=115, step_m=0.02, dt_per_cmd=0.35,
    )
    dc2, _rc2, sc2, _ = _run("probe_stop115", pc2, origin_m=4.00, extra_m=0.80)
    assert sc2 == "OK" and pc2.stop_rear_calls == 0
    assert dc2["tof1_recovered_count"] == 1
    assert dc2["tof1_confirmed"] is True
    assert pc2.stop_read_cmd == len(pc2.cmds)

    # (d) Warmup tolerates 5 consecutive None reads on encoder_proximity (limit = 6).
    pd_w = RecoveryPlant(MockImuReader(), start_dist_m=1.00, warmup_nones=5, step_m=0.02, dt_per_cmd=0.20)
    dd_w, _rdw, sd_w, _ = _run("warmup_5", pd_w, origin_m=1.00, extra_m=0.20)
    assert sd_w == "OK"
    assert dd_w["tof1_warmup_miss_count"] == 5
    assert "tof1_fallback_reason" not in dd_w
    assert dd_w["tof1_confirmed"] is True


def test_dock_guide_y_offset_unit_and_validation():
    guide = DockReturnGuide(None, 0.0, 0.35, y_offset_m=0.10)
    # At y=0, yaw=0 (u=0.50, span=0.090): target_u=0.60 -> error_u=-0.10 -> positive (CCW/+Y) trim.
    d_zero = guide.update(DockView(1.0, 0.50, 0.65, 0.090, 0.0), 1.0, 0.8, 0.9, 0.0)
    assert d_zero.phase == "guide"
    assert d_zero.error_u == pytest.approx(-0.10)
    assert d_zero.trim_deg > 0.0

    # At y=+0.10 m, yaw=0 (u=0.60, span=0.090): zero error, zero trim, and aligned_at_dock passes.
    at_target = DockView(1.1, 0.60, 0.65, 0.090, 0.0)
    # Span >= 0.095 is required for final aligned_at_dock without exit reference.
    at_dock = DockView(1.2, 0.60, 0.65, 0.090, 0.0)
    d_tgt = guide.update(at_target, 1.1, 0.8, 0.9, 0.0)
    assert d_tgt.phase == "guide"
    assert d_tgt.error_u == pytest.approx(0.0)
    assert d_tgt.trim_deg == pytest.approx(0.0)
    assert not at_dock.aligned_at_dock(y_offset_m=0.10)
    at_dock_close = DockView(1.2, 0.50 + 0.12 * (0.10 / 0.090), 0.65, 0.12, 0.0)
    assert at_dock_close.aligned_at_dock(y_offset_m=0.10)

    for bad in (float("nan"), float("inf"), 0.51, -0.51):
        with pytest.raises(ValueError, match="y_offset_m"):
            DockReturnGuide(None, 0.0, 0.35, y_offset_m=bad)
    for bad_s in (0.0, -0.05, float("nan")):
        with pytest.raises(ValueError, match="contact_spacing_m"):
            DockReturnGuide(None, 0.0, 0.35, contact_spacing_m=bad_s)


def test_dock_guide_default_y_offset_plus_10cm_closed_loop(tmp_path):
    imu = MockImuReader()

    class PinholePlusYPlant(MockAiCr02Controller):
        depth_at_dock = 0.25

        def __init__(self):
            super().__init__(imu)
            self.offset = 0.0
            self.depth = 1.80
            self.time = 0.0
            self.commands: list[tuple[int, int]] = []
            self.rear_on = False

        def enable_tofs(self, mode=0, channels=("tof4",)):
            if "tof1" in channels:
                self.rear_on = True
            return True

        def stop_rear_tof(self):
            self.rear_on = False
            return True

        def sleep(self, dt):
            self.time += dt

        def set_tracks(self, d1, c1, d2, c2):
            assert d1 == d2 == 0
            self.commands.append((c1, c2))
            step = 0.01
            self.imu.yaw_deg += 0.35 * (c2 - c1)
            yaw = math.radians(self.imu.yaw_deg)
            self.depth -= step * math.cos(yaw)
            self.offset += step * math.sin(yaw)
            self.pos1 -= round(step * math.cos(yaw) * 1_000_000)
            self.pos2 += round(step * math.cos(yaw) * 1_000_000)
            self.enabled = True

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof1":
                return round(112 + 1000 * max(0.0, self.depth - self.depth_at_dock))
            return super().query_tof(ch_name, timeout_s)

        def latest(self):
            d = max(0.20, self.depth)
            span = 0.045 / d
            u = 0.5 + 0.50 * (self.offset / d + math.tan(math.radians(self.imu.yaw_deg)))
            return DockView(self.time, u, 0.65, span, 0.0)

    plant = PinholePlusYPlant()
    runner = VerticalTrialRunner(
        plant,
        imu,
        horizontal_scale=1.0,
        dock_source=plant,
        vision_lane_mode="off",
        out_dir=tmp_path,
        stop_file=tmp_path / "stop",
        counts_per_meter=1_000_000,
        x_uphill_wheel_ratio=1.0,
        clock_fn=lambda: plant.time,
        sleep_fn=plant.sleep,
        settle_s=0.05,
    )
    runner._build_route = lambda: [Leg("reverse_to_dock", 1.80, 0.0, 180.0, reverse=True)]
    summary = runner.run()
    assert summary["status"] == "COMPLETED", summary["abort_reason"]
    result = summary["dock_return"]
    assert result["y_offset_m"] == pytest.approx(0.10)
    assert plant.commands[0][1] > plant.commands[0][0]
    assert 0.085 <= plant.offset <= 0.115, plant.offset
    assert abs(imu.yaw_deg) <= 1.5, imu.yaw_deg
    assert result["visual_pose_verified"] is True
    assert result["tof1_confirmed"] is True
    assert result["completion_basis"] == "tof1"
