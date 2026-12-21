import io
import json
from dataclasses import replace

import pytest

from spc_control import vertical_runner as vr
from spc_control.vertical_route import Leg
from spc_control.vision_lane import LaneObservation, VisionLaneController
from spc_control.vision_travel import VisionTravel


def history(t, speed=90, skew=0):
    def view(side, stamp, sign):
        return LaneObservation(side, True, False, None, 40, 0., 0., 0., stamp, 1.,
                               (10 + sign * speed * stamp) % 160)
    return {side: tuple(view(side, i / 20 + offset, sign) for i in range(1, int(t * 20) + 1))
            for side, offset, sign in (("front", 0., -1), ("rear", -skew, 1))}


def step(tracker, t, frames=None, allowed=True, ack=True):
    driver = vr.DriverStatus(1, 1, 24, 0, 0, 0, ack, t)
    return tracker.update(frames or history(t), (driver, driver), (60*t, 60*t), t, allowed=allowed)


def test_distinct_pairs_required_for_bounded_correction():
    tracker = VisionTravel(0, 1, "assist")
    step(tracker, .1)
    result = step(tracker, 1.5)
    assert result["valid"] and result["applied_counts"] == 0
    assert step(tracker, 1.5)["applied_counts"] == 0
    assert step(tracker, 1.7)["applied_counts"] == 30


@pytest.mark.parametrize("issue", ["invalid", "seam", "gap", "skew", "reverse", "late", "future",
                                   "missing_ack", "control_hold", "regression", "disagree"])
def test_untrusted_travel_cannot_change_target(issue):
    tracker = VisionTravel(0, 1, "assist")
    step(tracker, .1)
    step(tracker, .8)
    frames = history(1., skew=.04 if issue == "skew" else 0)
    if issue in ("invalid", "seam", "future", "regression", "disagree"):
        change = {"invalid": dict(valid=False), "seam": dict(seam_detected=True),
                  "future": dict(timestamp_s=1.1), "regression": dict(timestamp_s=.91),
                  "disagree": dict(phase_mm=85.)}[issue]
        frames["rear"] = (*frames["rear"][:-1], replace(frames["rear"][-1], **change))
    if issue == "skew":
        # At 10 Hz there is no adjacent frame within the 35 ms pairing window.
        frames = {k: v[1::2] for k, v in frames.items()}
    if issue == "late":
        frames["front"] = frames["front"][:-6]
    if issue == "gap":
        frames["rear"] = frames["rear"][:6] + frames["rear"][-3:]
    if issue == "reverse":
        frames = history(1., -90)
    result = step(tracker, 1., frames, issue != "control_hold", issue != "missing_ack")
    assert not result["valid"]
    assert result["applied_counts"] == 0


@pytest.mark.parametrize("mode,speed", [("assist", 50), ("shadow", 90), ("off", 90)])
def test_no_extension_or_passive_mode_adjustment(mode, speed):
    tracker = VisionTravel(0, 1, mode)
    for t in (.1, .8, 1.):
        assert step(tracker, t, history(t, speed))["applied_counts"] == 0


@pytest.mark.parametrize("mode", ["assist", "shadow", "off"])
@pytest.mark.parametrize("action,scale", [("uphill", .9), ("downhill", .5)])
def test_straight_leg_applies_once_in_scaled_counts(tmp_path, action, scale, mode):
    now = [0.]

    class Replay(vr.MockAiCr02Controller):
        def query_tof(self, ch_name, timeout_s=.22):
            if ch_name in ("tof2", "tof3"):
                return self.tof_values[ch_name]
            now[0] = round(now[0] + .2, 2)
            self.pos1 = round(now[0] * 60 * scale * 10)
            self.pos2 = -self.pos1
            return 90

        def query_driver(self, bus_cmd, timeout_s=.45):
            return replace(super().query_driver(bus_cmd, timeout_s), received_s=now[0])

    class Source:
        def travel_observations(self):
            return history(now[0])

        def latest_observations(self):
            return {k: v[-1] if v else None for k, v in self.travel_observations().items()}

    ctrl = Replay(vr.MockImuReader(), counts_per_step=0)
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, counts_per_meter=10000, uphill_scale=.9, downhill_scale=.5,
        vision_lane_mode=mode, stop_file=tmp_path / "stop", out_dir=tmp_path,
        sleep_fn=lambda dt: None, clock_fn=lambda: now[0],
    )
    runner._active_vision_source = Source()
    if mode != "off":
        runner._active_vision_ctrl = VisionLaneController(mode=mode)
    runner._vision_stats = dict(samples=0, valid_obs=0, active_trims=0, max_abs_trim_deg=0,
                                seam_holds=0, travel_valid=0, travel_adjustments_mm={})
    log = io.StringIO()
    row, status, reason = runner._execute_straight_leg(
        2, Leg(action, 0., .2, 0.), 0., (0., 0.), 0., log,
    )
    assert status == "OK", reason
    targets = [json.loads(line)["target_counts"] for line in log.getvalue().splitlines()]
    assert targets[0] == round(2000 * scale)
    assert targets[-1] == row["target_counts"]
    if mode == "assist":
        assert len(set(targets)) == 2
        assert 0 < targets[0] - targets[-1] <= 30 * scale * 10
        assert runner._vision_stats["travel_adjustments_mm"][2] == pytest.approx(
            (targets[0] - targets[-1]) / (scale * 10), abs=.01)
    else:
        assert len(set(targets)) == 1


def test_near_grid_survives_bright_background_and_measures_opposite_phases():
    import math
    import numpy as np
    pytest.importorskip("cv2")
    from spc_control.vision_lane import SeamGuardedLaneDetector

    def detector(cam):
        step = 32 if cam == "front" else 80
        marks = np.array([[(560, 500 - step*r), (720, 500 - step*r)] for r in range(5)])
        return SeamGuardedLaneDetector(cam, marks)

    def observe(cam, shift):
        det = detector(cam)
        step = 32 if cam == "front" else 80
        gray = np.full((720, 1280), 40, np.uint8)
        gray[:, 558:563] = gray[:, 718:723] = 225
        for r in range(-2, 4):
            y = 500 - step*r - step//2 + shift
            gray[y-1:y+2] = 235
        if cam == "front":
            gray[:460] = 225
        return det.observe(gray)

    for cam, shift in [("front", 4), ("rear", -10)]:
        a, b = observe(cam, 0), observe(cam, shift)
        assert a.valid and b.valid
        assert math.remainder(b.phase_mm - a.phase_mm, 160.) == pytest.approx(
            -20 if cam == "front" else 20, abs=1.)
        assert detector(cam).observe(np.full((720, 1280), 230, np.uint8)).phase_mm is None
