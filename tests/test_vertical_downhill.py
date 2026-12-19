import io
import json
from dataclasses import replace

import pytest

from spc_control import vertical_runner as vr
from spc_control.vertical_route import Leg


@pytest.mark.parametrize("right,left,extra", [
    (7_864_605, 6_693_165, 0),
    (8_773_605, 5_664_240, 720_000),
    (9_123_165, 5_430_105, 720_000),
    (7_920_000, 6_480_000, 0),
    (8_100_000, 6_300_000, 180_000),
    (14_400_000, 0, 0),
    (10_000_000, 4_400_000, 0),
])
def test_downhill_trim_at_nominal_stop(right, left, extra):
    for a, b in [(right, left), (left, right)]:
        assert vr.downhill_trim_counts(a, b, 7_200_000, 9_000_000) == extra


def test_trim_is_limited_by_both_distance_and_fraction():
    assert vr.downhill_trim_counts(250, 150, 200, 1000) == 20
    assert vr.downhill_trim_counts(2500, 1500, 2000, 1000) == 80


class DownhillReplay(vr.MockAiCr02Controller):
    def __init__(self, samples):
        super().__init__(vr.MockImuReader(), counts_per_step=0)
        self.imu.yaw_deg = 90.0
        self.samples = iter(samples)
        self.ack = True

    def query_tof(self, ch_name, timeout_s=.22):
        assert ch_name == "tof4"
        right, left, mm, self.ack = next(self.samples)
        self.pos1, self.pos2 = right, -left
        return mm

    def query_driver(self, bus_cmd, timeout_s=.45):
        return replace(super().query_driver(bus_cmd, timeout_s), ack=self.ack)


def replay(tmp_path, *samples):
    ctrl = DownhillReplay([(600, 400, 90, True), (650, 500, 90, True), *samples])
    runner = vr.VerticalTrialRunner(
        ctrl, ctrl.imu, counts_per_meter=1000, downhill_scale=0.40, stop_file=tmp_path / "stop",
        out_dir=tmp_path, sleep_fn=lambda dt: None, clock_fn=lambda: 0.,
    )
    log = io.StringIO()
    row, status, reason = runner._execute_straight_leg(
        6, Leg("downhill", -0.85, 0, -90), 90., (-0.85, 2.), 0., log,
    )
    assert ctrl.roller_level == ctrl.m1_code == ctrl.m2_code == 0
    return row, status, reason, [json.loads(line) for line in log.getvalue().splitlines()]


def test_downhill_freezes_trim_and_logs_actual_stop_target(tmp_path):
    row, status, _, samples = replay(
        tmp_path, (930, 670, 95, True), (980, 680, 96, True), (990, 710, 94, True),
    )
    assert status == "OK"
    assert [s["downhill_trim_counts"] for s in samples] == [0, 0, 50, 50, 50]
    assert row["target_counts"] == samples[-1]["target_counts"] == 850
    assert row["enc_dist_avg_cm"] == 85.0


@pytest.mark.parametrize("mm,ack", [(176, True), (None, True), (65535, True), (90, False)])
def test_unverified_feedback_never_extends_nominal_stop(tmp_path, mm, ack):
    row, status, _, samples = replay(tmp_path, (1000, 600, mm, ack), (1000, 600, None, True))
    assert status == "ABORTED"
    assert row["target_counts"] == 800
    assert samples[-1]["downhill_trim_counts"] == 0


@pytest.mark.parametrize("feedback", [
    (1030, 620, None, True), (1030, 620, 180, True),
    (1030, 620, 90, False), (1030, 600, 90, True),
])
def test_trim_aborts_on_first_bad_sample_without_turning(tmp_path, feedback):
    _, status, reason, _ = replay(tmp_path, (1000, 600, 90, True), feedback)
    assert status == "ABORTED"
    assert reason in ("DOWNHILL_TOF_UNVERIFIED", "NO_ENCODER_MOTION:downhill_trim")
    assert not vr.should_align_x_on_abort(reason)


@pytest.mark.parametrize("pair,encoders,expected", [
    ((14, 13), (1400, 825), (13, 13)),
    ((13, 14), (825, 1400), (13, 13)),
    ((14, 13), (825, 1400), (14, 13)),
    ((14, 13), (1000, 950), (14, 13)),
])
def test_downhill_limits_acceleration_of_leading_track(pair, encoders, expected):
    assert vr.downhill_balance(pair, *encoders, 1.8, 1000) == expected
    assert vr.downhill_balance(pair, *encoders, -4., 1000) == pair


def test_downhill_mean_cannot_hide_excessive_skew(tmp_path):
    row, status, reason, _ = replay(tmp_path, (1100, 510, 90, True))
    assert status == "ABORTED" and reason == "DOWNHILL_ENCODER_UNVERIFIED"
    assert row["target_counts"] == 800
    assert not vr.should_align_x_on_abort(reason)
