import csv
import json
import math
import struct

import pytest

from spc_control.vertical_route import Leg
from spc_control.vertical_runner import (
    Imu760Parser,
    MockAiCr02Controller,
    MockImuReader,
    VerticalTrialRunner,
    compute_leg_target_counts,
    compute_straight_codes,
    compute_turn_command,
    compute_x_differential_codes,
    tof_edge_triggered,
    wrap_deg,
    x_leg_uphill_motor,
)


def _build_imu_packet(tid: int, acc: tuple[int, int, int], gyro: tuple[int, int, int]) -> bytes:
    body = bytearray()
    body.extend(struct.pack("<H", tid))
    payload = bytearray()
    payload.extend(bytes([0x10, 12]))
    payload.extend(struct.pack("<iii", *acc))
    payload.extend(bytes([0x20, 12]))
    payload.extend(struct.pack("<iii", *gyro))
    body.append(len(payload))
    body.extend(payload)
    ck1 = 0
    ck2 = 0
    for b in body:
        ck1 = (ck1 + b) & 0xFF
        ck2 = (ck2 + ck1) & 0xFF
    return b"\x59\x53" + bytes(body) + bytes([ck1, ck2])


def test_compute_leg_target_counts_by_action():
    up = Leg("uphill", -0.5, 2.0, 90)
    down = Leg("downhill", -0.98, 0.0, -90)
    horiz = Leg("exit_dock", -0.5, 0.0, 180)
    assert compute_leg_target_counts(up, (-0.5, 0.0), 9_000_000, 1.15, 0.85, 1.0) == 20_700_000
    assert compute_leg_target_counts(down, (-0.98, 2.0), 9_000_000, 1.15, 0.85, 1.0) == 15_300_000
    assert compute_leg_target_counts(horiz, (0.0, 0.0), 9_000_000, 1.15, 0.85, 0.9) == 4_050_000


def test_compute_straight_codes_forward_and_reverse_signs():
    assert compute_straight_codes(1.0, 15, reverse=False) == (15, 15)
    # Forward, need CCW (+yaw_err): right track (M1) faster than left track (M2)
    assert compute_straight_codes(3.0, 15, reverse=False) == (15, 14)
    # Forward, need CW (-yaw_err): left track (M2) faster than right track (M1)
    assert compute_straight_codes(-3.0, 15, reverse=False) == (14, 15)
    # Reverse, need CCW (+yaw_err): left track (M2) backs faster than right track (M1)
    assert compute_straight_codes(3.0, 14, reverse=True) == (13, 14)
    # Reverse, need CW (-yaw_err): right track (M1) backs faster than left track (M2)
    assert compute_straight_codes(-3.0, 14, reverse=True) == (14, 13)
    # At min_code=12, bump the faster wheel to 13 instead of going below 12
    assert compute_straight_codes(3.0, 12, reverse=False) == (13, 12)


def test_compute_turn_command_directions_and_slowdown():
    # Right turn (-90 deg): M1 (right) reverse 0, M2 (left) forward 1
    assert compute_turn_command(-90.0, turn_code=14, slow_turn_code=13) == (0, 14, 1, 14)
    assert compute_turn_command(-10.0, turn_code=14, slow_turn_code=13) == (0, 13, 1, 13)
    # Left turn (+90 deg): M1 (right) forward 1, M2 (left) reverse 0
    assert compute_turn_command(90.0, turn_code=14, slow_turn_code=13) == (1, 14, 0, 14)
    assert compute_turn_command(8.0, turn_code=14, slow_turn_code=13) == (1, 13, 0, 13)


def test_tof_edge_triggered_consecutive_and_invalid():
    consec: dict[str, int] = {}
    assert tof_edge_triggered({"tof4": 100}, 220, consec, 2) is None
    assert tof_edge_triggered({"tof4": 250}, 220, consec, 2) is None
    assert tof_edge_triggered({"tof4": 98}, 220, consec, 2) is None  # resets
    assert tof_edge_triggered({"tof4": 0xFFFF}, 220, consec, 2) is None
    reason = tof_edge_triggered({"tof4": 0xFFFF}, 220, consec, 2)
    assert reason == "TOF_EDGE:TOF4=65535"


def test_imu760_parser_decodes_and_rejects_bad_crc():
    pkt = _build_imu_packet(42, (-370_000, -3_320_000, 9_170_000), (0, 0, 12_500_000))
    corrupted = bytearray(pkt)
    corrupted[-1] ^= 0xFF
    parser = Imu760Parser()
    assert parser.feed(bytes(corrupted)) == []
    assert parser.crc_errors >= 1
    decoded = parser.feed(pkt[:7]) + parser.feed(pkt[7:])
    assert len(decoded) == 1
    assert decoded[0].tid == 42
    assert decoded[0].acc_mps2 == pytest.approx((-0.37, -3.32, 9.17))
    assert decoded[0].gyro_dps == pytest.approx((0.0, 0.0, 12.5))


def test_x_leg_uphill_motor_and_differential_codes():
    assert x_leg_uphill_motor(Leg("exit_dock", -0.5, 0.0, 180)) == "m1"
    assert x_leg_uphill_motor(Leg("shift_lane", -0.98, 2.0, 180)) == "m1"
    assert x_leg_uphill_motor(Leg("return_to_staging", -0.5, 0.0, 0)) == "m2"
    assert x_leg_uphill_motor(Leg("reverse_to_dock", 0.0, 0.0, 180, reverse=True)) == "m1"
    assert x_leg_uphill_motor(Leg("uphill", -0.5, 2.0, 90)) is None
    assert x_leg_uphill_motor(Leg("downhill", -0.98, 0.0, -90)) is None
    assert x_leg_uphill_motor(Leg("turn_uphill", -0.5, 0.0, 90, turn_deg=-90)) is None

    # -X forward (m1 uphill, target_yaw=0): slow m1 when m1 > 0.95*m2 + deadband
    assert compute_x_differential_codes("m1", 1_050_000, 1_000_000, 0.0, 0.0, 14) == (13, 14)
    # Inside deadband: equal speed
    assert compute_x_differential_codes("m1", 950_000, 1_000_000, 0.0, 0.0, 14) == (14, 14)
    # Sagging downhill (yaw=+3 -> path_uphill=-3 < -2): force m1 slower immediately
    assert compute_x_differential_codes("m1", 900_000, 1_000_000, 3.0, 0.0, 14) == (13, 14)
    # Over uphill cap (+11 deg): relax to equal even if m1 ahead of 0.95
    assert compute_x_differential_codes("m1", 1_100_000, 1_000_000, -11.0, 0.0, 14) == (14, 14)
    # Over +13 deg: trim back toward target with downhill motor slower
    assert compute_x_differential_codes("m1", 1_100_000, 1_000_000, -14.0, 0.0, 14) == (14, 13)

    # +X forward (return_to_staging, m2 uphill, target_yaw=180)
    assert compute_x_differential_codes("m2", 1_050_000, 1_000_000, 180.0, 180.0, 15) == (15, 14)
    assert compute_x_differential_codes("m2", 900_000, 1_000_000, 177.0, 180.0, 15) == (15, 14)

    # reverse_to_dock (m1 uphill, reverse=True, target_yaw=0)
    assert compute_x_differential_codes("m1", 1_050_000, 1_000_000, 0.0, 0.0, 14, reverse=True) == (13, 14)
    assert compute_x_differential_codes("m1", 900_000, 1_000_000, -3.0, 0.0, 14, reverse=True) == (13, 14)


def test_dry_run_completes_full_route_and_writes_artifacts(tmp_path):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=300_000)
    t = [0.0]

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.05
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    assert runner.uphill_scale == pytest.approx(1.00)
    assert runner.downhill_scale == pytest.approx(0.40)
    assert runner.downhill_code == 14
    assert runner.x_uphill_wheel_ratio == pytest.approx(0.95)
    assert runner.tof_edge_mm == 175

    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 25
    assert ctrl.stopped_cleanly is True

    with open(summary["files"]["legs_csv"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 25
    assert rows[0]["action"] == "exit_dock"
    assert float(rows[0]["cmd_dist_cm"]) == pytest.approx(50.0)
    assert 0.85 <= float(rows[0]["x_wheel_ratio"]) <= 1.02
    assert rows[1]["action"] == "turn_uphill"
    assert rows[2]["action"] == "uphill"
    assert float(rows[2]["scale_used"]) == pytest.approx(1.0)
    assert float(rows[2]["acc_x_end"]) > 2.5
    assert rows[6]["action"] == "downhill"
    assert float(rows[6]["scale_used"]) == pytest.approx(0.4)
    assert float(rows[6]["acc_x_end"]) < -2.5
    assert rows[-2]["action"] == "turn_for_reverse"
    rev_row = rows[-1]
    assert rev_row["action"] == "reverse_to_dock"
    assert float(rev_row["cmd_dist_cm"]) == pytest.approx(300.0)
    assert 0.85 <= float(rev_row["x_wheel_ratio"]) <= 1.02


def test_dry_run_wider_area_scales_to_eight_lanes(tmp_path):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=300_000)
    t = [0.0]

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.05
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        width_x_m=3.5,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 33
    lanes = [r for r in summary["legs"] if r["action"] in ("uphill", "downhill")]
    assert len(lanes) == 8

    jsonl_lines = [
        json.loads(line)
        for line in open(summary["files"]["jsonl"], encoding="utf-8")
        if line.strip()
    ]
    assert len(jsonl_lines) > 24


def test_wrong_turn_direction_gravity_aborts(tmp_path):
    imu = MockImuReader(invert_turn_sign=True)
    ctrl = MockAiCr02Controller(imu, counts_per_step=1_500_000)
    t = [0.0]

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.5
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    summary = runner.run()
    assert summary["status"] == "ABORTED"
    assert "WRONG_TURN_DIRECTION_GRAVITY" in (summary["abort_reason"] or "")
    assert ctrl.stopped_cleanly is True
    assert math.isclose(wrap_deg(-180.0), 180.0) or math.isclose(wrap_deg(-180.0), -180.0)
