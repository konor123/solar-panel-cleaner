import csv
import json
import math
import struct

import pytest

from spc_control.vertical_route import Leg
from spc_control.vertical_runner import (
    CMD_DRIVER_BUS4,
    DriverStatus,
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
    assert compute_turn_command(-90.0) == (0, 13, 1, 13)
    assert compute_turn_command(-20.0) == (0, 12, 1, 12)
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
    # Over uphill cap (+4 deg > 3.5): relax to equal even if m1 ahead of 0.95
    assert compute_x_differential_codes("m1", 1_100_000, 1_000_000, -4.0, 0.0, 14) == (14, 14)
    # Over +3.5 + 3.0 (+7 deg): trim back toward target with downhill motor slower
    assert compute_x_differential_codes("m1", 1_100_000, 1_000_000, -7.0, 0.0, 14) == (14, 13)

    # +X forward (return_to_staging, m2 uphill, target_yaw=180)
    assert compute_x_differential_codes("m2", 1_050_000, 1_000_000, 180.0, 180.0, 15) == (15, 14)
    assert compute_x_differential_codes("m2", 900_000, 1_000_000, 177.0, 180.0, 15) == (15, 14)

    # reverse_to_dock (m1 uphill, reverse=True, target_yaw=0)
    assert compute_x_differential_codes("m1", 1_050_000, 1_000_000, 0.0, 0.0, 14, reverse=True) == (13, 14)
    assert compute_x_differential_codes("m1", 900_000, 1_000_000, -3.0, 0.0, 14, reverse=True) == (13, 14)

    # 1% differential (ratio=0.99): adaptive forward deadband (15k) and anti-chatter reverse deadband (225k)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (12, 13)
    assert compute_x_differential_codes("m1", 1_980_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 1_850_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 1_740_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 12)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, -4.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, -7.0, 0.0, 13, ratio=0.99) == (13, 12)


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
    assert runner.uphill_scale == pytest.approx(0.90)
    assert runner.downhill_scale == pytest.approx(0.40)
    assert runner.cruise_code == 14
    assert runner.slow_code == 13
    assert runner.downhill_code == 13
    assert runner.turn_code == 13
    assert runner.x_uphill_wheel_ratio == pytest.approx(0.99)
    assert runner.x_uphill_yaw_bias_deg == pytest.approx(0.0)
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
    assert float(rows[2]["scale_used"]) == pytest.approx(0.9)
    assert float(rows[2]["acc_x_end"]) > 2.5
    assert rows[6]["action"] == "downhill"
    assert float(rows[6]["scale_used"]) == pytest.approx(0.4)
    assert float(rows[6]["acc_x_end"]) < -2.5
    assert rows[-2]["action"] == "turn_for_reverse"
    rev_row = rows[-1]
    assert rev_row["action"] == "reverse_to_dock"
    assert float(rev_row["cmd_dist_cm"]) == pytest.approx(300.0)
    assert 0.85 <= float(rev_row["x_wheel_ratio"]) <= 1.15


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


def test_imu_horizontal_hold_tight_deadband_and_yaw_bias(tmp_path):
    # Pure IMU hold uses tight 0.8 deg deadband vs 1.5 deg on Y legs
    assert compute_straight_codes(0.5, 13, reverse=False, deadband_deg=0.8) == (13, 13)
    assert compute_straight_codes(1.0, 13, reverse=False, deadband_deg=0.8) == (13, 12)
    assert compute_straight_codes(-1.0, 13, reverse=True, deadband_deg=0.8) == (13, 12)

    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=1_500_000)
    t = [0.0]

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.05
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        x_uphill_wheel_ratio=1.0,
        x_uphill_yaw_bias_deg=4.0,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["params"]["x_uphill_yaw_bias_deg"] == pytest.approx(4.0)
    records = [json.loads(line) for line in open(summary["files"]["jsonl"], encoding="utf-8") if line.strip()]
    exit_cmds = [r["cmd"] for r in records if r["action"] == "exit_dock"]
    rev_cmds = [r["cmd"] for r in records if r["action"] == "reverse_to_dock"]
    assert exit_cmds and any(c[1] != c[3] for c in exit_cmds)
    assert rev_cmds and any(c[1] != c[3] for c in rev_cmds)
    assert summary["legs"][0]["yaw_end_deg"] < 0.0
    assert summary["legs"][-1]["yaw_end_deg"] > 2.5


def test_turn_stall_recovery_and_downhill_final_step(tmp_path):
    imu = MockImuReader()
    t = [0.0]
    turn_cmds: list[tuple[int, int, int, int]] = []
    downhill_cmds: list[tuple[int, int, int, int]] = []

    class StallOnceController(MockAiCr02Controller):
        def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
            if m1_dir != m2_dir:
                turn_cmds.append((m1_dir, m1_code, m2_dir, m2_code))
                if m1_code < 13 and len(turn_cmds) < 40:
                    # Simulate stall when slow_turn_code=12 without rotating IMU
                    self.enabled = True
                    return
            else:
                if abs(self.imu.yaw_deg - 90.0) < 10.0:
                    downhill_cmds.append((m1_dir, m1_code, m2_dir, m2_code))
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)

    ctrl = StallOnceController(imu, counts_per_step=400_000)

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.5
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        max_lanes=2,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert any(c[1] == 12 for c in turn_cmds)
    assert any(c[1] == 13 for c in turn_cmds)
    assert any(c[1] == 12 and c[3] == 12 for c in downhill_cmds)


def test_preflight_reinitializes_tofs_only_when_unavailable(tmp_path):
    imu = MockImuReader()
    ctrl_ok = MockAiCr02Controller(imu)
    t = [0.0]
    runner_ok = VerticalTrialRunner(
        ctrl_ok,
        imu,
        out_dir=tmp_path,
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.01,
    )
    pre_ok = runner_ok.preflight()
    assert pre_ok["tof_reinitialized"] is False
    assert ctrl_ok.enable_tof_calls == []
    assert pre_ok["tof_mm"] == {"tof2": 80, "tof3": 120, "tof4": 98}

    class RecoveringTofController(MockAiCr02Controller):
        def __init__(self, imu_ref):
            super().__init__(imu_ref)
            self.tof_values = {"tof2": 65535, "tof3": 65535, "tof4": 65535}

        def enable_tofs(self, mode=0, channels=("tof2", "tof3", "tof4", "tof1")):
            super().enable_tofs(mode=mode, channels=channels)
            self.tof_values = {"tof2": 72, "tof3": 126, "tof4": 85}

    ctrl_rec = RecoveringTofController(imu)
    runner_rec = VerticalTrialRunner(
        ctrl_rec,
        imu,
        out_dir=tmp_path,
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.01,
    )
    pre_rec = runner_rec.preflight()
    assert pre_rec["tof_reinitialized"] is True
    assert ctrl_rec.enable_tof_calls == [(0, ("tof2", "tof3", "tof4", "tof1"))]
    assert pre_rec["tof_mm"] == {"tof2": 72, "tof3": 126, "tof4": 85}


def test_preflight_retries_driver_query_after_drain(tmp_path):
    imu = MockImuReader()

    class FlakyOnceDriverController(MockAiCr02Controller):
        def __init__(self, imu_ref):
            super().__init__(imu_ref)
            self.drains: list[float] = []
            self.drv1_attempts = 0

        def drain(self, wait_s: float = 0.05) -> None:
            self.drains.append(wait_s)

        def query_driver(self, bus_cmd: int):
            if bus_cmd == CMD_DRIVER_BUS4:
                self.drv1_attempts += 1
                if self.drv1_attempts == 1:
                    return DriverStatus(bus_cmd=bus_cmd, pos=None, voltage_v=None, current_ma=None, speed_erpm=None, fault=None, ack=True)
            return super().query_driver(bus_cmd)

    ctrl = FlakyOnceDriverController(imu)
    t = [0.0]
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.01,
    )
    pre = runner.preflight()
    assert ctrl.drv1_attempts == 2
    assert ctrl.drains == [0.05, 0.3]
    assert pre["drv1"]["fault"] == 0 and pre["drv1"]["voltage_v"] == 24
