import csv
import errno
import json
import math
import struct

import pytest

from spc_control.vertical_route import Leg
from spc_control.vertical_runner import (
    CMD_DRIVER_BUS4,
    CMD_DRIVER_BUS5,
    CMD_M2_SPD,
    DEFAULT_TOF_EDGE_HOLD_S,
    MIN_DRIVE_CODE,
    AiCr02Controller,
    DriverStatus,
    Imu760Parser,
    MockAiCr02Controller,
    MockImuReader,
    VerticalTrialRunner,
    choose_safe_stop_x_yaw,
    compute_leg_target_counts,
    compute_reverse_arc_turn_command,
    compute_straight_codes,
    compute_turn_command,
    compute_x_differential_codes,
    should_align_x_on_abort,
    tof_edge_triggered,
    turn_uphill_drive_dir,
    wrap_deg,
    x_leg_uphill_motor,
)
from spc_hw_bridge.ai_cr02 import (
    AiCr02StreamParser,
    encode_frame,
    CMD_M1_DIR,
    CMD_M1_EN,
    CMD_M1_SPD,
    CMD_M2_DIR,
    CMD_M2_EN,
)


@pytest.mark.parametrize("label,reply_opcode,binary,expected", [
    ("TOF1: 112 mm", "69", 112, 112),
    ("TOF1: 113 mm", "69", 113, 113),
    ("TOF2: 112 mm", "69", 112, None),
    ("TOF1: 112 mm", "70", 112, None),
    ("TOF1: 112 mm", "69", 150, None),
    ("TOF1: FAIL", "69", 65535, 65535),
])
def test_rear_range_correlates_opcode_channel_and_binary(label, reply_opcode, binary, expected):
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    replies = []
    def send(payload, pace_s):
        assert payload == bytes([0x69])
        replies.extend([encode_frame(binary.to_bytes(2, "big")),
                        f"{label}\nRX flag, len=1, cmd=0x{reply_opcode}\n".encode()])
    ctrl._send = send
    ctrl._drain_into_parser = lambda wait: ctrl._parser.feed(replies.pop(0)) if replies else []
    assert ctrl.query_tof("tof1", timeout_s=.01) == expected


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
    # At MIN_DRIVE_CODE=13 (even if 12 requested), never drop below 13; bump the faster wheel to 14
    assert compute_straight_codes(3.0, 13, reverse=False) == (14, 13)
    assert compute_straight_codes(-3.0, 13, reverse=False) == (13, 14)
    assert compute_straight_codes(3.0, 12, reverse=False) == (14, 13)


def test_compute_turn_command_directions_and_slowdown():
    # Right turn (-90 deg): M1 (right) reverse 0, M2 (left) forward 1; floor at MIN_DRIVE_CODE=13
    assert compute_turn_command(-90.0) == (0, 13, 1, 13)
    assert compute_turn_command(-20.0) == (0, 13, 1, 13)
    assert compute_turn_command(-20.0, slow_turn_code=12) == (0, 13, 1, 13)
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

    # 1% differential (ratio=0.99) at base=13: never drops to 12; trims by bumping faster side to 14
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 14)
    assert compute_x_differential_codes("m1", 1_980_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 1_850_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 1_740_000, 2_000_000, 0.0, 0.0, 13, ratio=0.99) == (14, 13)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, -4.0, 0.0, 13, ratio=0.99) == (13, 13)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, -7.0, 0.0, 13, ratio=0.99) == (14, 13)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, -5.2, 0.0, 13, ratio=0.99) == (14, 13)
    assert (
        compute_x_differential_codes(
            "m1", 2_000_000, 2_000_000, 2.5, 0.0, 13, ratio=0.988, reverse=True, uphill_tilt_cap_deg=2.0
        )
        == (13, 13)
    )
    assert (
        compute_x_differential_codes(
            "m1", 2_000_000, 2_000_000, 3.6, 0.0, 13, ratio=0.988, reverse=True, uphill_tilt_cap_deg=2.0
        )
        == (14, 13)
    )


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
    assert runner.x_uphill_wheel_ratio == pytest.approx(0.988)
    assert runner.exit_dock_uphill_bonus == pytest.approx(0.05)
    assert runner.x_uphill_yaw_bias_deg == pytest.approx(0.0)
    assert runner.turn_uphill_bias is True
    assert runner.reverse_arc_turn is True
    assert runner.tof_edge_mm == 175

    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 25
    assert summary["reverse_arc_dx_m"] > 0.0
    assert ctrl.stopped_cleanly is True

    with open(summary["files"]["legs_csv"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 25
    assert rows[0]["action"] == "exit_dock"
    assert float(rows[0]["cmd_dist_cm"]) == pytest.approx(35.0)
    assert 0.85 <= float(rows[0]["x_wheel_ratio"]) <= 1.02
    assert rows[1]["action"] == "turn_uphill"
    assert rows[2]["action"] == "uphill"
    assert float(rows[2]["scale_used"]) == pytest.approx(0.9)
    assert float(rows[2]["acc_x_end"]) > 2.5
    assert rows[6]["action"] == "downhill"
    assert float(rows[6]["scale_used"]) == pytest.approx(0.4)
    assert float(rows[6]["acc_x_end"]) < -2.5
    arc_row = rows[-2]
    assert arc_row["action"] == "turn_for_reverse"
    assert float(arc_row["enc_dist_avg_cm"]) < 0.0
    rev_row = rows[-1]
    assert rev_row["action"] == "reverse_to_dock"
    expected_rev_cm = round((3.20 - summary["reverse_arc_dx_m"]) * 100.0, 1)
    assert float(rev_row["cmd_dist_cm"]) == pytest.approx(expected_rev_cm)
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
    # Pure IMU hold uses tight 0.8 deg deadband vs 1.5 deg on Y legs, keeping MIN_DRIVE_CODE=13
    assert compute_straight_codes(0.5, 13, reverse=False, deadband_deg=0.8) == (13, 13)
    assert compute_straight_codes(1.0, 13, reverse=False, deadband_deg=0.8) == (14, 13)
    assert compute_straight_codes(-1.0, 13, reverse=True, deadband_deg=0.8) == (14, 13)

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
        exit_dock_uphill_bonus=0.0,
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
                if m1_code < 14 and len(turn_cmds) < 40:
                    # Simulate stall when slow_turn_code=13 without rotating IMU
                    self.enabled = True
                    return
            else:
                if abs(self.imu.yaw_deg - 90.0) < 10.0:
                    downhill_cmds.append((m1_dir, m1_code, m2_dir, m2_code))
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)

    ctrl = StallOnceController(imu, counts_per_step=250_000)

    def fake_sleep(dt: float) -> None:
        t[0] += dt

    def fake_clock() -> float:
        t[0] += 0.5
        return t[0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        cruise_code=14,
        slow_code=14,
        downhill_code=14,
        turn_code=14,
        max_lanes=2,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert any(c[1] == 13 for c in turn_cmds)
    assert any(c[1] == 14 for c in turn_cmds)
    assert any(c[1] == 13 and c[3] == 13 for c in downhill_cmds)
    assert all(c[1] >= MIN_DRIVE_CODE and c[3] >= MIN_DRIVE_CODE for c in turn_cmds + downhill_cmds)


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


def test_exit_dock_5pct_uphill_bonus_and_zero_code_12_in_default_dry_run(tmp_path):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=120_000)
    t = [0.0]

    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.02,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["params"]["exit_dock_uphill_bonus"] == pytest.approx(0.05)

    by_idx = {r["leg_idx"]: r for r in summary["legs"]}
    exit_ratio = float(by_idx[0]["x_wheel_ratio"])
    shift_ratios = [float(r["x_wheel_ratio"]) for r in summary["legs"] if r["action"] == "shift_lane"]
    rev_ratio = float(by_idx[24]["x_wheel_ratio"])

    # Only exit_dock gets the +5% uphill trim (~0.938); shift_lane & reverse_to_dock stay near 0.988.
    assert 0.88 <= exit_ratio <= 0.96
    assert all(0.94 <= sr <= 1.02 for sr in shift_ratios)
    assert 0.97 <= rev_ratio <= 1.01
    assert exit_ratio < min(shift_ratios) - 0.015

    records = [json.loads(line) for line in open(summary["files"]["jsonl"], encoding="utf-8") if line.strip()]
    assert records
    assert all(min(r["cmd"][1], r["cmd"][3]) >= MIN_DRIVE_CODE for r in records)
    straight_recs = [r for r in records if "pos" in r]
    assert straight_recs
    assert all(r["drv"]["m1"] == [24, 100, 0, 0] and r["drv"]["m2"] == [24, 100, 0, 0] for r in straight_recs)


def test_controller_hard_guard_periodic_resend_eintr_and_watchdog_refresh(tmp_path):
    class FakeSerial:
        def __init__(self, flush_eintr_failures: int = 0, raise_eio: bool = False) -> None:
            self.writes: list[bytes] = []
            self.flush_eintr_failures = flush_eintr_failures
            self.raise_eio = raise_eio
            self.flush_calls = 0

        @property
        def in_waiting(self) -> int:
            return 0

        def reset_input_buffer(self) -> None:
            return

        def read(self, _n: int = 1) -> bytes:
            return b""

        def write(self, data: bytes) -> int:
            self.writes.append(bytes(data))
            return len(data)

        def flush(self) -> None:
            self.flush_calls += 1
            if self.raise_eio:
                raise OSError(errno.EIO, "io error")
            if self.flush_calls <= self.flush_eintr_failures:
                raise OSError(errno.EINTR, "Interrupted system call")

        def close(self) -> None:
            return

    def _make_fake_ctrl(fake_ser: FakeSerial) -> AiCr02Controller:
        ctrl_obj = object.__new__(AiCr02Controller)
        ctrl_obj._lock_fd = None
        ctrl_obj._ser = fake_ser
        from spc_hw_bridge.ai_cr02 import AiCr02StreamParser

        ctrl_obj._parser = AiCr02StreamParser(capture_text=True)
        ctrl_obj._last_m1_dir = None
        ctrl_obj._last_m1_spd = None
        ctrl_obj._last_m2_dir = None
        ctrl_obj._last_m2_spd = None
        ctrl_obj._tracks_refresh_count = 0
        return ctrl_obj

    # 1. Hard guard clamps codes < 13 to 13, and every 10th call forces dir/spd resend
    ser1 = FakeSerial()
    c1 = _make_fake_ctrl(ser1)
    c1._send = lambda payload, pace_s=0.018: AiCr02Controller._send(c1, payload, pace_s=0.0)  # type: ignore[method-assign]
    c1.set_tracks(1, 12, 1, 11)
    assert c1._last_m1_spd == 13 and c1._last_m2_spd == 13
    # Call #1 sent 6 frames (dir1, spd1, dir2, spd2, en1, en2)
    assert len(ser1.writes) == 6
    assert ser1.writes[1][3] == CMD_M1_SPD and ser1.writes[1][4] == 13
    assert ser1.writes[3][3] == CMD_M2_SPD and ser1.writes[3][4] == 13
    # Calls #2..#9 send only 2 enable frames each
    for _ in range(8):
        before = len(ser1.writes)
        c1.set_tracks(1, 13, 1, 13)
        assert len(ser1.writes) - before == 2
        assert ser1.writes[before][3] == CMD_M1_EN and ser1.writes[before + 1][3] == CMD_M2_EN
    # Call #10 forces full 6-frame resend (including dir/spd)
    before10 = len(ser1.writes)
    c1.set_tracks(1, 13, 1, 13)
    assert len(ser1.writes) - before10 == 6
    assert [w[3] for w in ser1.writes[before10:]] == [
        CMD_M1_DIR,
        CMD_M1_SPD,
        CMD_M2_DIR,
        CMD_M2_SPD,
        CMD_M1_EN,
        CMD_M2_EN,
    ]

    # 2. EINTR handling on flush(): retries up to 2 times without duplicating write()
    ser2 = FakeSerial(flush_eintr_failures=2)
    c2 = _make_fake_ctrl(ser2)
    c2._send(bytes([CMD_M1_EN, 0x01]), pace_s=0.0)
    assert len(ser2.writes) == 1
    assert ser2.flush_calls == 3

    ser3 = FakeSerial(flush_eintr_failures=5)
    c3 = _make_fake_ctrl(ser3)
    c3._send(bytes([CMD_M1_EN, 0x01]), pace_s=0.0)  # breaks cleanly after 3 attempts without crashing
    assert len(ser3.writes) == 1
    assert ser3.flush_calls == 3

    ser4 = FakeSerial(raise_eio=True)
    c4 = _make_fake_ctrl(ser4)
    with pytest.raises(OSError):
        c4._send(bytes([CMD_M1_EN, 0x01]), pace_s=0.0)

    # 3. Motion polling refreshes set_tracks before every driver query & between tof2/tof3
    imu = MockImuReader()
    t = [0.0]

    class TraceCtrl(MockAiCr02Controller):
        def __init__(self, imu_ref: MockImuReader) -> None:
            super().__init__(imu_ref, counts_per_step=400_000)
            self.events: list[tuple[str, Any]] = []
            self.timeouts_seen: list[float] = []

        def prepare_drive(self) -> None:
            self.events.append(("prepare_drive", None))
            super().prepare_drive()

        def send_stop(self, disable: bool = False) -> None:
            self.events.append(("send_stop", disable))
            super().send_stop(disable=disable)

        def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
            self.events.append(("set_tracks", (m1_dir, m1_code, m2_dir, m2_code)))
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)

        def query_driver(self, bus_cmd: int, timeout_s: float = 0.45) -> DriverStatus:
            self.events.append(("query_driver", bus_cmd))
            self.timeouts_seen.append(timeout_s)
            return super().query_driver(bus_cmd, timeout_s=timeout_s)

        def query_tof(self, ch_name: str, timeout_s: float = 0.22) -> int | None:
            self.events.append(("query_tof", ch_name))
            return super().query_tof(ch_name, timeout_s=timeout_s)

    trace = TraceCtrl(imu)
    runner = VerticalTrialRunner(
        trace,
        imu,
        max_lanes=2,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.02) or t[0]),
        settle_s=0.01,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    # Verify every in-motion query_driver (excluding preflight & post-leg send_stop settle) is immediately
    # preceded by set_tracks, and tof2 -> tof3 pairs always have set_tracks in between.
    evs = trace.events
    start_idx = next(i for i, e in enumerate(evs) if e[0] == "prepare_drive")
    assert 0.18 in trace.timeouts_seen
    in_motion = False
    for i in range(start_idx, len(evs)):
        kind, val = evs[i]
        if kind == "set_tracks":
            in_motion = True
        elif kind == "send_stop":
            in_motion = False
        elif kind == "query_tof" and val == "tof3" and in_motion and evs[i - 1][0] == "query_tof":
            pytest.fail(f"Missing set_tracks between consecutive ToF queries at {i}: {evs[i-2:i+2]}")
        elif kind == "query_driver" and in_motion and evs[i - 1][0] != "set_tracks":
            pytest.fail(f"Missing set_tracks immediately before in-motion query_driver at {i}: {evs[i-2:i+2]}")


def test_turn_uphill_bias_directions_for_all_four_quadrants():
    # 1. turn_uphill (0 -> -90): forward moves +Y uphill => dir=1 boosted to 14
    d1 = turn_uphill_drive_dir(-90.0, -90)
    assert d1 == 1
    assert compute_turn_command(-85.0, turn_code=13, slow_turn_code=13, uphill_bias_dir=d1, uphill_boost_code=14) == (0, 13, 1, 14)

    # 2. turn_across after uphill (-90 -> 0): forward moves +Y uphill => dir=1 boosted to 14
    d2 = turn_uphill_drive_dir(0.0, 90)
    assert d2 == 1
    assert compute_turn_command(85.0, turn_code=13, slow_turn_code=13, uphill_bias_dir=d2, uphill_boost_code=14) == (1, 14, 0, 13)

    # 3. turn_into_lane before downhill (0 -> +90): reverse moves +Y uphill => dir=0 boosted to 14
    d3 = turn_uphill_drive_dir(90.0, 90)
    assert d3 == 0
    assert compute_turn_command(85.0, turn_code=13, slow_turn_code=13, uphill_bias_dir=d3, uphill_boost_code=14) == (1, 13, 0, 14)

    # 4. turn_across after downhill (+90 -> 0): reverse moves +Y uphill => dir=0 boosted to 14
    d4 = turn_uphill_drive_dir(0.0, -90)
    assert d4 == 0
    assert compute_turn_command(-85.0, turn_code=13, slow_turn_code=13, uphill_bias_dir=d4, uphill_boost_code=14) == (0, 14, 1, 13)

    # Within final +/-10 deg band, settle symmetrically at (13, 13) to avoid overshoot
    assert compute_turn_command(-8.0, turn_code=13, slow_turn_code=13, uphill_bias_dir=d1, uphill_boost_code=14) == (0, 13, 1, 13)
    # 180-deg and 0-deg turns do not receive +Y bias
    assert turn_uphill_drive_dir(90.0, 180) is None
    assert turn_uphill_drive_dir(0.0, 0) is None


def test_reverse_arc_turn_command_and_credit_clamping(tmp_path):
    assert compute_reverse_arc_turn_command(-85.0) == (0, 14, 0, 13)
    assert compute_reverse_arc_turn_command(5.0) == (0, 13, 0, 14)
    assert compute_reverse_arc_turn_command(-85.0, outer_code=12, inner_code=11) == (0, 14, 0, 13)

    # Default run uses reverse arc on turn_for_reverse and credits +X displacement to reverse_to_dock
    imu_arc = MockImuReader()
    ctrl_arc = MockAiCr02Controller(imu_arc, counts_per_step=120_000)
    t_arc = [0.0]
    runner_arc = VerticalTrialRunner(
        ctrl_arc,
        imu_arc,
        out_dir=tmp_path / "arc",
        stop_file=tmp_path / "no_stop",
        sleep_fn=lambda dt: t_arc.__setitem__(0, t_arc[0] + dt),
        clock_fn=lambda: (t_arc.__setitem__(0, t_arc[0] + 0.05) or t_arc[0]),
        settle_s=0.02,
    )
    summary_arc = runner_arc.run()
    assert summary_arc["status"] == "COMPLETED"
    credit_m = summary_arc["reverse_arc_dx_m"]
    assert 0.0 < credit_m <= 0.80
    assert float(summary_arc["legs"][-1]["cmd_dist_cm"]) == pytest.approx(round((3.20 - credit_m) * 100.0, 1))

    records = [json.loads(line) for line in open(summary_arc["files"]["jsonl"], encoding="utf-8") if line.strip()]
    arc_recs = [r for r in records if r["action"] == "turn_for_reverse"]
    assert arc_recs
    assert all(r["cmd"][0] == 0 and r["cmd"][2] == 0 for r in arc_recs)
    assert all(r["cmd"][1] >= MIN_DRIVE_CODE and r["cmd"][3] >= MIN_DRIVE_CODE for r in arc_recs)
    assert all("arc_dx_m" in r for r in arc_recs)

    # Also verify non-arc 90-deg turns apply 14/13 +Y bias outside +-10 deg
    turn_up_recs = [r for r in records if r["action"] == "turn_uphill" and abs(r["target_yaw_deg"] - r["yaw_deg"]) > 10.0]
    assert turn_up_recs and any(r["cmd"] == [0, 13, 1, 14] for r in turn_up_recs)

    # With reverse_arc_turn=False, turn_for_reverse rotates in place and reverse_to_dock remains 320.0 cm
    imu_in_place = MockImuReader()
    ctrl_in_place = MockAiCr02Controller(imu_in_place, counts_per_step=120_000)
    t_ip = [0.0]
    runner_ip = VerticalTrialRunner(
        ctrl_in_place,
        imu_in_place,
        reverse_arc_turn=False,
        out_dir=tmp_path / "inplace",
        stop_file=tmp_path / "no_stop",
        sleep_fn=lambda dt: t_ip.__setitem__(0, t_ip[0] + dt),
        clock_fn=lambda: (t_ip.__setitem__(0, t_ip[0] + 0.05) or t_ip[0]),
        settle_s=0.02,
    )
    summary_ip = runner_ip.run()
    assert summary_ip["status"] == "COMPLETED"
    assert summary_ip["reverse_arc_dx_m"] == 0.0
    assert float(summary_ip["legs"][-1]["cmd_dist_cm"]) == pytest.approx(320.0)


def test_x_1p2_pct_default_and_exit_dock_bonus_preserved(tmp_path):
    # At ratio=0.988 (1.2% trim), eff_deadband=18,000 counts: triggers at 2,000k/2,000k (err=24k)
    assert compute_x_differential_codes("m1", 2_000_000, 2_000_000, 0.0, 0.0, 13, ratio=0.988) == (13, 14)
    assert compute_x_differential_codes("m1", 1_980_000, 2_000_000, 0.0, 0.0, 13, ratio=0.988) == (13, 13)

    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=120_000)
    t = [0.0]
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        stop_file=tmp_path / "no_stop",
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.02,
    )
    assert runner.x_uphill_wheel_ratio == pytest.approx(0.988)
    assert runner.exit_dock_uphill_bonus == pytest.approx(0.05)
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["params"]["x_uphill_wheel_ratio"] == pytest.approx(0.988)
    exit_ratio = float(summary["legs"][0]["x_wheel_ratio"])
    shift_ratios = [float(r["x_wheel_ratio"]) for r in summary["legs"] if r["action"] == "shift_lane"]
    rev_ratio = float(summary["legs"][-1]["x_wheel_ratio"])
    assert 0.88 <= exit_ratio <= 0.96
    assert all(0.94 <= sr <= 1.02 for sr in shift_ratios)
    assert 0.97 <= rev_ratio <= 1.01
    assert exit_ratio < min(shift_ratios) - 0.015


def test_stop_during_camera_start_finalizes_recording_before_summary(tmp_path, monkeypatch):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu)
    stop_file = tmp_path / "stop"

    class Camera:
        def __init__(self, directory, run_id, epoch, *, frame_callback=None):
            assert directory == tmp_path
            self.results = {}

        def __enter__(self):
            stop_file.touch()
            return self

        def __exit__(self, *_):
            assert ctrl.stopped_cleanly
            self.results["rear"] = {"status": "partial"}

    monkeypatch.setattr("spc_control.vertical_runner.RunVideo", Camera)
    monkeypatch.setattr(ctrl, "prepare_drive", lambda: pytest.fail("armed after stop"))
    runner = VerticalTrialRunner(ctrl, imu, out_dir=tmp_path, stop_file=stop_file)
    summary = runner.run(record_video=True)

    assert summary["abort_reason"] == "STOP_FILE_TRIGGERED"
    with open(summary["files"]["summary_json"]) as stream:
        assert json.load(stream)["cameras"]["rear"]["status"] == "partial"


def test_tof_edge_triggered_sustained_hold_duration():
    assert DEFAULT_TOF_EDGE_HOLD_S == pytest.approx(2.0)
    consec: dict[str, int] = {}
    edge_since: dict[str, float] = {}
    # 3 readings within 1.2 s (< 2.0 s) across a brief gap must not trip
    for t_s in (10.0, 10.6, 11.2):
        assert (
            tof_edge_triggered(
                {"tof4": 0xFFFF}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=t_s, hold_s=2.0
            )
            is None
        )
    # A None timeout preserves streak without tripping
    assert (
        tof_edge_triggered(
            {"tof4": None}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=11.5, hold_s=2.0
        )
        is None
    )
    assert consec["tof4"] == 3
    # Valid panel reading resets both count and timer
    assert (
        tof_edge_triggered(
            {"tof4": 95}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=11.8, hold_s=2.0
        )
        is None
    )
    assert consec["tof4"] == 0 and "tof4" not in edge_since
    # Sustained over-threshold readings >= 2.0 s and >= 3 samples trip cleanly
    for t_s in (12.0, 12.7):
        assert (
            tof_edge_triggered(
                {"tof4": 0xFFFF}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=t_s, hold_s=2.0
            )
            is None
        )
    reason = tof_edge_triggered(
        {"tof4": 0xFFFF}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=14.1, hold_s=2.0
    )
    assert reason == "TOF_EDGE:TOF4=65535"


def test_choose_safe_stop_x_yaw_directions_and_bias():
    # Downhill (+90 deg): CW to 0 deg uses reverse uphill bias (dir=0)
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF4=400") == (0.0, pytest.approx(-90.0), 0)
    assert choose_safe_stop_x_yaw(90.0, "STOP_FILE_TRIGGERED") == (0.0, pytest.approx(-90.0), 0)
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF2=400") == (0.0, pytest.approx(-90.0), 0)
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF3=400") == (180.0, pytest.approx(90.0), 0)

    # Uphill (-90 deg): STOP_FILE uses forward uphill bias, TOF4 uses symmetric pivot
    assert choose_safe_stop_x_yaw(-90.0, "STOP_FILE_TRIGGERED") == (0.0, pytest.approx(90.0), 1)
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF4=65535") == (0.0, pytest.approx(90.0), None)
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF2=65535") == (180.0, pytest.approx(-90.0), 1)
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF3=65535") == (0.0, pytest.approx(90.0), 1)

    # Already near X axis
    assert choose_safe_stop_x_yaw(5.0, "TOF_EDGE:TOF4=65535")[0] == 0.0
    assert abs(choose_safe_stop_x_yaw(-175.0, "STOP_FILE_TRIGGERED")[1]) <= 10.0


@pytest.mark.parametrize(
    "target_leg_idx,mode,expected_prefix",
    [
        (2, "tof_edge_high", "TOF_EDGE:TOF4=65535"),
        (6, "tof_edge_400", "TOF_EDGE:TOF4=400"),
        (6, "stop_file", "STOP_FILE_TRIGGERED"),
    ],
)
def test_emergency_stop_on_slope_aligns_to_x_before_final_stop(tmp_path, target_leg_idx, mode, expected_prefix):
    imu = MockImuReader()
    stop_file = tmp_path / "stop"
    t = [0.0]

    class SlopeAbortCtrl(MockAiCr02Controller):
        def __init__(self, imu_ref):
            super().__init__(imu_ref, counts_per_step=150_000)
            self.on_target_since: float | None = None
            self.triggered = False

        def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)
            if not self.triggered and m1_dir == m2_dir:
                facing_up = abs(wrap_deg(self.imu.yaw_deg + 90.0)) < 15.0
                facing_dn = abs(wrap_deg(self.imu.yaw_deg - 90.0)) < 15.0
                matched = (target_leg_idx == 2 and facing_up) or (target_leg_idx == 6 and facing_dn)
                if matched:
                    if self.on_target_since is None:
                        self.on_target_since = t[0]
                    elif t[0] - self.on_target_since >= 0.2:
                        self.triggered = True
                        if mode == "stop_file":
                            stop_file.write_text("STOP\n", encoding="utf-8")
                        elif mode == "tof_edge_high":
                            self.tof_values["tof4"] = 0xFFFF
                        elif mode == "tof_edge_400":
                            self.tof_values["tof4"] = 400

    ctrl = SlopeAbortCtrl(imu)
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        tof_edge_hold_s=2.0,
        safe_stop_align_x=True,
        out_dir=tmp_path,
        stop_file=stop_file,
        sleep_fn=lambda dt: t.__setitem__(0, t[0] + dt),
        clock_fn=lambda: (t.__setitem__(0, t[0] + 0.05) or t[0]),
        settle_s=0.02,
    )
    summary = runner.run()
    assert summary["status"] == "ABORTED"
    assert str(summary["abort_reason"]).startswith(expected_prefix)
    assert summary["legs_completed"] == target_leg_idx
    info = summary["safe_stop_align_x"]
    assert info["attempted"] is True and info["performed"] is True and info["status"] == "OK"
    assert abs(wrap_deg(0.0 - imu.yaw_deg)) <= 5.0
    assert ctrl.stopped_cleanly is True

    with open(summary["files"]["legs_csv"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert rows[-1]["action"] == "safe_stop_align_x"
    assert rows[-1]["status"] == "OK"


def test_safe_stop_align_skips_unsafe_faults_and_honors_hard_stop(tmp_path):
    assert should_align_x_on_abort("TOF_EDGE:TOF4=65535") is True
    assert should_align_x_on_abort("STOP_FILE_TRIGGERED") is True
    for unsafe in (
        "DRIVER_FAULT:m1=1",
        "IMU_TIMEOUT:1.0s",
        "WRONG_TURN_DIRECTION_GRAVITY:yaw=20",
        "NO_ENCODER_MOTION:m1=0,m2=0",
        "DOCK_STOP_UNVERIFIED",
        "HARD_STOP",
    ):
        assert should_align_x_on_abort(unsafe) is False

    # 1. DRIVER_FAULT skips X alignment and stops immediately
    imu1 = MockImuReader()

    class FaultyCtrl(MockAiCr02Controller):
        def query_driver(self, bus_cmd: int, timeout_s: float = 0.45) -> DriverStatus:
            res = super().query_driver(bus_cmd, timeout_s)
            if abs(wrap_deg(imu1.yaw_deg + 90.0)) < 15.0 and bus_cmd == CMD_DRIVER_BUS4:
                return DriverStatus(bus_cmd, res.pos, res.voltage_v, res.current_ma, 0, 1, True)
            return res

    t1 = [0.0]
    ctrl1 = FaultyCtrl(imu1, counts_per_step=400_000)
    r1 = VerticalTrialRunner(
        ctrl1,
        imu1,
        out_dir=tmp_path / "r1",
        stop_file=tmp_path / "no_stop",
        sleep_fn=lambda dt: t1.__setitem__(0, t1[0] + dt),
        clock_fn=lambda: (t1.__setitem__(0, t1[0] + 0.05) or t1[0]),
        settle_s=0.02,
    )
    s1 = r1.run()
    assert s1["abort_reason"] == "DRIVER_FAULT:m1=1"
    assert s1["safe_stop_align_x"]["performed"] is False
    assert s1["safe_stop_align_x"]["status"] == "SKIPPED_UNSAFE_REASON"
    assert ctrl1.stopped_cleanly is True

    # 2. Already X-aligned exit_dock skips pivot
    imu2 = MockImuReader()
    stop2 = tmp_path / "stop2"

    class ExitStopCtrl(MockAiCr02Controller):
        def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)
            stop2.write_text("STOP\n", encoding="utf-8")

    t2 = [0.0]
    ctrl2 = ExitStopCtrl(imu2, counts_per_step=400_000)
    r2 = VerticalTrialRunner(
        ctrl2,
        imu2,
        out_dir=tmp_path / "r2",
        stop_file=stop2,
        sleep_fn=lambda dt: t2.__setitem__(0, t2[0] + dt),
        clock_fn=lambda: (t2.__setitem__(0, t2[0] + 0.05) or t2[0]),
        settle_s=0.02,
    )
    s2 = r2.run()
    assert s2["abort_reason"] == "STOP_FILE_TRIGGERED"
    assert s2["safe_stop_align_x"]["performed"] is False
    assert s2["safe_stop_align_x"]["status"] == "ALREADY_ALIGNED_X"
    assert ctrl2.stopped_cleanly is True

    # 3. HARD_STOP cancels an in-progress safe-stop X pivot immediately
    imu3 = MockImuReader()
    stop3 = tmp_path / "stop3"

    class HardStopDuringAlignCtrl(MockAiCr02Controller):
        def set_tracks(self, m1_dir: int, m1_code: int, m2_dir: int, m2_code: int) -> None:
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)
            if m1_dir == m2_dir and abs(wrap_deg(imu3.yaw_deg + 90.0)) < 15.0:
                stop3.write_text("STOP\n", encoding="utf-8")
            elif m1_dir != m2_dir and stop3.exists() and "STOP" in stop3.read_text(encoding="utf-8"):
                stop3.write_text("HARD_STOP\n", encoding="utf-8")

    t3 = [0.0]
    ctrl3 = HardStopDuringAlignCtrl(imu3, counts_per_step=400_000)
    r3 = VerticalTrialRunner(
        ctrl3,
        imu3,
        out_dir=tmp_path / "r3",
        stop_file=stop3,
        sleep_fn=lambda dt: t3.__setitem__(0, t3[0] + dt),
        clock_fn=lambda: (t3.__setitem__(0, t3[0] + 0.05) or t3[0]),
        settle_s=0.02,
    )
    s3 = r3.run()
    assert s3["abort_reason"] == "STOP_FILE_TRIGGERED"
    assert s3["safe_stop_align_x"]["performed"] is True
    assert s3["safe_stop_align_x"]["status"] == "HARD_STOP_FILE"
    assert ctrl3.stopped_cleanly is True
