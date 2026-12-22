import csv
import errno
import json
import math
import struct

import pytest

from spc_control.vertical_route import Leg
from tests.vertical_defaults_contract import EXPECTED_VERTICAL_DEFAULTS
from spc_control.vertical_runner import (
    CMD_DRIVER_BUS4,
    CMD_DRIVER_BUS5,
    CMD_M2_SPD,
    DEFAULT_TOF_EDGE_HOLD_S,
    INTER_LEG_SETTLE_S,
    MIN_DRIVE_CODE,
    AiCr02Controller,
    DriverStatus,
    Imu760Parser,
    MockAiCr02Controller,
    MockImuReader,
    VerticalTrialRunner,
    choose_safe_stop_x_yaw,
    build_arg_parser,
    compute_leg_target_counts,
    compute_straight_codes,
    compute_turn_command,
    compute_x_differential_codes,
    should_align_x_on_abort,
    tof_edge_triggered,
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
    assert reason == "TOF_INVALID:TOF4=65535"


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


def test_vertical_runner_defaults_match_contract(tmp_path):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=300_000)
    runner = VerticalTrialRunner(
        ctrl,
        imu,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
    )
    for key, expected in EXPECTED_VERTICAL_DEFAULTS.items():
        actual = getattr(runner, key)
        if isinstance(expected, float):
            assert actual == pytest.approx(expected), f"{key}: {actual} != {expected}"
        else:
            assert actual == expected, f"{key}: {actual} != {expected}"
    assert runner.reverse_arc_turn is False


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
        uphill_scale=0.91,
        downhill_scale=0.58,
        horizontal_scale=0.78,
        out_dir=tmp_path,
        stop_file=tmp_path / "nonexistent_stop",
        sleep_fn=fake_sleep,
        clock_fn=fake_clock,
        settle_s=0.05,
    )

    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs_completed"] == summary["legs_total"] == 25
    assert summary["reverse_arc_dx_m"] == 0.0
    assert ctrl.stopped_cleanly is True

    with open(summary["files"]["legs_csv"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 25
    assert rows[0]["action"] == "exit_dock"
    assert float(rows[0]["cmd_dist_cm"]) == pytest.approx(20.0)
    assert 0.85 <= float(rows[0]["x_wheel_ratio"]) <= 1.20
    assert rows[1]["action"] == "turn_uphill"
    assert rows[2]["action"] == "uphill"
    assert float(rows[2]["scale_used"]) == pytest.approx(0.91)
    assert float(rows[2]["acc_x_end"]) > 2.5
    assert rows[6]["action"] == "downhill"
    assert float(rows[6]["scale_used"]) == pytest.approx(0.58)
    assert float(rows[6]["acc_x_end"]) < -2.5
    assert rows[-2]["action"] == "turn_for_reverse"
    rev_row = rows[-1]
    assert rev_row["action"] == "reverse_to_dock"
    assert float(rev_row["cmd_dist_cm"]) == pytest.approx(324.0)
    assert summary["dock_return"]["extra_reverse_m"] == pytest.approx(0.54)
    assert [int(rows[i]["target_counts"]) for i in (0, 2, 4, 6, 24)] == [
        1_404_000, 16_380_000, 3_510_000, 10_440_000, 22_744_800,
    ]
    with open(summary["files"]["jsonl"], encoding="utf-8") as stream:
        turns = [s for s in map(json.loads, stream) if s["action"] == "turn_for_reverse"]
    assert turns
    assert all(s["cmd"][0] != s["cmd"][2] and s["cmd"][1] == s["cmd"][3] for s in turns)
    assert all("arc_dx_m" not in s for s in turns)
    assert 0.85 <= float(rev_row["x_wheel_ratio"]) <= 1.15


def test_return_adds_20pct_extra_reverse_without_delaying_rear_guard(tmp_path):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=300_000)
    runner = VerticalTrialRunner(
        ctrl, imu, dock_exit_m=0.25, horizontal_scale=0.78, out_dir=tmp_path, stop_file=tmp_path / "stop",
        sleep_fn=lambda _: None, settle_s=0.0,
    )
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert summary["legs"][-2]["target_x_m"] == -2.75
    reverse = summary["legs"][-1]
    assert reverse["target_x_m"] == pytest.approx(0.55)
    assert reverse["cmd_dist_cm"] == pytest.approx(330.0)
    assert reverse["target_counts"] == 23_166_000
    assert summary["dock_return"]["extra_reverse_m"] == pytest.approx(0.55)
    assert summary["dock_return"]["rear_tof_enabled"] is False
    assert summary["dock_return"]["tof1_confirmed"] is False
    assert summary["dock_return"]["completion_basis"] == "encoder"
    assert not any("tof1" in chs for _mode, chs in ctrl.enable_tof_calls)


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
    assert summary["legs"][-1]["yaw_end_deg"] > summary["legs"][-1]["yaw_start_deg"]
    assert summary["legs"][-1]["yaw_end_deg"] > 0.0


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
    assert ctrl_rec.enable_tof_calls == [(0, ("tof2", "tof3", "tof4"))]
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

    # Only exit_dock gets the +5% uphill trim (~0.938); shift_lane stays near 0.988,
    # while reverse_to_dock prioritizes damped heading control to finish within +/-1 deg.
    assert 0.88 <= exit_ratio <= 0.96
    assert all(0.93 <= sr <= 1.07 for sr in shift_ratios)
    assert 0.96 <= (sum(shift_ratios) / len(shift_ratios)) <= 1.04
    assert abs(float(by_idx[24]["yaw_end_deg"])) <= 1.0
    assert exit_ratio < (sum(shift_ratios) / len(shift_ratios)) - 0.015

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
        ctrl_obj._reset_tracks()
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

    # refresh_tracks() sends only enables while active, nothing before set_tracks or after _reset_tracks
    ser_r = FakeSerial()
    cr = _make_fake_ctrl(ser_r)
    cr._send = lambda payload, pace_s=0.018: AiCr02Controller._send(cr, payload, pace_s=0.0)  # type: ignore[method-assign]
    cr.refresh_tracks()
    assert ser_r.writes == []
    cr.set_tracks(0, 13, 0, 13)
    before_ref = len(ser_r.writes)
    cr.refresh_tracks()
    assert [w[3] for w in ser_r.writes[before_ref:]] == [CMD_M1_EN, CMD_M2_EN]
    cr._reset_tracks()
    before_rst = len(ser_r.writes)
    cr.refresh_tracks()
    assert len(ser_r.writes) == before_rst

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

        def refresh_tracks(self) -> None:
            self.events.append(("refresh_tracks", None))
            super().refresh_tracks()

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
    # preceded by set_tracks, consecutive ToF queries always have set_tracks/refresh_tracks in between,
    # and tof2, tof3, tof4 are all queried.
    evs = trace.events
    start_idx = next(i for i, e in enumerate(evs) if e[0] == "prepare_drive")
    assert 0.18 in trace.timeouts_seen
    in_motion = False
    tofs_seen = set()
    for i in range(start_idx, len(evs)):
        kind, val = evs[i]
        if kind == "set_tracks":
            in_motion = True
        elif kind == "send_stop":
            in_motion = False
        elif kind == "query_tof":
            tofs_seen.add(val)
            if in_motion and evs[i - 1][0] == "query_tof":
                pytest.fail(f"Missing track refresh between consecutive ToF queries at {i}: {evs[i-2:i+2]}")
        elif kind == "query_driver" and in_motion and evs[i - 1][0] != "set_tracks":
            pytest.fail(f"Missing set_tracks immediately before in-motion query_driver at {i}: {evs[i-2:i+2]}")
    assert {"tof2", "tof3", "tof4"}.issubset(tofs_seen)


def test_in_place_turn_commands_are_symmetric():
    # Any left/right speed bias translates the body and creates a +Y offset
    # because the route model treats every non-arc turn as a fixed pivot.
    for yaw_err in (-179.0, -90.0, -26.0, -25.0, -8.0, 8.0, 25.0, 26.0, 90.0, 179.0):
        m1_dir, m1_code, m2_dir, m2_code = compute_turn_command(
            yaw_err, turn_code=14, slow_turn_code=13
        )
        assert m1_dir != m2_dir
        assert m1_code == m2_code
    assert compute_turn_command(-90.0, turn_code=14, slow_turn_code=13) == (0, 14, 1, 14)
    assert compute_turn_command(90.0, turn_code=14, slow_turn_code=13) == (1, 14, 0, 14)
    assert compute_turn_command(-8.0, turn_code=14, slow_turn_code=13) == (0, 13, 1, 13)
    assert compute_turn_command(8.0, turn_code=14, slow_turn_code=13) == (1, 13, 0, 13)


def test_return_pivot_stops_on_driver_fault(tmp_path):
    from dataclasses import replace
    from io import StringIO

    class PivotFault(MockAiCr02Controller):
        def query_driver(self, bus_cmd, timeout_s=.45):
            return replace(super().query_driver(bus_cmd, timeout_s), fault=7)

    imu = MockImuReader()
    imu.yaw_deg = 90.
    ctrl = PivotFault(imu)
    runner = VerticalTrialRunner(ctrl, imu, stop_file=tmp_path / "stop", sleep_fn=lambda _: None)
    leg = Leg("turn_for_reverse", -2.85, 0., 180, turn_deg=-90)
    _, status, reason = runner._execute_turn_leg(23, leg, 0., 0., StringIO())
    assert (status, reason) == ("ABORTED", "DRIVER_FAULT:m1=7")
    assert ctrl.m1_code == ctrl.m2_code == 0


def test_vertical_cli_defaults_and_no_arc_override():
    args = build_arg_parser().parse_args([])
    for key in (
        "dock_exit_m",
        "dock_y_offset_m",
        "uphill_scale",
        "downhill_scale",
        "horizontal_scale",
        "cruise_code",
        "slow_code",
        "downhill_code",
        "turn_code",
    ):
        assert getattr(args, key) == EXPECTED_VERTICAL_DEFAULTS[key]
    imu = MockImuReader()
    with pytest.raises(ValueError, match="reverse_arc_turn"):
        VerticalTrialRunner(MockAiCr02Controller(imu), imu, reverse_arc_turn=True)


def test_snap_yaw_90_helper():
    from spc_control.vertical_runner import snap_yaw_90

    assert snap_yaw_90(0.0) == 0.0
    assert snap_yaw_90(-0.8) == 0.0
    assert snap_yaw_90(44.9) == 0.0
    assert snap_yaw_90(-88.5) == -90.0
    assert snap_yaw_90(82.0) == 90.0
    assert snap_yaw_90(179.0) == 180.0
    assert snap_yaw_90(-179.0) == 180.0
    with pytest.raises(ValueError, match="finite"):
        snap_yaw_90(float("nan"))
    with pytest.raises(ValueError, match="finite"):
        snap_yaw_90(float("inf"))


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
    assert 0.88 <= exit_ratio <= 0.96
    assert all(0.93 <= sr <= 1.07 for sr in shift_ratios)
    assert 0.96 <= (sum(shift_ratios) / len(shift_ratios)) <= 1.04
    assert abs(float(summary["legs"][-1]["yaw_end_deg"])) <= 1.0
    assert exit_ratio < (sum(shift_ratios) / len(shift_ratios)) - 0.015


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
    # A timeout counts as another missing measurement before the hold expires.
    assert (
        tof_edge_triggered(
            {"tof4": None}, 175, consec, 3, ("tof4",), first_trigger_s=edge_since, now_s=11.5, hold_s=2.0
        )
        is None
    )
    assert consec["tof4"] == 4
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
    assert reason == "TOF_INVALID:TOF4=65535"


def test_choose_safe_stop_x_yaw_directions():
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF4=400") == (0.0, pytest.approx(-90.0))
    assert choose_safe_stop_x_yaw(90.0, "STOP_FILE_TRIGGERED") == (0.0, pytest.approx(-90.0))
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF2=400") == (0.0, pytest.approx(-90.0))
    assert choose_safe_stop_x_yaw(90.0, "TOF_EDGE:TOF3=400") == (180.0, pytest.approx(90.0))

    assert choose_safe_stop_x_yaw(-90.0, "STOP_FILE_TRIGGERED") == (0.0, pytest.approx(90.0))
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF4=65535") == (0.0, pytest.approx(90.0))
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF2=65535") == (180.0, pytest.approx(-90.0))
    assert choose_safe_stop_x_yaw(-90.0, "TOF_EDGE:TOF3=65535") == (0.0, pytest.approx(90.0))

    # Already near X axis
    assert choose_safe_stop_x_yaw(5.0, "TOF_EDGE:TOF4=65535")[0] == 0.0
    assert abs(choose_safe_stop_x_yaw(-175.0, "STOP_FILE_TRIGGERED")[1]) <= 10.0


@pytest.mark.parametrize(
    "target_leg_idx,mode,expected_prefix",
    [
        (2, "tof_edge_high", None),
        (6, "tof_edge_400", "RETREAT_REPEATED_EDGE"),
        (6, "stop_file", "STOP_FILE_TRIGGERED"),
    ],
)
def test_invalid_front_continues_but_confirmed_turn_edge_and_stop_are_handled(tmp_path, target_leg_idx, mode, expected_prefix):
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
    if mode == "tof_edge_high":
        assert summary["status"] == "COMPLETED" and summary["tof_invalid_count"] > 0
        assert not summary["front_recoveries"]
        return
    assert summary["status"] == "ABORTED"
    assert str(summary["abort_reason"]).startswith(expected_prefix)
    info = summary["safe_stop_align_x"]
    if mode != "stop_file":
        assert summary["legs_completed"] == target_leg_idx + 1
        assert not info["attempted"] and not info["performed"]
        assert ctrl.stopped_cleanly and summary["legs"][-1]["leg_idx"] == target_leg_idx + 1
        assert summary["front_recoveries"][0]["status"] == "EARLY_FINISH"
        assert summary["front_recoveries"][-1]["status"] == "BLOCKED"
        return
    assert summary["legs_completed"] == target_leg_idx
    assert info["attempted"] is True and info["performed"] is True and info["status"] == "OK"
    assert abs(wrap_deg(0.0 - imu.yaw_deg)) <= 5.0
    assert ctrl.stopped_cleanly is True

    with open(summary["files"]["legs_csv"], encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert rows[-1]["action"] == "safe_stop_align_x"
    assert rows[-1]["status"] == "OK"


def test_safe_stop_align_skips_unsafe_faults_and_honors_hard_stop(tmp_path):
    assert not should_align_x_on_abort("TOF_EDGE:TOF4=65535")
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


@pytest.mark.parametrize("yaw", [20., 90.])
def test_turn_stall_escalates_from_thirteen_to_fifteen(tmp_path, yaw):
    from io import StringIO
    codes = []
    now = [0.]

    class Stall(MockAiCr02Controller):
        def set_tracks(self, d1, c1, d2, c2):
            assert c1 == c2
            codes.append(c1)
            if c1 == 15:
                self.imu.yaw_deg = yaw

    ctrl = Stall(MockImuReader())
    runner = VerticalTrialRunner(ctrl, ctrl.imu, turn_code=13, stop_file=tmp_path / "stop",
                                 clock_fn=lambda: now[0], sleep_fn=lambda _: now.__setitem__(0, now[0] + .5))
    _, status, _ = runner._execute_turn_leg(0, Leg("turn_across", 0., 0., 180., turn_deg=yaw),
                                            yaw, 0., StringIO())
    assert status == "OK" and codes == [13, 13, 13, 14, 14, 14, 15]


def test_second_signal_during_align_immediately_hard_stops(tmp_path, monkeypatch):
    import signal
    handlers = {}
    monkeypatch.setattr(signal, "signal", lambda sig, fn: handlers.__setitem__(sig, fn))

    class Stop(MockAiCr02Controller):
        align_commands = 0

        def set_tracks(self, *cmd):
            super().set_tracks(*cmd)
            if runner._in_safe_stop_align:
                self.align_commands += 1
                handlers[signal.SIGTERM](signal.SIGTERM, None)
            else:
                self.imu.yaw_deg = -90.
                handlers[signal.SIGINT](signal.SIGINT, None)

    ctrl = Stop(MockImuReader())
    runner = VerticalTrialRunner(ctrl, ctrl.imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
                                 clock_fn=lambda: 0., sleep_fn=lambda _: None, safe_stop_align_x=True)
    result = runner.run()
    assert result["safe_stop_align_x"]["status"] == "HARD_STOP_SIGNAL"
    assert ctrl.align_commands == 1 and ctrl.stopped_cleanly


def test_imu_timeout_uses_gyro_even_with_fresh_acceleration(monkeypatch, tmp_path):
    from types import SimpleNamespace
    from spc_control import vertical_runner as vr

    port = SimpleNamespace(reset_input_buffer=lambda: None)
    monkeypatch.setattr(vr, "serial", SimpleNamespace(Serial=lambda *a, **kw: port))
    monkeypatch.setattr(vr.time, "monotonic", lambda: 10.)
    imu = vr.Imu760Reader()
    imu._last_rx_mono = 10.
    imu._last_gyro_mono = 8.
    runner = VerticalTrialRunner(MockAiCr02Controller(imu), imu, stop_file=tmp_path / "stop")
    assert runner._check_stop() is None and runner._check_hard_stop() is None
    imu._last_gyro_mono = 7.99
    assert runner._check_stop() == "IMU_TIMEOUT:2.01s"
    assert runner._check_hard_stop().startswith("IMU_INVALID:")


def test_driver_fault_streak_is_per_motor_and_resets_on_zero(tmp_path):
    from dataclasses import replace
    ctrl = MockAiCr02Controller(MockImuReader())
    runner = VerticalTrialRunner(ctrl, ctrl.imu, stop_file=tmp_path / "stop")
    ok = ctrl.query_driver(CMD_DRIVER_BUS4)
    bad = replace(ok, fault=5)
    other = replace(bad, bus_cmd=CMD_DRIVER_BUS5)
    for sample in (bad, other, bad, ok, bad, bad):
        assert runner._driver_fault(sample) is None
    assert runner._driver_fault(bad) == "DRIVER_FAULT:m1=5"


@pytest.mark.parametrize("mode", ["late", "small_slip", "stationary", "backwards"])
def test_exit_dock_motion_grace_and_sign_check(tmp_path, mode):
    from io import StringIO

    now = [0.]
    commands = []

    class Probe(MockAiCr02Controller):
        def set_tracks(self, d1, c1, d2, c2):
            commands.append((now[0], c1, c2))
            if mode == "late" and now[0] >= 4.:
                super().set_tracks(d1, c1, d2, c2)
            elif mode == "small_slip":
                if now[0] < 7.:
                    self.pos1, self.pos2 = -11000, 11000
                else:
                    super().set_tracks(d1, c1, d2, c2)
            elif mode == "backwards":
                self.pos1, self.pos2 = -55000, 55000

    ctrl = Probe(MockImuReader(), counts_per_step=20000)
    runner = VerticalTrialRunner(
        ctrl, ctrl.imu, stop_file=tmp_path / "stop", horizontal_scale=1., counts_per_meter=1_000_000,
        x_uphill_wheel_ratio=1., exit_dock_uphill_bonus=0., settle_s=0.,
        clock_fn=lambda: now[0], sleep_fn=lambda dt: now.__setitem__(0, now[0] + (1. if dt else 0.)),
    )
    _, status, reason = runner._execute_straight_leg(
        0, Leg("exit_dock", -.10, 0., 180.), 0., (0., 0.), 0., StringIO(),
    )
    if mode == "backwards":
        assert now[0] == 8. and reason.startswith("ENCODER_SIGN_MISMATCH")
    elif mode == "small_slip":
        assert status == "OK" and reason is None
    else:
        assert all(c1 == c2 == (14 if stamp < 4. else 15) for stamp, c1, c2 in commands)
        if mode == "stationary":
            assert now[0] == 12. and reason.startswith("NO_ENCODER_MOTION")
        else:
            assert status == "OK" and reason is None


def test_turn_leg_exits_without_long_motor_free_wait(tmp_path):
    from io import StringIO

    driver_polls = {"count": 0}
    stop_calls = []
    sleeps = []

    class TrackTurn(MockAiCr02Controller):
        def send_stop(self, disable=False, *, stop_roller=None):
            stop_calls.append(disable)
            super().send_stop(disable, stop_roller=stop_roller)

        def query_driver(self, bus_cmd):
            driver_polls["count"] += 1
            return super().query_driver(bus_cmd)

    imu = MockImuReader()
    imu.yaw_deg = 2.0
    ctrl = TrackTurn(imu)
    now = [0.0]

    def fake_sleep(dt):
        sleeps.append(dt)
        now[0] += dt

    runner = VerticalTrialRunner(
        ctrl, imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        settle_s=0.5, clock_fn=lambda: now[0], sleep_fn=fake_sleep,
    )
    _, status, reason = runner._execute_turn_leg(
        5, Leg("turn_into_lane", -0.8, 2.5, 90.0, turn_deg=90.0), 90.0, 0.0, StringIO(),
    )
    assert status == "OK" and reason is None
    assert driver_polls["count"] == 0
    assert stop_calls == [False]
    assert sleeps and sleeps[-1] <= INTER_LEG_SETTLE_S


def test_turn_to_straight_transition_holds_watchdog_between_initial_driver_queries(tmp_path):
    from io import StringIO

    now = [0.0]
    tx_events: list[tuple[float, str, Any]] = []
    init_query_log: list[tuple[int, float | None]] = []
    in_straight_init = [False]

    class LatencyCtrl(MockAiCr02Controller):
        def send_stop(self, disable=False, *, stop_roller=None):
            now[0] += 0.04
            tx_events.append((now[0], "send_stop", disable))
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def set_tracks(self, m1_dir, m1_code, m2_dir, m2_code):
            in_straight_init[0] = False
            now[0] += 0.04
            tx_events.append((now[0], "set_tracks", (m1_dir, m1_code, m2_dir, m2_code)))
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)

        def query_driver(self, bus_cmd, timeout_s=None):
            now[0] += 0.18
            if in_straight_init[0]:
                init_query_log.append((bus_cmd, timeout_s))
            return super().query_driver(bus_cmd, timeout_s=0.45 if timeout_s is None else timeout_s)

    imu = MockImuReader()
    imu.yaw_deg = -85.0
    ctrl = LatencyCtrl(imu, counts_per_step=400_000)
    runner = VerticalTrialRunner(
        ctrl, imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        settle_s=0.5, clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt),
    )
    jf = StringIO()
    t_status = runner._execute_turn_leg(
        1, Leg("turn_uphill", 0.35, 0.0, 90, turn_deg=-90), -90.0, 0.0, jf
    )[1]
    assert t_status == "OK"
    transition_start_idx = len(tx_events) - 1
    in_straight_init[0] = True
    s_status = runner._execute_straight_leg(
        2, Leg("uphill", 0.35, 2.5, 90), -90.0, (0.35, 0.0), 0.0, jf
    )[1]
    assert s_status == "OK"

    assert init_query_log == [(CMD_DRIVER_BUS4, 0.18), (CMD_DRIVER_BUS5, 0.18)]
    transition_tx = tx_events[transition_start_idx:]
    assert all(not val for _, kind, val in transition_tx if kind == "send_stop")
    assert any(kind == "send_stop" for _, kind, _ in transition_tx[1:])
    gaps = [
        transition_tx[i][0] - transition_tx[i - 1][0]
        for i in range(1, len(transition_tx))
    ]
    assert max(gaps) < 0.30


def test_set_tracks_reconfirms_dir_after_reversal():
    class FakeSerial:
        def __init__(self) -> None:
            self.writes: list[bytes] = []

        def write(self, data: bytes) -> int:
            self.writes.append(bytes(data))
            return len(data)

        def flush(self) -> None:
            return

    from spc_hw_bridge.ai_cr02 import AiCr02StreamParser

    ser = FakeSerial()
    ctrl = object.__new__(AiCr02Controller)
    ctrl._lock_fd = None
    ctrl._ser = ser
    ctrl._parser = AiCr02StreamParser(capture_text=True)
    ctrl._reset_tracks()
    ctrl._send = lambda payload, pace_s=0.018: AiCr02Controller._send(ctrl, payload, pace_s=0.0)  # type: ignore[method-assign]

    # Initial command: 6 frames (dir/spd/en for both); second steady command: 2 enable frames.
    ctrl.set_tracks(1, 14, 0, 14)
    assert len(ser.writes) == 6
    ser.writes.clear()
    ctrl.set_tracks(1, 14, 0, 14)
    assert [w[3] for w in ser.writes] == [CMD_M1_EN, CMD_M2_EN]
    ser.writes.clear()

    # Direction reversal: send flipped DIR now and reconfirm DIR+SPD on the next 2 calls.
    ctrl.set_tracks(0, 14, 1, 14)
    assert [w[3] for w in ser.writes] == [CMD_M1_DIR, CMD_M2_DIR, CMD_M1_EN, CMD_M2_EN]
    ser.writes.clear()
    for _ in range(2):
        ctrl.set_tracks(0, 14, 1, 14)
        assert [w[3] for w in ser.writes] == [
            CMD_M1_DIR, CMD_M1_SPD, CMD_M2_DIR, CMD_M2_SPD, CMD_M1_EN, CMD_M2_EN,
        ]
        ser.writes.clear()
    ctrl.set_tracks(0, 14, 1, 14)
    assert [w[3] for w in ser.writes] == [CMD_M1_EN, CMD_M2_EN]


def test_turn_leg_lead_stop_and_wrong_spin_recovery(tmp_path):
    from io import StringIO

    # (a) Stops early when gyro rate predicts crossing the target within lead time.
    imu_a = MockImuReader()
    imu_a.yaw_deg = -86.5
    imu_a.gyro_z_dps = -38.0
    ctrl_a = MockAiCr02Controller(imu_a)
    cmds_a: list[tuple[int, int, int, int]] = []
    orig_set_a = ctrl_a.set_tracks

    def track_a(d1, c1, d2, c2):
        cmds_a.append((d1, c1, d2, c2))
        orig_set_a(d1, c1, d2, c2)

    ctrl_a.set_tracks = track_a  # type: ignore[method-assign]
    runner_a = VerticalTrialRunner(
        ctrl_a, imu_a, out_dir=tmp_path / "a", stop_file=tmp_path / "stop_a",
        sleep_fn=lambda _: None, settle_s=0.01,
    )
    _, st_a, rsn_a = runner_a._execute_turn_leg(
        1, Leg("turn_uphill", -0.2, 0.0, 90, turn_deg=-90), -90.0, 0.0, StringIO(),
    )
    assert st_a == "OK" and rsn_a is None
    assert cmds_a == []

    # (b) Two consecutive opposite-spin cycles issue non-disabling stop to flush cached DIR.
    imu_b = MockImuReader()
    imu_b.yaw_deg = 85.0
    now_b = [0.0]

    class WrongSpinPlant(MockAiCr02Controller):
        def __init__(self) -> None:
            super().__init__(imu_b)
            self.dir_latched_wrong = True
            self.flush_stops = 0

        def send_stop(self, disable: bool = False, *, stop_roller: bool | None = None) -> None:
            if not disable and stop_roller is False:
                self.flush_stops += 1
                self.dir_latched_wrong = False
            super().send_stop(disable=disable, stop_roller=stop_roller)

        def set_tracks(self, d1, c1, d2, c2) -> None:
            if self.dir_latched_wrong:
                # Simulate dropped DIR leaving prior CCW spin active.
                self.imu.gyro_z_dps = 25.0
                self.imu.yaw_deg = min(170.0, self.imu.yaw_deg + 2.5)
                self.enabled = True
                return
            super().set_tracks(d1, c1, d2, c2)

    ctrl_b = WrongSpinPlant()
    runner_b = VerticalTrialRunner(
        ctrl_b, imu_b, out_dir=tmp_path / "b", stop_file=tmp_path / "stop_b",
        clock_fn=lambda: now_b[0],
        sleep_fn=lambda dt: now_b.__setitem__(0, now_b[0] + dt),
        settle_s=0.01,
    )
    _, st_b, rsn_b = runner_b._execute_turn_leg(
        7, Leg("turn_across", -0.8, 0.0, 180, turn_deg=-90), 0.0, 0.0, StringIO(),
    )
    assert st_b == "OK" and rsn_b is None
    assert ctrl_b.flush_stops == 1
    assert abs(imu_b.yaw_deg) <= 4.5
