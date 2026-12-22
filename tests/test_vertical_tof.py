import io
import json
from pathlib import Path

import pytest

from spc_control.vertical_api import SerialTofKeeper
from spc_control.vertical_route import Leg
from spc_control.vertical_runner import (
    ACTIVE_TOFS, AiCr02Controller, AiCr02StreamParser, MockAiCr02Controller,
    MockImuReader, VerticalTrialRunner, apply_turn_side_tof_bias, build_arg_parser,
    compute_side_tof_steer_codes, encode_frame, tof_edge_triggered,
)


@pytest.mark.parametrize("raw,expected,result", [
    (b"TOF4: FAIL\n", 65535, "sensor_fail"),
    (encode_frame(b"\xff\xff"), 65535, "binary_invalid"),
    (b"TOF4: 95 mm\n" + encode_frame(b"\x00\x5f"), 95, "label"),
    (b"TOF4: 95 mm\n" + encode_frame(b"\x00\xfa"), 65535, "conflicting_distance"),
    (b"TOF2: 90 mm\n" + encode_frame(b"\x00\x5a"), 65535, "uncorrelated_frame"),
    (b"", None, "timeout"),
])
def test_tof_wire_diagnostics(raw, expected, result):
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl.tof_log = io.StringIO()
    rx = bytearray()

    class Serial:
        @property
        def in_waiting(self):
            return len(rx)

        def read(self, size):
            data = bytes(rx[:size])
            del rx[:size]
            return data

    ctrl._ser = Serial()
    ctrl._send = lambda payload, pace_s: rx.extend(b"RX flag, len=1, cmd=0x72\n" + raw)
    assert ctrl.query_tof("tof4", timeout_s=.015) == expected
    row = json.loads(ctrl.tof_log.getvalue())
    assert row["result"] == result and row["value_mm"] == expected
    assert row["ack"] and row["elapsed_ms"] > 0
    assert bytes.fromhex(row["rx_hex"]).endswith(raw)
    assert row["tx_hex"] == encode_frame(b"\x72").hex()


def test_side_tofs_enabled_and_idle_recovery(monkeypatch):
    events = []
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl._drain_into_parser = lambda wait: []
    ctrl._send = lambda payload, **kw: events.append(payload)
    ctrl.close = lambda: None
    attempt = [0]

    def query(channel, **kw):
        events.append(channel)
        attempt[0] += 1
        if channel == "tof4":
            return 95
        if channel == "tof2":
            return 80
        # Force one retry on tof3 during non-forced poll
        return None if attempt[0] <= 6 else 120

    ctrl.query_tof = query
    monkeypatch.setattr("spc_control.vertical_api.AiCr02Controller", lambda **kw: ctrl)
    keeper = SerialTofKeeper(lock_path=None)
    monkeypatch.setattr(keeper._stop, "wait", lambda dt: False)
    assert not keeper._probe_once(force_enable=True)
    assert keeper._probe_once(force_enable=False)
    sent_opcodes = [x[0] for x in events if isinstance(x, bytes)]
    assert 0x21 not in sent_opcodes and 0x31 not in sent_opcodes
    assert 0x11 in sent_opcodes
    assert {0x20, 0x22, 0x30, 0x32, 0x40, 0x42}.issubset(set(sent_opcodes))
    assert [x for x in events if isinstance(x, str)] == [
        "tof2", "tof3", "tof4",
        "tof2", "tof3", "tof4",
        "tof2", "tof3", "tof4",
    ]
    distances, _ = keeper.snapshot()
    assert distances == {"1": None, "2": 80, "3": 120, "4": 95}


@pytest.mark.parametrize("bad", [None, 65535, 310])
def test_retry_front_without_side_queries(tmp_path, bad):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu, counts_per_step=10000)
    now = [0.]
    queries = []

    def query(channel, **kw):
        queries.append(channel)
        return ctrl.tof_values[channel] if len(queries) <= 2 else bad

    ctrl.query_tof = query
    runner = VerticalTrialRunner(
        ctrl, imu, out_dir=tmp_path, stop_file=tmp_path/"stop", clock_fn=lambda: now[0],
        sleep_fn=lambda delay: now.__setitem__(0, now[0]+delay), tof_edge_hold_s=0.,
        side_tof_guard=False,
    )
    runner_leg = runner._build_route()[0]
    runner._build_route = lambda: [runner_leg]
    summary = runner.run()
    assert ctrl.stopped_cleanly
    assert queries[:4] == ["tof4"] * 4
    if bad != 310:
        assert summary["status"] == "COMPLETED" and summary["tof_invalid_count"] > 0
        return
    reason = "TOF_EDGE:TOF4=310"
    assert summary["abort_reason"] == reason
    assert set(queries) == {"tof4"}
    lines = Path(summary["files"]["jsonl"]).read_text().splitlines()
    assert json.loads(lines[-1])["abort_reason"] == reason
    assert json.loads(lines[-1])["tof_mm"] == {"tof4": bad}


def test_interleaved_missing_sensor_cannot_extend_guard():
    counts, since = {}, {}

    def check(t, sample):
        return tof_edge_triggered(sample, 175, counts, 3, first_trigger_s=since, now_s=t, hold_s=2.)

    assert check(0, {"tof2": None}) is None
    assert check(.5, {"tof4": 90}) is None
    assert check(1, {"tof2": None}) is None
    assert check(2, {"tof2": None}) == "TOF_TIMEOUT:TOF2"


@pytest.mark.parametrize("first,last,blocked", [
    (None, 260, False), (0, 0, False), (65535, 65535, False), (8190, 8191, True),
    (8190, 90, False), (260, 90, False), (260, None, False), (260, 250, True),
])
def test_departure_requires_consecutive_finite_edges(tmp_path, first, last, blocked):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu)
    samples = iter((first, last))
    ctrl.query_tof = lambda ch, *a, **kw: next(samples) if ch == "tof4" else ctrl.tof_values[ch]
    armed = []
    ctrl.prepare_drive = lambda: armed.append(True)
    runner = VerticalTrialRunner(ctrl, imu, out_dir=tmp_path, stop_file=tmp_path/"stop", sleep_fn=lambda _: None)
    runner._build_route = lambda: []
    summary = runner.run()
    assert bool(armed) != blocked
    if blocked:
        assert summary["abort_reason"] == f"TOF_EDGE:TOF4={last}"
    elif first in (None, 0, 65535) or last is None:
        assert "tof_warning" in summary["preflight"]


@pytest.mark.parametrize("first,last,edge,refreshed,stopped", [
    (None, 400, None, 1, False),
    (65535, 90, None, 1, False),
    (400, 0, None, 0, True),
    (400, 90, None, 0, True),
    (400, 401, "TOF_EDGE:TOF4=401", 0, True),
    (8190, 8191, "TOF_EDGE:TOF4=8191", 0, True),
    (8190, 90, None, 0, True),
    (8190, 260, "TOF_EDGE:TOF4=260", 0, True),
])
def test_front_confirmation_refreshes_tracks(tmp_path, first, last, edge, refreshed, stopped):
    ctrl = MockAiCr02Controller(MockImuReader())
    samples = iter((first, last))
    ctrl.query_tof = lambda channel: next(samples)
    ctrl.set_tracks(1, 13, 1, 13)
    runner = VerticalTrialRunner(ctrl, ctrl.imu, out_dir=tmp_path, stop_file=tmp_path/"stop")
    assert runner._sample_front() == (last, edge)
    assert ctrl.refresh_count == refreshed
    assert ctrl.enabled is True
    assert (ctrl.m1_code == 0 and ctrl.m2_code == 0) is stopped


def test_clear_text_discards_partial_ascii_preserving_binary():
    parser = AiCr02StreamParser(capture_text=True)
    packet = encode_frame(b"\x01\x02")
    parser.feed(b"cmd=0x66\nTOF4: 9" + packet[:4])
    parser.clear_text()
    frames = parser.feed(packet[4:] + b"5 mm\n")
    assert list(parser.text_lines) == ["5 mm"]
    assert frames[0].payload == b"\x01\x02"


def test_rear_stop_start_require_fresh_matching_ack():
    ctrl = object.__new__(AiCr02Controller)
    ctrl._parser = AiCr02StreamParser()
    ctrl._drain_into_parser = lambda wait: []
    writes = []

    def send(payload, **kw):
        writes.append(payload)
        ctrl._parser.feed(f"RX flag, len=1, cmd=0x{payload[0]:02X}\r\n".encode())

    ctrl._send = send
    assert ctrl.stop_rear_tof()
    assert ctrl.enable_tofs(channels=("tof1",))
    assert writes == [b"\x11", b"\x10\x00", b"\x12"]
    ctrl._send = lambda *a, **kw: ctrl._parser.feed(b"cmd=0x42\r\n")
    assert not ctrl.stop_rear_tof()
    assert not ctrl.enable_tofs(channels=("tof1",))


@pytest.mark.parametrize("side,base,max_code,expected", [
    ("tof2", 13, 16, (13, 14)),
    ("tof2", 14, 16, (14, 15)),
    ("tof2", 15, 16, (15, 16)),
    ("tof2", 16, 16, (15, 16)),
    ("tof3", 13, 16, (14, 13)),
    ("tof3", 14, 16, (15, 14)),
    ("tof3", 15, 16, (16, 15)),
    ("tof3", 16, 16, (16, 15)),
    ("tof2", 14, 14, (13, 14)),
    ("tof3", 14, 14, (14, 13)),
])
def test_compute_side_tof_steer_codes_and_cap(side, base, max_code, expected):
    assert compute_side_tof_steer_codes(
        side, base, yaw_deg=0.0, target_yaw_deg=0.0, reverse=False, max_code=max_code
    ) == expected
    assert compute_side_tof_steer_codes(
        side, base, yaw_deg=0.0, target_yaw_deg=0.0, reverse=True, max_code=max_code
    ) == expected


@pytest.mark.parametrize("side,reverse,at_cap_yaw,over_cap_yaw,expect_back_m1_gt_m2", [
    ("tof2", False, -15.0, -18.0, True),
    ("tof2", True, 15.0, 18.0, True),
    ("tof3", False, 15.0, 18.0, False),
    ("tof3", True, -15.0, -18.0, False),
])
def test_compute_side_tof_steer_codes_yaw_cap(side, reverse, at_cap_yaw, over_cap_yaw, expect_back_m1_gt_m2):
    # At 15 deg inward deflection, hold heading (deadband => equal codes)
    assert compute_side_tof_steer_codes(
        side, 14, yaw_deg=at_cap_yaw, target_yaw_deg=0.0, reverse=reverse
    ) == (14, 14)
    # Beyond 15 deg inward deflection, trim back toward capped heading
    m1, m2 = compute_side_tof_steer_codes(
        side, 14, yaw_deg=over_cap_yaw, target_yaw_deg=0.0, reverse=reverse
    )
    assert (m1 > m2) is expect_back_m1_gt_m2


@pytest.mark.parametrize("side,turn_in,expected", [
    ("tof2", (0, 14, 1, 14), (0, 14, 1, 15)),  # CW away from left edge -> boost M2
    ("tof2", (1, 14, 0, 14), (1, 13, 0, 14)),  # CCW toward left edge -> reduce M1
    ("tof3", (1, 14, 0, 14), (1, 15, 0, 14)),  # CCW away from right edge -> boost M1
    ("tof3", (0, 14, 1, 14), (0, 14, 1, 13)),  # CW toward right edge -> reduce M2
    ("tof2", (0, 16, 1, 16), (0, 15, 1, 16)),
    ("tof2", (1, 13, 0, 13), (1, 13, 0, 14)),
    ("tof3", (1, 16, 0, 16), (1, 16, 0, 15)),
    ("tof3", (0, 13, 1, 13), (0, 14, 1, 13)),
])
def test_apply_turn_side_tof_bias(side, turn_in, expected):
    assert apply_turn_side_tof_bias(side, *turn_in) == expected


@pytest.mark.parametrize("action,reverse,target_yaw,prev_xy,end_xy", [
    ("uphill", False, -90.0, (-0.35, 0.0), (-0.35, 0.6)),
    ("downhill", False, 90.0, (-0.85, 0.6), (-0.85, 0.0)),
    ("shift_lane", False, 0.0, (-0.35, 0.6), (-0.85, 0.6)),
    ("reverse_to_dock", True, 0.0, (-0.35, 0.0), (0.35, 0.0)),
])
@pytest.mark.parametrize("side", ["tof2", "tof3"])
def test_straight_leg_side_tof_steers_inward_and_releases(tmp_path, action, reverse, target_yaw, prev_xy, end_xy, side):
    if action == "reverse_to_dock" and side == "tof3":
        pytest.skip("ToF3 (right/upper side) is excluded during reverse_to_dock")
    imu = MockImuReader()
    imu.yaw_deg = target_yaw
    now = [0.0]

    class SidePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=30_000)
            self.side_calls = 0

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == side:
                self.side_calls += 1
                # Trigger for reads 2..5 (confirmed at 2+3), then release with 2 safe reads
                return 350 if 2 <= self.side_calls <= 5 else 80
            return super().query_tof(ch_name, timeout_s)

    ctrl = SidePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    if action == "reverse_to_dock":
        runner._dock_stats = {"guided_samples": 0, "route_samples": 0}
    leg = Leg(action, end_xy[0], end_xy[1], int(target_yaw + 180.0), reverse=reverse)
    log = io.StringIO()
    row, status, reason = runner._execute_straight_leg(2, leg, target_yaw, prev_xy, 0.0, log)
    assert status == "OK" and reason is None
    samples = [json.loads(line) for line in log.getvalue().splitlines()]
    active = [s for s in samples if s.get("side_steer", {}).get("channel") == side]
    assert active, f"expected active side_steer for {action}/{side}"
    expected_wheel = "m2" if side == "tof2" else "m1"
    assert active[0]["side_steer"]["wheel"] == expected_wheel
    if side == "tof2":
        assert active[0]["cmd"][3] > active[0]["cmd"][1]
    else:
        assert active[0]["cmd"][1] > active[0]["cmd"][3]
    assert runner._side_recoveries
    assert runner._side_recoveries[0]["status"] in ("RETURNED", "LEG_END")
    assert row[f"{side}_max_mm"] == 350


def test_reverse_to_dock_skips_tof3_and_keeps_tof2(tmp_path):
    imu = MockImuReader()
    now = [0.0]
    queried: list[str] = []

    class ReturnSidePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=30_000)
            self.tof2_calls = 0

        def query_tof(self, ch_name, timeout_s=0.22):
            queried.append(ch_name)
            if ch_name == "tof2":
                self.tof2_calls += 1
                return 350 if 2 <= self.tof2_calls <= 5 else 80
            if ch_name == "tof3":
                return 400
            return super().query_tof(ch_name, timeout_s)

    ctrl = ReturnSidePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    runner._dock_stats = {"guided_samples": 0, "route_samples": 0}
    leg = Leg("reverse_to_dock", 0.35, 0.0, 180.0, reverse=True)
    log = io.StringIO()
    row, status, reason = runner._execute_straight_leg(2, leg, 0.0, (-0.35, 0.0), 0.0, log)
    assert status == "OK" and reason is None
    assert "tof3" not in queried
    assert "tof2" in queried
    samples = [json.loads(line) for line in log.getvalue().splitlines()]
    active = [s for s in samples if s.get("side_steer", {}).get("channel") == "tof2"]
    assert active and active[0]["side_steer"]["wheel"] == "m2"
    assert active[0]["cmd"][3] > active[0]["cmd"][1]
    assert row["tof2_max_mm"] == 350


@pytest.mark.parametrize("bad_val", [None, 0, 65535])
def test_side_tof_ignores_spike_and_invalid_values(tmp_path, bad_val):
    imu = MockImuReader()
    now = [0.0]

    class SpikePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=150_000)
            self.n = 0

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof2":
                self.n += 1
                if self.n == 1:
                    return 400  # single spike
                if self.n == 2:
                    return 80   # clears immediately
                return bad_val
            return super().query_tof(ch_name, timeout_s)

    ctrl = SpikePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    log = io.StringIO()
    leg = Leg("uphill", -0.35, 0.5, 90)
    imu.yaw_deg = -90.0
    _, status, reason = runner._execute_straight_leg(2, leg, -90.0, (-0.35, 0.0), 0.0, log)
    assert status == "OK" and reason is None
    assert not runner._side_recoveries
    assert ctrl.tof_values["tof4"] == 98


def test_side_tof_releases_on_persistent_invalid_and_both_sides(tmp_path):
    imu = MockImuReader()
    now = [0.0]

    class InvalidReleasePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=60_000)
            self.n = 0

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == "tof2":
                self.n += 1
                return 350 if self.n <= 2 else 65535
            return super().query_tof(ch_name, timeout_s)

    ctrl = InvalidReleasePlant()
    imu.yaw_deg = -90.0
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    _, status, _ = runner._execute_straight_leg(2, Leg("uphill", -0.35, 1.5, 90), -90.0, (-0.35, 0.0), 0.0, io.StringIO())
    assert status == "OK"
    assert any(r["status"] == "INVALID_RELEASED" for r in runner._side_recoveries)

    # Both sides simultaneously edge -> BOTH_SIDES_RELEASED
    now2 = [0.0]
    imu2 = MockImuReader()
    imu2.yaw_deg = -90.0

    class BothSidesPlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu2, counts_per_step=30_000)

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name in ("tof2", "tof3"):
                return 400
            return super().query_tof(ch_name, timeout_s)

    ctrl2 = BothSidesPlant()
    runner2 = VerticalTrialRunner(
        ctrl2, imu2, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now2[0],
        sleep_fn=lambda dt: now2.__setitem__(0, now2[0] + dt), settle_s=0.01,
    )
    _, status2, _ = runner2._execute_straight_leg(2, Leg("uphill", -0.35, 1.0, 90), -90.0, (-0.35, 0.0), 0.0, io.StringIO())
    assert status2 == "OK"
    assert any(r["status"] == "BOTH_SIDES_RELEASED" for r in runner2._side_recoveries)


def test_simultaneous_side_and_front_edge_still_enters_front_recovery(tmp_path):
    imu = MockImuReader()
    imu.yaw_deg = -90.0
    now = [0.0]

    class FrontAndSidePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=100_000)
            self.ticks = 0

        def set_tracks(self, m1_dir, m1_code, m2_dir, m2_code):
            super().set_tracks(m1_dir, m1_code, m2_dir, m2_code)
            if m1_dir == 1 and m2_dir == 1:
                self.ticks += 1
                if self.ticks >= 2:
                    self.tof_values["tof4"] = 400
                    self.tof_values["tof2"] = 400

    ctrl = FrontAndSidePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    runner._tof_counts["tof2"] = 2
    row, status, reason = runner._execute_straight_leg(
        2, Leg("uphill", -0.35, 1.0, 90), -90.0, (-0.35, 0.0), 0.0, io.StringIO(),
    )
    assert status == "OK" and reason is None
    assert runner._recoveries and runner._recoveries[0]["status"] == "EARLY_FINISH"
    assert row["status"] == "OK"


@pytest.mark.parametrize("action,start_yaw,target_yaw,turn_deg,side", [
    ("turn_uphill", 0.0, -90.0, -90, "tof2"),
    ("turn_across", -90.0, 0.0, 90, "tof3"),
])
def test_turn_leg_side_tof_biases_detected_wheel_without_abort(tmp_path, action, start_yaw, target_yaw, turn_deg, side):
    imu = MockImuReader()
    imu.yaw_deg = start_yaw
    now = [0.0]

    class TurnSidePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu)
            self.n = 0

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == side:
                self.n += 1
                return 350 if self.n <= 4 else 90
            return super().query_tof(ch_name, timeout_s)

    ctrl = TurnSidePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, out_dir=tmp_path, stop_file=tmp_path / "stop",
        clock_fn=lambda: now[0], sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    log = io.StringIO()
    leg = Leg(action, -0.35, 0.0, int(target_yaw + 180.0), turn_deg=turn_deg)
    row, status, reason = runner._execute_turn_leg(1, leg, target_yaw, 0.0, log)
    assert status == "OK" and reason is None
    samples = [json.loads(line) for line in log.getvalue().splitlines()]
    active = [s for s in samples if s.get("side_steer", {}).get("channel") == side]
    assert active
    if side == "tof2":
        assert active[0]["cmd"][3] > active[0]["cmd"][1]
    else:
        assert active[0]["cmd"][1] > active[0]["cmd"][3]
    assert row[f"{side}_max_mm"] == 350


@pytest.mark.parametrize("side_val", [65535, 450])
def test_preflight_side_tof_warning_does_not_block_departure(tmp_path, side_val):
    imu = MockImuReader()
    ctrl = MockAiCr02Controller(imu)
    ctrl.tof_values["tof2"] = side_val
    ctrl.tof_values["tof3"] = side_val
    armed = []
    ctrl.prepare_drive = lambda: armed.append(True)
    runner = VerticalTrialRunner(ctrl, imu, out_dir=tmp_path, stop_file=tmp_path / "stop", sleep_fn=lambda _: None)
    runner._build_route = lambda: []
    summary = runner.run()
    assert summary["status"] == "COMPLETED"
    assert armed == [True]
    if side_val == 65535:
        assert summary["preflight"]["side_tof_warning"] == {"tof2": 65535, "tof3": 65535}


def test_cli_no_side_tof_guard_flag():
    default_args = build_arg_parser().parse_args([])
    off_args = build_arg_parser().parse_args(["--no-side-tof-guard"])
    assert default_args.no_side_tof_guard is False
    assert off_args.no_side_tof_guard is True


def test_side_tof_circuit_breaker_backs_off_hung_channel_and_skips_in_turn(tmp_path):
    imu = MockImuReader()
    now = [0.0]

    class HungTof2Plant(MockAiCr02Controller):
        def __init__(self) -> None:
            super().__init__(imu, counts_per_step=40_000)
            self.tof2_calls = 0
            self.tof2_dead = True

        def query_tof(self, ch_name: str, timeout_s: float = 0.22) -> int | None:
            if ch_name == "tof2":
                self.tof2_calls += 1
                return None if self.tof2_dead else 80
            return super().query_tof(ch_name, timeout_s)

    ctrl = HungTof2Plant()
    imu.yaw_deg = -90.0
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    _, st1, _ = runner._execute_straight_leg(
        2, Leg("uphill", -0.35, 2.5, 90), -90.0, (-0.35, 0.0), 0.0, io.StringIO()
    )
    assert st1 == "OK"
    assert ctrl.tof2_calls == 8
    assert len(runner._side_tof_faults) == 1
    assert runner._side_tof_faults[0]["channel"] == "tof2"
    assert runner._side_tof_faults[0]["backoff_s"] == 8.0

    # Even after backoff expires, a faulted side channel stays skipped during turns.
    now[0] += 20.0
    calls_before_turn = ctrl.tof2_calls
    _, st_turn, _ = runner._execute_turn_leg(
        3, Leg("turn_across", -0.35, 2.5, 180, turn_deg=90), 0.0, 0.0, io.StringIO()
    )
    assert st_turn == "OK"
    assert ctrl.tof2_calls == calls_before_turn

    # On a later straight leg after backoff expires, recovery resets streak/backoff.
    ctrl.tof2_dead = False
    _, st2, _ = runner._execute_straight_leg(
        4, Leg("shift_lane", -0.80, 2.5, 180), 0.0, (-0.35, 2.5), 0.0, io.StringIO()
    )
    assert st2 == "OK"
    assert ctrl.tof2_calls > calls_before_turn
    assert runner._side_tof_fail_streak.get("tof2", 0) == 0


def test_query_tof_ignores_stale_other_channel_fail_frame():
    from spc_hw_bridge.ai_cr02 import AiCr02StreamParser, encode_frame

    stale_fail = encode_frame(b"\xFF\xFF") + b"TOF2: FAIL\r\nRX flag, len=1, cmd=0x72\r\n"
    real_tof4 = encode_frame(b"\x00\x5F") + b"TOF4: 95 mm\r\nRX flag, len=1, cmd=0x72\r\n"

    class ChunkSerial:
        def __init__(self) -> None:
            self.chunks = [stale_fail, real_tof4]
            self.idx = 0

        @property
        def in_waiting(self) -> int:
            return len(self.chunks[self.idx]) if self.idx < len(self.chunks) else 0

        def read(self, _n: int = 1) -> bytes:
            if self.idx >= len(self.chunks):
                return b""
            data = self.chunks[self.idx]
            self.idx += 1
            return data

        def write(self, data: bytes) -> int:
            return len(data)

        def flush(self) -> None:
            return

    ctrl = object.__new__(AiCr02Controller)
    ctrl._ser = ChunkSerial()
    ctrl._lock_fd = None
    ctrl._parser = AiCr02StreamParser(capture_text=True)
    ctrl._tof_rx = None
    ctrl.tof_log = None
    assert ctrl.query_tof("tof4", timeout_s=0.3) == 95


def test_serial_tof_keeper_backs_off_persistent_dead_side_tof(monkeypatch):
    ctrl = object.__new__(AiCr02Controller)
    ctrl.drain = lambda wait_s=0.05: None
    ctrl.stop_rear_tof = lambda: True
    ctrl._send = lambda payload, **kw: None
    ctrl.close = lambda: None
    ctrl.enable_tofs = lambda mode=0, channels=(): True
    queries: list[str] = []

    def query(ch: str, **kw) -> int | None:
        queries.append(ch)
        if ch == "tof2":
            return None
        return 125 if ch == "tof3" else 92

    ctrl.query_tof = query
    monkeypatch.setattr("spc_control.vertical_api.AiCr02Controller", lambda **kw: ctrl)
    now = [100.0]
    keeper = SerialTofKeeper(lock_path=None, clock=lambda: now[0])
    monkeypatch.setattr(keeper._stop, "wait", lambda dt: False)

    # First 6 non-forced probes include dead tof2 and report unhealthy.
    assert keeper._probe_once(force_enable=True) is False   # fail count = 1
    assert keeper._probe_once(force_enable=False) is False  # fail count = 2
    assert keeper._probe_once(force_enable=False) is False  # fail count = 3
    assert keeper._probe_once(force_enable=False) is False  # fail count = 4
    assert keeper._probe_once(force_enable=False) is False  # fail count = 5
    assert keeper._probe_once(force_enable=False) is False  # fail count = 6 -> backoff until 115.0
    queries.clear()

    # Probe during backoff skips tof2 and stays healthy for tof3/tof4.
    now[0] = 105.0
    assert keeper._probe_once(force_enable=False) is True
    assert queries == ["tof3", "tof4"]
    distances, _ = keeper.snapshot()
    assert distances == {"1": None, "2": None, "3": 125, "4": 92}


@pytest.mark.parametrize("channel", ["tof2", "tof3"])
def test_side_tof_treats_oor_sentinels_as_edge_without_fault(tmp_path, channel):
    imu = MockImuReader()
    now = [0.0]

    class OorSidePlant(MockAiCr02Controller):
        def __init__(self):
            super().__init__(imu, counts_per_step=120_000)
            self.seq = iter((8190, 90, 8190, 8191, 8190))

        def query_tof(self, ch_name, timeout_s=0.22):
            if ch_name == channel:
                return next(self.seq, 8191)
            return super().query_tof(ch_name, timeout_s)

    ctrl = OorSidePlant()
    runner = VerticalTrialRunner(
        ctrl, imu, counts_per_meter=1_000_000, out_dir=tmp_path,
        stop_file=tmp_path / "stop", clock_fn=lambda: now[0],
        sleep_fn=lambda dt: now.__setitem__(0, now[0] + dt), settle_s=0.01,
    )
    leg = Leg("uphill", -0.35, 0.8, 90)
    imu.yaw_deg = -90.0
    log = io.StringIO()
    _, status, reason = runner._execute_straight_leg(2, leg, -90.0, (-0.35, 0.0), 0.0, log)
    assert status == "OK" and reason is None
    assert not runner._side_tof_faults
    samples = [json.loads(line) for line in log.getvalue().splitlines()]
    active = [s for s in samples if s.get("side_steer", {}).get("channel") == channel]
    assert active
    assert active[0]["side_steer"]["edge_mm"] == 8191
    # First poll returned (8190, 90), which must not activate side steering.
    assert samples[0].get("side_steer") is None
    assert len(runner._side_recoveries) == 1
    assert runner._side_recoveries[0]["channel"] == channel
    assert runner._side_recoveries[0]["first_mm"] == 8191
