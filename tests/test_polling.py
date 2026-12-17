import pytest
from spc_hw_bridge.ai_cr02 import encode_frame
from spc_hw_bridge.polling import STOP_FRAMES, PollScheduler

MS = 1_000_000
TOF = encode_frame(bytes([0, 76]))


def scheduler():
    s = PollScheduler(tof_timeout_ns=95 * MS, period_ns=125 * MS)
    s.reconnect(1, 0, rx_drained=True)
    return s


def test_sequential_tof_observed_latency_exceeds_refresh_target():
    s = scheduler()
    for i in range(7):
        now = i * 94 * MS
        req = s.poll(now)
        assert req.opcode == 0x70 + i % 3
        if i >= 3:
            assert req.start_ns - (i - 3) * 94 * MS == 282 * MS
        assert s.poll(now + 1) is None
        assert s.receive(1, now + 2, b"diagnostic\n" + TOF[:3]) is None
        reply = s.receive(1, now + 94 * MS, TOF[3:])
        assert reply.request == req and reply.distance_mm == 76


def test_driver_timeout_and_delayed_reply_quarantined():
    s = scheduler()
    for i in range(3):
        s.poll(i * MS)
        assert s.receive(1, (i + 1) * MS, TOF)
    params = dict(driver=0x66, driver_timeout_ns=120 * MS, guard_ns=2 * MS)
    assert s.poll(3 * MS, stationary=True, **params) is None
    params["driver_timeout_ns"] = 50 * MS
    assert s.poll(3 * MS, **params) is None
    req = s.poll(3 * MS, stationary=True, **params)
    assert req.frame == bytes.fromhex("A5 5A 01 66 80 0A 3C")
    assert s.receive(1, req.deadline_ns, TOF) is None
    assert s.fault == "RESPONSE_TIMEOUT" and s.poll(999 * MS) is None
    with pytest.raises(ValueError):
        s.reconnect(1, 1000 * MS, rx_drained=True)
    with pytest.raises(ValueError):
        s.reconnect(2, 1000 * MS, rx_drained=False)
    s.reconnect(2, 1000 * MS, rx_drained=True)
    assert s.poll(1000 * MS).seq == 1
    assert s.receive(1, 1001 * MS, TOF) is None
    assert s.receive(2, 1002 * MS, TOF).request.session == 2


@pytest.mark.parametrize("chunk", [TOF + TOF, TOF + TOF[:2], encode_frame(b"x"), TOF[:-2] + b"\0<"])
def test_uncertain_rx_never_advances_the_channel(chunk):
    s = scheduler()
    s.poll(0)
    assert s.receive(1, 1, chunk) is None
    assert s.fault and s.poll(2) is None
    s.reconnect(2, 3, rx_drained=True)
    assert s.poll(3).opcode == 0x70
    assert s.receive(2, 4, TOF).distance_mm == 76


@pytest.mark.parametrize("reason", ["STOP", "MCU_REBOOT", "LINK_LOST"])
def test_stop_preempts_pending_rx_and_clears_parser(reason):
    s = scheduler()
    s.poll(0)
    s.receive(1, 1, TOF[:4])
    assert (
        s.stop(reason)
        == STOP_FRAMES
        == (bytes.fromhex("A5 5A 01 61 C1 C8 3C"), bytes.fromhex("A5 5A 02 65 00 FB 50 3C"))
    )
    assert s.pending is None and s.poll(1) is None
    assert s.receive(1, 2, TOF[4:]) is None
    assert s.fault == reason
