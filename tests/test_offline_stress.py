"""Virtual-clock transactions, including the observed slow single-channel case."""

import pytest
from spc_hw_bridge.ai_cr02 import encode_frame
from spc_hw_bridge.polling import CHANNELS, PollScheduler
from spc_safety.safety_gate import DOWNWARD_CHANNELS
from spc_safety.tof_audit import MIN_DURATION_NS, audit_tof

MS = 1_000_000


def _simulate(response_ms, deadline_ms):
    scheduler = PollScheduler(tof_timeout_ns=95 * MS, period_ns=125 * MS)
    scheduler.reconnect(1, 0, rx_drained=True)
    frames = [encode_frame(mm.to_bytes(2, "big")) for mm in (76, 119, 98)]

    def samples():
        now = 0
        while now + response_ms * MS <= MIN_DURATION_NS:
            req = scheduler.poll(
                now, driver=0x66, stationary=True, driver_timeout_ns=839 * MS, guard_ns=MS
            )
            if req is None:
                now = min(scheduler.due.values())
                continue
            assert req.opcode in CHANNELS
            i = CHANNELS.index(req.opcode)
            now += response_ms * MS
            reply = scheduler.receive(1, now, frames[i])
            assert reply.request == req
            # Synthetic optical acquisition at request start.
            yield DOWNWARD_CHANNELS[i], (req.seq - 1) // 3, req.start_ns, now

    return audit_tof(samples(), start_ns=0, end_ns=MIN_DURATION_NS, deadline_ms=deadline_ms)


@pytest.mark.parametrize("ms,limit,peak,passed", [(10, 135, 135, True), (94, 250, 376, False)])
def test_virtual_thirty_minutes(ms, limit, peak, passed):
    result = _simulate(ms, limit)
    assert result.passed is passed
    for stats in result.channels.values():
        assert not stats.missing and not stats.sequence_errors
        assert stats.max_age_ns == peak * MS
        assert (stats.deadline_misses == 0) is passed
