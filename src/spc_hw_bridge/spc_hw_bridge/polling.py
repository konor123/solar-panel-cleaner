"""Offline, single-flight AI-CR02 transaction scheduling on a monotonic clock."""

from dataclasses import dataclass

from .ai_cr02 import (
    CMD_DRIVER_BUS4,
    CMD_DRIVER_BUS5,
    CMD_MOTORS_STOP,
    CMD_ROLLER_STOP,
    CMD_TOF2_QUERY,
    CMD_TOF3_QUERY,
    CMD_TOF4_QUERY,
    AiCr02StreamParser,
    decode_tof_distance_mm,
    encode_frame,
)

CHANNELS = (CMD_TOF2_QUERY, CMD_TOF3_QUERY, CMD_TOF4_QUERY)
STOP_FRAMES = (encode_frame(bytes([CMD_MOTORS_STOP])), encode_frame(bytes([CMD_ROLLER_STOP, 0])))


@dataclass(frozen=True)
class Request:
    session: int
    seq: int
    opcode: int
    start_ns: int
    deadline_ns: int

    @property
    def frame(self):
        return encode_frame(bytes([self.opcode]))


@dataclass(frozen=True)
class Reply:
    request: Request
    received_ns: int
    distance_mm: int | None


class PollScheduler:
    """Model query slots only. A timeout quarantines the untagged RX stream."""

    def __init__(self, *, tof_timeout_ns: int, period_ns: int):
        if any(type(t) is not int or t <= 0 for t in (tof_timeout_ns, period_ns)):
            raise ValueError("invalid polling interval")
        self.timeout = tof_timeout_ns
        self.period = period_ns
        self.session = self.seq = self.now = 0
        self.pending: Request | None = None
        self.fault = "DISCONNECTED"
        self.parser = AiCr02StreamParser(capture_text=False)

    def reconnect(self, session: int, now_ns: int, *, rx_drained: bool):
        """Require a new, externally isolated transport epoch after any fault."""
        if (
            type(session) is not int
            or not self.session < session < 2**64
            or type(now_ns) is not int
            or now_ns < self.now
            or rx_drained is not True
        ):
            raise ValueError("fresh drained session required")
        self.session, self.now = session, now_ns
        self.seq = 0
        self.pending = None
        self.fault = ""
        self.parser = AiCr02StreamParser(capture_text=False)
        self.due = dict.fromkeys(CHANNELS, now_ns)

    def stop(self, reason="STOP"):
        self.pending = None
        self.parser.end_of_stream()
        self.fault = self.fault or reason or "STOP"
        return STOP_FRAMES

    def _tick(self, now_ns):
        if type(now_ns) is not int or now_ns < self.now:
            self.stop("CLOCK_REGRESSION")
            return
        self.now = now_ns
        if self.pending and now_ns >= self.pending.deadline_ns:
            self.stop("RESPONSE_TIMEOUT")

    def poll(
        self, now_ns, *, driver=None, driver_timeout_ns=None, guard_ns=None, stationary=False
    ) -> Request | None:
        """Reserve a driver query only in a proven idle gap while stationary."""
        self._tick(now_ns)
        if self.fault or self.pending:
            return None
        channel = min(self.due, key=self.due.get)
        if self.due[channel] <= now_ns:
            opcode, timeout = channel, self.timeout
            self.due[channel] = now_ns + self.period
        elif (
            stationary is True
            and type(driver) is int
            and driver in (CMD_DRIVER_BUS4, CMD_DRIVER_BUS5)
            and type(driver_timeout_ns) is int
            and driver_timeout_ns > 0
            and type(guard_ns) is int
            and guard_ns > 0
            and now_ns + driver_timeout_ns + guard_ns < self.due[channel]
        ):
            opcode, timeout = driver, driver_timeout_ns
        else:
            return None
        self.seq += 1
        self.pending = Request(self.session, self.seq, opcode, now_ns, now_ns + timeout)
        return self.pending

    def receive(self, session, now_ns, chunk, *, driver_reply_verified=False) -> Reply | None:
        """Associate a response with the only pending request, never infer acquisition time."""
        if type(session) is not int or session != self.session or self.fault:
            return None
        self._tick(now_ns)
        if self.fault:
            return None
        if not self.pending:
            if chunk:
                self.stop("UNSOLICITED_RX")
            return None
        frames = self.parser.feed(chunk)
        if self.parser.crc_errors or self.parser.framing_errors:
            self.stop("CORRUPT_RX")
            return None
        if not frames:
            return None
        request = self.pending
        if len(frames) != 1 or self.parser.end_of_stream():
            self.stop("AMBIGUOUS_RX")
            return None
        payload = frames[0].payload
        distance = None
        if request.opcode in CHANNELS:
            if len(payload) != 2:
                self.stop("INVALID_TOF_REPLY")
                return None
            distance = decode_tof_distance_mm(payload)
        elif driver_reply_verified is not True:
            self.stop("UNVERIFIED_DRIVER_REPLY")
            return None
        self.pending = None
        return Reply(request, now_ns, distance)
