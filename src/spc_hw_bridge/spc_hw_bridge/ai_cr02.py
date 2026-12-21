"""AI-CR02 frame encoding, decoding, and stream parsing."""

from dataclasses import dataclass

FRAME_HEADER = b"\xA5\x5A"
FRAME_TAIL = 0x3C
CMD_BRAKE_RELEASE = 0x00
CMD_TOF1_MODE = 0x10
CMD_TOF1_STOP = 0x11
CMD_TOF1_START = 0x12
CMD_TOF2_MODE = 0x20
CMD_TOF2_STOP = 0x21
CMD_TOF2_START = 0x22
CMD_TOF3_MODE = 0x30
CMD_TOF3_STOP = 0x31
CMD_TOF3_START = 0x32
CMD_TOF4_MODE = 0x40
CMD_TOF4_STOP = 0x41
CMD_TOF4_START = 0x42
CMD_M1_DIR = 0x50
CMD_M1_SPD = 0x51
CMD_M1_EN = 0x52
CMD_M2_DIR = 0x53
CMD_M2_EN = 0x55
CMD_MOTORS_STOP = 0x61
CMD_ROLLER_POWER = 0x64
CMD_ROLLER_LEVEL = 0x65
CMD_ROLLER_START = CMD_ROLLER_POWER
CMD_ROLLER_STOP = CMD_ROLLER_LEVEL
CMD_DRIVER_BUS4 = 0x66
CMD_DRIVER_BUS5 = 0x67
CMD_TOF1_QUERY = 0x69
CMD_TOF2_QUERY = 0x70
CMD_TOF3_QUERY = 0x71
CMD_TOF4_QUERY = 0x72
CMD_BRAKE_ENGAGE = 0xFF


def crc16_modbus(data: bytes) -> int:
    """Return the CRC-16/MODBUS checksum of *data*."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def encode_frame(payload: bytes) -> bytes:
    """Encode *payload* into an AI-CR02 wire frame."""
    if not 1 <= len(payload) <= 255:
        raise ValueError("payload length must be between 1 and 255 bytes")
    length = len(payload)
    crc = crc16_modbus(bytes([length]) + payload)
    return FRAME_HEADER + bytes([length]) + payload + crc.to_bytes(2, "little") + bytes([FRAME_TAIL])


def decode_tof_distance_mm(payload: bytes) -> int:
    """Decode a two-byte big-endian ToF distance in millimeters."""
    if len(payload) != 2:
        raise ValueError("ToF distance payload must be exactly 2 bytes")
    return int.from_bytes(payload, "big")


@dataclass(frozen=True)
class AiCr02Frame:
    """A validated AI-CR02 frame."""

    payload: bytes
    crc: int
    raw: bytes


class AiCr02StreamParser:
    """Incrementally separate AI-CR02 frames from interleaved text."""

    def __init__(self, *, capture_text: bool = True) -> None:
        self.crc_errors: int = 0
        self.framing_errors: int = 0
        self.text_lines: list[str] = []
        self._buf: bytearray = bytearray()
        self._text_buf: bytearray = bytearray()
        self._capture_text = capture_text

    def feed(self, chunk: bytes) -> list[AiCr02Frame]:
        """Consume a byte chunk and return all frames completed by it."""
        self._buf.extend(chunk)
        frames: list[AiCr02Frame] = []

        while self._buf:
            idx = self._buf.find(FRAME_HEADER)
            if idx == -1:
                if self._buf.endswith(b"\xA5"):
                    self._consume_text(self._buf[:-1])
                    self._buf[:] = b"\xA5"
                else:
                    self._consume_text(self._buf)
                    self._buf.clear()
                break

            if idx > 0:
                self._consume_text(self._buf[:idx])
                del self._buf[:idx]

            if len(self._buf) < 3:
                break

            length = self._buf[2]
            if length == 0:
                self.framing_errors += 1
                del self._buf[:1]
                continue

            total_len = length + 6
            if len(self._buf) < total_len:
                break

            if self._buf[total_len - 1] != FRAME_TAIL:
                self.framing_errors += 1
                del self._buf[:1]
                continue

            wire_crc = self._buf[total_len - 3] | (self._buf[total_len - 2] << 8)
            calc_crc = crc16_modbus(bytes(self._buf[2 : 3 + length]))
            if wire_crc != calc_crc:
                self.crc_errors += 1
                consumed = self._crc_error_boundary(total_len)
                del self._buf[:consumed]
                continue

            raw = bytes(self._buf[:total_len])
            payload = raw[3 : 3 + length]
            del self._buf[:total_len]
            frames.append(AiCr02Frame(payload=payload, crc=wire_crc, raw=raw))

        return frames

    def _crc_error_boundary(self, total_len: int) -> int:
        """Recognize a shorter packet whose length byte alone was corrupted."""
        start = 7  # Smallest complete packet before a second header.
        while (end := self._buf.find(FRAME_HEADER, start, total_len)) != -1:
            length = end - 6
            if self._buf[end - 1] == FRAME_TAIL:
                prefix_crc = int.from_bytes(self._buf[end - 3:end - 1], "little")
                if crc16_modbus(bytes([length]) + self._buf[3:end - 3]) == prefix_crc:
                    return end
            start = end + len(FRAME_HEADER)
        return total_len

    def clear_text(self) -> None:
        """Discard both complete and partial ASCII replies between queries."""
        self.text_lines.clear()
        self._text_buf.clear()

    def end_of_stream(self) -> int:
        """Discard partial input at EOF/disconnect and return the pending frame byte count."""
        discarded = len(self._buf)
        self._buf.clear()
        self._text_buf.clear()
        return discarded

    def _consume_text(self, data: bytes) -> None:
        """Accumulate bytes and emit complete non-empty UTF-8 text lines."""
        if not self._capture_text:
            return
        self._text_buf.extend(data)
        while True:
            idx = self._text_buf.find(b"\n")
            if idx == -1:
                break
            line = bytes(self._text_buf[:idx])
            del self._text_buf[: idx + 1]
            text = line.decode("utf-8", errors="replace").strip("\r\n")
            if text:
                self.text_lines.append(text)
