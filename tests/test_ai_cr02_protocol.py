"""Minimal wire-protocol tests grounded in observed AI_CR02_v1.0 telemetry."""

import pytest

from spc_hw_bridge.ai_cr02 import (
    AiCr02StreamParser,
    crc16_modbus,
    decode_tof_distance_mm,
    encode_frame,
)

OBSERVED_FRAMES = [
    ("A5 5A 01 70 01 C4 3C", bytes.fromhex("70")),
    ("A5 5A 01 71 C0 04 3C", bytes.fromhex("71")),
    ("A5 5A 01 72 80 05 3C", bytes.fromhex("72")),
    ("A5 5A 02 00 48 D0 36 3C", bytes.fromhex("00 48")),
    ("A5 5A 02 00 7F 91 E0 3C", bytes.fromhex("00 7F")),
    ("A5 5A 02 00 62 51 E9 3C", bytes.fromhex("00 62")),
    ("A5 5A 01 61 C1 C8 3C", bytes.fromhex("61")),
    ("A5 5A 01 66 80 0A 3C", bytes.fromhex("66")),
    ("A5 5A 01 67 41 CA 3C", bytes.fromhex("67")),
    ("A5 5A 02 52 00 ED 60 3C", bytes.fromhex("52 00")),
    ("A5 5A 02 55 00 EF 50 3C", bytes.fromhex("55 00")),
    ("A5 5A 02 50 01 2D C0 3C", bytes.fromhex("50 01")),
    ("A5 5A 02 51 0E 6C 54 3C", bytes.fromhex("51 0E")),
    ("A5 5A 02 53 01 2D 30 3C", bytes.fromhex("53 01")),
    ("A5 5A 02 65 00 FB 50 3C", bytes.fromhex("65 00")),
    ("A5 5A 02 20 00 C9 C0 3C", bytes.fromhex("20 00")),
]


@pytest.mark.parametrize(("wire_hex", "payload"), OBSERVED_FRAMES)
def test_observed_frames_round_trip_and_crc(wire_hex: str, payload: bytes) -> None:
    expected = bytes.fromhex(wire_hex)
    assert encode_frame(payload) == expected
    parser = AiCr02StreamParser()
    frames = parser.feed(expected)
    assert len(frames) == 1
    assert frames[0].payload == payload
    assert crc16_modbus(expected[2:-3]) == frames[0].crc


def test_decode_observed_tof_distances_mm() -> None:
    assert decode_tof_distance_mm(bytes.fromhex("00 48")) == 72
    assert decode_tof_distance_mm(bytes.fromhex("00 7F")) == 127
    assert decode_tof_distance_mm(bytes.fromhex("00 62")) == 98


def test_stream_parser_resyncs_across_text_chunks_and_bad_crc() -> None:
    good_tof4 = bytes.fromhex("A5 5A 02 00 62 51 E9 3C")
    bad_crc_roller = bytes.fromhex("A5 5A 02 65 00 00 00 3C")
    false_hdr = b"\xA5\x5A\x01\x70\xFF"
    stream = (
        b"Motor Stop\r\n"
        + bad_crc_roller
        + b"RX flag, len=1, cmd=0x61\r\n"
        + false_hdr
        + good_tof4
    )

    parser = AiCr02StreamParser()
    emitted = []
    for idx in range(0, len(stream), 3):
        emitted.extend(parser.feed(stream[idx : idx + 3]))

    assert [f.payload for f in emitted] == [bytes.fromhex("00 62")]
    assert parser.crc_errors == 1
    assert parser.framing_errors >= 1
    assert "Motor Stop" in parser.text_lines
    assert "RX flag, len=1, cmd=0x61" in parser.text_lines
