"""Offline AI-CR02 replay using observed wire vectors and synthetic stream faults."""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys

import pytest

from spc_hw_bridge.ai_cr02 import AiCr02StreamParser, encode_frame


LEFT = bytes.fromhex("a5 5a 02 00 48 d0 36 3c")
RIGHT = bytes.fromhex("a5 5a 02 00 7f 91 e0 3c")
FRONT = bytes.fromhex("a5 5a 02 00 62 51 e9 3c")
BAD_ROLLER_CRC = bytes.fromhex("a5 5a 02 65 00 00 00 3c")
MOTOR_ECHO = bytes.fromhex("a5 5a 02 51 0e 6c 54 3c")
MIXED = (
    LEFT + b"Motor Stop\r\n" + BAD_ROLLER_CRC
    + RIGHT[:-1] + b"!" + b"\xa5\x5a\x00" + MOTOR_ECHO
    + b"\xa5\x5a\x01\x70" + FRONT + b"\xa5\x5a\x02"
)


def test_mixed_capture_independent_of_read_boundaries():
    partitions = [[MIXED[:i], MIXED[i:]] for i in range(len(MIXED) + 1)]
    partitions.append([MIXED[i:i + 1] for i in range(len(MIXED))])
    for chunks in partitions:
        parser = AiCr02StreamParser()
        received = [frame.raw for chunk in chunks for frame in parser.feed(chunk)]
        assert received == [LEFT, MOTOR_ECHO, FRONT]
        assert parser.text_lines == ["Motor Stop"]
        assert (parser.crc_errors, parser.framing_errors) == (1, 3)
        assert parser.end_of_stream() == 3


@pytest.mark.parametrize("observed", [LEFT, RIGHT, FRONT])
def test_single_bit_damage_does_not_emit_a_frame_and_next_frame_recovers(observed):
    for bit in range(len(observed) * 8):
        damaged = bytearray(observed)
        damaged[bit // 8] ^= 1 << (bit % 8)
        parser = AiCr02StreamParser()
        # Enough input to resolve even a corrupted length before ending the capture.
        frames = parser.feed(damaged + FRONT + bytes(261))
        assert [frame.raw for frame in frames] == [FRONT], bit
        assert parser.end_of_stream() == 0


def test_nested_header_waits_for_outer_crc_even_at_max_length():
    payload = FRONT + bytes(255 - len(FRONT))
    outer = encode_frame(payload)
    parser = AiCr02StreamParser()
    assert parser.feed(outer[:-3]) == []
    assert [f.raw for f in parser.feed(outer[-3:])] == [outer]

    damaged = bytearray(outer)
    damaged[-2] ^= 1
    assert [f.raw for f in parser.feed(damaged + LEFT)] == [LEFT]
    assert parser.crc_errors == 1


def test_overstated_length_needs_an_intact_shorter_crc_to_split():
    damaged = bytearray(LEFT)
    damaged[2] += len(RIGHT)
    damaged[4] ^= 1
    parser = AiCr02StreamParser()
    frames = parser.feed(damaged + RIGHT + FRONT)
    assert [f.raw for f in frames] == [FRONT]
    assert parser.crc_errors == 1


def test_disconnect_drops_partial_binary_and_text_across_sessions():
    for split in range(1, len(LEFT)):
        parser = AiCr02StreamParser()
        assert parser.feed(b"old diagnostic" + LEFT[:split]) == []
        assert parser.end_of_stream() == split
        assert parser.end_of_stream() == 0
        assert [f.raw for f in parser.feed(LEFT[split:] + RIGHT)] == [RIGHT]
        assert parser.feed(b"\nnew diagnostic\n") == []
        assert parser.text_lines[-1] == "new diagnostic"
        assert all("old diagnostic" not in line for line in parser.text_lines)


def test_unresolved_length_at_eof_does_not_promote_nested_frame():
    parser = AiCr02StreamParser()
    incomplete = b"\xa5\x5a\xff" + FRONT
    assert parser.feed(incomplete) == []
    assert parser.end_of_stream() == len(incomplete)
    assert [f.raw for f in parser.feed(RIGHT)] == [RIGHT]


def test_replay_entry_point_emits_diagnostics_and_no_return_traffic():
    package = Path(__file__).resolve().parents[1] / "src" / "spc_hw_bridge"
    peer, replay_input = socket.socketpair()
    with peer:
        peer.sendall(MIXED)
        peer.shutdown(socket.SHUT_WR)
        with replay_input:
            result = subprocess.run(
                [sys.executable, "-m", "spc_hw_bridge.replay"],
                env={**os.environ, "PYTHONPATH": str(package)},
                stdin=replay_input, capture_output=True, check=True, timeout=5,
            )
        peer.settimeout(2)
        assert peer.recv(1) == b""
    records = [json.loads(line) for line in result.stdout.splitlines()]
    assert records[:-1] == [{"frame_hex": f.hex(" ")} for f in (LEFT, MOTOR_ECHO, FRONT)]
    assert records[-1] == {
        "rx_bytes": len(MIXED), "valid_frames": 3, "crc_errors": 1,
        "framing_errors": 3, "discarded_tail_bytes": 3,
    }
