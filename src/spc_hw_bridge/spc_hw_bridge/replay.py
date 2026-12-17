"""Inspect one recorded AI-CR02 RX session from stdin and write JSON lines to stdout."""

import json
import sys

from .ai_cr02 import AiCr02StreamParser


def main() -> None:
    parser = AiCr02StreamParser(capture_text=False)
    rx_bytes = 0
    valid_frames = 0
    while chunk := sys.stdin.buffer.read(4096):
        rx_bytes += len(chunk)
        for frame in parser.feed(chunk):
            print(json.dumps({"frame_hex": frame.raw.hex(" ")}))
            valid_frames += 1

    print(json.dumps({
        "rx_bytes": rx_bytes,
        "valid_frames": valid_frames,
        "crc_errors": parser.crc_errors,
        "framing_errors": parser.framing_errors,
        "discarded_tail_bytes": parser.end_of_stream(),
    }))


if __name__ == "__main__":
    main()
