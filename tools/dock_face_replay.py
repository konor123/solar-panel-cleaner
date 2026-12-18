#!/usr/bin/env python3
"""Print one dock appearance observation per image or decoded video frame."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import cv2

from spc_vision.dock_face import detect_dock_face


def frames(path):
    if cv2.haveImageReader(str(path)):
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError("cannot decode input image")
        yield image
        return
    cap = cv2.VideoCapture(str(path))
    try:
        ok, frame = cap.read()
        if not ok:
            raise ValueError("cannot decode input as an image or video")
        while ok:
            yield frame
            ok, frame = cap.read()
    finally:
        cap.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    args = parser.parse_args()
    if not args.input.is_file():
        parser.error("input file does not exist")
    try:
        for index, frame in enumerate(frames(args.input)):
            face = detect_dock_face(frame)
            print(json.dumps(dict(frame=index, detected=face is not None, **(asdict(face) if face else {}))))
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
