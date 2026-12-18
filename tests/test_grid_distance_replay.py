import csv
import json
import sys

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from tools.grid_distance_replay import main


def test_images_to_signed_encoder_correction_and_loss(tmp_path, monkeypatch, capsys):
    height, width = 720, 400
    def grid(shift):
        gray = np.full((height, width), 25, np.uint8)
        gray[:, 117:122] = gray[:, 277:282] = 220
        for y in range(60+shift, height-2, 160):
            gray[y-2:y+3] = 220
        return gray

    marks = tmp_path / "marks.csv"
    with marks.open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["camera", "frame", "boundary_index", "row_index", "u_px", "v_px"])
        for camera in ("front", "rear"):
            for r in range(5):
                for c in range(2):
                    writer.writerow([camera, 1, c, r, 119+160*c, 700-160*r])
    for name, gray in [("ref", grid(0)), ("front", grid(12)), ("rear", grid(-12)),
                       ("lost", np.full((height, width), 255, np.uint8))]:
        assert cv2.imwrite(str(tmp_path/f"{name}.png"), gray)
    samples = tmp_path / "samples.csv"
    samples.write_text("front_ns,rear_ns,front_image,rear_image,encoder_ns,encoder_mm\n"
                       "1,1,ref.png,ref.png,1,100\n"
                       "100000001,100000001,front.png,rear.png,100000001,115\n"
                       "200000001,200000001,front.png,lost.png,200000001,130\n")
    monkeypatch.setattr(sys, "argv", ["replay", str(marks), *[str(tmp_path/"ref.png")]*2,
                        str(samples), "--max-speed-mm-s", "200", "--phase-error-mm", "5",
                        "--agreement-mm", "8", "--max-skew-ms", "3"])
    assert main() == 1
    zero, moved, lost = map(json.loads, capsys.readouterr().out.splitlines())
    assert zero["travel_mm"] == 0
    assert moved["travel_mm"] == pytest.approx(12, abs=.5)
    assert moved["correction_mm"] == pytest.approx(-3, abs=.5)
    assert lost["reason"] == "GRID_LOST" and "travel_mm" not in lost
