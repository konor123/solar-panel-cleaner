import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from tools.camera_lane_replay import CameraLaneReplay, load_marks


def scene(offset=0, angle=0, missing=(), extra=False):
    # Increasing plane distance points up the image at 1 mm per pixel.
    grid = np.full((600, 400), 35, dtype=np.uint8)
    near_y = 540
    for y in range(600):
        mid = 199.5 - offset - math.tan(math.radians(angle)) * (near_y - y)
        for boundary in (-80, 80):
            if boundary not in missing:
                x = round(mid + boundary)
                grid[y, x-2:x+3] = 220
                if extra:
                    grid[y, x+9:x+14] = 220
    for y in range(near_y, 0, -160):
        grid[y-2:y+3, :] = 220
    marks = np.array([[[119.5, y], [279.5, y]] for y in range(near_y, 0, -160)])
    return grid, marks


@pytest.mark.parametrize("offset,angle", [(-12, -2), (8, .8), (0, 0)])
def test_fixed_reference_tracks_metric_change(offset, angle):
    reference, marks = scene()
    tracker = CameraLaneReplay(marks, reference.shape)
    tracker.check_reference(reference)
    image, _ = scene(offset, angle)
    result = tracker.observe(image)
    assert result["valid"]
    assert result["offset_mm"] == pytest.approx(offset, abs=.6)
    assert result["angle_deg"] == pytest.approx(angle, abs=.13)


@pytest.mark.parametrize("fault", ["glare", "single", "ambiguous", "lost_far", "out_of_window"])
def test_missing_or_ambiguous_lane_is_invalid(fault):
    image, marks = scene(offset=53 if fault == "out_of_window" else 0,
                         missing=(80,) if fault == "single" else (), extra=fault == "ambiguous")
    if fault == "glare":
        image[:] = 255
    if fault == "lost_far":
        image[:220, :] = 0
    result = CameraLaneReplay(marks, image.shape).observe(image)
    assert result["valid"] is False
    assert "offset_mm" not in result and "angle_deg" not in result


def test_reference_image_must_match_marks():
    image, marks = scene(15)
    with pytest.raises(ValueError, match="corroborate"):
        CameraLaneReplay(marks, image.shape).check_reference(image)


def test_reference_filter_and_incomplete_rows(tmp_path):
    file = tmp_path / "marks.csv"
    file.write_text("camera,frame,boundary_index,row_index,u_px,v_px\n"
                    "rear,1,0,0,120,530\nfront,2,0,0,120,520\nfront,1,0,0,120,540\n")
    with pytest.raises(ValueError, match="both boundaries"):
        load_marks(file, "front", 1)


@pytest.mark.parametrize("consistent", [True, False])
def test_one_edge_only_corroborates_the_paired_fit(consistent):
    image, marks = scene()
    image[:210, :] = 35
    x = 120 if consistent else 140
    image[:210, x-2:x+3] = 220
    result = CameraLaneReplay(marks, image.shape).observe(image)
    assert result["valid"] is consistent
