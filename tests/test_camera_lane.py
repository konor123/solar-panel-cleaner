import math

import numpy as np
import pytest

from spc_vision.lane import LaneReference, lane_error


def stripes(offset, angle):
    image = np.zeros((240, 480), np.uint8)
    for row in range(240):
        centre = round(200 + offset + math.tan(math.radians(angle)) * (row - 119.5))
        for x in (centre - 160, centre, centre + 160):
            image[row, x - 2:x + 3] = 210
    return image


@pytest.mark.parametrize("along", ["columns", "rows"])
@pytest.mark.parametrize("offset,angle", [(-15, -3), (0, 0), (11, 2.5)])
def test_signed_lane_errors(along, offset, angle):
    roi = stripes(offset, angle)
    mask = np.ones_like(roi, bool)
    mask[80:110] = False
    if along == "columns":
        roi, mask = roi.T, mask.T
    ref = LaneReference(along, .200, .040)
    ref.validate(roi.shape, .001)
    lateral, heading = lane_error(roi, mask, .001, 180, ref)
    assert lateral == pytest.approx(offset / 1000, abs=.0005)
    assert math.degrees(heading) == pytest.approx(angle, abs=.12)


@pytest.mark.parametrize("fault", ["ambiguous", "single", "cropped", "out_of_window", "bent", "glare"])
def test_lane_rejects_unreliable_guide(fault):
    roi = stripes(60 if fault == "out_of_window" else 0, 0)
    mask = np.ones_like(roi, bool)
    if fault == "ambiguous":
        roi[:, 216:220] = 210
    if fault == "single":
        roi[:, :160] = roi[:, 240:] = 0
    if fault == "cropped":
        mask[:80] = False
    if fault == "bent":
        roi[100:130] = np.roll(roi[100:130], 8, axis=1)
    if fault == "glare":
        mask[:, 202] = False
    assert lane_error(roi, mask, .001, 180, LaneReference("rows", .2, .04)) is None


@pytest.mark.parametrize("ref", [
    LaneReference("rows", .2, .08), LaneReference("columns", .001, .03),
    LaneReference("x", .2, .03),
])
def test_invalid_lane_reference(ref):
    with pytest.raises(ValueError):
        ref.validate((240, 480), .001)
