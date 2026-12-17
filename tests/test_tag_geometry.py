import math

import pytest
from spc_docking.tag_geometry import (
    TagPose,
    depth_consistent,
    handoff_visible,
    project_tag,
)


@pytest.mark.parametrize("near,z,size", [(False, 1100, 120), (True, 350, 40)])
def test_perspective_differs_from_center_scale(near, z, size):
    tag = project_tag(TagPose(0, 0, z, 30), near=near)
    half = size / 2 * math.cos(math.radians(30))
    assert tag.visible
    assert tag.width_px == pytest.approx(658.5 * half * (1 / (z - size / 4) + 1 / (z + size / 4)))
    assert tag.width_px > 658.5 * 2 * half / z


@pytest.mark.parametrize("x,y,visible", [(65, 28.5, True), (65.01, 0, False), (0, -28.51, False)])
def test_final_fov_includes_printed_border(x, y, visible):
    tag = project_tag(TagPose(x, y, 100, 0), near=True)
    assert tag.visible is visible
    assert tag.width_px == pytest.approx(263.4)


@pytest.mark.parametrize("depth,expected", [(299, False), (300, True), (350, True), (351, False)])
def test_handoff_requires_nonoverlapping_prints(depth, expected):
    near = TagPose(0, 0, depth, 0)
    assert handoff_visible(TagPose(130, 0, depth, 0), near) is expected
    assert not handoff_visible(TagPose(0, 0, 1100, 30), near)
    assert not handoff_visible(TagPose(400, 0, depth, 0), near)


def test_tof_cross_check():
    assert depth_consistent(100, 155, 5)
    assert not depth_consistent(100, 155.01, 5)
    assert not depth_consistent(49, 100, 5)
    assert not depth_consistent(100, math.nan, 5)
    with pytest.raises(ValueError):
        project_tag(TagPose(0, 0, 10, 45), near=False)
