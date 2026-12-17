from dataclasses import replace

import pytest
from spc_docking.sequence import CaptureReplay, DockSample, Phase
from spc_docking.tag_geometry import TagPose


def sample(i):
    z = [1100, 600, 325, 250, 100, 100][i]
    return DockSample(
        i,
        5,
        True,
        True,
        True,
        True,
        True,
        z - 50,
        TagPose(110, 0, z, 0) if i <= 2 else None,
        TagPose(0, 0, z, 0) if i >= 2 else None,
        -0.015 if i in (1, 2, 3) else 0.0,
        -10.0,
        0.0,
        0.0,
        i >= 4,
        i >= 4,
    )


def replay():
    return CaptureReplay(5, tolerance_mm=3.0, guide_half_width_mm=25.0, residual_mm=1.0)


def test_unpowered_capture_and_switch_loss():
    r = replay()
    assert [r.observe(sample(i)) for i in range(5)] == [
        Phase.STAGING,
        Phase.ALIGN_FAR,
        Phase.ALIGN_NEAR,
        Phase.CAPTURE,
        Phase.CAPTURED,
    ]
    assert r.observe(replace(sample(5), captured_left=False, captured_right=False)) == Phase.FAULT


@pytest.mark.parametrize(
    "index,changes",
    [
        (0, {"control_idle": False}),
        (1, {"contacts_zero": False}),
        (1, {"speed_mps": -0.0151}),
        (2, {"near": None}),
        (2, {"session": 4}),
        (2, {"far": TagPose(0, 0, 325, 0)}),
        (2, {"stamp_ns": 1}),
        (3, {"rear_supported": False}),
        (3, {"tof1_mm": 216}),
        (4, {"lateral_mm": -10.01}),
        (4, {"crab_deg": 0.01}),
        (4, {"captured_right": False}),
    ],
)
def test_fault_has_no_retry(index, changes):
    r = replay()
    for i in range(index):
        r.observe(sample(i))
    assert r.observe(replace(sample(index), **changes)) == Phase.FAULT
    reason = r.reason
    assert r.observe(sample(5)) == Phase.FAULT and r.reason == reason
