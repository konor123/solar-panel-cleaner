"""Replay one unpowered mechanical docking attempt without a retry transition."""

import math
from dataclasses import dataclass
from enum import IntEnum

from .dock_geometry import evaluate_dock_entry
from .tag_geometry import TagPose, depth_consistent, handoff_visible, project_tag


class Phase(IntEnum):
    IDLE = 0
    STAGING = 1
    ALIGN_FAR = 2
    ALIGN_NEAR = 3
    CAPTURE = 4
    CAPTURED = 5
    FAULT = 6


@dataclass(frozen=True)
class DockSample:
    stamp_ns: int
    session: int
    control_idle: bool
    docking_granted: bool
    contacts_zero: bool
    bridge_and_guides: bool
    rear_supported: bool
    tof1_mm: float
    far: TagPose | None
    near: TagPose | None
    speed_mps: float
    lateral_mm: float
    yaw_deg: float
    crab_deg: float
    captured_left: bool
    captured_right: bool


class CaptureReplay:
    def __init__(self, session, *, tolerance_mm, guide_half_width_mm, residual_mm):
        if (
            type(session) is not int
            or not 0 < session < 2**64
            or not all(map(math.isfinite, (tolerance_mm, guide_half_width_mm, residual_mm)))
            or min(tolerance_mm, residual_mm) < 0
            or guide_half_width_mm <= 0
        ):
            raise ValueError("invalid capture geometry or session")
        self.session = session
        self.tolerance = tolerance_mm
        self.width = guide_half_width_mm
        self.residual = residual_mm
        self.phase = Phase.IDLE
        self.last_stamp = -1
        self.reason = ""

    def _fail(self, reason):
        self.phase = Phase.FAULT
        self.reason = reason
        return self.phase

    def observe(self, s: DockSample):
        if self.phase == Phase.FAULT:
            return self.phase
        if (
            type(s.stamp_ns) is not int
            or s.stamp_ns <= self.last_stamp
            or type(s.session) is not int
            or s.session != self.session
        ):
            return self._fail("STALE_SAMPLE")
        self.last_stamp = s.stamp_ns
        if not all(
            v is True
            for v in (
                s.control_idle,
                s.docking_granted,
                s.contacts_zero,
                s.bridge_and_guides,
                s.rear_supported,
            )
        ):
            return self._fail("INTERLOCK")
        if (
            type(s.captured_left) is not bool
            or type(s.captured_right) is not bool
            or s.captured_left != s.captured_right
        ):
            return self._fail("CAPTURE_SWITCH")
        if s.captured_left and self.phase < Phase.CAPTURE:
            return self._fail("EARLY_CONTACT")
        if self.phase == Phase.CAPTURED and not s.captured_left:
            return self._fail("CAPTURE_LOST")
        if (
            s.speed_mps > 0
            or not math.isfinite(s.crab_deg)
            or (self.phase >= Phase.CAPTURE and s.crab_deg != 0)
        ):
            return self._fail("INVALID_APPROACH")

        # Tag depths must already refer to the ToF target plane.
        target = s.near if self.phase >= Phase.ALIGN_NEAR else s.far
        if target is None or not depth_consistent(s.tof1_mm, target.z_mm, self.tolerance):
            return self._fail("TAG_TOF1_MISMATCH")
        try:
            if not project_tag(target, near=self.phase >= Phase.ALIGN_NEAR).visible:
                return self._fail("TAG_CLIPPED")
            if self.phase == Phase.ALIGN_FAR and target.z_mm <= 350:
                if (
                    s.near is None
                    or not handoff_visible(target, s.near)
                    or not depth_consistent(s.tof1_mm, s.near.z_mm, self.tolerance)
                ):
                    return self._fail("HANDOFF_LOST")
        except ValueError:
            return self._fail("INVALID_TAG")

        decision = evaluate_dock_entry(
            s.contacts_zero,
            s.bridge_and_guides,
            s.speed_mps,
            True,
            s.lateral_mm,
            s.tof1_mm - 50,
            s.yaw_deg,
            self.width,
            meas_err_mm=self.residual,
        )
        if not decision.allowed:
            return self._fail(decision.reason)
        if self.phase == Phase.IDLE:
            if s.speed_mps != 0:
                return self._fail("NOT_STOPPED")
            self.phase = Phase.STAGING
        elif self.phase == Phase.STAGING:
            self.phase = Phase.ALIGN_FAR
        elif self.phase == Phase.ALIGN_FAR and target.z_mm <= 350:
            self.phase = Phase.ALIGN_NEAR
        elif self.phase == Phase.ALIGN_NEAR and s.crab_deg == 0 and target.z_mm < 300:
            self.phase = Phase.CAPTURE
        elif s.captured_left:
            if s.speed_mps != 0 or abs(s.lateral_mm) > 10 or s.tof1_mm - 50 > self.tolerance:
                return self._fail("CAPTURE_MISMATCH")
            self.phase = Phase.CAPTURED
        return self.phase
