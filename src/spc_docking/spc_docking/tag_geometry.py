"""Perspective and dual-marker checks for the rear camera, in millimetres."""

import math
from dataclasses import dataclass

from .dock_geometry import tof1_to_dock_geometry_mm


@dataclass(frozen=True)
class TagPose:
    x_mm: float
    y_mm: float
    z_mm: float
    tilt_deg: float


@dataclass(frozen=True)
class Projection:
    active_px: tuple[tuple[float, float], ...]
    printed_px: tuple[tuple[float, float], ...]
    visible: bool

    @property
    def width_px(self):
        xs = [x for x, _ in self.active_px]
        return max(xs) - min(xs)


def project_tag(pose: TagPose, *, near: bool, fx=658.5, fy=658.5) -> Projection:
    """Return corner offsets from the principal point for a tilt about camera Y."""
    values = (pose.x_mm, pose.y_mm, pose.z_mm, pose.tilt_deg, fx, fy)
    if (
        type(near) is not bool
        or not all(map(math.isfinite, values))
        or min(fx, fy) <= 0
        or abs(pose.tilt_deg) >= 90
    ):
        raise ValueError("invalid camera or marker pose")
    angle = math.radians(pose.tilt_deg)

    def corners(size):
        dx = size * math.cos(angle) / 2
        dz = size * math.sin(angle) / 2
        pixels = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            z = pose.z_mm + sx * dz
            if z <= 0:
                raise ValueError("marker crosses camera plane")
            u = fx * (pose.x_mm + sx * dx) / z
            v = fy * (pose.y_mm + sy * size / 2) / z
            if not math.isfinite(u) or not math.isfinite(v):
                raise ValueError("invalid projected corner")
            pixels.append((u, v))
        return tuple(pixels)

    active, printed = (40, 50) if near else (120, 150)
    outer = corners(printed)
    visible = all(abs(u) <= 0.90 * fx and abs(v) <= 0.535 * fy for u, v in outer)
    return Projection(corners(active), outer, visible)


def _separated(a, b):
    """Separating-axis test on the two projected printed quadrilaterals."""
    for polygon in (a, b):
        for (x, y), (u, v) in zip(polygon, polygon[1:] + polygon[:1]):

            def dots(points, nx=y - v, ny=u - x):
                return [px * nx + py * ny for px, py in points]

            first, second = dots(a), dots(b)
            if max(first) < min(second) or max(second) < min(first):
                return True
    return False


def handoff_visible(far: TagPose, near: TagPose) -> bool:
    """Require distinct, fully visible prints at the near-marker handoff depth."""
    if not 300 <= near.z_mm <= 350:
        return False
    a, b = project_tag(far, near=False), project_tag(near, near=True)
    return a.visible and b.visible and _separated(a.printed_px, b.printed_px)


def depth_consistent(tof1_mm, marker_z_mm, tolerance_mm):
    """Compare independent depth estimates referred to the same dock plane."""
    if (
        not all(map(math.isfinite, (tof1_mm, marker_z_mm, tolerance_mm)))
        or tof1_mm < 50
        or marker_z_mm < 100
        or tolerance_mm < 0
    ):
        return False
    _, z = tof1_to_dock_geometry_mm(tof1_mm)
    return abs(z - marker_z_mm) <= tolerance_mm
