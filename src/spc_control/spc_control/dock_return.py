"""Visual dock steering during reverse_to_dock (optional exit reference)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from statistics import median
from threading import Lock


# Docked measurements were 112–113 mm. Allow 5 mm for stopped confirmation.
DOCK_STOP_MM = 113
DOCK_RANGE_MIN_MM = 112 - 5
DOCK_RANGE_MAX_MM = DOCK_STOP_MM + 5


def valid_rear_range(mm: object) -> bool:
    return type(mm) is int and 0 < mm <= 2000


@dataclass(frozen=True)
class DockView:
    stamp: float
    u: float       # Contact midpoint, as a fraction of image width and height.
    v: float
    span: float    # Horizontal contact separation / image width.
    roll: float    # Contact line angle in raw image pixels (degrees).

    def fresh(self, now):
        return (all(map(math.isfinite, (self.stamp, self.u, self.v, self.span, self.roll)))
                and 0 <= now - self.stamp <= .35 and 0 < self.u < 1 and 0 < self.v < 1
                and 0 < self.span < 1)

    def lateral_error(self, ref=None):
        if ref is None:
            return self.u - .5
        return self.u - (.5 + (ref.u - .5) * self.span / ref.span)

    def aligned_at_dock(self, exit_view=None):
        # Inside the exit position the contacts can grow in the image or disappear.
        if exit_view is None:
            return (self.span >= .095
                    and abs(self.u - .5) <= .25 * self.span
                    and abs(self.roll) <= 4)
        return (self.span >= .95 * exit_view.span
                and abs(self.lateral_error(exit_view)) <= .10 * self.span
                and abs(self.roll - exit_view.roll) <= 3)

    def matches(self, ref):
        return (abs(self.span / ref.span - 1) <= .05
                and abs(self.u - ref.u) <= .10 * ref.span
                and abs(self.v - ref.v) <= .012
                and abs(self.roll - ref.roll) <= 3)


class RearDockFeed:
    """Read the latest JPEG only; the recorder's pipe thread never waits for inference."""

    def __init__(self):
        import cv2
        from spc_vision.dock_face import detect_dock_face
        self._cv = cv2
        self._detect = detect_dock_face
        self._lock = Lock()
        self._frame = None
        self._processed = None
        self._view = None
        self.last_error: str | None = None

    def on_jpeg(self, side, jpeg, stamp):
        if side == "rear":
            with self._lock:
                self._frame = (stamp, jpeg)

    def latest(self):
        import numpy as np
        with self._lock:
            frame = self._frame
        if frame is None:
            return None
        stamp, jpeg = frame
        if stamp != self._processed:
            self._processed, self._view = stamp, None
            if not jpeg:
                self.last_error = None
                return None
            try:
                image = self._cv.imdecode(np.frombuffer(jpeg, np.uint8), self._cv.IMREAD_COLOR)
            except (self._cv.error, ValueError, TypeError) as exc:
                self.last_error = f"DOCK_VISION_ERROR:{type(exc).__name__}"
                return None
            if image is None:
                self.last_error = "DOCK_VISION_ERROR:InvalidImage"
                return None
            try:
                face = self._detect(image)
            except Exception as exc:
                self.last_error = f"DOCK_VISION_ERROR:{type(exc).__name__}"
                return None
            self.last_error = None
            if face:
                h, w = image.shape[:2]
                x1, y1 = face.left_contact_px
                x2, y2 = face.right_contact_px
                self._view = DockView(stamp, (x1+x2)/(2*w), (y1+y2)/(2*h), (x2-x1)/w,
                                      math.degrees(math.atan2(y2-y1, x2-x1)))
        return self._view


def stationary_view(source, clock, sleep, check_stop, *, expected=None, final_check=False):
    """Require three different, consistent frames delivered after the robot stopped."""
    start = clock()
    samples = []
    saw_mismatch = False
    verify_final = final_check or expected is not None
    while clock() - start < 1.8:
        reason = check_stop()
        if reason:
            return None, reason
        sample = source.latest()
        if sample is None or not sample.fresh(clock()) or sample.stamp <= start:
            samples.clear()
        elif verify_final and not sample.aligned_at_dock(expected):
            saw_mismatch = True
            samples.clear()
        elif not samples or sample.stamp != samples[-1].stamp:
            if samples and (sample.stamp < samples[-1].stamp or not sample.matches(samples[0])):
                samples.clear()
            samples.append(sample)
            if len(samples) == 3:
                return DockView(sample.stamp, *(median(getattr(s, key) for s in samples)
                                                for key in ("u", "v", "span", "roll"))), None
        sleep(.025)
    if not verify_final:
        return None, "DOCK_EXIT_REFERENCE_MISSING"
    return None, "DOCK_FINAL_POSE_UNVERIFIED" if saw_mismatch else "DOCK_FINAL_VIEW_MISSING"


@dataclass(frozen=True)
class DockDecision:
    phase: str
    trim_deg: float = 0.
    error_u: float | None = None
    span_ratio: float | None = None
    fault: str | None = None


class DockReturnGuide:
    def __init__(self, reference, yaw_deg, exit_distance_m, exit_range_mm=None):
        self.reference = reference
        self.yaw_deg = yaw_deg
        self.exit_distance_m = exit_distance_m
        self.exit_range_mm = exit_range_mm
        self.reset_tracking()

    def reset_tracking(self):
        self.last = None
        self.locked = False

    def update(self, sample, now, remaining_m, since, yaw_deg, rear_mm=None):
        if not math.isfinite(yaw_deg):
            return DockDecision("stop", fault="DOCK_INVALID_HEADING")
        fresh = sample is not None and sample.fresh(now) and sample.stamp >= since
        if not fresh:
            self.reset_tracking()
            return DockDecision("search")
        ratio = sample.span / self.reference.span if self.reference is not None else None
        if ratio is not None and ratio >= .97 and remaining_m > self.exit_distance_m + .25:
            self.reset_tracking()
            return DockDecision("search", span_ratio=ratio, fault="DOCK_ENCODER_DISAGREEMENT")
        if (ratio is not None and ratio >= .97 and valid_rear_range(self.exit_range_mm)
                and valid_rear_range(rear_mm)
                and rear_mm > self.exit_range_mm + max(25, .05 * self.exit_range_mm)):
            self.reset_tracking()
            return DockDecision("search", span_ratio=ratio, fault="DOCK_RANGE_DISAGREEMENT")
        if self.last and sample.stamp - self.last.stamp > .35:
            self.reset_tracking()
        if self.last and (sample.stamp < self.last.stamp or not .70 <= sample.span/self.last.span <= 1.35
                          or abs(sample.u - self.last.u) > .10):
            self.reset_tracking()
            return DockDecision("search")
        if self.last and 0 < sample.stamp - self.last.stamp <= .35:
            self.locked = True
        self.last = sample
        # Perspective scales the fixed lateral camera offset with the contact span.
        error = sample.lateral_error(self.reference)
        if not self.locked:
            return DockDecision("acquire", error_u=error, span_ratio=ratio)
        if abs(error) > .16:
            self.reset_tracking()
            return DockDecision("search", error_u=error, span_ratio=ratio, fault="DOCK_ALIGNMENT_LIMIT")
        # In native rear-camera pixels, image right requires clockwise (negative) yaw.
        # Blend back to departure heading on the last part of the approach.
        distance_to_dock = (rear_mm - DOCK_STOP_MM) / 1000 if valid_rear_range(rear_mm) else remaining_m
        limit = 3. * min(1., max(0., distance_to_dock / .10))
        relative_yaw = math.remainder(yaw_deg - self.yaw_deg, 360.)
        bearing_target = relative_yaw - 150. * error
        return DockDecision("guide", max(-limit, min(limit, bearing_target)), error, ratio)
