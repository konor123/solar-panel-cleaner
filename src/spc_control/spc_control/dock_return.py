"""Visual dock steering during reverse_to_dock (optional exit reference)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from statistics import median
from threading import Condition, Thread


# Stop immediately at <= 120 mm; allow 5 mm stopped margin.
DOCK_STOP_MM = 120
DOCK_RANGE_MIN_MM = 112 - 5
DOCK_RANGE_MAX_MM = DOCK_STOP_MM + 5
DOCK_PROXIMITY_SPAN = 0.075
DOCK_CAMERA_FOCAL_U = 0.50
DOCK_CONTACT_SPACING_M = 0.090
DOCK_GUIDE_Y_OFFSET_M = 0.10
DOCK_PURSUIT_GAIN = 1.8
DOCK_TAPER_START_M = 0.20
DOCK_SQUARE_UP_M = 0.08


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

    def lateral_error(
        self,
        ref=None,
        center_u: float = 0.5,
        *,
        y_offset_m: float = 0.0,
        contact_spacing_m: float = DOCK_CONTACT_SPACING_M,
    ):
        base_u = center_u if ref is None else center_u + (ref.u - center_u) * self.span / ref.span
        if y_offset_m:
            offset_u = self.span * (y_offset_m / contact_spacing_m)
            target_u = min(0.95, max(0.05, base_u + offset_u))
        else:
            target_u = base_u
        return self.u - target_u

    def aligned_at_dock(
        self,
        exit_view=None,
        center_u: float = 0.5,
        *,
        y_offset_m: float = 0.0,
        contact_spacing_m: float = DOCK_CONTACT_SPACING_M,
    ):
        # Inside the exit position the contacts can grow in the image or disappear.
        err = self.lateral_error(
            exit_view, center_u, y_offset_m=y_offset_m, contact_spacing_m=contact_spacing_m
        )
        if exit_view is None:
            return (self.span >= .095
                    and abs(err) <= .25 * self.span
                    and abs(self.roll) <= 4)
        return (self.span >= .95 * exit_view.span
                and abs(err) <= .10 * self.span
                and abs(self.roll - exit_view.roll) <= 3)

    def matches(self, ref):
        return (abs(self.span / ref.span - 1) <= .05
                and abs(self.u - ref.u) <= .10 * ref.span
                and abs(self.v - ref.v) <= .012
                and abs(self.roll - ref.roll) <= 3)


@dataclass(frozen=True)
class DockFrames:
    stamp: float | None = None
    previous: DockView | None = None
    current: DockView | None = None
    error: str | None = None


class RearDockFeed:
    """Track on the camera clock. Replace pending work instead of queuing stale JPEGs."""

    def __init__(self):
        import cv2
        from spc_vision.dock_face import detect_dock_face
        self._cv = cv2
        self._detect = detect_dock_face
        self._ready = Condition()
        self._worker = None
        self._pending = None
        self._frames = DockFrames()
        self._closed = False
        self._received = self._processed = self._detected = self._errors = 0

    def start(self):
        with self._ready:
            if self._worker is None and not self._closed:
                worker = Thread(target=self._run, name="spc-dock-vision", daemon=True)
                worker.start()
                self._worker = worker

    def close(self):
        with self._ready:
            self._closed = True
            self._pending = None
            self._ready.notify_all()
        if self._worker is not None:
            self._worker.join(timeout=1.)

    def stats(self):
        with self._ready:
            return dict(received=self._received, processed=self._processed,
                        detected=self._detected, errors=self._errors)

    def on_jpeg(self, side, jpeg, stamp):
        if side != "rear":
            return
        with self._ready:
            if self._worker is None or self._closed:
                return
            self._received += 1
            self._pending = (stamp, jpeg)
            self._ready.notify()

    def snapshot(self):
        with self._ready:
            return self._frames

    def latest(self):
        return self.snapshot().current

    def _decode(self, stamp, jpeg):
        import numpy as np
        if not jpeg:
            return None, None
        image = self._cv.imdecode(np.frombuffer(jpeg, np.uint8), self._cv.IMREAD_COLOR)
        if image is None:
            return None, "DOCK_VISION_ERROR:InvalidImage"
        face = self._detect(image)
        if face is None:
            return None, None
        h, w = image.shape[:2]
        x1, y1 = face.left_contact_px
        x2, y2 = face.right_contact_px
        return DockView(stamp, (x1+x2)/(2*w), (y1+y2)/(2*h), (x2-x1)/w,
                        math.degrees(math.atan2(y2-y1, x2-x1))), None

    def _run(self):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                stamp, jpeg = self._pending
                self._pending = None
            try:
                view, error = self._decode(stamp, jpeg)
            except Exception as exc:
                view, error = None, f"DOCK_VISION_ERROR:{type(exc).__name__}"
            with self._ready:
                if self._closed:
                    return
                self._processed += 1
                self._detected += int(view is not None)
                self._errors += int(error is not None)
                self._frames = DockFrames(stamp, self._frames.current, view, error)


def stationary_view(
    source,
    clock,
    sleep,
    check_stop,
    *,
    expected=None,
    final_check=False,
    center_u: float = 0.5,
    y_offset_m: float = 0.0,
    contact_spacing_m: float = DOCK_CONTACT_SPACING_M,
):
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
        elif verify_final and not sample.aligned_at_dock(
            expected,
            center_u=center_u,
            y_offset_m=y_offset_m,
            contact_spacing_m=contact_spacing_m,
        ):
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
    def __init__(
        self,
        reference,
        yaw_deg,
        exit_distance_m,
        exit_range_mm=None,
        *,
        center_u: float = 0.5,
        y_offset_m: float = 0.0,
        contact_spacing_m: float = DOCK_CONTACT_SPACING_M,
    ):
        if not math.isfinite(center_u) or not (0.0 < center_u < 1.0):
            raise ValueError(f"center_u must be in (0, 1), got {center_u}")
        if not math.isfinite(y_offset_m) or abs(y_offset_m) > 0.50:
            raise ValueError(f"y_offset_m must be in [-0.50, 0.50], got {y_offset_m}")
        if not math.isfinite(contact_spacing_m) or contact_spacing_m <= 0.0:
            raise ValueError(f"contact_spacing_m must be finite and positive, got {contact_spacing_m}")
        self.reference = reference
        self.yaw_deg = yaw_deg
        self.exit_distance_m = exit_distance_m
        self.exit_range_mm = exit_range_mm
        self.center_u = center_u
        self.y_offset_m = float(y_offset_m)
        self.contact_spacing_m = float(contact_spacing_m)
        self._rejected_stamp = None
        self.reset_tracking()

    def reset_tracking(self):
        self.last = None
        self.locked = False

    def update_frames(self, frames, now, remaining_m, since, yaw_deg, rear_mm=None):
        """Use the latest fresh camera observation, checking continuity with the previous one."""
        self.reset_tracking()
        if not math.isfinite(yaw_deg):
            return DockDecision("stop", fault="DOCK_INVALID_HEADING")
        if frames.error:
            return DockDecision("search", fault=frames.error)
        if frames.current is not None and frames.current.stamp == self._rejected_stamp:
            return DockDecision("search")
        if (frames.previous is not None and frames.previous.stamp != self._rejected_stamp
                and frames.previous.fresh(now) and frames.previous.stamp >= since):
            self.update(frames.previous, now, remaining_m, since, yaw_deg, rear_mm)
        return self.update(frames.current, now, remaining_m, since, yaw_deg, rear_mm)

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
                          or abs(sample.u - self.last.u) > .10
                          or abs(sample.v - self.last.v) > .08
                          or abs(sample.roll - self.last.roll) > 8.):
            self._rejected_stamp = sample.stamp
            self.reset_tracking()
            return DockDecision("search")
        self.locked = True
        self.last = sample
        # Perspective scales the fixed lateral camera offset with the contact span.
        error = sample.lateral_error(
            self.reference,
            self.center_u,
            y_offset_m=self.y_offset_m,
            contact_spacing_m=self.contact_spacing_m,
        )
        # In native rear-camera pixels, image right requires clockwise (negative) yaw.
        # Blend back to departure heading on the final part of the approach.
        distance_to_dock = (rear_mm - DOCK_STOP_MM) / 1000 if valid_rear_range(rear_mm) else remaining_m
        taper = min(1., max(0., (distance_to_dock - DOCK_SQUARE_UP_M) / (DOCK_TAPER_START_M - DOCK_SQUARE_UP_M)))
        relative_yaw = math.remainder(yaw_deg - self.yaw_deg, 360.)
        bearing = relative_yaw - math.degrees(math.atan2(error, DOCK_CAMERA_FOCAL_U))
        trim_deg = DOCK_PURSUIT_GAIN * bearing * taper
        return DockDecision("guide", trim_deg, error, ratio)
