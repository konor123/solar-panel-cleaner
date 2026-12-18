"""Compare paired camera motion with time-aligned track travel on one cleaning leg."""

from __future__ import annotations

import math
from collections import deque
from itertools import pairwise

from spc_localization.travel import StraightTravel


def _interpolate(samples, stamp):
    for (t0, p0), (t1, p1) in pairwise(samples):
        if t0 <= stamp <= t1 and 0 < t1 - t0 <= 1.6 and p1 > p0:
            return p0 + (p1 - p0) * (stamp - t0) / (t1 - t0)
    return None


class VisionTravel:
    """Accept one conservative stop reduction per leg, without extending the route."""

    def __init__(self, start, counts_per_mm, mode):
        self.start = start
        self.counts_per_mm = counts_per_mm
        self.mode = mode
        self.tracks = [deque(maxlen=16), deque(maxlen=16)]
        self.applied_counts = 0
        self.last_pair = None
        self.candidate = None

    def _hold(self, reason):
        self.candidate = None
        return {"valid": False, "reason": reason, "applied_counts": self.applied_counts}

    def update(self, history, drivers, counts, now, *, allowed):
        for track, driver, position in zip(self.tracks, drivers, counts):
            stamp = driver.received_s
            if (not driver.ack or driver.fault != 0 or driver.pos is None or stamp is None
                    or not math.isfinite(stamp) or not 0 <= now - stamp <= .65
                    or track and stamp < track[-1][0]):
                self.start = now
                return self._hold("ENCODER_TIMING")
            if not track or track[-1][0] < stamp:
                track.append((stamp, position / self.counts_per_mm))
        if not allowed:
            self.start = now
            return self._hold("CONTROL_HOLD")

        # Never bridge an occlusion, a seam, or a frame from the previous leg.
        start = max(self.start, now - 2.5, *(track[0][0] for track in self.tracks))
        end = min(track[-1][0] for track in self.tracks)
        front, rear = history["front"], history["rear"]
        for frames in (front, rear):
            if not frames or not 0 <= now - frames[-1].timestamp_s <= .20:
                return self._hold("STALE_CAMERA")
            if any(not math.isfinite(o.timestamp_s) for o in frames) or any(
                    a.timestamp_s >= b.timestamp_s for a, b in pairwise(frames)):
                return self._hold("CAMERA_TIMING")
            for obs in reversed(frames):
                if obs.timestamp_s < start:
                    break
                if not obs.valid or obs.seam_detected or obs.phase_mm is None:
                    start = max(start, obs.timestamp_s)
                    break
        tracker = StraightTravel(max_speed_mm_s=200, phase_error_mm=6,
                                 agreement_mm=20, max_skew_ms=35)
        i = j = n = 0
        result = None
        stamp = None
        while i < len(front) and j < len(rear):
            f, r = front[i], rear[j]
            tf, tr = f.timestamp_s, r.timestamp_s
            if tf <= start or tf < tr - .035:
                i += 1
                continue
            if tr <= start or tr < tf - .035:
                j += 1
                continue
            if (tf + tr) / 2 > end:
                break
            stamp = (tf + tr) / 2
            positions = [_interpolate(track, stamp) for track in self.tracks]
            if None in positions:
                return self._hold("ENCODER_GAP")
            result = tracker.observe(round(tf * 1e9), round(tr * 1e9), f.phase_mm, r.phase_mm,
                                     sum(positions) / 2, round(stamp * 1e9))
            if not result["valid"]:
                return self._hold(result["reason"])
            if abs(result["front_mm"] - result["rear_mm"]) > 10:
                return self._hold("CAMERA_DISAGREEMENT")
            i += 1
            j += 1
            n += 1
        if result is None or n < 5 or end - stamp > .20:
            return self._hold("WAITING_FOR_PAIRS")

        delta = result["encoder_delta_mm"]
        motion = result["travel_mm"]
        error = result["correction_mm"]
        if min(delta, motion) < 25 or not .5 <= motion / delta <= 1.5:
            return self._hold("MOTION_UNVERIFIED")
        # Require agreement on two distinct endpoints. Reserve 10 mm for
        # capture/driver receipt jitter and cap the leg adjustment at 30 mm.
        if stamp != self.last_pair:
            previous = self.candidate
            self.last_pair = stamp
            self.candidate = (stamp, error)
            if (self.mode == "assist" and not self.applied_counts and previous
                    and start < previous[0] < stamp and min(error, previous[1]) > 10):
                reduction_mm = min(30, min(error, previous[1]) - 10)
                self.applied_counts = math.floor(reduction_mm * self.counts_per_mm)
        return {**result, "pairs": n, "applied_counts": self.applied_counts,
                "pair_age_ms": round((now - stamp) * 1000, 1)}
