"""Signed straight-line distance from two oppositely facing periodic grid views."""

import math


PITCH_MM = 160.


class StraightTravel:
    """One uninterrupted segment. A failed observation invalidates its continuation."""

    def __init__(self, *, max_speed_mm_s, phase_error_mm, agreement_mm, max_skew_ms):
        values = (max_speed_mm_s, phase_error_mm, agreement_mm, max_skew_ms)
        if (not all(map(math.isfinite, values)) or max_speed_mm_s <= 0 or max_skew_ms < 0
                or not 0 <= phase_error_mm < PITCH_MM / 2 or not 0 < agreement_mm < PITCH_MM / 2):
            raise ValueError("invalid straight-travel bounds")
        self.speed = max_speed_mm_s
        self.error = phase_error_mm
        self.agreement = agreement_mm
        self.max_skew_ms = max_skew_ms
        self.previous = None
        self.front_mm = self.rear_mm = 0.
        self.origin_encoder = None
        self.last_encoder_ns = None
        self.origin_skew_s = 0.
        self.fault = None

    def reject(self, reason):
        self.fault = self.fault or reason
        return {"valid": False, "reason": self.fault}

    def observe(self, front_ns, rear_ns, front_phase, rear_phase, encoder_mm, encoder_ns=None):
        if self.fault:
            return self.reject(self.fault)
        if any(type(t) is not int or t <= 0 for t in (front_ns, rear_ns)):
            return self.reject("INVALID_EXPOSURE")
        if self.previous is not None:
            if front_ns <= self.previous[0] or rear_ns <= self.previous[1]:
                return self.reject("EXPOSURE_REGRESSION")
        skew_s = abs(front_ns - rear_ns) * 1e-9
        if skew_s * 1000 > self.max_skew_ms:
            return self.reject("CAMERA_SKEW")
        if any(p is None or not math.isfinite(p) or not 0 <= p < PITCH_MM
               for p in (front_phase, rear_phase)):
            return self.reject("GRID_LOST")
        if (encoder_ns is None) != (encoder_mm is None):
            return self.reject("INVALID_ENCODER")
        if encoder_ns is not None:
            if type(encoder_ns) is not int or encoder_ns <= 0 or not math.isfinite(encoder_mm):
                return self.reject("INVALID_ENCODER")
            skew_ns = max(abs(encoder_ns - front_ns), abs(encoder_ns - rear_ns))
            if (skew_ns > self.max_skew_ms * 1e6
                    or self.last_encoder_ns is not None and encoder_ns <= self.last_encoder_ns):
                return self.reject("ENCODER_TIMING")

        if self.origin_encoder is not None and encoder_mm is not None:
            if not math.isfinite(encoder_mm - self.origin_encoder):
                return self.reject("INVALID_ENCODER")
        if self.previous is None:
            self.origin_encoder = encoder_mm
            self.origin_skew_s = skew_s
        else:
            if (encoder_mm is None) != (self.origin_encoder is None):
                return self.reject("ENCODER_AVAILABILITY_CHANGED")
            tf, tr, pf, pr = self.previous
            bounds = []
            for ns in (front_ns - tf, rear_ns - tr):
                bound = self.speed * ns * 1e-9 + self.error
                if bound >= PITCH_MM / 2:
                    return self.reject("CELL_INDEX_AMBIGUOUS")
                bounds.append(bound)
            # Forward chassis travel moves front features nearer and rear features farther.
            df = math.remainder(pf - front_phase, PITCH_MM)
            dr = math.remainder(rear_phase - pr, PITCH_MM)
            if abs(df) > bounds[0] or abs(dr) > bounds[1]:
                return self.reject("MOTION_BOUND")
            front, rear = self.front_mm + df, self.rear_mm + dr
            sync_error = self.speed * (skew_s + self.origin_skew_s)
            step_sync_error = self.speed * (skew_s + abs(tf - tr) * 1e-9)
            if (abs(df - dr) + step_sync_error > self.agreement
                    or abs(front - rear) + sync_error > self.agreement):
                return self.reject("CAMERA_DISAGREEMENT")
            self.front_mm, self.rear_mm = front, rear

        self.last_encoder_ns = encoder_ns
        self.previous = front_ns, rear_ns, front_phase, rear_phase
        travel = (self.front_mm + self.rear_mm) / 2
        result = {"valid": True, "front_mm": self.front_mm, "rear_mm": self.rear_mm,
                  "travel_mm": travel}
        if encoder_mm is not None:
            result["encoder_delta_mm"] = encoder_mm - self.origin_encoder
            result["correction_mm"] = travel - result["encoder_delta_mm"]
        return result
