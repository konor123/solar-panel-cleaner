"""Offline 10 Hz lateral and 100 Hz yaw tracking against measured track pairs."""

import math
from dataclasses import astuple, dataclass


@dataclass(frozen=True)
class TrackPair:
    left: int
    right: int
    vx_mps: float
    vy_mps: float
    yaw_rate: float
    hold_ms: int
    hysteresis_rps: float
    current_a: float
    stopping_m: float


@dataclass(frozen=True)
class Gains:
    lateral_p: float
    lateral_i: float
    yaw_p: float
    rate_d: float
    trim_limit_rad: float


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def initial_heading(direction, slip_down_mps, speed_mps):
    if direction not in ("left", "right", "reverse"):
        raise ValueError("unknown sweep direction")
    if (
        not all(map(math.isfinite, (slip_down_mps, speed_mps)))
        or speed_mps <= 0
        or slip_down_mps < 0
    ):
        raise ValueError("invalid speed")
    delta = math.atan2(slip_down_mps, speed_mps)
    return {"left": math.pi - delta, "right": delta, "reverse": math.pi + delta}[direction]


class CrabReplay:
    """One measured slope and speed band per run. No interpolation between codes."""

    def __init__(self, pairs, gains: Gains, direction, speed_mps, slip_down_mps):
        self.base = initial_heading(direction, slip_down_mps, speed_mps)
        self.sign = -1 if direction == "left" else 1
        self.gains = gains
        self.pairs = tuple(pairs)
        if (
            not self.pairs
            or not all(math.isfinite(v) and v >= 0 for v in astuple(gains))
            or not 0 < gains.trim_limit_rad < math.pi / 2
        ):
            raise ValueError("invalid controller parameters")
        sign = -1 if direction == "reverse" else 1
        seen = set()
        for row in self.pairs:
            key = row.left, row.right
            if (
                key in seen
                or any(type(c) is not int or not 12 <= sign * c <= 19 for c in key)
                or not all(map(math.isfinite, astuple(row)))
                or type(row.hold_ms) is not int
                or row.hold_ms < 0
                or min(row.current_a, row.stopping_m, row.hysteresis_rps) < 0
                or sign * row.vx_mps <= 0
            ):
                raise ValueError("invalid or duplicate measured track pair")
            seen.add(key)
        self.speed = speed_mps
        self.integral = 0.0
        self.yaw_ref = self.base
        self.current = None
        self.last_switch = self.last_tick = self.last_vision = None
        self.fault = ""

    def _fail(self, reason):
        self.current = None
        self.fault = reason
        return None

    def step(self, time_ms, yaw, yaw_rate, *, lateral_error_m=None, healthy):
        """Positive lateral error means the tool lies above its target in panel Y."""
        if self.fault:
            return None
        if healthy is not True or not all(map(math.isfinite, (yaw, yaw_rate))):
            return self._fail("TRACKING_LOST")
        if (
            type(time_ms) is not int
            or time_ms < 0
            or self.last_tick is not None
            and time_ms - self.last_tick != 10
        ):
            return self._fail("INNER_TIMING")
        self.last_tick = time_ms
        g = self.gains
        due = self.last_vision is None or time_ms - self.last_vision == 100
        if due != (lateral_error_m is not None):
            return self._fail("VISION_TIMING")
        if due:
            if not math.isfinite(lateral_error_m):
                return self._fail("VISION_LOST")
            self.last_vision = time_ms
            proposed = self.integral + g.lateral_i * lateral_error_m * 0.1
            demand = g.lateral_p * lateral_error_m + proposed
            if not math.isfinite(demand) or abs(demand) > 0.8 * g.trim_limit_rad:
                return self._fail("TRIM_LIMIT")
            self.integral = proposed
            self.yaw_ref = self.base - self.sign * demand

        target = g.yaw_p * _wrap(self.yaw_ref - yaw) - g.rate_d * yaw_rate
        if not math.isfinite(target):
            return self._fail("INVALID_RATE")

        def cost(pair):
            return abs(pair.yaw_rate - target), abs(abs(pair.vx_mps) - self.speed)

        best = min(self.pairs, key=cost)
        if self.current is not None:
            if time_ms - self.last_switch < self.current.hold_ms:
                return self.current
            improvement = cost(self.current)[0] - cost(best)[0]
            if improvement <= self.current.hysteresis_rps:
                return self.current
        self.current, self.last_switch = best, time_ms
        return best
