"""Delayed, time-ordered panel pose updates for offline localization."""

from collections import deque
from dataclasses import astuple, dataclass
import math

import numpy as np

from .integrity_gate import CycleSlipGate, EkfState, GateEvaluation, propagate_kinematics


@dataclass(frozen=True)
class _Step:
    end_ns: int
    speed: float
    gyro: float


@dataclass(frozen=True)
class _Estimate:
    stamp_ns: int
    state: EkfState
    covariance: np.ndarray


def _diagonal(values, n):
    values = np.asarray(values, dtype=float)
    if values.shape != (n,) or not np.isfinite(values).all() or (values <= 0).any():
        raise ValueError(f"expected {n} finite positive variances")
    return np.diag(values)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class PanelEKF:
    """Process inputs in order, then correct at exposure and replay newer inputs.

    The initial pose is a known landmark fix. Times share one monotonic clock.
    Pose observations are absolute panel coordinates, never raw grid phases.
    """

    def __init__(self, stamp_ns: int, state: EkfState, *, initial_variances,
                 process_variances_per_s, pose_variances, history_ns: int):
        if type(stamp_ns) is not int or stamp_ns < 0 or type(history_ns) is not int or history_ns <= 0:
            raise ValueError("invalid time origin or history window")
        if not all(map(math.isfinite, astuple(state))):
            raise ValueError("nonfinite state")
        self._q = _diagonal(process_variances_per_s, 5)
        self._r = _diagonal(pose_variances, 3)
        self._history_ns = history_ns
        self._anchor = self._now = _Estimate(stamp_ns, state, _diagonal(initial_variances, 5))
        self._steps: deque[_Step] = deque()
        self._last_fix = stamp_ns
        self.gate = CycleSlipGate()

    @property
    def state(self):
        return self._now.state

    @property
    def covariance(self):
        return self._now.covariance.copy()

    def _predict(self, prior, step):
        dt = (step.end_ns - prior.stamp_ns) / 1e9
        state = propagate_kinematics(prior.state, step.speed, step.gyro, dt)
        f = np.eye(5)
        f[0, 2] = -step.speed * math.sin(prior.state.psi) * dt
        f[1, 2] = step.speed * math.cos(prior.state.psi) * dt
        f[1, 3] = dt
        f[2, 4] = -dt
        p = f @ prior.covariance @ f.T + self._q * dt
        return _Estimate(step.end_ns, state, p)

    def advance(self, stamp_ns: int, u_mps: float, gyro_rps: float):
        """Integrate constant inputs from the current time to stamp_ns."""
        if type(stamp_ns) is not int or stamp_ns <= self._now.stamp_ns:
            raise ValueError("prediction time must advance")
        if not math.isfinite(u_mps) or not math.isfinite(gyro_rps):
            raise ValueError("invalid motion input")
        step = _Step(stamp_ns, u_mps, gyro_rps)
        self._now = self._predict(self._now, step)
        self._steps.append(step)
        while self._steps and self._steps[0].end_ns <= stamp_ns - self._history_ns:
            self._anchor = self._predict(self._anchor, self._steps.popleft())

    def observe(self, exposure_ns: int, pose, *, bounds_xy_m, candidate_count: int,
                vo_anomaly: bool) -> GateEvaluation:
        """Fuse a unique fix only inside both conservative axis bounds."""
        if (type(exposure_ns) is not int or exposure_ns <= self._last_fix
                or not 0 <= self._now.stamp_ns - exposure_ns <= self._history_ns):
            return self.gate.evaluate(math.inf, math.inf, 0, True)
        verdict = self.gate.evaluate(*bounds_xy_m, candidate_count, vo_anomaly)
        if not verdict.gate_ok:
            return verdict

        prior = self._anchor
        remaining = deque()
        for step in self._steps:
            if step.end_ns <= exposure_ns:
                prior = self._predict(prior, step)
            else:
                if prior.stamp_ns < exposure_ns:
                    prior = self._predict(prior, _Step(exposure_ns, step.speed, step.gyro))
                remaining.append(step)

        z = np.asarray(pose, dtype=float)
        if z.shape != (3,) or not np.isfinite(z).all():
            return self.gate.evaluate(math.inf, math.inf, 0, True)
        x = np.array(astuple(prior.state))
        residual = z - x[:3]
        residual[2] = _wrap(residual[2])
        if (np.abs(residual[:2]) > bounds_xy_m).any():
            return self.gate.evaluate(math.inf, math.inf, 1, False)

        # H selects the first three states. Joseph form preserves symmetry.
        p = prior.covariance
        k = np.linalg.solve(p[:3, :3] + self._r, p[:3, :]).T
        corrected = x + k @ residual
        corrected[2] = _wrap(corrected[2])
        a = np.eye(5)
        a[:, :3] -= k
        covariance = a @ p @ a.T + k @ self._r @ k.T
        fix = _Estimate(exposure_ns, EkfState(*corrected), covariance)
        now = fix
        for step in remaining:
            now = self._predict(now, step)
        self._last_fix = exposure_ns
        self._anchor, self._now, self._steps = fix, now, remaining
        return verdict
