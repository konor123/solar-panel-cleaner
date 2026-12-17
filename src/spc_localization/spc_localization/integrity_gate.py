"""Kinematic propagation and cycle-slip gating for landmark localization."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class EkfState:
    """Planar EKF state with lateral slip and gyro bias."""

    x: float
    y: float
    psi: float
    v_slip_y: float
    b_gz: float


def propagate_kinematics(
    state: EkfState, u_mps: float, omega_normal_rps: float, dt_s: float
) -> EkfState:
    """Propagate pose while holding lateral slip and gyro bias constant."""
    x_new = state.x + (u_mps * math.cos(state.psi)) * dt_s
    y_new = state.y + (u_mps * math.sin(state.psi) + state.v_slip_y) * dt_s
    psi_unwrapped = state.psi + (omega_normal_rps - state.b_gz) * dt_s
    psi_new = math.atan2(math.sin(psi_unwrapped), math.cos(psi_unwrapped))
    return EkfState(x_new, y_new, psi_new, state.v_slip_y, state.b_gz)


def compute_axis_error_bound_m(
    e_prev_m: float,
    e_motion_slip_m: float,
    e_angle_lever_m: float,
    v_max_mps: float,
    dt_gap_s: float,
    e_projection_m: float,
) -> float:
    """Sum the independent terms contributing to an axis error bound."""
    terms = (e_prev_m, e_motion_slip_m, e_angle_lever_m, v_max_mps, dt_gap_s, e_projection_m)
    if any(not math.isfinite(value) or value < 0 for value in terms):
        return math.inf
    return (
        e_prev_m
        + e_motion_slip_m
        + e_angle_lever_m
        + (v_max_mps * dt_gap_s)
        + e_projection_m
    )


@dataclass(frozen=True)
class GateEvaluation:
    """Result of a cycle-slip gate evaluation or reacquisition update."""

    gate_ok: bool
    latched: bool
    manual_resume_required: bool
    reacquire_consensus_count: int
    reason: str


class CycleSlipGate:
    """Latch localization faults until consensus and manual resume are present."""

    def __init__(
        self, pitch_min_m: float = 0.16, required_reacquire_frames: int = 3
    ) -> None:
        if not math.isfinite(pitch_min_m) or not 0 < pitch_min_m <= 0.16:
            raise ValueError("cell pitch must be positive and at most 0.16 m")
        if type(required_reacquire_frames) is not int or required_reacquire_frames < 3:
            raise ValueError("at least three consecutive landmarks required")
        self.pitch_min_m = pitch_min_m
        self.required_reacquire_frames = required_reacquire_frames
        self.latched = False
        self.reacquire_consensus_count = 0

    @property
    def limit_m(self) -> float:
        """Return half the minimum landmark pitch."""
        return self.pitch_min_m / 2.0

    def evaluate(
        self,
        error_bound_x_m: float,
        error_bound_y_m: float,
        candidate_count: int,
        vo_anomaly: bool,
    ) -> GateEvaluation:
        """Evaluate the current localization cycle and latch any failure."""
        reason = None
        if (
            not math.isfinite(error_bound_x_m)
            or not math.isfinite(error_bound_y_m)
            or error_bound_x_m < 0.0
            or error_bound_y_m < 0.0
            or error_bound_x_m >= self.limit_m
            or error_bound_y_m >= self.limit_m
        ):
            reason = "ERROR_BOUND_EXCEEDED"
        elif type(candidate_count) is not int or candidate_count != 1:
            reason = "AMBIGUOUS_OR_MISSING_CANDIDATE"
        elif vo_anomaly is not False:
            reason = "VO_ANOMALY"

        if reason is not None:
            self.latched = True
            self.reacquire_consensus_count = 0
            return GateEvaluation(False, True, True, 0, reason)

        if self.latched:
            return GateEvaluation(False, True, True, self.reacquire_consensus_count,
                                  "REACQUIRE_REQUIRED")
        return GateEvaluation(True, False, False, 0, "OK")

    def submit_reacquire_frame(
        self, unique_landmark_ok: bool, operator_manual_resume: bool = False
    ) -> GateEvaluation:
        """Accumulate unique-landmark consensus and conditionally clear the latch."""
        if not self.latched:
            return GateEvaluation(
                True, False, False, self.reacquire_consensus_count, "OK"
            )

        if unique_landmark_ok is True:
            self.reacquire_consensus_count += 1
        else:
            self.reacquire_consensus_count = 0

        if (
            self.reacquire_consensus_count >= self.required_reacquire_frames
            and operator_manual_resume is True
        ):
            self.latched = False
            return GateEvaluation(
                True,
                False,
                False,
                self.reacquire_consensus_count,
                "REACQUIRED",
            )

        return GateEvaluation(
            False,
            True,
            True,
            self.reacquire_consensus_count,
            "REACQUIRING",
        )
