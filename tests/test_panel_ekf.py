import math
from dataclasses import astuple

import numpy as np
import pytest

from spc_localization.ekf import PanelEKF
from spc_localization.integrity_gate import CycleSlipGate, EkfState, compute_axis_error_bound_m


def make_filter(**kwargs):
    options = dict(initial_variances=[0.01] * 5, process_variances_per_s=[0.0001] * 5,
                   pose_variances=[0.001] * 3, history_ns=300_000_000)
    return PanelEKF(0, EkfState(0, 0, 0, 0, 0), **{**options, **kwargs})


def fix(ekf, ms, pose=(0.012, -0.001, 0.002), **kwargs):
    checks = dict(bounds_xy_m=(0.04, 0.04), candidate_count=1, vo_anomaly=False)
    return ekf.observe(ms * 1_000_000, pose, **{**checks, **kwargs})


def test_delayed_and_interpolated_exposures_equal_ordered_updates():
    ordered, delayed = make_filter(), make_filter()
    for ms, speed, gyro in [(100, .1, .05), (150, .2, -.03), (200, .2, -.03), (300, .1, .12)]:
        ordered.advance(ms * 1_000_000, speed, gyro)
        if ms in (100, 150):
            assert fix(ordered, ms).gate_ok
        if ms != 150:
            delayed.advance(ms * 1_000_000, speed, gyro)
    for ms in (100, 150):
        assert fix(delayed, ms).gate_ok
    np.testing.assert_allclose(astuple(ordered.state), astuple(delayed.state))
    np.testing.assert_allclose(ordered.covariance, delayed.covariance)
    assert np.linalg.eigvalsh(delayed.covariance).min() > 0
    assert delayed.state.v_slip_y < 0 and delayed.state.b_gz != 0


@pytest.mark.parametrize("ms,pose,checks", [
    (99, (0, 0, 0), {}), (401, (0, 0, 0), {}),
    (300, (.19, 0, 0), {}), (300, (.03, -.16, 0), {}),
    (300, (.03, 0, math.nan), {}), (300, (0, 0, 0), {"candidate_count": 2}),
    (300, (.03, 0, 0), {"vo_anomaly": True}),
    (300, (.03, 0, 0), {"bounds_xy_m": (.08, .02)}),
])
def test_bad_observation_never_changes_filter(ms, pose, checks):
    ekf = make_filter()
    for t in range(50, 401, 50):
        ekf.advance(t * 1_000_000, .1, 0)
    state, covariance = ekf.state, ekf.covariance
    assert fix(ekf, ms, pose, **checks).latched
    assert fix(ekf, 400).latched
    assert ekf.state == state
    np.testing.assert_array_equal(ekf.covariance, covariance)


def test_history_edge_and_duplicate_observation():
    ekf = make_filter()
    ekf.advance(100_000_000, .1, 0)
    ekf.advance(400_000_000, .1, 0)
    assert fix(ekf, 100).gate_ok
    assert fix(ekf, 100).latched


def test_yaw_innovation_wraps_across_pi():
    ekf = make_filter()
    ekf.advance(100_000_000, 0, 10 * (math.pi - .01))
    assert fix(ekf, 100, (0, 0, -math.pi + .01)).gate_ok
    assert abs(ekf.state.psi) > math.pi - .01


def test_invalid_prediction_and_noise():
    for bad in (math.nan, 0, -1, math.inf):
        with pytest.raises(ValueError):
            make_filter(pose_variances=[.1, bad, .1])
    ekf = make_filter()
    with pytest.raises(ValueError):
        ekf.advance(0, .1, 0)
    with pytest.raises(ValueError):
        ekf.advance(1, .1, math.inf)


def test_consensus_cannot_span_a_fault_or_relax_limits():
    with pytest.raises(ValueError):
        CycleSlipGate(.17)
    with pytest.raises(ValueError):
        CycleSlipGate(required_reacquire_frames=2)
    assert math.isinf(compute_axis_error_bound_m(.01, -.01, 0, 0, .1, .01))
    gate = CycleSlipGate()
    assert gate.evaluate(.01, .01, True, False).latched
    gate.submit_reacquire_frame(True)
    gate.submit_reacquire_frame(True)
    assert gate.evaluate(.01, .01, 1, True).reacquire_consensus_count == 0
    assert gate.submit_reacquire_frame(True, True).latched
