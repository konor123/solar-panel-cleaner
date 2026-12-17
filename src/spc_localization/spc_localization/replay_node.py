"""Isolated observation-to-health replay with an externally anchored pose."""

import math

from rclpy.node import Node

from spc_interfaces.msg import GridObservation, LocalizationHealth


class LocalizationReplay(Node):
    """The replay source provides motion history and independent VO checks."""

    def __init__(self, namespace, ekf, prepare_fix):
        super().__init__(
            "localization",
            namespace=namespace,
            use_global_arguments=False,
            start_parameter_services=False,
        )
        self.ekf = ekf
        self.prepare_fix = prepare_fix
        self.output = self.create_publisher(LocalizationHealth, "localization_health", 10)
        self.create_subscription(GridObservation, "grid_observation", self.observe, 10)

    def observe(self, msg):
        stamp = msg.exposure_monotonic_ns
        valid = (
            stamp > 0
            and msg.x_valid
            and msg.y_valid
            and msg.candidate_count == 1
            and 0 <= msg.phase_x_m < 0.16
            and 0 <= msg.phase_y_m < 0.16
            and math.isfinite(msg.yaw_grid_rad)
            and 0 < msg.quality_score <= 1
            and 0 <= msg.glare_ratio < 1
        )
        if valid and not self.ekf.gate.latched:
            pose, bounds, anomaly = self.prepare_fix(msg)
            verdict = self.ekf.observe(
                stamp, pose, bounds_xy_m=bounds, candidate_count=1, vo_anomaly=anomaly
            )
        else:
            bounds = (self.ekf.gate.limit_m,) * 2
            anomaly = False
            verdict = self.ekf.gate.evaluate(*bounds, 0, anomaly)
        result = LocalizationHealth(
            header=msg.header,
            error_bound_x_m=bounds[0],
            error_bound_y_m=bounds[1],
            cycle_slip_limit_m=self.ekf.gate.limit_m,
            cycle_slip_gate_ok=verdict.gate_ok,
            vo_anomaly=anomaly,
            reacquire_consensus_count=verdict.reacquire_consensus_count,
            manual_resume_required=verdict.manual_resume_required,
        )
        self.output.publish(result)
