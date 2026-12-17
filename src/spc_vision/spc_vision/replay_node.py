"""Grid observations on panel-aligned mono8 replay images."""

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from spc_interfaces.msg import GridObservation

from .grid import grid_features
from .masks import valid_mask


class GridReplay(Node):
    """Images in this fixture have monotonic exposure times in their headers."""

    def __init__(self, namespace, *, width_m, threshold, vibration_px):
        super().__init__(
            "grid", namespace=namespace, use_global_arguments=False, start_parameter_services=False
        )
        self.width_m = width_m
        self.threshold = threshold
        self.vibration = vibration_px
        self.output = self.create_publisher(GridObservation, "grid_observation", 10)
        self.create_subscription(
            Image,
            "front_ipm",
            self.observe,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    def observe(self, msg):
        result = GridObservation(header=msg.header)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (
            stamp <= 0
            or msg.header.frame_id != "front_ipm"
            or msg.encoding != "mono8"
            or msg.step < msg.width
            or len(msg.data) != msg.height * msg.step
            or not msg.width
            or not msg.height
        ):
            self.output.publish(result)
            return
        result.exposure_monotonic_ns = stamp
        gray = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        mask = valid_mask(gray, vibration_px=self.vibration)
        x, y = grid_features(gray, mask, width_m=self.width_m, line_threshold=self.threshold)
        result.x_valid, result.y_valid = x.phase_m is not None, y.phase_m is not None
        result.phase_x_m, result.phase_y_m = x.phase_m or 0.0, y.phase_m or 0.0
        result.frame_seam_detected = bool(x.seams_m or y.seams_m)
        result.candidate_count = int(result.x_valid and result.y_valid)
        result.glare_ratio = float((gray >= 245).mean())
        result.quality_score = float(mask.mean()) if result.candidate_count else 0.0
        self.output.publish(result)
