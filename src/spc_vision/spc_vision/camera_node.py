"""Rectify one raw camera stream and publish camera-local grid features."""

import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from spc_interfaces.msg import CameraGridFeatures

from .camera_grid import CameraGrid


IMAGE_TOPICS = {"front": "/camera/cam1/image_raw", "rear": "/camera/sync/cam2/image_raw"}


class CameraGridNode(Node):
    def __init__(self, camera, grid):
        super().__init__(f"{camera}_camera_grid")
        self.grid = grid
        self.last_stamp = 0
        self.output = self.create_publisher(CameraGridFeatures, f"/spc/vision/{camera}/grid_features", 10)
        self.create_subscription(Image, IMAGE_TOPICS[camera], self.observe,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def observe(self, msg):
        result = CameraGridFeatures(header=msg.header, calibration_id=self.grid.calibration_id)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        try:
            if stamp <= self.last_stamp or msg.header.stamp.nanosec >= 10**9:
                raise ValueError("invalid or regressed camera exposure")
            if msg.header.frame_id != self.grid.frame_id:
                raise ValueError("unexpected camera frame")
            self.last_stamp = stamp
            x, y, fraction, lane = self.grid.observe(msg)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
        else:
            result.x_valid, result.y_valid = x.phase_m is not None, y.phase_m is not None
            result.phase_x_m, result.phase_y_m = x.phase_m or 0.0, y.phase_m or 0.0
            result.seams_x_m, result.seams_y_m = list(x.seams_m), list(y.seams_m)
            result.valid_roi_fraction = fraction
            if lane is not None:
                result.lane_valid = True
                result.lane_offset_m, result.lane_angle_rad = lane
        self.output.publish(result)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("camera", choices=IMAGE_TOPICS)
    parser.add_argument("calibration")
    args = parser.parse_args(remove_ros_args()[1:])
    grid = CameraGrid.load(args.calibration, f"{args.camera}_cam")
    rclpy.init()
    try:
        node = CameraGridNode(args.camera, grid)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
