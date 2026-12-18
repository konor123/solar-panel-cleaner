"""Publish image-space dock observations from the rear camera."""

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from spc_interfaces.msg import DockFaceObservation

from .camera_node import IMAGE_TOPICS
from .dock_face import detect_dock_face
from .raw_image import rgb8_view


class DockFaceNode(Node):
    def __init__(self):
        super().__init__("rear_dock_face")
        self.last_stamp = 0
        self.output = self.create_publisher(DockFaceObservation, "/spc/vision/rear/dock_face", 10)
        self.create_subscription(Image, IMAGE_TOPICS["rear"], self.observe,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def observe(self, msg):
        result = DockFaceObservation(header=msg.header, image_width=msg.width, image_height=msg.height)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        try:
            if msg.header.frame_id != "rear_cam":
                raise ValueError("unexpected rear camera frame")
            if stamp <= self.last_stamp or msg.header.stamp.nanosec >= 10**9:
                raise ValueError("invalid or regressed camera exposure")
            self.last_stamp = stamp
            face = detect_dock_face(cv2.cvtColor(rgb8_view(msg), cv2.COLOR_RGB2BGR))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
        else:
            if face:
                result.detected = True
                result.x, result.y, result.width, result.height = face.bbox_px
                result.left_contact_px = list(face.left_contact_px)
                result.right_contact_px = list(face.right_contact_px)
        self.output.publish(result)


def main():
    rclpy.init()
    node = DockFaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
