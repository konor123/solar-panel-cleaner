"""Exercise DDS writer identity on isolated, remapped TF topics."""

import os
import subprocess
import time
import uuid

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage


def test_shadow_rejects_competing_static_writer():
    name = "shadow_" + uuid.uuid4().hex
    topic = f"/{name}/tf_static"
    args = [os.environ["SHADOW_MONITOR"], "--ros-args", "-r", f"__node:={name}"]
    for source in ("/tf", "/tf_static", "/camera/cam1/image_raw",
                   "/camera/sync/cam2/image_raw", "/imu/data"):
        args.extend(["-r", f"{source}:=/{name}{source}"])

    rclpy.init(args=[])
    node = rclpy.create_node(name + "_fixture")
    try:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        original = node.create_publisher(TFMessage, topic, qos)
        transform = TransformStamped(child_frame_id="tof2")
        transform.header.frame_id = "base_link"
        transform.transform.rotation.w = 1.0
        sample = TFMessage(transforms=[transform])
        original.publish(sample)
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True) as monitor:
            try:
                deadline = time.monotonic() + 15
                while original.get_subscription_count() < 2:
                    assert time.monotonic() < deadline and monitor.poll() is None
                    rclpy.spin_once(node, timeout_sec=0.05)
                outputs = node.get_publisher_names_and_types_by_node(name, "/")
                assert all(topic_name == "/rosout" for topic_name, _ in outputs)

                competitor = node.create_publisher(TFMessage, topic, 1)
                while monitor.poll() is None and time.monotonic() < deadline:
                    competitor.publish(sample)
                    rclpy.spin_once(node, timeout_sec=0.05)
                assert monitor.poll() == 1
                assert "Conflicting TF publishers for tof2" in monitor.stdout.read()
            finally:
                if monitor.poll() is None:
                    monitor.kill()
    finally:
        node.destroy_node()
        rclpy.shutdown()
