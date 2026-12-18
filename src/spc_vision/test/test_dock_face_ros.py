import os
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from spc_interfaces.msg import DockFaceObservation


def test_installed_rear_dock_observer():
    domain = 100 + os.getpid() % 40
    rclpy.init(domain_id=domain)
    probe = rclpy.create_node("dock_probe")
    output = "/spc/vision/rear/dock_face"
    observed = []
    probe.create_subscription(DockFaceObservation, output, observed.append, 10)
    pub = probe.create_publisher(Image, "/camera/sync/cam2/image_raw",
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    proc = subprocess.Popen([os.environ["DOCK_FACE_EXE"]], env={**os.environ, "ROS_DOMAIN_ID": str(domain)})

    def wait_for(predicate):
        deadline = time.monotonic() + 12
        while not predicate():
            assert proc.poll() is None and time.monotonic() < deadline
            rclpy.spin_once(probe, timeout_sec=.05)

    rgb = np.full((250, 360, 3), 160, np.uint8)
    rgb[65:153, 80:281] = 32
    for x in (164, 197):
        rgb[114:129, x-11:x+12] = [149, 110, 55]
    msg = Image(width=360, height=250, step=1084, encoding="rgb8")
    msg.header.frame_id = "rear_cam"
    msg.data = np.pad(rgb.reshape(250, -1), ((0, 0), (0, 4))).tobytes()

    def send(sec):
        observed.clear()
        msg.header.stamp.sec = sec
        pub.publish(msg)
        wait_for(lambda: observed)
        assert observed[0].header == msg.header
        return observed[0]

    try:
        wait_for(lambda: pub.get_subscription_count() and probe.count_publishers(output))
        detected = send(1)
        assert detected.detected and list(detected.left_contact_px) == [164, 121]
        assert detected.image_width == 360 and abs(detected.width - 201) <= 6
        assert not send(1).detected
        msg.header.frame_id = "front_cam"
        assert not send(2).detected
        msg.header.frame_id = "rear_cam"
        msg.data = bytes(msg.height * msg.step)
        missing = send(3)
        assert not missing.detected and missing.width == 0 and list(missing.right_contact_px) == [0, 0]
        msg.data = b""
        assert not send(4).detected
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        probe.destroy_node()
        rclpy.shutdown()
