import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from spc_interfaces.msg import CameraGridFeatures


@pytest.mark.parametrize("camera,topic", [
    ("front", "/camera/cam1/image_raw"), ("rear", "/camera/sync/cam2/image_raw"),
])
def test_raw_camera_to_lane(tmp_path, camera, topic):
    domain = 50 + os.getpid() % 40
    frame = camera + "_cam"
    config = dict(frame_id=frame, calibration_id="fixture", source_shape=[360, 640],
                  roi_shape=[240, 600], width_m=.600, intrinsics=[1, 1, 0, 0],
                  pixel_to_ray=[[1, 0, 10], [0, 1, 10], [0, 0, 1]], distortion=[0]*5,
                  line_threshold=180, vibration_px=2, training_ids=[str(i) for i in range(30)],
                  residuals_by_image_mm={str(i): [[1, 0]] for i in range(30, 40)},
                  lane=dict(along="rows", target_m=.199, window_m=.04))
    path = tmp_path / "camera.json"
    path.write_text(json.dumps(config))
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("vision_probe")
    observed = []
    node.create_subscription(CameraGridFeatures, f"/spc/vision/{camera}/grid_features",
                             observed.append, 10)
    pub = node.create_publisher(Image, topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    rgb = np.zeros((360, 640, 3), np.uint8)
    for col in (60, 220, 380):
        rgb[:, col:col+5] = 210
    rgb[:, 450:500] = 210
    msg = Image(width=640, height=360, encoding="rgb8", step=640*3+4)
    msg.header.frame_id = frame
    def set_pixels():
        msg.data = np.pad(rgb.reshape(360, -1), ((0, 0), (0, 4))).tobytes()
    def wait_for(predicate):
        deadline = time.monotonic() + 12
        while not predicate():
            assert proc.poll() is None
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.05)
    def send(sec):
        observed.clear()
        msg.header.stamp.sec = sec
        pub.publish(msg)
        wait_for(lambda: observed)
        assert observed[0].header == msg.header
        return observed[0]
    env = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
    exe = Path(os.environ["CAMERA_GRID_EXE"])
    proc = subprocess.Popen([exe, camera, path], env=env)
    try:
        wait_for(lambda: pub.get_subscription_count() and node.count_publishers(f"/spc/vision/{camera}/grid_features"))
        set_pixels()
        out = send(10)
        assert out.lane_valid and out.x_valid and not out.y_valid
        assert out.lane_offset_m == pytest.approx(.013)
        assert out.lane_angle_rad == pytest.approx(0)
        assert list(out.seams_x_m) == pytest.approx([.4645])
        assert out.calibration_id == "fixture"
        assert not send(10).lane_valid
        rgb.fill(255)
        set_pixels()
        out = send(11)
        assert not out.lane_valid and not out.x_valid and not out.seams_x_m
        assert out.valid_roi_fraction == 0
        rgb[:, 60:65] = rgb[:, 220:225] = 210
        rgb[rgb == 255] = 0
        set_pixels()
        msg.encoding = "bgr8"
        assert not send(14).lane_valid
        msg.encoding = "rgb8"
        assert not send(13).lane_valid
        msg.header.frame_id = "other_cam"
        assert not send(15).lane_valid
        msg.header.frame_id = frame
        assert send(15).lane_valid
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
