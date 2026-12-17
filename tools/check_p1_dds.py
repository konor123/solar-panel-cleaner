"""Exercise image, grid and localization health topics in one local replay."""

import os
import time
import uuid

import rclpy
from p1_replay import DELAY_NS, SCALE, SPEED, _nearest, sequence
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image
from spc_localization.ekf import PanelEKF
from spc_localization.integrity_gate import EkfState, compute_axis_error_bound_m
from spc_localization.replay_node import LocalizationReplay
from spc_localization.vo import phase_shift_px, vo_anomaly
from spc_vision.masks import valid_mask
from spc_vision.replay_node import GridReplay

from spc_interfaces.msg import LocalizationHealth


def main():
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "87":
        raise RuntimeError("local replay domain required")
    frames = dict(sequence())
    ekf = PanelEKF(
        0,
        EkfState(0.0, 0.0, 0.0, 0.0, 0.0),
        initial_variances=[0.001] * 5,
        process_variances_per_s=[0.00001] * 5,
        pose_variances=[0.0001] * 3,
        history_ns=1_000_000_000,
    )
    previous = 0

    def prepare(msg):
        nonlocal previous
        stamp = msg.exposure_monotonic_ns
        dt = (stamp - previous) / 1e9
        a, b = frames[previous], frames[stamp]
        mask = valid_mask(a, vibration_px=2) & valid_mask(b, vibration_px=2)
        anomaly = vo_anomaly(phase_shift_px(a, b, mask), (-SPEED * dt / SCALE, 0), 2)
        bound = compute_axis_error_bound_m(0.005, 0.005, 0.002, 0.15, dt, 0.005)
        ekf.advance(stamp, SPEED, 0.0)
        pose = (
            _nearest(msg.phase_x_m, 0.04, ekf.state.x),
            _nearest(msg.phase_y_m, 0.06, ekf.state.y),
            msg.yaw_grid_rad,
        )
        ekf.advance(stamp + DELAY_NS, SPEED, 0.0)
        previous = stamp
        return pose, (bound, bound), anomaly

    rclpy.init(args=[])
    namespace = "/replay_" + uuid.uuid4().hex
    nodes = [
        GridReplay(namespace, width_m=0.48, threshold=180, vibration_px=2),
        LocalizationReplay(namespace, ekf, prepare),
        rclpy.create_node("fixture", namespace=namespace),
    ]
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    reports = []
    source = nodes[-1].create_publisher(Image, "front_ipm", 1)
    nodes[-1].create_subscription(LocalizationHealth, "localization_health", reports.append, 10)

    def until(condition):
        deadline = time.monotonic() + 8
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError("DDS discovery or message timeout")
            executor.spin_once(timeout_sec=0.02)

    try:
        until(
            lambda: all(
                p.get_subscription_count() == 1 for p in (source, nodes[0].output, nodes[1].output)
            )
        )
        for i, (stamp, gray) in enumerate(frames.items()):
            if not i:
                continue
            if i == 5:
                gray.fill(255)
            msg = Image(
                width=gray.shape[1],
                height=gray.shape[0],
                encoding="mono8",
                step=gray.shape[1],
                data=gray.tobytes(),
            )
            msg.header.frame_id = "front_ipm"
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            source.publish(msg)
            until(lambda: len(reports) == i)
            health = reports[-1]
            if (
                health.cycle_slip_gate_ok != (i < 5)
                or health.manual_resume_required != (i >= 5)
                or health.header != msg.header
            ):
                raise RuntimeError(f"unexpected health at frame {i}: {health}")
        print(f"accepted=4 latched={len(reports) - 4} automatic_resume=0")
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
