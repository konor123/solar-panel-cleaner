import os
import select
import signal
import struct
import termios
import subprocess
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu


def imu_packet(seq):
    data = b"\x10\x0c" + struct.pack("<iii", 0, 0, -9_800_000)
    data += b"\x20\x0c" + struct.pack("<iii", 0, 1_000_000, 0)
    data += b"\x51\x04" + struct.pack("<I", (time.monotonic_ns() // 1000) & 0xffffffff)
    body = struct.pack("<HB", seq, len(data)) + data
    a = b = 0
    for byte in body:
        a = (a + byte) & 255
        b = (b + a) & 255
    return b"YS" + body + bytes((a, b))


def test_capture_and_release():
    stop = os.environ["CAPTURE_STOP"]
    domain = 69 + 3 * (os.getpid() % 8) + ["competing_writer", "imu_silent", "sigint"].index(stop)
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("capture_probe")
    front = "/camera/cam1/image_raw"
    rear = "/camera/sync/cam2/image_raw"
    imu = "/imu/data"
    topics = {front: (Image, 1), rear: (Image, 1), imu: (Imu, 10)}
    received = {}

    def receive(topic, msg):
        received[topic] = (msg, time.time_ns())

    wfd, slave = os.openpty()
    slave_name = os.ttyname(slave)
    rfd = os.open(slave_name, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    os.close(slave)
    original_termios = termios.tcgetattr(rfd)
    try:
        for topic, (msg_type, depth) in topics.items():
            qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(msg_type, topic, lambda m, t=topic: receive(t, m), qos)
        env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "IMU_FIXTURE_FD": str(rfd)}
        with subprocess.Popen([os.environ["CAPTURE_FIXTURE"]], env=env, pass_fds=(rfd,),
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as proc:
            try:
                seq = 0
                deadline = time.monotonic() + 20
                # Begin sending only once discovery sees the collector.
                while set(received) != set(topics):
                    assert proc.poll() is None, proc.stdout.read()
                    assert time.monotonic() < deadline
                    if node.count_publishers(imu):
                        seq += 1
                        os.write(wfd, imu_packet(seq))
                    rclpy.spin_once(node, timeout_sec=0.02)
                for topic in topics:
                    (writer,) = node.get_publishers_info_by_topic(topic)
                    assert writer.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                    assert writer.qos_profile.durability == DurabilityPolicy.VOLATILE
                for topic, frame, channel in ((front, "front_cam", 0), (rear, "rear_cam", 2)):
                    msg, arrival = received[topic]
                    assert msg.header.frame_id == frame and msg.encoding == "rgb8"
                    assert (msg.width, msg.height, msg.step) == (1280, 720, 3840)
                    assert len(msg.data) == 720 * 3840 and msg.data[channel] > 250
                    assert msg.data[2 - channel] < 5
                    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                    assert stamp > 0 and arrival - stamp >= 140_000_000
                msg, _ = received[imu]
                assert msg.header.frame_id == "imu760"
                assert abs(msg.linear_acceleration.z - 9.8) < 1e-6
                assert msg.angular_velocity.y < 0 and msg.orientation_covariance[0] == -1
                outputs = node.get_publisher_names_and_types_by_node("spc_sensor_capture", "/")
                assert {name for name, _ in outputs} - {"/rosout"} == set(topics)
                settings = termios.tcgetattr(rfd)
                assert settings[4:6] == [termios.B460800, termios.B460800]
                assert not settings[3] & (termios.ICANON | termios.ECHO)
                assert not select.select([wfd], [], [], 0)[0]
                if stop == "competing_writer":
                    node.create_publisher(Image, front, 1)
                    assert proc.wait(timeout=5) == 1
                    assert "Competing sensor publisher" in proc.stdout.read()
                    restart = subprocess.run([os.environ["CAPTURE_FIXTURE"]], env=env,
                                             pass_fds=(rfd,), capture_output=True, timeout=5)
                    assert restart.returncode == 1
                    assert b"Competing sensor publisher" in restart.stderr
                    assert b"negotiated" not in restart.stderr
                elif stop == "imu_silent":
                    assert proc.wait(timeout=6) == 1
                    assert "no valid sensor sample" in proc.stdout.read()
                else:
                    proc.send_signal(signal.SIGINT)
                    assert proc.wait(timeout=5) == 0
                assert termios.tcgetattr(rfd) == original_termios
                os.close(os.open(slave_name, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY))
            finally:
                if proc.poll() is None:
                    proc.kill()
    finally:
        os.close(rfd)
        os.close(wfd)
        node.destroy_node()
        rclpy.shutdown()
