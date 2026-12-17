"""Exercise the sensor auditor with an isolated three-topic SQLite bag."""

from pathlib import Path
from tempfile import TemporaryDirectory

import rosbag2_py as bag
from rclpy.serialization import serialize_message
from sensor_audit import EXPECTED, NS, build_report, read_bag
from sensor_msgs.msg import Image, Imu


def write_bag(path):
    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(uri=str(path), storage_id="sqlite3"), bag.ConverterOptions("cdr", "cdr")
    )
    for topic, (kind, _) in EXPECTED.items():
        writer.create_topic(bag.TopicMetadata(name=topic, type=kind, serialization_format="cdr"))
    for i in range(101):
        for topic, (_, frame) in EXPECTED.items():
            if frame == "imu760":
                message = Imu()
            elif i % 10 == 0:
                message = Image(width=1, height=1, step=1, encoding="mono8", data=bytes([1]))
            else:
                continue
            stamp = NS + i * NS // 100
            message.header.frame_id = frame
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, NS)
            writer.write(topic, serialize_message(message), stamp + 1000)


def main():
    with TemporaryDirectory() as directory:
        path = Path(directory) / "recording"
        write_bag(path)
        audits, types = read_bag(str(path))
        report = build_report(audits, bag_types=types)
        if not report["ok"]:
            raise RuntimeError(report)
        for topic, stats in report["topics"].items():
            hz = 100 if topic == "/imu/data" else 10
            if (
                stats["count"] != hz + 1
                or stats["header_rate_hz"] != hz
                or stats["receive_rate_hz"] != hz
                or stats["worst_gap_s"] != 1 / hz
            ):
                raise RuntimeError(stats)
            print(topic, stats["count"], hz, stats["worst_gap_s"])


if __name__ == "__main__":
    main()
