"""Replay synthetic panel-aligned frames through vision and localization offline."""

from dataclasses import asdict, dataclass
import json
from pathlib import Path
import tempfile

import numpy as np

from spc_localization.ekf import PanelEKF
from spc_localization.integrity_gate import EkfState, compute_axis_error_bound_m
from spc_localization.vo import phase_shift_px, vo_anomaly
from spc_vision.grid import grid_features
from spc_vision.masks import valid_mask

PERIOD_NS = 100_000_000
DELAY_NS = 30_000_000
SCALE = .001
PITCH = .16
SPEED = .10
TOPIC = "/fixture/front_ipm"
FAULT_FRAME = 4
FRAMES = 19


def sequence():
    """Constant speed along +X, starting at a known panel landmark."""
    rng = np.random.default_rng(320)
    world = rng.integers(30, 100, size=(360, 480 + 10 * FRAMES), dtype=np.uint8)
    for column in range(38, world.shape[1], 160):
        world[:, column:column + 5] = 220
    for row in (58, 218):
        world[row:row + 5, :] = 220
    for i in range(FRAMES):
        yield i * PERIOD_NS, world[:, i * 10:i * 10 + 480].copy()


def bag_round_trip(path):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import Image

    options = bag.StorageOptions(uri=str(path), storage_id="sqlite3")
    converter = bag.ConverterOptions("cdr", "cdr")
    writer = bag.SequentialWriter()
    writer.open(options, converter)
    writer.create_topic(bag.TopicMetadata(
        name=TOPIC, type="sensor_msgs/msg/Image", serialization_format="cdr"))
    for stamp, gray in sequence():
        msg = Image(height=gray.shape[0], width=gray.shape[1], encoding="mono8",
                    step=gray.shape[1], data=gray.tobytes())
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        writer.write(TOPIC, serialize_message(msg), stamp + DELAY_NS)
    del writer

    reader = bag.SequentialReader()
    reader.open(options, converter)
    while reader.has_next():
        topic, data, arrival = reader.read_next()
        msg = deserialize_message(data, Image)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (topic != TOPIC or arrival != stamp + DELAY_NS or msg.encoding != "mono8"
                or msg.step != msg.width):
            raise ValueError("unexpected fixture record")
        yield stamp, np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)


@dataclass(frozen=True)
class Result:
    accepted: int
    first_alarm: str | None
    alarm_frame: int | None
    silent_misindices: int
    peak_error_mm: float


def _nearest(phase, origin, prediction):
    offset = origin - phase
    return offset + PITCH * round((prediction - offset) / PITCH)


def replay(frames, fault):
    ekf = PanelEKF(0, EkfState(0, 0, 0, 0, 0), initial_variances=[.001] * 5,
                   process_variances_per_s=[.00001] * 5, pose_variances=[.0001] * 3,
                   history_ns=1_000_000_000)
    accepted = silent = 0
    first_alarm = alarm_frame = None
    peak = 0.
    last_fix = 0
    previous = previous_mask = None
    for i, (stamp, image) in enumerate(frames):
        if stamp != i * PERIOD_NS:
            raise ValueError("nonuniform fixture clock")
        if fault == "loss" and FAULT_FRAME <= i < FAULT_FRAME + 5:
            continue
        if i == FAULT_FRAME:
            if fault == "glare":
                image = np.full_like(image, 255)
            elif fault == "stall":
                image = previous
        mask = valid_mask(image, vibration_px=2)
        if i == 0:
            previous, previous_mask = image, mask
            continue

        dt = (stamp - last_fix) / 1e9
        bound = compute_axis_error_bound_m(.005, .005, .002, .15, dt, .005)
        ekf.advance(stamp, SPEED, 0)
        prediction = ekf.state
        x, y = grid_features(image, mask, width_m=image.shape[1] * SCALE, line_threshold=180)
        unique = x.phase_m is not None and y.phase_m is not None
        pose = None
        if unique:
            px = _nearest(x.phase_m, .040, prediction.x)
            py = _nearest(y.phase_m, .060, prediction.y)
            # A whole-cell indexing fault leaves the periodic image phase unchanged.
            if i == FAULT_FRAME:
                px += {"x+": PITCH, "x-": -PITCH}.get(fault, 0.)
                py += {"y+": PITCH, "y-": -PITCH}.get(fault, 0.)
            pose = px, py, 0.
        shift = phase_shift_px(previous, image, previous_mask & mask)
        anomaly = vo_anomaly(shift, (-SPEED * dt / SCALE, 0), 2)
        ekf.advance(stamp + DELAY_NS, SPEED, 0)
        verdict = ekf.observe(stamp, pose, bounds_xy_m=(bound, bound),
                              candidate_count=int(unique), vo_anomaly=anomaly)
        if not verdict.gate_ok:
            if first_alarm is None:
                first_alarm, alarm_frame = verdict.reason, i
        else:
            accepted += 1
            last_fix = stamp
            truth = stamp * SPEED / 1e9
            error = max(abs(pose[0] - truth), abs(pose[1]),
                        abs(ekf.state.x - truth - SPEED * DELAY_NS / 1e9), abs(ekf.state.y))
            silent += int(error >= PITCH / 2)
            peak = max(peak, float(error * 1000))
        previous, previous_mask = image, mask
    return Result(accepted, first_alarm, alarm_frame, silent, peak)


CASES = {
    "clean": None, "x+": "ERROR_BOUND_EXCEEDED", "x-": "ERROR_BOUND_EXCEEDED",
    "y+": "ERROR_BOUND_EXCEEDED", "y-": "ERROR_BOUND_EXCEEDED",
    "glare": "AMBIGUOUS_OR_MISSING_CANDIDATE", "loss": "ERROR_BOUND_EXCEEDED",
    "stall": "VO_ANOMALY",
}


def main():
    with tempfile.TemporaryDirectory() as tmp:
        frames = list(bag_round_trip(Path(tmp) / "fixture"))
    if len(frames) != FRAMES:
        raise ValueError("incomplete rosbag")
    passed = True
    for fault, reason in CASES.items():
        result = replay(frames, fault)
        print(json.dumps({"case": fault, **asdict(result)}, allow_nan=False))
        expected = None if fault == "clean" else FAULT_FRAME + (5 if fault == "loss" else 0)
        passed &= (result.first_alarm == reason and result.alarm_frame == expected
                   and result.accepted == (FRAMES - 1 if expected is None else FAULT_FRAME - 1)
                   and result.silent_misindices == 0 and result.peak_error_mm <= 1.)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
