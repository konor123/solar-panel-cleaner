"""Local ROS service and state replay. No actuator or command publisher."""

import os
import uuid

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from spc_interfaces.msg import DriveCommand, SafetyState
from spc_interfaces.srv import ResetSafetyLatch, SetArmState

from .safety_gate import DriveCommandEnvelope
from .supervisor import CYCLE_NS


class SafetyReplay(Node):
    """A fixture supplies observation time, independent of DDS transport jitter."""

    def __init__(self, supervisor, next_sample):
        if os.getenv("ROS_LOCALHOST_ONLY") != "1" or os.getenv("ROS_DOMAIN_ID") != "87":
            raise RuntimeError("local replay domain required")
        super().__init__(
            "safety",
            namespace="/replay_" + uuid.uuid4().hex,
            use_global_arguments=False,
            start_parameter_services=False,
        )
        self.supervisor = supervisor
        self.next_sample = next_sample
        self.now = 0
        self.pending = []
        self.state_pub = self.create_publisher(
            SafetyState,
            "safety_state",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(SetArmState, "set_arm_state", self._arm)
        self.create_service(ResetSafetyLatch, "reset_safety_latch", self._reset)
        for owner in ("control", "docking"):
            self.create_subscription(
                DriveCommand,
                owner + "/candidate",
                lambda msg, sender=owner: self._queue(sender, msg),
                1,
            )
        self.timer = self.create_timer(CYCLE_NS / 1e9, self.cycle)

    def _queue(self, sender, msg):
        sources = {
            DriveCommand.SOURCE_CONTROL: "control",
            DriveCommand.SOURCE_DOCKING: "docking",
            DriveCommand.SOURCE_SAFETY_STOP: "safety_stop",
        }
        if len(self.pending) < 2:
            self.pending.append(
                (
                    sender,
                    DriveCommandEnvelope(
                        msg.session_id,
                        msg.seq,
                        msg.stamp_monotonic_ns,
                        msg.ttl_ms,
                        sources.get(msg.source, "unknown"),
                        msg.linear_x_mps,
                        msg.angular_z_rps,
                        msg.left_code,
                        msg.right_code,
                        msg.roller_enable,
                        msg.emergency_stop,
                    ),
                )
            )

    def cycle(self):
        self.now, observation = self.next_sample()
        self.supervisor.tick(self.now, observation, self.pending)
        self.pending.clear()
        self._report()

    def _report(self):
        gate = self.supervisor.gate
        msg = SafetyState(
            mode=SafetyState.MODE_SHADOW,
            state=int(gate.state),
            is_live_snapshot=False,
            session_id=gate.session_id,
            first_fault_code=gate.first_fault_code,
            first_fault_reason=gate.first_fault_reason,
            monotonic_ns=self.now,
        )
        msg.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(msg)

    def _arm(self, request, response):
        response.accepted = not (request.arm and self.pending) and self.supervisor.request_arm(
            self.now, request.session_id, request.arm, request.operator_confirmed
        )
        if response.accepted:
            self.pending.clear()
        return self._respond(response, response.accepted)

    def _reset(self, request, response):
        response.reset = not self.pending and self.supervisor.reset(
            self.now, request.session_id, request.fault_cleared, request.operator_confirmed
        )
        return self._respond(response, response.reset)

    def _respond(self, response, accepted):
        gate = self.supervisor.gate
        response.resulting_state = int(gate.state)
        response.message = gate.first_fault_reason or ("ACCEPTED" if accepted else "REJECTED")
        self._report()
        return response
