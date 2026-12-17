import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from spc_safety.replay_node import SafetyReplay
from spc_safety.supervisor import CYCLE_NS, Envelope, Observation, Supervisor

from spc_interfaces.msg import DriveCommand, SafetyState
from spc_interfaces.srv import ResetSafetyLatch, SetArmState
from spc_safety import P0Flags, RunMode, SafetyGate, TofChannelConfig, TofReading


def test_services_and_first_fault_in_isolated_domain():
    ranges = {"tof2_left": 76, "tof3_right": 119, "tof4_front": 98}
    windows = {k: TofChannelConfig(k, v - 20, v + 20) for k, v in ranges.items()}
    flags = P0Flags(True, True, True, True, derived_tof_deadline_ms=100.0)
    gate = SafetyGate(RunMode.AUTONOMY, 72, flags, windows)
    supervisor = Supervisor(gate, Envelope((0.0, 0.0, 3.0, 2.0), 0.3, 0.3))
    seq = 0

    def sample():
        nonlocal seq
        seq += 1
        t = seq * CYCLE_NS
        readings = {k: TofReading(v, t, seq) for k, v in ranges.items()}
        return t, Observation(
            t, True, True, True, False, t, True, 1.0, 1.0, 0.01, 0.01, t, readings
        )

    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    node = SafetyReplay(supervisor, sample)
    peer = rclpy.create_node("test_client", namespace=node.get_namespace())
    executor.add_node(node)
    executor.add_node(peer)
    states = []
    peer.create_subscription(
        SafetyState,
        "safety_state",
        states.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    arm = peer.create_client(SetArmState, "set_arm_state")
    reset = peer.create_client(ResetSafetyLatch, "reset_safety_latch")
    source = peer.create_publisher(DriveCommand, "control/candidate", 1)

    def until(condition):
        deadline = time.monotonic() + 8
        while not condition():
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=0.02)

    def call(client, request):
        task = client.call_async(request)
        until(task.done)
        return task.result()

    try:
        until(lambda: states and gate.consecutive_tof_sets >= 3 and source.get_subscription_count())
        node.timer.cancel()
        assert node.timer.timer_period_ns == CYCLE_NS
        assert arm.wait_for_service(3.0) and reset.wait_for_service(3.0)
        for session, accepted in [(71, False), (72, True)]:
            req = SetArmState.Request(session_id=session, arm=True, operator_confirmed=True)
            assert call(arm, req).accepted is accepted
        source.publish(
            DriveCommand(
                session_id=71,
                seq=1,
                source=DriveCommand.SOURCE_CONTROL,
                stamp_monotonic_ns=node.now,
                ttl_ms=100,
            )
        )
        until(lambda: node.pending)
        node.cycle()
        until(lambda: states[-1].state == SafetyState.STATE_FAULT_LATCHED)
        assert states[-1].first_fault_reason == "SESSION_MISMATCH"
        node.cycle()
        assert not call(arm, SetArmState.Request(session_id=72, operator_confirmed=True)).accepted
        for confirmed in (False, True):
            req = ResetSafetyLatch.Request(
                session_id=72, fault_cleared=True, operator_confirmed=confirmed
            )
            assert call(reset, req).reset is confirmed
        until(lambda: states[-1].session_id == 73)
        assert states[-1].state == SafetyState.STATE_DISARMED
        assert not call(
            arm, SetArmState.Request(session_id=73, arm=True, operator_confirmed=True)
        ).accepted
        assert all(
            not (s.motion_allowed or s.roller_allowed or s.reverse_allowed or s.is_live_snapshot)
            for s in states
        )
        outputs = node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
        assert all(kind != ["spc_interfaces/msg/DriveCommand"] for _, kind in outputs)
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()
