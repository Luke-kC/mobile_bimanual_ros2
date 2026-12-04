"""Validate immediate gripper setpoints without creating ROS nodes."""

import time
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mobile_bimanual_control.core.operating_modes import (
    OperatingMode,
    OperatingModeController,
)
from mobile_bimanual_control.ros.command_gate_node import (
    LEFT_JOINTS,
    RIGHT_JOINTS,
    CommandGateNode,
)


@pytest.fixture
def gate():
    node = SimpleNamespace(
        _controller=OperatingModeController(), _transitioning=False,
        _gripper_pubs={side: Mock() for side in ("left", "right")},
        _left_pub=Mock(), _right_pub=Mock(),
        _joint_stamp=time.monotonic(), _joint_timeout=0.5,
        _joint_positions={
            **dict.fromkeys(LEFT_JOINTS + RIGHT_JOINTS, 0.0),
            "openarm_left_finger_joint1": 0.004,
            "openarm_right_finger_joint1": 0.005,
        },
    )
    node._controller.set_mode(OperatingMode.MANIPULATION)
    node._allowed = MethodType(CommandGateNode._allowed, node)
    return node


def command(side, position=0.01, duration_ns=0):
    return JointTrajectory(
        joint_names=[f"openarm_{side}_finger_joint1"],
        points=[JointTrajectoryPoint(
            positions=[position],
            time_from_start=Duration(nanosec=duration_ns),
        )],
    )


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("duration_ns", [0, 100_000_000, 250_000_000])
def test_immediate_and_existing_short_commands_are_forwarded(
    gate, side, duration_ns,
):
    msg = command(side, duration_ns=duration_ns)
    CommandGateNode._on_gripper(gate, side, msg)
    gate._gripper_pubs[side].publish.assert_called_once_with(msg)


@pytest.mark.parametrize("mode", [
    OperatingMode.NO_MOTION, OperatingMode.BASE_MOTION,
    OperatingMode.HEIGHT_ADJUST,
])
def test_immediate_commands_do_not_bypass_mode_authorization(gate, mode):
    gate._controller.set_mode(mode)
    CommandGateNode._on_gripper(gate, "left", command("left"))
    gate._gripper_pubs["left"].publish.assert_not_called()


def test_immediate_commands_are_blocked_during_transition(gate):
    gate._transitioning = True
    CommandGateNode._on_gripper(gate, "left", command("left"))
    gate._gripper_pubs["left"].publish.assert_not_called()


@pytest.mark.parametrize("position", [-0.001, 0.045, float("inf"), float("nan")])
def test_invalid_positions_remain_rejected(gate, position):
    CommandGateNode._on_gripper(gate, "left", command("left", position))
    gate._gripper_pubs["left"].publish.assert_not_called()


def test_negative_duration_and_long_trajectories_remain_rejected(gate):
    msg = command("left")
    msg.points[0].time_from_start = Duration(sec=-1, nanosec=999_000_000)
    CommandGateNode._on_gripper(gate, "left", msg)
    CommandGateNode._on_gripper(
        gate, "left", command("left", duration_ns=300_000_000)
    )
    gate._gripper_pubs["left"].publish.assert_not_called()


def test_wrong_joint_and_multi_point_commands_remain_rejected(gate):
    CommandGateNode._on_gripper(gate, "left", command("right"))
    msg = command("left")
    msg.points.append(JointTrajectoryPoint(positions=[0.02]))
    CommandGateNode._on_gripper(gate, "left", msg)
    gate._gripper_pubs["left"].publish.assert_not_called()


def test_mode_exit_publishes_immediate_measured_gripper_holds(gate):
    success, _ = CommandGateNode._hold_arms(gate)
    assert success
    for side in ("left", "right"):
        msg = gate._gripper_pubs[side].publish.call_args.args[0]
        assert msg.joint_names == [f"openarm_{side}_finger_joint1"]
        assert list(msg.points[0].positions) == [
            gate._joint_positions[f"openarm_{side}_finger_joint1"]
        ]
        assert msg.points[0].time_from_start == Duration()


def test_stale_feedback_cannot_generate_a_hold(gate):
    gate._joint_stamp -= 1.0
    success, _ = CommandGateNode._hold_arms(gate)
    assert not success
    for pub in gate._gripper_pubs.values():
        pub.publish.assert_not_called()
