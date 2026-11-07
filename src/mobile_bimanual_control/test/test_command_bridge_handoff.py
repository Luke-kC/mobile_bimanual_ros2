"""Exercise bridge handoffs without creating ROS nodes or moving hardware."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mobile_bimanual_control.core.controller import BimanualController
from mobile_bimanual_control.core.joints import ARM_JOINTS
from mobile_bimanual_control.core.models import (
    ControllerConfig,
    JointStateSnapshot,
    JointTarget,
)
from mobile_bimanual_control.ros.command_bridge_node import CommandBridgeNode


def positions(joint4):
    return {
        name: joint4 if name.endswith("joint4") else 0.0 for name in ARM_JOINTS
    }


@pytest.fixture
def bridge():
    controller = BimanualController(ControllerConfig(50.0, 0.1, 0.5, 0.25, 0.25))
    controller.update_state(
        JointStateSnapshot(positions(0.5), {}, {}, 1.0)
    )
    return SimpleNamespace(
        _controller=controller,
        _operating_mode="manipulation",
        _last_target_time=0.9,
        _target_timeout_sec=0.35,
        _external_command_allowed=True,
        _now_sec=lambda: 1.01,
        _publish_arm_commands=Mock(),
        _reject_target=Mock(),
        get_logger=Mock(),
    )


def test_closed_gate_tracks_measured_and_does_not_replay_old_target(bridge):
    assert bridge._controller.set_target(
        JointTarget(positions(0.7)), 1.01
    ).accepted
    CommandBridgeNode._mode_callback(bridge, String(data="no_motion"))
    assert bridge._last_target_time is None

    # The physical arm settles lower while the gate is closed.
    CommandBridgeNode._joint_state_callback(
        bridge,
        JointState(
            name=list(ARM_JOINTS), position=list(positions(0.3).values())
        ),
    )
    CommandBridgeNode._command_timer_callback(bridge)
    assert bridge._controller.command_positions == positions(0.3)

    CommandBridgeNode._mode_callback(bridge, String(data="manipulation"))
    CommandBridgeNode._command_timer_callback(bridge)
    assert bridge._publish_arm_commands.call_args.args[0] == positions(0.3)
    # Only a new request moves it, in the requested parking direction.
    assert bridge._controller.set_target(
        JointTarget(positions(0.24)), 1.01
    ).accepted
    CommandBridgeNode._command_timer_callback(bridge)
    assert bridge._controller.command_positions[
        "openarm_right_joint4"
    ] == pytest.approx(0.29)


@pytest.mark.parametrize("mode", ["", "no_motion", "height_adjust", "base_motion"])
def test_targets_rejected_while_gate_closed(bridge, mode):
    bridge._operating_mode = mode
    msg = JointTrajectory(
        joint_names=list(ARM_JOINTS),
        points=[JointTrajectoryPoint(positions=list(positions(0.6).values()))],
    )
    CommandBridgeNode._joint_target_callback(bridge, msg)
    bridge._reject_target.assert_called_once()
    assert bridge._controller.command_positions == positions(0.5)


def test_repeated_mode_publications_do_not_reset_live_motion(bridge):
    CommandBridgeNode._mode_callback(bridge, String(data="manipulation"))
    assert bridge._last_target_time == 0.9


def test_standalone_bridge_without_gate_keeps_accepting_targets(bridge):
    bridge._operating_mode = None
    CommandBridgeNode._joint_target_callback(
        bridge,
        JointTrajectory(
            joint_names=list(ARM_JOINTS),
            points=[JointTrajectoryPoint(positions=list(positions(0.6).values()))],
        ),
    )
    bridge._reject_target.assert_not_called()
    assert bridge._last_target_time == 1.01


def test_active_target_watchdog_still_cancels_pending_motion(bridge):
    bridge._last_target_time = 0.5
    assert bridge._controller.set_target(
        JointTarget(positions(0.7)), 1.01
    ).accepted
    CommandBridgeNode._command_timer_callback(bridge)
    assert bridge._last_target_time is None
    assert bridge._publish_arm_commands.call_args.args[0] == positions(0.5)


def test_stale_feedback_still_suspends_commands(bridge):
    bridge._now_sec = lambda: 2.0
    CommandBridgeNode._command_timer_callback(bridge)
    bridge._publish_arm_commands.assert_not_called()
