"""Parking must command and verify both grippers without real ROS nodes."""

from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from sensor_msgs.msg import JointState

from mobile_bimanual_control.core.joints import ARM_JOINTS
from mobile_bimanual_control.ros.park_robot_node import GRIPPER_JOINTS, ParkRobot


@pytest.fixture
def robot(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(
        "mobile_bimanual_control.ros.park_robot_node.time.monotonic",
        lambda: clock[0],
    )
    node = SimpleNamespace(
        measured={**dict.fromkeys(ARM_JOINTS, 0.0),
                  **dict.fromkeys(GRIPPER_JOINTS.values(), 0.04)},
        velocities=dict.fromkeys(ARM_JOINTS, 0.0), measured_at=clock[0],
        commanded=dict.fromkeys(ARM_JOINTS, 0.0),
        commands_at=dict.fromkeys(("left", "right"), clock[0]),
        mode="manipulation", mode_at=clock[0],
        supervisor_ok=True, supervisor_at=clock[0],
        gripper_commands={}, gripper_last_at=None,
        gripper_pubs={side: Mock() for side in GRIPPER_JOINTS},
        targets=Mock(), get_logger=Mock(),
        wait_for_exclusive_control=Mock(),
    )
    node.close_grippers = MethodType(ParkRobot.close_grippers, node)
    node.grippers_closed = MethodType(ParkRobot.grippers_closed, node)
    node.feedback_fresh = MethodType(ParkRobot.feedback_fresh, node)
    return node, clock


def test_closing_uses_immediate_position_ramp_at_existing_speed(robot):
    node, clock = robot
    for dt in (0, 0.005, 0.01, 0.02):
        clock[0] = 10 + dt
        node.close_grippers(clock[0])
    left = node.gripper_pubs["left"].publish.call_args_list
    assert [c.args[0].points[0].positions[0] for c in left] == pytest.approx(
        [0.04, 0.0395, 0.039, 0.038]
    )
    for side, pub in node.gripper_pubs.items():
        msg = pub.publish.call_args.args[0]
        assert msg.joint_names == [GRIPPER_JOINTS[side]]
        assert msg.points[0].time_from_start.sec == 0
        assert msg.points[0].time_from_start.nanosec == 0


def test_delayed_callback_does_not_jump_or_rebase_on_stationary_feedback(robot):
    node, clock = robot
    node.close_grippers(clock[0])
    clock[0] += 1
    node.close_grippers(clock[0])
    assert node.gripper_commands[GRIPPER_JOINTS["left"]] == pytest.approx(0.038)
    clock[0] += 0.02
    node.close_grippers(clock[0])
    assert node.gripper_commands[GRIPPER_JOINTS["left"]] == pytest.approx(0.036)


def test_zero_command_alone_does_not_count_as_verified_closure(robot):
    node, _ = robot
    node.gripper_commands = dict.fromkeys(GRIPPER_JOINTS.values(), 0.0)
    assert not node.grippers_closed()
    node.measured.update(dict.fromkeys(GRIPPER_JOINTS.values(), 0.0029))
    assert node.grippers_closed()


@pytest.mark.parametrize("opening,closed", [
    (0.0045, True), (0.005, True), (0.0051, False),
])
def test_parking_accepts_5mm_gripper_closure_tolerance(robot, opening, closed):
    node, _ = robot
    node.gripper_commands = dict.fromkeys(GRIPPER_JOINTS.values(), 0.0)
    node.measured.update(dict.fromkeys(GRIPPER_JOINTS.values(), opening))
    assert node.grippers_closed() is closed


@pytest.mark.parametrize("value", [None, float("nan"), -0.001, 0.045])
def test_bad_gripper_feedback_prevents_parking_and_partial_commands(robot, value):
    node, clock = robot
    joint = GRIPPER_JOINTS["right"]
    if value is None:
        del node.measured[joint]
    else:
        node.measured[joint] = value
    assert not node.feedback_fresh()
    with pytest.raises(RuntimeError, match="Gripper feedback"):
        node.close_grippers(clock[0])
    for pub in node.gripper_pubs.values():
        pub.publish.assert_not_called()


def test_joint_callback_preserves_gripper_feedback_and_removes_missing_values(robot):
    node, _ = robot
    names = list(ARM_JOINTS) + list(GRIPPER_JOINTS.values())
    ParkRobot.on_joints(node, JointState(name=names, position=[0.0] * 16))
    assert all(j in node.measured for j in GRIPPER_JOINTS.values())
    ParkRobot.on_joints(node, JointState(name=list(ARM_JOINTS), position=[0.0] * 14))
    assert not node.feedback_fresh()


def test_parking_refuses_a_competing_gripper_publisher(robot):
    node, _ = robot
    owner = SimpleNamespace(node_name="park_robot")
    competitor = SimpleNamespace(node_name="other_gripper_commander")
    node.get_name = lambda: "park_robot"
    node.get_publishers_info_by_topic = lambda topic: (
        [owner, competitor] if "left_gripper_controller" in topic else [owner]
    )

    def spin_until(predicate, timeout, description):
        if not predicate():
            raise RuntimeError(description)

    node.spin_until = spin_until
    with pytest.raises(RuntimeError, match="exclusive arm/gripper"):
        ParkRobot.wait_for_exclusive_control(node)


@pytest.mark.parametrize("blocked", [False, True])
def test_park_requires_gripper_closure_and_rate_limits_publications(
    robot, monkeypatch, blocked,
):
    node, clock = robot
    published_at = []
    published_positions = []
    node.commanded.update(zip(ARM_JOINTS, (0.06, -0.06, 0.002)))
    node.measured.update(node.commanded)

    def follow_arm_target(msg):
        published_at.append(clock[0])
        positions = list(msg.points[0].positions)
        published_positions.append(positions)
        node.commanded.update(zip(msg.joint_names, positions))
        node.measured.update(node.commanded)

    node.targets.publish.side_effect = follow_arm_target

    def change_mode(mode):
        node.mode, node.mode_at = mode, clock[0]

    node.change_mode = change_mode
    node.spin_until = lambda predicate, *_: predicate() or pytest.fail("Not ready")

    def feedback_tick(*args, **kwargs):
        clock[0] += 0.001  # Feedback arrives much faster than command rate.
        if not blocked:
            node.measured.update(node.gripper_commands)
        node.measured_at = node.mode_at = node.supervisor_at = clock[0]
        node.commands_at = dict.fromkeys(("left", "right"), clock[0])

    monkeypatch.setattr(
        "mobile_bimanual_control.ros.park_robot_node.rclpy.spin_once", feedback_tick
    )
    monkeypatch.setattr(
        "mobile_bimanual_control.ros.park_robot_node.rclpy.ok", lambda: True
    )
    if blocked:
        with pytest.raises(RuntimeError, match="grippers closed"):
            ParkRobot.park(node, timeout=5)
        assert not node.grippers_closed()
    else:
        ParkRobot.park(node, timeout=5)
        assert node.grippers_closed()
    assert all(b - a >= 0.02 - 1e-9
               for a, b in zip(published_at, published_at[1:]))
    assert published_positions[0][:3] == pytest.approx([0.055, -0.055, 0.0])
    assert all(
        abs(next_position - previous_position) <= 0.005 + 1e-9
        for previous, current in zip(published_positions, published_positions[1:])
        for previous_position, next_position in zip(previous, current)
    )
