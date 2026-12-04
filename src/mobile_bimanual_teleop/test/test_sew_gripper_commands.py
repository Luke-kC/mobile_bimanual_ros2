"""Check gripper publication/fault handling without creating ROS nodes."""

from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from std_msgs.msg import String

from mobile_bimanual_teleop.core.gripper_ramp import (
    GripperRamp,
    GripperRampConfig,
)
from mobile_bimanual_teleop.ros.sew_bridge_node import SewBridgeNode


@pytest.fixture
def bridge(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(
        "mobile_bimanual_teleop.ros.sew_bridge_node.time.monotonic",
        lambda: clock[0],
    )
    node = SimpleNamespace(
        _phase="tracking", _mode="manipulation", _reason="",
        _latest_target={"left": (0.0,) * 7, "right": (0.0,) * 7},
        _latest_gripper={"left": 0.04, "right": 0.04},
        _measured={
            "openarm_left_finger_joint1": 0.004,
            "openarm_right_finger_joint1": 0.005,
        },
        _gripper_feedback_stamps={"left": clock[0], "right": clock[0]},
        _gripper_ramps={
            side: GripperRamp(GripperRampConfig()) for side in ("left", "right")
        },
        _gripper_pubs={side: Mock() for side in ("left", "right")},
        _feedback_timeout=0.25, _target_timeout=0.4,
        _last_target=clock[0], _got_target=True, _teleop_step=0.10,
        _mode_client=Mock(), get_logger=Mock(),
        _poll=Mock(), _fresh=Mock(return_value=True),
        _send_state=Mock(), _publish_arm_target=Mock(),
    )
    node._fail = MethodType(SewBridgeNode._fail, node)
    node._publish_grippers = MethodType(SewBridgeNode._publish_grippers, node)
    return node, clock


def test_published_targets_advance_while_feedback_is_stationary(bridge):
    node, clock = bridge
    for offset in (0, 0.02, 0.04):
        clock[0] = 10 + offset
        assert node._publish_grippers()
    goals = [call.args[0].points[0].positions[0]
             for call in node._gripper_pubs["left"].publish.call_args_list]
    assert goals == pytest.approx([0.004, 0.006, 0.008])
    msg = node._gripper_pubs["left"].publish.call_args.args[0]
    assert msg.joint_names == ["openarm_left_finger_joint1"]
    assert msg.points[0].time_from_start.sec == 0
    assert msg.points[0].time_from_start.nanosec == 0
    assert msg.header.stamp.sec == 0
    assert msg.header.stamp.nanosec == 0


@pytest.mark.parametrize("invalid", ["missing", "stale", "nonfinite", "range"])
def test_bad_feedback_faults_without_a_partial_gripper_batch(bridge, invalid):
    node, clock = bridge
    if invalid == "missing":
        del node._measured["openarm_right_finger_joint1"]
    elif invalid == "stale":
        node._gripper_feedback_stamps["right"] = clock[0] - 0.3
    elif invalid == "nonfinite":
        node._measured["openarm_right_finger_joint1"] = float("nan")
    else:
        node._measured["openarm_right_finger_joint1"] = 0.045
    SewBridgeNode._tick(node)
    assert node._phase == "fault"
    for pub in node._gripper_pubs.values():
        pub.publish.assert_not_called()
    node._publish_arm_target.assert_not_called()
    request = node._mode_client.call_async.call_args.args[0]
    assert request.mode == "no_motion"
    assert all(ramp.command is None for ramp in node._gripper_ramps.values())


def test_stationary_gripper_keeps_receiving_setpoints_without_aborting_arms(bridge):
    node, clock = bridge
    for tick in range(150):
        clock[0] = 10 + tick * 0.02
        node._last_target = clock[0]
        node._gripper_feedback_stamps = dict.fromkeys(("left", "right"), clock[0])
        SewBridgeNode._tick(node)
    assert node._phase == "tracking"
    assert node._publish_arm_target.call_count == 150
    node._mode_client.call_async.assert_not_called()
    for pub in node._gripper_pubs.values():
        assert pub.publish.call_count == 150
        assert abs(
            pub.publish.call_args.args[0].points[0].positions[0] - 0.04
        ) <= 0.003 + 1e-9


def test_mode_exit_discards_the_previous_gripper_ramp(bridge):
    node, clock = bridge
    node._publish_grippers()
    clock[0] += 0.02
    node._publish_grippers()
    SewBridgeNode._mode_cb(node, String(data="no_motion"))
    assert all(ramp.command is None for ramp in node._gripper_ramps.values())
    node._measured["openarm_left_finger_joint1"] = 0.003
    SewBridgeNode._mode_cb(node, String(data="manipulation"))
    node._publish_grippers()
    msg = node._gripper_pubs["left"].publish.call_args.args[0]
    assert msg.points[0].positions[0] == 0.003


def test_missing_hand_value_clears_only_that_hands_ramp(bridge):
    node, clock = bridge
    node._publish_grippers()
    node._latest_gripper["left"] = None
    node._gripper_pubs["left"].publish.reset_mock()
    clock[0] += 0.02
    assert node._publish_grippers()
    assert node._gripper_ramps["left"].command is None
    node._gripper_pubs["left"].publish.assert_not_called()
