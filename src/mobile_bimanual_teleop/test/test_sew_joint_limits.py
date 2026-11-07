"""Snap solver roundoff, never real limit violations, at the ROS boundary."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from mobile_bimanual_control.core.joints import JOINT_LIMITS
from mobile_bimanual_teleop.core.sew_link import encode
from mobile_bimanual_teleop.ros.sew_bridge_node import (
    JOINT_LIMIT_ROUNDOFF_RAD,
    JOINT_NAMES,
    SewBridgeNode,
)


def pose(side, index, value):
    q = {arm: (0.0,) * 7 for arm in JOINT_NAMES}
    values = list(q[side])
    values[index] = value
    q[side] = tuple(values)
    return q


JOINTS = [
    (side, i, name)
    for side, names in JOINT_NAMES.items()
    for i, name in enumerate(names)
]


@pytest.mark.parametrize("side,index,joint", JOINTS)
@pytest.mark.parametrize("boundary", ["lower", "upper"])
def test_boundary_roundoff_is_snapped_without_mutating_input(
    side, index, joint, boundary
):
    lower, upper = JOINT_LIMITS[joint]
    bound = lower if boundary == "lower" else upper
    direction = -1 if boundary == "lower" else 1
    raw = bound + direction * JOINT_LIMIT_ROUNDOFF_RAD * 0.5
    q = pose(side, index, raw)
    validated = SewBridgeNode._validate_limits(q)
    assert validated[side][index] == bound
    assert q[side][index] == raw


@pytest.mark.parametrize("side,index,joint", JOINTS)
@pytest.mark.parametrize("boundary", ["lower", "upper"])
def test_real_limit_violations_still_abort(side, index, joint, boundary):
    lower, upper = JOINT_LIMITS[joint]
    bound = lower if boundary == "lower" else upper
    direction = -1 if boundary == "lower" else 1
    raw = bound + direction * JOINT_LIMIT_ROUNDOFF_RAD * 2
    with pytest.raises(ValueError) as error:
        SewBridgeNode._validate_limits(pose(side, index, raw))
    assert f"{joint}={raw!r}" in str(error.value)


@pytest.mark.parametrize("side,index,joint", JOINTS)
def test_in_range_values_are_unchanged(side, index, joint):
    lower, upper = JOINT_LIMITS[joint]
    q = pose(side, index, (lower + upper) / 2)
    assert SewBridgeNode._validate_limits(q) == q


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_values_are_not_snapped(value):
    with pytest.raises(ValueError):
        SewBridgeNode._validate_limits(pose("left", 3, value))


def packet_bridge(kind, value):
    peer = ("127.0.0.1", 18778)
    packet = {"kind": kind, "seq": 1}
    packet["ready" if kind == "hello" else "q"] = pose("left", 3, value)
    return SimpleNamespace(
        _socket=SimpleNamespace(
            recvfrom=Mock(side_effect=[(encode(packet), peer), BlockingIOError()])
        ),
        _peer=peer,
        _phase="tracking",
        _ready=None,
        _last_sequence=-1,
        _validate_limits=SewBridgeNode._validate_limits,
        _intent_pub=Mock(),
        _fail=Mock(),
        get_logger=Mock(),
    )


def test_ready_packet_uses_validated_boundary_value():
    bridge = packet_bridge("hello", -1e-8)
    SewBridgeNode._poll(bridge, 1.0)
    assert bridge._ready["left"][3] == 0.0
    bridge._fail.assert_not_called()


def test_target_is_snapped_but_recorded_intent_preserves_solver_output():
    bridge = packet_bridge("target", -1e-8)
    SewBridgeNode._poll(bridge, 1.0)
    assert bridge._latest_target["left"][3] == 0.0
    intent = bridge._intent_pub.publish.call_args.args[0]
    index = intent.joint_names.index("openarm_left_joint4")
    assert intent.points[0].positions[index] == -1e-8
    bridge._fail.assert_not_called()


def test_rejected_packet_reports_the_value_hidden_by_old_log_rounding():
    bridge = packet_bridge("target", -0.0001)
    SewBridgeNode._poll(bridge, 1.0)
    reason = bridge._fail.call_args.args[0]
    assert "openarm_left_joint4=-0.0001" in reason
    bridge._intent_pub.publish.assert_not_called()
