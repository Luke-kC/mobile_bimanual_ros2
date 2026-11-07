"""Transport and value-contract tests; runnable without ROS or the solver."""
import math
import pytest

from mobile_bimanual_teleop.core.sew_link import (
    arm_positions, both_arms, approach, decode, encode, gripper_opening,
)


def test_packet_roundtrip():
    packet = {"kind": "hello", "ready": {"right": [0.1]*7, "left": [0.2]*7}}
    assert decode(encode(packet))["ready"] == packet["ready"]


def test_malformed_and_nonfinite_rejected():
    with pytest.raises(ValueError):
        decode(b'{"v":2}')
    with pytest.raises(ValueError):
        decode(b'x' * 4097)
    with pytest.raises(ValueError):
        encode({"value": math.nan})
    with pytest.raises(ValueError):
        arm_positions([0.0] * 6)
    with pytest.raises(ValueError):
        arm_positions([0.0] * 6 + [math.inf])
    with pytest.raises(ValueError):
        arm_positions([0.0] * 6 + [True])
    with pytest.raises(ValueError):
        both_arms({"right": [0.0] * 7})


def test_joint_position_order_preserved():
    values = [float(i) for i in range(7)]
    assert arm_positions(values) == tuple(values)


def test_bounded_increment():
    assert approach(0.0, 2.0, 0.06) == pytest.approx(0.06)
    assert approach(0.1, -2.0, 0.06) == pytest.approx(0.04)
    assert approach(0.10, 0.12, 0.06) == pytest.approx(0.12)


def test_gripper_calibration_in_meters():
    assert gripper_opening(None) is None
    assert gripper_opening(0.0) == 0.0
    assert gripper_opening(0.034) == pytest.approx(0.024)
    assert gripper_opening(0.07) == pytest.approx(0.044)
    with pytest.raises(ValueError):
        gripper_opening(float('nan'))
