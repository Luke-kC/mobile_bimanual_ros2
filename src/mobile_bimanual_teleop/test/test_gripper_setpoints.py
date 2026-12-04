"""Simple gripper setpoint/rate/deadband tests; no ROS or hardware access."""

import math

import pytest

from mobile_bimanual_teleop.core.gripper_ramp import (
    GripperFault,
    GripperRamp,
    GripperRampConfig,
)


def test_commands_advance_without_measured_motion_or_a_4mm_cap():
    ramp = GripperRamp(GripperRampConfig())
    commands = [ramp.step(0.04, 0.004, t) for t in (0, 0.02, 0.04, 0.06)]
    assert commands == pytest.approx([0.004, 0.006, 0.008, 0.010])


def test_fast_callbacks_scale_down_and_delayed_callbacks_do_not_catch_up():
    ramp = GripperRamp(GripperRampConfig())
    assert ramp.step(0.04, 0.01, 0) == 0.01
    assert ramp.step(0.04, 0.01, 0) == 0.01
    assert ramp.step(0.04, 0.01, 0.005) == pytest.approx(0.0105)
    assert ramp.step(0.04, 0.01, 0.01) == pytest.approx(0.011)
    assert ramp.step(0.04, 0.01, 10) == pytest.approx(0.013)


@pytest.mark.parametrize("target,measured", [(0.0, 0.02), (0.044, 0.01)])
def test_object_contact_or_stationary_feedback_does_not_abort(target, measured):
    ramp = GripperRamp(GripperRampConfig())
    last = measured
    for tick in range(1000):
        command = ramp.step(target, measured, tick * 0.02)
        assert 0 <= command <= 0.044
        assert abs(command - last) <= 0.002 + 1e-9
        last = command
    assert abs(command - target) <= 0.003 + 1e-9
    assert abs(command - measured) > 0.004
    held = command
    assert ramp.step(target, measured, 1000) == held


def test_opening_releases_a_position_hold_without_resetting_the_session():
    ramp = GripperRamp(GripperRampConfig())
    for tick in range(100):
        closing = ramp.step(0.0, 0.02, tick * 0.02)
    opening = ramp.step(0.044, 0.02, 2.0)
    assert opening == pytest.approx(closing + 0.002)
    for tick in range(101, 200):
        opening = ramp.step(0.044, 0.02, tick * 0.02)
    assert abs(opening - 0.044) <= 0.003 + 1e-9


@pytest.mark.parametrize("target,measured", [
    (0.044, 0.0425), (0.044, 0.041), (0.0, 0.0029),
])
def test_3mm_deadband_holds_the_last_command_not_contact_feedback(
    target, measured,
):
    ramp = GripperRamp(GripperRampConfig())
    assert ramp.step(target, measured, 0) == measured
    # Later feedback changes must not rebase/release the held setpoint.
    assert ramp.step(target, 0.02, 5) == measured


def test_small_hand_target_changes_do_not_chatter_but_larger_ones_move():
    ramp = GripperRamp(GripperRampConfig())
    ramp.step(0.02, 0.02, 0)
    assert ramp.step(0.0229, 0.02, 0.02) == 0.02
    assert ramp.step(0.0171, 0.02, 0.04) == 0.02
    assert ramp.step(0.024, 0.02, 0.06) == pytest.approx(0.022)


def test_zero_tolerance_can_reach_the_exact_target():
    ramp = GripperRamp(GripperRampConfig(goal_tolerance_m=0.0))
    for tick in range(100):
        command = ramp.step(0.044, 0.01, tick * 0.02)
    assert command == 0.044


def test_mode_reset_seeds_from_new_feedback_without_replaying_old_commands():
    ramp = GripperRamp(GripperRampConfig())
    ramp.step(0.04, 0.01, 0)
    ramp.step(0.04, 0.01, 0.02)
    ramp.reset()
    assert ramp.step(0.0, 0.005, 1.0) == 0.005


def test_feedback_movement_does_not_trigger_a_tracking_error_fault():
    ramp = GripperRamp(GripperRampConfig())
    ramp.step(0.04, 0.01, 0)
    assert ramp.step(0.04, 0.03, 0.02) == pytest.approx(0.012)


@pytest.mark.parametrize("target,measured", [
    (-0.001, 0.01), (0.045, 0.01), (0.01, -0.001), (0.01, 0.045),
    (math.nan, 0.01), (0.01, math.inf),
])
def test_invalid_positions_remain_rejected(target, measured):
    with pytest.raises(GripperFault):
        GripperRamp(GripperRampConfig()).step(target, measured, 0)


def test_invalid_or_backwards_clock_is_rejected():
    ramp = GripperRamp(GripperRampConfig())
    with pytest.raises(GripperFault):
        ramp.step(0.04, 0.01, math.nan)
    ramp.step(0.04, 0.01, 1)
    with pytest.raises(GripperFault):
        ramp.step(0.04, 0.01, 0)


@pytest.mark.parametrize("kwargs", [
    {"max_step_m": 0.003}, {"max_step_m": 0}, {"max_step_m": math.inf},
    {"goal_tolerance_m": -0.001}, {"goal_tolerance_m": 0.044},
    {"goal_tolerance_m": math.nan},
])
def test_invalid_configuration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        GripperRampConfig(**kwargs)
