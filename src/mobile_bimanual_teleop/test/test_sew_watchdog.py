"""Verify stale-target hold cancels a pending move at the core level."""
import pytest

from mobile_bimanual_control.core.controller import BimanualController
from mobile_bimanual_control.core.joints import ARM_JOINTS
from mobile_bimanual_control.core.models import (
    ControllerConfig, JointStateSnapshot, JointTarget,
)


def test_hold_measured_cancels_pending_motion():
    config = ControllerConfig(50.0, 0.1, 0.5, 0.25, 0.25)
    controller = BimanualController(config)
    measured = {name: 0.0 for name in ARM_JOINTS}
    controller.update_state(JointStateSnapshot(measured, {}, {}, 1.0))
    target = {name: 0.1 for name in ARM_JOINTS}
    assert controller.set_target(JointTarget(target), 1.01).accepted
    assert controller.step(1.02).command_positions != measured
    controller.hold_measured()
    assert controller.command_positions == measured
    assert controller.step(1.03).command_positions == measured
