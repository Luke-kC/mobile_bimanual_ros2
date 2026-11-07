"""Ready keepalives must not hide worker loss or a stale tracked target."""

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from mobile_bimanual_teleop.ros.sew_bridge_node import SewBridgeNode


@pytest.fixture
def bridge():
    return SimpleNamespace(
        _phase="tracking",
        _mode="manipulation",
        _ready={"right": (0.0,) * 7, "left": (0.0,) * 7},
        _latest_target=None,
        _got_target=False,
        _last_target=0.0,
        _last_hello=time.monotonic(),
        _target_timeout=0.4,
        _homing_step=0.06,
        _teleop_step=0.10,
        _poll=Mock(),
        _fresh=Mock(return_value=True),
        _fail=Mock(),
        _publish_arm_target=Mock(),
        _publish_grippers=Mock(),
        _send_state=Mock(),
    )


def test_waiting_for_quest_or_countdown_keeps_ready_target(bridge):
    SewBridgeNode._tick(bridge)
    bridge._publish_arm_target.assert_called_once_with(bridge._ready, 0.06)
    bridge._publish_grippers.assert_not_called()
    bridge._fail.assert_not_called()


def test_missing_worker_does_not_keep_ready_alive(bridge):
    bridge._last_hello -= 1.0
    SewBridgeNode._tick(bridge)
    bridge._fail.assert_called_once_with(
        "SEW worker lost while waiting for XR targets"
    )
    bridge._publish_arm_target.assert_not_called()


def test_stale_tracked_target_does_not_fall_back_to_ready(bridge):
    bridge._got_target = True
    bridge._latest_target = bridge._ready
    bridge._last_target = time.monotonic() - 1.0
    SewBridgeNode._tick(bridge)
    bridge._fail.assert_called_once_with(
        "SEW target stream stale; restart required"
    )
    bridge._publish_arm_target.assert_not_called()


def test_live_tracked_target_takes_precedence_over_ready(bridge):
    bridge._got_target = True
    bridge._latest_target = {"right": (0.1,) * 7, "left": (0.1,) * 7}
    bridge._last_target = time.monotonic()
    SewBridgeNode._tick(bridge)
    bridge._publish_arm_target.assert_called_once_with(
        bridge._latest_target, 0.10
    )
    bridge._publish_grippers.assert_called_once()


def test_stale_feedback_still_aborts_ready_wait(bridge):
    bridge._fresh.return_value = False
    SewBridgeNode._tick(bridge)
    bridge._fail.assert_called_once()
    bridge._publish_arm_target.assert_not_called()


def test_mode_exit_still_aborts_ready_wait(bridge):
    bridge._mode = "no_motion"
    SewBridgeNode._tick(bridge)
    bridge._fail.assert_called_once()
    bridge._publish_arm_target.assert_not_called()
