"""Simple position-bounded, command-relative gripper slew limiter.

Distances are ROS finger-joint metres, not motor radians or total jaw width.
No stall detection or measured-relative error cap is applied: object contact
does not cancel a grasp. MIT gains/current limits determine the resulting force.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from mobile_bimanual_teleop.core.sew_link import approach

GRIPPER_PERIOD_S = 0.02
GRIPPER_UPPER_M = 0.044


@dataclass(frozen=True)
class GripperRampConfig:
    max_step_m: float = 0.002
    goal_tolerance_m: float = 0.003

    def __post_init__(self) -> None:
        if not math.isfinite(self.max_step_m) or not 0 < self.max_step_m <= 0.002:
            raise ValueError("Gripper step must be in (0, 0.002] m per 20 ms")
        if (not math.isfinite(self.goal_tolerance_m)
                or not 0 <= self.goal_tolerance_m < GRIPPER_UPPER_M):
            raise ValueError("Gripper goal tolerance must be in [0, 0.044) m")


class GripperFault(RuntimeError):
    """Invalid input must stop gripper publication."""


class GripperRamp:
    def __init__(self, config: GripperRampConfig) -> None:
        self.config = config
        self.reset()

    def reset(self) -> None:
        self.command: float | None = None
        self._last_at: float | None = None

    def step(self, target: float, measured: float, now: float) -> float:
        if not math.isfinite(now):
            raise GripperFault("Invalid gripper command time")
        for name, value in (("target", target), ("feedback", measured)):
            if (not math.isfinite(value)
                    or not 0.0 <= value <= GRIPPER_UPPER_M):
                raise GripperFault(
                    f"Gripper {name} {value!r} outside [0, 0.044] m"
                )

        if self.command is None:
            self.command = measured
            self._last_at = now

        assert self._last_at is not None
        if now < self._last_at:
            raise GripperFault("Gripper command clock moved backwards")

        # No catch-up jump after a delayed callback, nor extra motion when
        # called repeatedly within a nominal 20 ms command period.
        dt = min(now - self._last_at, GRIPPER_PERIOD_S)
        max_step = self.config.max_step_m * dt / GRIPPER_PERIOD_S
        # Hold the last COMMAND inside the deadband, not measured position:
        # rebasing onto contact feedback would remove the holding torque.
        if abs(target - self.command) > self.config.goal_tolerance_m + 1e-12:
            self.command = approach(self.command, target, max_step)
        self._last_at = now
        return self.command
