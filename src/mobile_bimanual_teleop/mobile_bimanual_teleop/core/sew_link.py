"""Minimal, loopback-only protocol between SEW's uv Python and ROS 2 Python.

Deliberately stdlib-only so both Python environments can use the same schema.
The network link is not a safety controller; physical commands are validated by ROS.
"""

from __future__ import annotations

import json
import math

VERSION = 1
ARM_SIZE = 7
MAX_PACKET_BYTES = 4096
HOST = "127.0.0.1"
ROS_PORT = 18777
SEW_PORT = 18778


def encode(packet: dict) -> bytes:
    result = json.dumps(
        {"v": VERSION, **packet}, allow_nan=False, separators=(",", ":")
    ).encode()
    if len(result) > MAX_PACKET_BYTES:
        raise ValueError("SEW packet too large")
    return result


def decode(data: bytes) -> dict:
    if len(data) > MAX_PACKET_BYTES:
        raise ValueError("SEW packet too large")
    packet = json.loads(data)
    if not isinstance(packet, dict) or packet.get("v") != VERSION:
        raise ValueError("invalid SEW packet version")
    return packet


def arm_positions(values: object) -> tuple[float, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != ARM_SIZE:
        raise ValueError("expected seven joint positions")
    if any(
        isinstance(v, bool)
        or not isinstance(v, (float, int))
        or not math.isfinite(v)
        for v in values
    ):
        raise ValueError("invalid joint position")
    return tuple(float(x) for x in values)


def both_arms(packet: dict) -> dict[str, tuple[float, ...]]:
    if not isinstance(packet, dict) or set(packet) != {"right", "left"}:
        raise ValueError("expected left and right arm arrays")
    return {side: arm_positions(packet[side]) for side in ("right", "left")}


def gripper_opening(val: object) -> float | None:
    """SEW's MuJoCo calibration: opening in meters, minus 10 mm offset."""
    if val is None:
        return None
    if (
        isinstance(val, bool)
        or not isinstance(val, (int, float))
        or not math.isfinite(val)
    ):
        raise ValueError("invalid gripper opening")
    return min(0.044, max(0.0, float(val) - 0.01))


def approach(current: float, target: float, maximum_step: float) -> float:
    return current + max(-maximum_step, min(maximum_step, target - current))
