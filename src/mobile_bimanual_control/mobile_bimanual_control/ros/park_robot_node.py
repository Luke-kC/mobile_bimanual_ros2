"""One-shot, supervised two-arm parking command; run while robot bringup is alive.

The main launch is intentionally NOT stopped by this command. Parking must be
completed before stopping ros2_control; it does not guarantee torque-off safety.
"""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mobile_bimanual_control.core.joints import ARM_JOINTS, LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS
from mobile_bimanual_interfaces.msg import RobotStatus
from mobile_bimanual_interfaces.srv import SetOperatingMode


class ParkRobot(Node):
    """Temporarily own the public joint-target command topic and park both arms."""

    def __init__(self) -> None:
        super().__init__("park_robot")
        self.measured: dict[str, float] = {}
        self.velocities: dict[str, float] = {}
        self.measured_at = 0.0
        self.commanded: dict[str, float] = {}
        self.commands_at = {"right": 0.0, "left": 0.0}
        self.mode = ""
        self.mode_at = 0.0
        self.supervisor_ok = False
        self.supervisor_at = 0.0
        self.create_subscription(JointState, "/leader/joint_states", self.on_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "/mobile_bimanual/operating_mode", self.on_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(RobotStatus, "/mobile_bimanual/supervisor/robot_status",
                                 self.on_status, 10)
        for side, names in (("right", RIGHT_ARM_JOINTS), ("left", LEFT_ARM_JOINTS)):
            self.create_subscription(
                Float64MultiArray, f"/leader/{side}_forward_position_controller/commands",
                lambda msg, joints=names, s=side: self.on_command(s, joints, msg), 10)
        self.targets = self.create_publisher(JointTrajectory,
                                             "/mobile_bimanual/leader/joint_targets", 10)
        self.mode_client = self.create_client(SetOperatingMode,
                                              "/mobile_bimanual/set_operating_mode")

    def on_joints(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        positions = dict(zip(msg.name, msg.position))
        if not all(j in positions and math.isfinite(positions[j]) for j in ARM_JOINTS):
            return
        self.measured = {j: float(positions[j]) for j in ARM_JOINTS}
        self.velocities = {j: float(msg.velocity[i]) for i, j in enumerate(msg.name)
                           if i < len(msg.velocity) and j in ARM_JOINTS
                           and math.isfinite(msg.velocity[i])}
        self.measured_at = time.monotonic()

    def on_mode(self, msg: String) -> None:
        self.mode, self.mode_at = msg.data, time.monotonic()

    def on_status(self, msg: RobotStatus) -> None:
        self.supervisor_ok = bool(msg.external_commands_allowed)
        self.supervisor_at = time.monotonic()

    def on_command(self, side: str, joints: list[str], msg: Float64MultiArray) -> None:
        if len(msg.data) != 7 or not all(math.isfinite(x) for x in msg.data):
            return
        self.commanded.update(zip(joints, msg.data))
        self.commands_at[side] = time.monotonic()

    def spin_until(self, predicate, timeout: float, description: str) -> None:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise RuntimeError(f"Timed out waiting for {description}")

    def change_mode(self, requested: str) -> None:
        self.spin_until(self.mode_client.service_is_ready, 5.0, "mode service")
        future = self.mode_client.call_async(SetOperatingMode.Request(mode=requested))
        self.spin_until(future.done, 5.0, f"{requested} mode response")
        response = future.result()
        if response is None or not response.success or response.current_mode != requested:
            raise RuntimeError(f"Mode transition to {requested} rejected: {response}")
        self.spin_until(lambda: self.mode == requested and
                        time.monotonic() - self.mode_at < 0.5,
                        2.0, f"{requested} mode publication")
        self.get_logger().info(f"Operating mode: {requested}")

    def feedback_fresh(self) -> bool:
        now = time.monotonic()
        return (len(self.measured) == 14 and now - self.measured_at < 0.20
                and all(j in self.commanded for j in ARM_JOINTS)
                and all(now - stamp < 0.30 for stamp in self.commands_at.values())
                and now - self.supervisor_at < 0.35 and self.supervisor_ok
                and now - self.mode_at < 0.5 and self.mode == "manipulation")

    def wait_for_exclusive_control(self) -> None:
        # The publisher created above is ours. A second publisher may be SEW
        # (or another controller). Refuse to compete for authority.
        def uncontended():
            pubs = self.get_publishers_info_by_topic(
                "/mobile_bimanual/leader/joint_targets")
            return len(pubs) == 1 and pubs[0].node_name == self.get_name()
        self.spin_until(uncontended, 8.0, "exclusive joint-target publisher (stop SEW)")
        # Allow DDS discovery / SEW shutdown to settle before reacquiring mode.
        settled_until = time.monotonic() + 0.4
        self.spin_until(lambda: time.monotonic() >= settled_until, 0.6,
                        "publisher discovery to settle")
        if not uncontended():
            raise RuntimeError("Another joint-target publisher is still active")

    def park(self, timeout: float = 40.0, tolerance: float = 0.18) -> None:
        if not 0.02 <= tolerance <= 0.20:
            raise ValueError("parking tolerance must be in [0.02, 0.20] rad")
        if not 5 <= timeout <= 120:
            raise ValueError("parking timeout must be in [5, 120] s")

        # This may be called from ANY operating mode. Closing the gate first
        # cancels an active SEW worker, rather than fighting another publisher.
        self.get_logger().info("Taking control for parking (requesting no_motion)")
        self.change_mode("no_motion")
        self.wait_for_exclusive_control()
        self.change_mode("manipulation")
        self.spin_until(self.feedback_fresh, 4.0, "fresh arm/supervisor feedback")
        self.get_logger().info("Parking both arms at joint zero; keep main launch running")
        reached_since = None
        deadline = time.monotonic() + timeout
        last_log = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if not self.feedback_fresh():
                raise RuntimeError("Feedback or operating mode became stale during parking")
            # The upstream bridge enforces a 0.25 rad target-step limit.
            # These 0.06 rad increments are relative to its *published command*.
            msg = JointTrajectory()
            msg.joint_names = list(ARM_JOINTS)
            point = JointTrajectoryPoint()
            point.positions = [max(-0.06, min(0.06, -self.commanded[j]))
                               + self.commanded[j] for j in ARM_JOINTS]
            msg.points = [point]
            self.targets.publish(msg)
            max_measured = max(abs(self.measured[j]) for j in ARM_JOINTS)
            max_command = max(abs(self.commanded[j]) for j in ARM_JOINTS)
            low_velocity = (len(self.velocities) == 14 and
                            max(abs(self.velocities[j]) for j in ARM_JOINTS) <= 0.08)
            if max_measured <= tolerance and max_command <= 0.03 and low_velocity:
                if reached_since is None:
                    reached_since = now
                elif now - reached_since >= 0.75:
                    self.get_logger().info("Arms parked at zero (feedback verified)")
                    return
            else:
                reached_since = None
            if now - last_log > 2.0:
                self.get_logger().info(
                    f"Parking: largest measured offset {max_measured:.3f} rad; "
                    f"command offset {max_command:.3f} rad")
                last_log = now
        raise RuntimeError("Parking timed out before measured joints settled")


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description="Explicitly park both arms at zero")
    parser.add_argument("--timeout", type=float, default=40.0)
    parser.add_argument("--tolerance", type=float, default=0.18)
    cli, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = ParkRobot()
    try:
        node.park(cli.timeout, cli.tolerance)
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        node.get_logger().error(f"Parking not completed: {exc}")
        raise SystemExit(1) from exc
    finally:
        # Always close the external arm-command gate, including on timeout.
        # Avoid assuming that motors are safely supported after controller exit.
        try:
            if rclpy.ok() and node.mode_client.service_is_ready():
                node.change_mode("no_motion")
        except (RuntimeError, KeyboardInterrupt) as exc:
            node.get_logger().error(f"Could not restore no_motion: {exc}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
