"""ROS-side startup sequencer and safety boundary for licensed SEW teleop.

The licensed solver lives in a separate Python environment and sends targets
via a loopback UDP socket. This node is the only SEW component publishing ROS
commands, and it only uses the existing supervised command path.
"""

from __future__ import annotations

import math
import socket
import time

import rclpy
from mobile_bimanual_control.core.joints import (
    JOINT_LIMITS,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mobile_bimanual_interfaces.msg import RobotStatus
from mobile_bimanual_interfaces.srv import SetOperatingMode
from mobile_bimanual_teleop.core.gripper_ramp import (
    GripperFault,
    GripperRamp,
    GripperRampConfig,
)
from mobile_bimanual_teleop.core.sew_link import (
    HOST,
    ROS_PORT,
    SEW_PORT,
    approach,
    both_arms,
    decode,
    encode,
    gripper_opening,
)

JOINT_NAMES = {"right": RIGHT_ARM_JOINTS, "left": LEFT_ARM_JOINTS}
ALL_JOINTS = RIGHT_ARM_JOINTS + LEFT_ARM_JOINTS
# Numerical solver roundoff only; never widen the physical command limits.
JOINT_LIMIT_ROUNDOFF_RAD = 1e-6


class SewBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("sew_bridge")
        self.declare_parameter("ready_timeout_s", 30.0)
        self.declare_parameter("ready_tolerance_rad", 0.20)
        self.declare_parameter("max_homing_step_rad", 0.06)
        self.declare_parameter("max_teleop_step_rad", 0.10)
        self.declare_parameter("max_feedback_age_s", 0.25)
        self.declare_parameter("target_timeout_s", 0.40)
        self.declare_parameter("gripper_max_step_m", 0.002)
        self.declare_parameter("gripper_goal_tolerance_m", 0.003)
        self._ready_timeout = float(self.get_parameter("ready_timeout_s").value)
        self._tolerance = float(self.get_parameter("ready_tolerance_rad").value)
        self._homing_step = float(
            self.get_parameter("max_homing_step_rad").value
        )
        self._teleop_step = float(
            self.get_parameter("max_teleop_step_rad").value
        )
        self._feedback_timeout = float(
            self.get_parameter("max_feedback_age_s").value
        )
        self._target_timeout = float(
            self.get_parameter("target_timeout_s").value
        )
        self._gripper_step = float(
            self.get_parameter("gripper_max_step_m").value
        )
        if not all(
            math.isfinite(v) and v > 0
            for v in (
                self._ready_timeout,
                self._tolerance,
                self._homing_step,
                self._teleop_step,
                self._feedback_timeout,
                self._target_timeout,
                self._gripper_step,
            )
        ):
            raise ValueError(
                "All SEW bridge parameters must be finite and positive"
            )
        if self._homing_step > 0.10 or self._teleop_step > 0.10:
            raise ValueError("SEW step limits may not exceed 0.10 rad")

        gripper_config = GripperRampConfig(
            max_step_m=self._gripper_step,
            goal_tolerance_m=float(
                self.get_parameter("gripper_goal_tolerance_m").value
            ),
        )
        self._gripper_ramps = {
            side: GripperRamp(gripper_config) for side in JOINT_NAMES
        }
        self._gripper_feedback_stamps: dict[str, float] = {}

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((HOST, ROS_PORT))
        self._socket.setblocking(False)
        self._peer = (HOST, SEW_PORT)
        self._phase = "waiting"
        self._reason = ""
        self._ready = None
        self._measured: dict[str, float] = {}
        self._measured_stamp = 0.0
        self._commanded: dict[str, float] = {}
        self._command_stamps = {"right": 0.0, "left": 0.0}
        self._mode = ""
        self._mode_stamp = 0.0
        self._supervisor_ok = False
        self._supervisor_stamp = 0.0
        self._mode_future = None
        self._mode_requested_at = 0.0
        self._homing_started_at = 0.0
        self._reached_since = None
        self._last_hello = 0.0
        self._last_target = 0.0
        self._got_target = False
        self._last_sequence = -1
        self._latest_target = None
        self._latest_gripper = {}

        self._joint_sub = self.create_subscription(
            JointState,
            "/leader/joint_states",
            self._joint_cb,
            qos_profile_sensor_data,
        )
        self._mode_sub = self.create_subscription(
            String,
            "/mobile_bimanual/operating_mode",
            self._mode_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._supervisor_sub = self.create_subscription(
            RobotStatus,
            "/mobile_bimanual/supervisor/robot_status",
            self._supervisor_cb,
            10,
        )
        self._arm_subs = [
            self.create_subscription(
                Float64MultiArray,
                f"/leader/{side}_forward_position_controller/commands",
                lambda msg, side=side: self._command_cb(side, msg),
                10,
            )
            for side in ("right", "left")
        ]
        self._target_pub = self.create_publisher(
            JointTrajectory,
            "/mobile_bimanual/leader/joint_targets",
            10,
        )
        self._intent_pub = self.create_publisher(
            JointTrajectory,
            "/mobile_bimanual/sew/joint_intent",
            10,
        )
        self._gripper_pubs = {
            side: self.create_publisher(
                JointTrajectory,
                f"/leader/{side}_gripper_controller/joint_trajectory",
                10,
            )
            for side in ("right", "left")
        }
        self._mode_client = self.create_client(
            SetOperatingMode, "/mobile_bimanual/set_operating_mode"
        )
        self._timer = self.create_timer(0.02, self._tick)
        self.get_logger().info(
            "SEW bridge waiting for solver ready pose. No commands sent."
        )

    def _joint_cb(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        positions = dict(zip(msg.name, msg.position))
        if not all(
            name in positions and math.isfinite(positions[name])
            for name in ALL_JOINTS
        ):
            return
        self._measured = {
            name: float(value)
            for name, value in positions.items()
            if math.isfinite(value)
        }
        self._measured_stamp = time.monotonic()
        for side in JOINT_NAMES:
            joint = f"openarm_{side}_finger_joint1"
            if joint in self._measured:
                self._gripper_feedback_stamps[side] = self._measured_stamp
            else:
                self._gripper_feedback_stamps.pop(side, None)

    def _command_cb(self, side: str, msg: Float64MultiArray) -> None:
        if len(msg.data) != 7 or not all(math.isfinite(x) for x in msg.data):
            return
        self._commanded.update(zip(JOINT_NAMES[side], msg.data))
        self._command_stamps[side] = time.monotonic()

    def _mode_cb(self, msg: String) -> None:
        if msg.data != "manipulation":
            for ramp in self._gripper_ramps.values():
                ramp.reset()
        self._mode = msg.data
        self._mode_stamp = time.monotonic()

    def _supervisor_cb(self, msg: RobotStatus) -> None:
        self._supervisor_ok = bool(msg.external_commands_allowed)
        self._supervisor_stamp = time.monotonic()

    def _fresh(self, now: float) -> bool:
        return (
            bool(self._measured)
            and now - self._measured_stamp < self._feedback_timeout
            and now - self._supervisor_stamp < 0.35
            and self._supervisor_ok
            and now - self._mode_stamp < 0.5
            and all(
                now - stamp < 0.35 for stamp in self._command_stamps.values()
            )
            and all(j in self._commanded for j in ALL_JOINTS)
        )

    def _send_state(self) -> None:
        q = (
            {
                side: [self._measured[j] for j in names]
                for side, names in JOINT_NAMES.items()
            }
            if self._measured
            else None
        )
        try:
            self._socket.sendto(
                encode(
                    {
                        "kind": "state",
                        "phase": self._phase,
                        "reason": self._reason,
                        "q": q,
                    }
                ),
                self._peer,
            )
        except OSError as exc:
            self.get_logger().error(f"Unable to send SEW feedback: {exc}")

    def _poll(self, now: float) -> None:
        for _ in range(32):
            try:
                data, sender = self._socket.recvfrom(4096)
            except BlockingIOError:
                break
            if sender != self._peer:
                continue
            try:
                packet = decode(data)
                kind = packet.get("kind")
                if kind == "hello":
                    candidate = self._validate_limits(
                        both_arms(packet["ready"])
                    )
                    if self._ready is None:
                        self._ready = candidate
                        self.get_logger().info(
                            "SEW ready pose received and validated"
                        )
                    elif candidate != self._ready:
                        raise ValueError("SEW ready pose changed")
                    self._last_hello = now
                elif kind == "abort":
                    self._fail("SEW worker stopped")
                elif kind == "target" and self._phase == "tracking":
                    seq = packet.get("seq")
                    if type(seq) is not int or seq <= self._last_sequence:
                        continue
                    raw_candidate = both_arms(packet["q"])
                    candidate = self._validate_limits(raw_candidate)
                    grippers = packet.get("g", {})
                    if not isinstance(grippers, dict):
                        raise ValueError("invalid gripper packet")
                    grippers = {
                        side: gripper_opening(grippers.get(side))
                        for side in ("right", "left")
                    }
                    self._latest_target, self._latest_gripper = (
                        candidate,
                        grippers,
                    )
                    # Record full SEW intent separately from rate-bounded and
                    # hardware-authorized commands for VLA data provenance.
                    intent = JointTrajectory()
                    intent.joint_names = list(ALL_JOINTS)
                    intent.points = [
                        JointTrajectoryPoint(
                            positions=[
                                q
                                for side in ("right", "left")
                                for q in raw_candidate[side]
                            ]
                        )
                    ]
                    self._intent_pub.publish(intent)
                    self._last_sequence, self._last_target = seq, now
                    self._got_target = True
            except (ValueError, KeyError, TypeError) as exc:
                self._fail(f"Malformed SEW packet: {exc}")
                return

    @staticmethod
    def _validate_limits(
        q: dict[str, tuple[float, ...]],
    ) -> dict[str, tuple[float, ...]]:
        validated = {}
        for side, names in JOINT_NAMES.items():
            positions = []
            for joint, value in zip(names, q[side]):
                lower, upper = JOINT_LIMITS[joint]
                # Accept only numerical-scale boundary noise. Real limit
                # violations/model mismatches still fail closed, not clip.
                if (
                    not math.isfinite(value)
                    or value < lower - JOINT_LIMIT_ROUNDOFF_RAD
                    or value > upper + JOINT_LIMIT_ROUNDOFF_RAD
                ):
                    raise ValueError(
                        f"{joint}={value!r} outside [{lower!r}, {upper!r}] rad "
                        f"(roundoff tolerance {JOINT_LIMIT_ROUNDOFF_RAD:g} rad)"
                    )
                positions.append(min(upper, max(lower, value)))
            validated[side] = tuple(positions)
        return validated

    def _fail(self, reason: str) -> None:
        if self._phase in ("fault", "stopped"):
            return
        self._phase, self._reason = "fault", reason
        self._latest_target = None
        self._latest_gripper = {}
        for ramp in self._gripper_ramps.values():
            ramp.reset()
        self.get_logger().error(f"SEW aborted: {reason}")
        # Request a measured-position hold through the gate, if it still owns
        # manipulation. The command bridge also has an independent watchdog.
        if (
            self._mode == "manipulation"
            and self._mode_client.service_is_ready()
        ):
            request = SetOperatingMode.Request()
            request.mode = "no_motion"
            self._mode_client.call_async(request)

    def _publish_arm_target(
        self, goal: dict[str, tuple[float, ...]], max_step: float
    ) -> None:
        # Bounded relative to last bridge COMMAND, not stale desired target.
        # This ensures BimanualController's 0.25-rad target step check passes.
        msg = JointTrajectory()
        msg.joint_names = list(ALL_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [
            approach(self._commanded[j], value, max_step)
            for side in ("right", "left")
            for j, value in zip(JOINT_NAMES[side], goal[side])
        ]
        msg.points.append(point)
        self._target_pub.publish(msg)

    def _publish_grippers(self) -> bool:
        now = time.monotonic()
        pending = []
        for side, target in self._latest_gripper.items():
            ramp = self._gripper_ramps[side]
            if target is None:
                ramp.reset()
                continue
            measured = self._measured.get(f"openarm_{side}_finger_joint1")
            stamp = self._gripper_feedback_stamps.get(side)
            if (measured is None or stamp is None
                    or not 0 <= now - stamp < self._feedback_timeout):
                self._fail(f"{side} gripper feedback missing or stale")
                return False
            try:
                goal = ramp.step(target, measured, now)
            except GripperFault as exc:
                self._fail(f"{side} gripper: {exc}")
                return False
            msg = JointTrajectory()
            msg.joint_names = [f"openarm_{side}_finger_joint1"]
            point = JointTrajectoryPoint()
            point.positions = [goal]
            # The wrapper already rate-limits this setpoint. Apply it on the
            # next controller update instead of starting another timed ramp.
            point.time_from_start.nanosec = 0
            msg.points = [point]
            pending.append((side, msg))
        # Validate both hands first: no partial command batch on a fault tick.
        for side, msg in pending:
            self._gripper_pubs[side].publish(msg)
        return True

    def _tick(self) -> None:
        now = time.monotonic()
        self._poll(now)
        if self._phase == "waiting":
            if (
                self._ready is not None
                and now - self._last_hello < 0.6
                and self._fresh(now)
            ):
                if not self._mode_client.service_is_ready():
                    return
                self._phase = "mode"
                self._mode_requested_at = now
                request = SetOperatingMode.Request()
                request.mode = "manipulation"
                self._mode_future = self._mode_client.call_async(request)
                self.get_logger().info("Requesting MANIPULATION mode")
        elif self._phase == "mode":
            if not self._fresh(now):
                self._fail(
                    "Robot feedback/supervisor lost while switching mode"
                )
            elif now - self._last_hello > 0.6:
                self._fail("SEW worker lost before mode transition")
            elif now - self._mode_requested_at > 5.0:
                self._fail("Mode service timed out")
            elif self._mode_future is not None and self._mode_future.done():
                try:
                    response = self._mode_future.result()
                    if (
                        not response.success
                        or response.current_mode != "manipulation"
                    ):
                        self._fail(f"Mode request rejected: {response.message}")
                    elif self._mode == "manipulation":
                        self._phase = "homing"
                        self._homing_started_at = now
                        self.get_logger().info(
                            "Moving both arms to SEW ready pose"
                        )
                except Exception as exc:
                    self._fail(f"Mode service failed: {exc}")
        elif self._phase in ("homing", "tracking"):
            if self._mode != "manipulation":
                self._fail("Manipulation mode exited; restart SEW to resume")
            elif not self._fresh(now):
                self._fail(
                    "Joint feedback, supervisor, or bridge command stale"
                )
            elif self._phase == "homing":
                if now - self._homing_started_at > self._ready_timeout:
                    self._fail("Failed to reach ready pose before timeout")
                elif now - self._last_hello > 0.6:
                    self._fail("SEW worker unavailable during ready motion")
                else:
                    self._publish_arm_target(self._ready, self._homing_step)
                    if all(
                        abs(self._measured[j] - target) <= self._tolerance
                        for side in ("right", "left")
                        for j, target in zip(
                            JOINT_NAMES[side], self._ready[side]
                        )
                    ):
                        if self._reached_since is None:
                            self._reached_since = now
                        elif now - self._reached_since > 0.5:
                            self._phase = "tracking"
                            self.get_logger().info(
                                "Ready reached; SEW XR streaming authorized"
                            )
                    else:
                        self._reached_since = None
            elif self._phase == "tracking":
                if (
                    self._got_target
                    and now - self._last_target > self._target_timeout
                ):
                    self._fail("SEW target stream stale; restart required")
                elif self._latest_target is not None:
                    if self._publish_grippers():
                        self._publish_arm_target(
                            self._latest_target, self._teleop_step
                        )
                elif now - self._last_hello > 0.6:
                    self._fail("SEW worker lost while waiting for XR targets")
                else:
                    # Waiting for Quest (including its countdown) is healthy,
                    # not a target-stream failure. Keep the ready setpoint so
                    # the bridge watchdog does not replace it with measured q
                    # and remove the position error supporting the arm's load.
                    self._publish_arm_target(self._ready, self._homing_step)
        self._send_state()

    def destroy_node(self):
        try:
            self._socket.close()
        finally:
            return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SewBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
