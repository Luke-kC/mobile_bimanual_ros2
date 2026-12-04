"""Check streamed gripper trajectories using isolated mock ros2_control.

Only mock_components/GenericSystem is loaded: no physical hardware, CAN,
robot bringup launch, or public robot command topics are used.
"""

import copy
import os
import signal
import subprocess
import time
import uuid
from pathlib import Path
from types import SimpleNamespace
from typing import NamedTuple

import pytest
import yaml

pytest.importorskip("rclpy")
import rclpy
from ament_index_python.packages import get_package_prefix
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


CONFIG = (
    Path(__file__).resolve().parents[1]
    / "config/controllers/openarm_leader_controllers.yaml"
)
SIDES = ("left", "right")


class ControllerCase(NamedTuple):
    interpolation: str
    from_desired: bool
    freeze_feedback: bool = False


def test_only_grippers_enable_interpolation():
    config = yaml.safe_load(CONFIG.read_text())
    for side in SIDES:
        assert config[f"/**/{side}_gripper_controller"]["ros__parameters"][
            "interpolation_method"
        ] == "splines"
        assert config[f"/**/{side}_gripper_controller"]["ros__parameters"][
            "interpolate_from_desired_state"
        ] is True
        assert config[f"/**/{side}_joint_trajectory_controller"][
            "ros__parameters"
        ]["interpolation_method"] == "none"


def mock_urdf(freeze_feedback=False):
    links = '<link name="base"/>'
    joints = ""
    interfaces = ""
    for side in SIDES:
        joint = f"openarm_{side}_finger_joint1"
        links += f'<link name="{side}_finger"/>'
        joints += f'''
          <joint name="{joint}" type="prismatic">
            <parent link="base"/><child link="{side}_finger"/>
            <axis xyz="0 1 0"/>
            <limit lower="0" upper="0.044" effort="10" velocity="1"/>
          </joint>'''
        interfaces += f'''
          <joint name="{joint}">
            <command_interface name="position"/>
            <state_interface name="position">
              <param name="initial_value">0.01</param>
            </state_interface>
          </joint>'''
    return f'''<robot name="mock_grippers">
      {links}{joints}
      <ros2_control name="MockGrippers" type="system">
        <hardware>
          <plugin>mock_components/GenericSystem</plugin>
          <param name="disable_commands">{str(freeze_feedback).lower()}</param>
        </hardware>
        {interfaces}
      </ros2_control>
    </robot>'''


@pytest.fixture(params=(
    ControllerCase("none", False), ControllerCase("splines", True),
))
def mock_grippers(request, tmp_path):
    case = request.param
    config = copy.deepcopy(yaml.safe_load(CONFIG.read_text()))
    config["/**/controller_manager"]["ros__parameters"]["update_rate"] = 250
    for side in SIDES:
        config[f"/**/{side}_gripper_controller"]["ros__parameters"][
            "interpolation_method"
        ] = case.interpolation
        config[f"/**/{side}_gripper_controller"]["ros__parameters"][
            "interpolate_from_desired_state"
        ] = case.from_desired
    config_file = tmp_path / "controllers.yaml"
    config_file.write_text(yaml.safe_dump(config))

    # A separate domain AND unique namespace prevent contact with live nodes.
    domain = 199
    namespace = "/gripper_test_" + uuid.uuid4().hex[:8]
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1")
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    peer = Node("test_peer", namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(peer)
    description = peer.create_publisher(
        String,
        namespace + "/robot_description",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    description.publish(String(data=mock_urdf(case.freeze_feedback)))
    positions = {}
    references = {}

    def on_state(msg):
        positions.update(zip(msg.name, msg.position))

    subscriptions = [peer.create_subscription(
        JointState, namespace + "/joint_states", on_state,
        qos_profile_sensor_data,
    )]
    publishers = {}
    for side in SIDES:
        def on_reference(msg, side=side):
            if msg.reference.positions:
                references[side] = msg.reference.positions[0]

        subscriptions.append(peer.create_subscription(
            JointTrajectoryControllerState,
            f"{namespace}/{side}_gripper_controller/controller_state",
            on_reference, qos_profile_sensor_data,
        ))
        publishers[side] = peer.create_publisher(
            JointTrajectory,
            f"{namespace}/{side}_gripper_controller/joint_trajectory", 10,
        )

    prefix = Path(get_package_prefix("controller_manager"))
    binary_dir = prefix / "lib/controller_manager"
    log = (tmp_path / "controller.log").open("w+")
    processes = []

    def wait_for(predicate, timeout=15.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        if not predicate():
            log.flush()
            pytest.fail((tmp_path / "controller.log").read_text())

    try:
        processes.append(subprocess.Popen([
            str(binary_dir / "ros2_control_node"), "--ros-args",
            "-r", f"__ns:={namespace}", "--params-file", str(config_file),
            "-r", f"robot_description:={namespace}/robot_description",
            "-r", f"~/robot_description:={namespace}/robot_description",
        ], env=env, stdout=log, stderr=subprocess.STDOUT))
        spawner = subprocess.Popen([
            str(binary_dir / "spawner"), "joint_state_broadcaster",
            "left_gripper_controller", "right_gripper_controller",
            "-c", namespace + "/controller_manager",
            "--controller-manager-timeout", "10",
        ], env=env, stdout=log, stderr=subprocess.STDOUT)
        processes.append(spawner)
        wait_for(lambda: spawner.poll() is not None)
        assert spawner.returncode == 0, (tmp_path / "controller.log").read_text()
        wait_for(lambda: len(positions) == 2 and len(references) == 2
                 and all(p.get_subscription_count() for p in publishers.values()))
        yield case, peer, executor, publishers, positions, references
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait(timeout=5)
        executor.shutdown()
        peer.destroy_node()
        rclpy.shutdown(context=context)
        log.close()


def test_streamed_open_and_close_progress_without_waiting_for_stream_to_stop(
    mock_grippers,
):
    case, peer, executor, publishers, positions, references = mock_grippers

    for target in (0.04, 0.0):
        initial = {
            side: positions[f"openarm_{side}_finger_joint1"] for side in SIDES
        }
        samples = {side: [] for side in SIDES}

        def publish():
            for side in SIDES:
                joint = f"openarm_{side}_finger_joint1"
                measured = positions[joint]
                # Reproduce SEW's original measured-relative step/deadline.
                goal = measured + max(-0.002, min(0.002, target - measured))
                point = JointTrajectoryPoint(positions=[goal])
                point.time_from_start.nanosec = 100_000_000
                publishers[side].publish(JointTrajectory(
                    joint_names=[joint], points=[point],
                ))
                samples[side].append((measured, references[side]))

        timer = peer.create_timer(0.02, publish)
        deadline = time.monotonic() + 1.0
        try:
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)
        finally:
            peer.destroy_timer(timer)
        # Inspect samples DURING streaming, not after the last waypoint expires.
        for side in SIDES:
            assert len(samples[side]) >= 35
            measured, reference = samples[side][-1]
            assert all(0.0 <= q <= 0.044 for pair in samples[side] for q in pair)
            if case.interpolation == "none":
                assert measured == pytest.approx(initial[side], abs=1e-6)
                assert reference == pytest.approx(initial[side], abs=1e-6)
            else:
                direction = 1 if target > initial[side] else -1
                assert direction * (measured - initial[side]) > 0.003
                assert direction * (reference - initial[side]) > 0.003


def test_stateful_gripper_ramp_with_real_trajectory_controller(mock_grippers):
    from mobile_bimanual_teleop.core.gripper_ramp import (
        GripperRamp,
        GripperRampConfig,
    )

    _, peer, executor, publishers, positions, references = mock_grippers
    ramps = {side: GripperRamp(GripperRampConfig()) for side in SIDES}
    for target in (0.04, 0.0):
        initial = {
            side: positions[f"openarm_{side}_finger_joint1"] for side in SIDES
        }
        samples = {side: [] for side in SIDES}

        def publish():
            for side in SIDES:
                joint = f"openarm_{side}_finger_joint1"
                measured = positions[joint]
                goal = ramps[side].step(target, measured, time.monotonic())
                point = JointTrajectoryPoint(positions=[goal])
                publishers[side].publish(JointTrajectory(
                    joint_names=[joint], points=[point],
                ))
                samples[side].append((measured, references[side], goal))

        timer = peer.create_timer(0.02, publish)
        deadline = time.monotonic() + 1.2
        try:
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)
        finally:
            peer.destroy_timer(timer)
        for side in SIDES:
            assert len(samples[side]) >= 35
            measured, reference, _ = samples[side][-1]
            direction = 1 if target > initial[side] else -1
            assert direction * (measured - initial[side]) > 0.003
            assert direction * (reference - initial[side]) > 0.003
            assert all(0 <= goal <= 0.044 for _, _, goal in samples[side])


@pytest.mark.parametrize("mock_grippers", [
    ControllerCase("none", False, True),
    ControllerCase("splines", True, True),
], indirect=True, ids=("immediate-none", "immediate-splines"))
def test_object_contact_does_not_stop_gripper_setpoints(mock_grippers):
    """A stationary mock finger must not cancel closing/holding/releasing."""
    from mobile_bimanual_teleop.core.gripper_ramp import (
        GripperRamp,
        GripperRampConfig,
    )

    _, peer, executor, publishers, positions, references = mock_grippers
    ramps = {side: GripperRamp(GripperRampConfig()) for side in SIDES}
    initial = {
        side: positions[f"openarm_{side}_finger_joint1"] for side in SIDES
    }
    target = 0.04
    counts = dict.fromkeys(SIDES, 0)

    def publish():
        pending = []
        for side in SIDES:
            joint = f"openarm_{side}_finger_joint1"
            measured = positions[joint]
            goal = ramps[side].step(target, measured, time.monotonic())
            assert 0 <= goal <= 0.044
            point = JointTrajectoryPoint(positions=[goal])
            pending.append((side, JointTrajectory(
                joint_names=[joint], points=[point],
            )))
        for side, msg in pending:
            publishers[side].publish(msg)
            counts[side] += 1

    def observe(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
            for side in SIDES:
                assert positions[f"openarm_{side}_finger_joint1"] == initial[side]
                assert 0 <= references[side] <= 0.044

    timer = peer.create_timer(0.02, publish)
    try:
        observe(0.7)
        for side in SIDES:
            assert abs(references[side] - target) <= 0.003 + 1e-9

        # Command closure against stationary feedback, then maintain contact.
        target = 0.0
        observe(0.7)
        for side in SIDES:
            assert abs(references[side] - target) <= 0.003 + 1e-9
            assert initial[side] - references[side] > 0.004

        held = references.copy()
        previous_counts = counts.copy()
        observe(1.2)  # Longer than the removed one-second stall timeout.
        for side in SIDES:
            assert counts[side] > previous_counts[side] + 35
            assert references[side] == pytest.approx(held[side])

        # A release request works without resetting the session/ramp.
        target = 0.04
        observe(0.7)
        for side in SIDES:
            assert abs(references[side] - target) <= 0.003 + 1e-9
    finally:
        peer.destroy_timer(timer)


def test_immediate_setpoints_have_no_intermediate_reference_ramp(mock_grippers):
    """Zero-time points work regardless of interpolation method/state seed."""
    from mobile_bimanual_teleop.core.gripper_ramp import (
        GripperRamp,
        GripperRampConfig,
    )

    _, peer, executor, publishers, positions, references = mock_grippers
    ramps = {side: GripperRamp(GripperRampConfig()) for side in SIDES}
    valid_references = {side: [references[side]] for side in SIDES}
    observed = {side: [] for side in SIDES}

    for target in (0.04, 0.0):
        initial = {
            side: positions[f"openarm_{side}_finger_joint1"] for side in SIDES
        }

        def publish():
            for side in SIDES:
                joint = f"openarm_{side}_finger_joint1"
                measured = positions[joint]
                goal = ramps[side].step(target, measured, time.monotonic())
                assert 0 <= goal <= 0.044
                valid_references[side].append(goal)
                publishers[side].publish(JointTrajectory(
                    joint_names=[joint],
                    points=[JointTrajectoryPoint(positions=[goal])],
                ))

        timer = peer.create_timer(0.02, publish)
        deadline = time.monotonic() + 0.7
        try:
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)
                for side in SIDES:
                    observed[side].append(references[side])
        finally:
            peer.destroy_timer(timer)
        for side in SIDES:
            direction = 1 if target > initial[side] else -1
            assert direction * (references[side] - initial[side]) > 0.003
            assert direction * (
                positions[f"openarm_{side}_finger_joint1"] - initial[side]
            ) > 0.003
    for side in SIDES:
        # Every sampled reference must be an issued position, never a point
        # interpolated along an additional 100 ms controller trajectory.
        assert all(any(abs(ref - goal) < 1e-9
                       for goal in valid_references[side])
                   for ref in observed[side])


def test_parking_closes_both_mock_grippers(mock_grippers):
    from mobile_bimanual_control.ros.park_robot_node import (
        GRIPPER_JOINTS,
        ParkRobot,
    )

    _, peer, executor, publishers, positions, references = mock_grippers
    park = SimpleNamespace(
        measured={}, gripper_commands={}, gripper_last_at=None,
        gripper_pubs=publishers,
    )

    def publish():
        park.measured = {joint: positions[joint] for joint in GRIPPER_JOINTS.values()}
        ParkRobot.close_grippers(park, time.monotonic())

    timer = peer.create_timer(0.02, publish)
    deadline = time.monotonic() + 1.0
    try:
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
    finally:
        peer.destroy_timer(timer)
    park.measured = {joint: positions[joint] for joint in GRIPPER_JOINTS.values()}
    assert ParkRobot.grippers_closed(park)
    for side in SIDES:
        assert references[side] == 0.0
