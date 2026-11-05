"""Inspect the combined launch without starting controllers or hardware."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.substitutions import FindPackageShare


ROOT = Path(__file__).resolve().parents[1]


def description():
    spec = importlib.util.spec_from_file_location(
        "combined_launch", ROOT / "launch/supervised_robot_cameras.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def resolved(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def test_defaults_and_existing_launches_are_reused(monkeypatch):
    monkeypatch.setattr(FindPackageShare, "find", lambda self, name: str(ROOT))
    launch = description()
    context = LaunchContext()
    for action in launch.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations["use_fake_hardware"] == "true"
    assert context.launch_configurations["zed_backend"] == "sdk"
    groups = [action for action in launch.entities if isinstance(action, GroupAction)]
    assert len(groups) == 2
    includes = [
        action for group in groups for action in group.get_sub_entities()
        if isinstance(action, IncludeLaunchDescription)
    ]
    assert len(includes) == 2
    for action in includes:
        # Resolve/load descriptions only; do not execute any launch actions.
        action.launch_description_source.get_launch_description(context)
    assert [Path(resolved(context, action.launch_description_source.location)).name
            for action in includes] == ["supervised_robot.launch.py", "cameras.launch.py"]
    # No duplicate Foxglove or command gate: the supervised launch owns both.
    assert len(launch.entities) == 9 + len(groups)
    assert set(dict(includes[0].launch_arguments)) == {
        "use_fake_hardware", "tracer_can_interface",
    }


def test_overrides_are_forwarded_to_each_launch():
    launch = description()
    context = LaunchContext()
    overrides = {
        "use_fake_hardware": "false", "tracer_can_interface": "can_custom",
        "enable_realsense": "false", "enable_oak": "false", "enable_zed": "true",
        "zed_backend": "uvc", "zed_serial_number": "123456",
        "zed_device": "/dev/v4l/by-id/zed", "head_left_frame_id": "custom_optical",
    }
    context.launch_configurations.update(overrides)
    for group in launch.entities:
        if isinstance(group, GroupAction):
            for action in group.get_sub_entities():
                if isinstance(action, IncludeLaunchDescription):
                    for name, value in action.launch_arguments:
                        assert resolved(context, value) == overrides[name]
