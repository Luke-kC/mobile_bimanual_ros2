"""Check backend selection/configuration without opening physical cameras."""

import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, Shutdown, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer, Node, SetRemap


ROOT = Path(__file__).resolve().parents[1]


def camera_launch():
    spec = importlib.util.spec_from_file_location(
        "cameras_launch", ROOT / "launch" / "cameras.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


@pytest.mark.parametrize("backend", ["uvc", "sdk"])
@pytest.mark.parametrize("enabled", ["true", "false"])
def test_backend_selection(backend, enabled):
    context = LaunchContext()
    context.launch_configurations.update(zed_backend=backend, enable_zed=enabled)
    groups = [action for action in camera_launch().entities if isinstance(action, GroupAction)]
    selected = [group for group in groups if group.condition.evaluate(context)]
    assert len(selected) == 1
    actions = selected[0].get_sub_entities()
    capture_actions = [
        action for action in actions if isinstance(action, (Node, IncludeLaunchDescription))
    ]
    assert len(capture_actions) == (2 if backend == "uvc" else 1)
    assert all(
        action.condition.evaluate(context) == (enabled == "true") for action in capture_actions
    )
    remaps = [action for action in actions if isinstance(action, SetRemap)]
    assert len(remaps) == (2 if backend == "sdk" else 0)


def test_uvc_is_default():
    context = LaunchContext()
    for action in camera_launch().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations["zed_backend"] == "uvc"


def test_realsense_uses_single_named_prefix():
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    realsense = next(
        action for action in camera_launch().entities
        if isinstance(action, IncludeLaunchDescription)
    )
    arguments = dict(realsense.launch_arguments)
    context = LaunchContext()
    for name, expected in [("camera_namespace", ""), ("camera_name", "realsense")]:
        assert perform_substitutions(
            context, normalize_to_list_of_substitutions(arguments[name])
        ) == expected


def test_oak_has_images_without_model_or_tf_publisher(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        "cameras_launch_oak", ROOT / "launch" / "cameras.launch.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    components = []
    original = module.ComposableNode

    def capture(**kwargs):
        components.append(kwargs)
        return original(**kwargs)

    monkeypatch.setattr(module, "ComposableNode", capture)
    launch = module.generate_launch_description()
    assert [component["plugin"] for component in components] == [
        "depthai_ros_driver::Camera", "image_proc::RectifyNode",
    ]
    assert not any(component["package"] == "robot_state_publisher" for component in components)
    oak = next(action for action in launch.entities if isinstance(action, ComposableNodeContainer))
    context = LaunchContext()
    for enabled in ("true", "false"):
        context.launch_configurations["enable_oak"] = enabled
        assert oak.condition.evaluate(context) == (enabled == "true")
    config = yaml.safe_load((ROOT / "config/cameras/oak.yaml").read_text())
    assert not config["/oak"]["ros__parameters"]["camera"]["i_publish_tf_from_calibration"]


def test_invalid_backend_rejected():
    context = LaunchContext()
    context.launch_configurations["zed_backend"] = "both"
    declaration = next(
        action for action in camera_launch().entities
        if isinstance(action, DeclareLaunchArgument) and action.name == "zed_backend"
    )
    with pytest.raises(RuntimeError):
        declaration.execute(context)


@pytest.mark.parametrize("backend", ["uvc", "sdk"])
def test_disabled_cameras_launch_without_driver_packages(backend):
    # Exercise launch traversal, not just condition evaluation. In particular,
    # a disabled SDK include must not resolve zed_wrapper on UVC-only images.
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(ROOT / "launch/cameras.launch.py")),
            launch_arguments={
                "zed_backend": backend,
                "enable_zed": "false",
                "enable_realsense": "false",
                "enable_oak": "false",
            }.items(),
        ),
        TimerAction(period=0.01, actions=[Shutdown()]),
    ]))
    assert service.run() == 0


def test_sdk_color_only_matches_uvc():
    sdk_path = ROOT / "config/cameras/zed_sdk.yaml"
    sdk = yaml.safe_load(sdk_path.read_text())["/**"]["ros__parameters"]
    uvc = yaml.safe_load((ROOT / "config/cameras/zed.yaml").read_text())["/**"]["ros__parameters"]
    assert sdk["general"]["grab_resolution"] == "HD720"
    assert sdk["general"]["grab_frame_rate"] == uvc["framerate"] == 30
    assert uvc["image_width"] == 2560 and uvc["image_height"] == 720
    assert sdk["video"]["publish_rgb"] and sdk["video"]["publish_raw"]
    assert sdk["video"]["enable_24bit_output"]
    assert sdk["depth"]["depth_mode"] == "NONE"
    assert not any(value for key, value in sdk["depth"].items() if key.startswith("publish_"))
    assert not any(value for key, value in sdk["sensors"].items() if key.startswith("publish_"))
    for section, key in [
        ("pos_tracking", "pos_tracking_enabled"), ("mapping", "mapping_enabled"),
        ("object_detection", "od_enabled"), ("body_tracking", "bt_enabled"),
    ]:
        assert not sdk[section][key]
