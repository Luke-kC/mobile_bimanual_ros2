"""The recording manifest uses existing camera topic names, without transforms."""

import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))

from record_episode import load_contract, select_topics  # noqa: E402


def test_camera_topics_are_recorded_unchanged():
    contract = load_contract(SCRIPTS.parent / "config/recording/topics.yaml")
    expected = {
        "/cameras/head/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
        "/cameras/head/camera_info": "sensor_msgs/msg/CameraInfo",
        "/realsense/color/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
        "/realsense/color/camera_info": "sensor_msgs/msg/CameraInfo",
        "/oak/rgb/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
        "/oak/rgb/camera_info": "sensor_msgs/msg/CameraInfo",
    }
    specs = {name: contract["topics"][name] for name in expected}
    chosen, errors, missing = select_topics(specs, expected)
    assert set(chosen) == set(expected)
    assert not errors and not missing
    assert "cameras" not in contract
    assert not any(name.startswith("/recording/") for name in contract["topics"])


def test_missing_optional_camera_topics_do_not_block_recording():
    contract = load_contract(SCRIPTS.parent / "config/recording/topics.yaml")
    specs = {
        name: spec for name, spec in contract["topics"].items()
        if spec["type"] in ("sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/CameraInfo")
    }
    chosen, errors, missing = select_topics(specs, {})
    assert not chosen and not errors
    assert len(missing) == 6
