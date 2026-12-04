"""Both terminal stop gestures finalize the recorder before asking to save."""

import signal
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import record_episode  # noqa: E402


def test_missing_tracer_still_fails_without_flag(tmp_path, monkeypatch, capsys):
    manifest = tmp_path / "topics.yaml"
    manifest.write_text(yaml.safe_dump({
        "schema_version": 1,
        "topics": {"/odom": {"type": "nav_msgs/msg/Odometry", "required": True}},
    }))
    monkeypatch.setattr(sys, "argv", [
        "record_episode.py", "--manifest", str(manifest),
    ])
    monkeypatch.setattr(record_episode.shutil, "which", lambda _: "/usr/bin/ros2")
    monkeypatch.setattr(record_episode, "graph", lambda: {})
    monkeypatch.setattr("builtins.input", lambda _: "test")
    assert record_episode.main() == 2
    assert "[FAIL] /odom: not advertised" in capsys.readouterr().out


@pytest.mark.parametrize("stop", ["enter", "ctrl_c"])
@pytest.mark.parametrize("save", ["yes", "discard", "cancel_discard"])
@pytest.mark.parametrize("no_video", [False, True])
@pytest.mark.parametrize("no_tracer", [False, True])
def test_stop_and_save(tmp_path, monkeypatch, stop, save, no_video, no_tracer):
    manifest = tmp_path / "topics.yaml"
    manifest.write_text(yaml.safe_dump({
        "schema_version": 1,
        "topics": {
            "/test": {"type": "std_msgs/msg/String", "required": True},
            "/camera/image": {"type": "sensor_msgs/msg/Image", "required": True},
            "/camera/compressed": {"type": "sensor_msgs/msg/CompressedImage", "required": True},
            "/camera/camera_info": {"type": "sensor_msgs/msg/CameraInfo", "required": True},
            "/tf": {"type": "tf2_msgs/msg/TFMessage", "required": True},
            **{name: {"type": "std_msgs/msg/String", "required": True}
               for name in record_episode.TRACER_TOPICS},
        },
    }))
    output = tmp_path / "episodes"
    monkeypatch.setattr(sys, "argv", [
        "record_episode.py", "--manifest", str(manifest), "--output", str(output),
    ] + (["--no-video"] if no_video else [])
      + (["--no-tracer"] if no_tracer else []))
    monkeypatch.setattr(record_episode.shutil, "which", lambda _: "/usr/bin/ros2")
    topics = yaml.safe_load(manifest.read_text())["topics"]
    monkeypatch.setattr(record_episode, "graph", lambda: {
        name: spec["type"] for name, spec in topics.items()
        if not (no_tracer and name in record_episode.TRACER_TOPICS)
    })
    events = []

    class Recorder:
        pid = 12345

        def poll(self):
            return None

        def wait(self, timeout):
            events.append("finalized")
            return 0

    def popen(command, **kwargs):
        assert "/test" in command
        assert "/camera/camera_info" in command
        assert "/tf" in command
        for name in record_episode.TRACER_TOPICS:
            assert (name in command) == (not no_tracer)
        for name in ("/camera/image", "/camera/compressed"):
            assert (name in command) == (not no_video)
        return Recorder()

    monkeypatch.setattr(record_episode.subprocess, "Popen", popen)
    monkeypatch.setattr(record_episode.os, "killpg",
                        lambda pid, sig: events.append((pid, sig)))

    def run(command, **kwargs):
        if command[0] == "git":
            return SimpleNamespace(returncode=0, stdout="test-commit\n")
        events.append("validated")
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(record_episode.subprocess, "run", run)

    def answer(prompt):
        if prompt.startswith("Task"):
            return "test"
        if prompt.startswith("Press ENTER to start"):
            return ""
        if prompt.startswith("Recording."):
            if stop == "ctrl_c":
                raise KeyboardInterrupt
            return ""
        if prompt.startswith("Save this episode"):
            assert "finalized" in events
            events.append("save_prompt")
            return "y" if save == "yes" else "n"
        if prompt.startswith("Permanently delete"):
            return "delete" if save == "discard" else ""
        if prompt.startswith("Result"):
            events.append("result_prompt")
            return "1"
        if prompt.startswith("Optional notes"):
            return "notes"
        pytest.fail(f"Unexpected prompt: {prompt}")

    monkeypatch.setattr("builtins.input", answer)
    assert record_episode.main() == 0
    assert events.count("save_prompt") == 1
    assert (12345, signal.SIGINT) in events
    episodes = list((output / "test").iterdir())
    if save == "discard":
        assert not episodes
        assert "validated" not in events
        assert "result_prompt" not in events
    else:
        assert len(episodes) == 1
        metadata = yaml.safe_load((episodes[0] / "metadata.yaml").read_text())
        assert metadata["result"] == "success"
        assert metadata["recording_status"] == "finished"
        assert metadata["video_enabled"] == (not no_video)
        expected_excluded = set(record_episode.TRACER_TOPICS) if no_tracer else set()
        if no_video:
            expected_excluded.update(("/camera/compressed", "/camera/image"))
        assert set(metadata["topics_excluded"]) == expected_excluded
        saved_topics = yaml.safe_load((episodes[0] / "topics.yaml").read_text())["topics"]
        assert set(saved_topics) == set(metadata["topics_requested"])
        assert "validated" in events
