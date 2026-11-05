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


@pytest.mark.parametrize("stop", ["enter", "ctrl_c"])
@pytest.mark.parametrize("save", ["yes", "discard", "cancel_discard"])
def test_stop_and_save(tmp_path, monkeypatch, stop, save):
    manifest = tmp_path / "topics.yaml"
    manifest.write_text(yaml.safe_dump({
        "schema_version": 1,
        "topics": {"/test": {"type": "std_msgs/msg/String", "required": True}},
    }))
    output = tmp_path / "episodes"
    monkeypatch.setattr(sys, "argv", [
        "record_episode.py", "--manifest", str(manifest), "--output", str(output),
    ])
    monkeypatch.setattr(record_episode.shutil, "which", lambda _: "/usr/bin/ros2")
    monkeypatch.setattr(record_episode, "graph", lambda: {"/test": "std_msgs/msg/String"})
    events = []

    class Recorder:
        pid = 12345

        def poll(self):
            return None

        def wait(self, timeout):
            events.append("finalized")
            return 0

    monkeypatch.setattr(record_episode.subprocess, "Popen", lambda *a, **kw: Recorder())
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
        assert "validated" in events
