"""Exercise devcontainer startup without touching Docker or starting containers."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
CONFIG = str(ROOT / ".devcontainer/linux/devcontainer.json")

MOCK = """#!/usr/bin/env python3
import json
import os
from pathlib import Path
import sys

command = Path(sys.argv[0]).name
args = sys.argv[1:]
with open(os.environ['DEV_TEST_LOG'], 'a') as log:
    log.write(json.dumps([command, *args]) + '\\n')
containers = json.loads(os.environ['DEV_TEST_CONTAINERS'])
if command == 'docker':
    if args[0] == 'ps':
        print('\\n'.join(container['id'] for container in containers))
    elif args[0] == 'inspect':
        if os.environ.get('DEV_TEST_INSPECT_FAIL'):
            sys.exit(1)
        container = next(c for c in containers if c['id'] == args[-1])
        print(str(container['running']).lower(), container['config'])
    elif args[0] == 'rm':
        sys.exit(int(os.environ.get('DEV_TEST_RM_STATUS', '0')))
elif command == 'devcontainer' and args[0] == 'up':
    sys.exit(int(os.environ.get('DEV_TEST_UP_STATUS', '0')))
"""


class DevStartupTest(unittest.TestCase):
    def run_dev(self, containers, command="up", **extra_env):
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory)
            for name in ("docker", "devcontainer"):
                executable = temp / name
                executable.write_text(MOCK)
                executable.chmod(0o755)
            log = temp / "commands.jsonl"
            env = {
                **os.environ,
                "PATH": f"{temp}:{os.environ['PATH']}",
                "HOME": str(temp),
                "ZDOTDIR": str(temp / "no-zsh"),
                "DEVCONTAINER_NVIDIA": "0",
                "DEVCONTAINER_PEDESTAL": "0",
                "DEV_TEST_LOG": str(log),
                "DEV_TEST_CONTAINERS": json.dumps(containers),
                **extra_env,
            }
            result = subprocess.run(
                ["bash", str(ROOT / "scripts/dev"), command],
                env=env, capture_output=True, text=True,
            )
            calls = [json.loads(line) for line in log.read_text().splitlines()]
            return result, calls

    def container(self, config=CONFIG, running=False):
        return {"id": "workspace-container", "config": config, "running": running}

    def test_no_existing_container(self):
        result, calls = self.run_dev([])
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[-1][:2], ["devcontainer", "up"])

    def test_matching_containers_are_reused(self):
        for running in (False, True):
            with self.subTest(running=running):
                result, calls = self.run_dev([self.container(running=running)])
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertFalse(any(call[:2] == ["docker", "rm"] for call in calls))

    def test_stale_container_removed_for_all_startup_commands(self):
        for command in ("up", "shell", "nvim"):
            with self.subTest(command=command):
                result, calls = self.run_dev([self.container(config="old-config")], command)
                self.assertEqual(result.returncode, 0, result.stderr)
                removal = calls.index(["docker", "rm", "workspace-container"])
                startup = next(i for i, call in enumerate(calls)
                               if call[:2] == ["devcontainer", "up"])
                self.assertLess(removal, startup)
                if command != "up":
                    self.assertEqual(calls[-1][:2], ["devcontainer", "exec"])

    def test_running_conflict_is_not_stopped_or_removed(self):
        result, calls = self.run_dev([self.container(config="old-config", running=True)])
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("./scripts/dev stop", result.stderr)
        self.assertFalse(any(call[0] == "devcontainer" or call[1] in ("rm", "stop")
                             for call in calls))

    def test_cleanup_failure_prevents_startup(self):
        result, calls = self.run_dev([self.container(config="old-config")],
                                     DEV_TEST_RM_STATUS="1")
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(any(call[0] == "devcontainer" for call in calls))

    def test_inspection_failure_prevents_startup(self):
        result, calls = self.run_dev([self.container()], DEV_TEST_INSPECT_FAIL="1")
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(any(call[0] == "devcontainer" or call[1] == "rm" for call in calls))

    def test_startup_failure_is_not_retried(self):
        result, calls = self.run_dev([], DEV_TEST_UP_STATUS="7")
        self.assertEqual(result.returncode, 7)
        self.assertEqual(sum(call[:2] == ["devcontainer", "up"] for call in calls), 1)

    def test_workspace_filter_is_used(self):
        _, calls = self.run_dev([])
        self.assertEqual(calls[0], ["docker", "ps", "-aq", "--filter",
                                    f"label=devcontainer.local_folder={ROOT}"])


if __name__ == "__main__":
    unittest.main()
