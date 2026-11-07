#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mkdir -p "$ROOT/src"
cd "$ROOT"

if [[ -s "$ROOT/upstream.repos.lock" ]]; then
    MANIFEST="$ROOT/upstream.repos.lock"
else
    MANIFEST="$ROOT/upstream.repos"
fi

echo "Importing upstream dependencies from $(basename "$MANIFEST")"
# SEW is tracked by the same manifests, but is installed into a separate
# Python environment outside the ROS colcon src tree by setup_sew.sh.
# Exclude it from the vcs import to avoid an unintended colcon package.
python3 - "$MANIFEST" <<'PYCODE' | vcs import src
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as manifest_file:
    manifest = yaml.safe_load(manifest_file)

repos = manifest.get("repositories", {})
repos.pop("openarm_teleop", None)
print(yaml.safe_dump({"repositories": repos}, sort_keys=False), end="")
PYCODE
