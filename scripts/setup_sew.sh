#!/usr/bin/env bash
# Install the SEW / XRT Python environment *inside* the container.
# Only the private signed wheel/license bundle must be supplied separately.
set -euo pipefail

# The same manifest used by the ROS workspace pins SEW, but its checkout
# remains outside src/ so it does not participate in the colcon build.
SEW_MANIFEST="${SEW_MANIFEST:-/workspace/upstream.repos.lock}"
SEW_DIR="${SEW_DIR:-$HOME/openarm_teleop}"
SEW_PRIVATE_DIR="${SEW_PRIVATE_DIR:-/workspace/.sew_private}"
SEW_PYTHON="${SEW_PYTHON:-/usr/bin/python3.12}"

if [[ ! -f "$SEW_MANIFEST" ]]; then
    echo "SEW setup: missing lock manifest: $SEW_MANIFEST" >&2
    exit 1
fi

# Read upstream URL and commit from the version-controlled lock file.
# SEW_REPO_URL and SEW_REF may explicitly override the lock for development.
mapfile -t sew_repo_settings < <(
    python3 - "$SEW_MANIFEST" <<'PYCODE'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as stream:
    manifest = yaml.safe_load(stream)
entry = manifest["repositories"]["openarm_teleop"]
if entry.get("type") != "git":
    raise SystemExit("openarm_teleop must be a Git repository")
print(entry["url"])
print(entry["version"])
PYCODE
)
if ((${#sew_repo_settings[@]} != 2)); then
    echo "SEW setup: failed to load openarm_teleop from $SEW_MANIFEST" >&2
    exit 1
fi
SEW_REPO_URL="${SEW_REPO_URL:-${sew_repo_settings[0]}}"
SEW_REF="${SEW_REF:-${sew_repo_settings[1]}}"
if [[ ! "$SEW_REF" =~ ^[[:xdigit:]]{40}$ ]]; then
    echo "SEW setup: expected a full 40-character Git commit in lock file, got '$SEW_REF'" >&2
    exit 1
fi

for tool in git uv curl jq unzip sha256sum python3; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "SEW setup: missing dependency: $tool" >&2
        exit 1
    fi
done
if [[ ! -x "$SEW_PYTHON" ]]; then
    echo "SEW setup: Python not found at $SEW_PYTHON" >&2
    exit 1
fi

# Host-key trust is fetched from GitHub's HTTPS API, rather than blindly
# accepting whatever SSH host key is presented during an unattended clone.
prepare_github_known_hosts() {
    if [[ "$SEW_REPO_URL" != git@github.com:* ]]; then
        return 0
    fi
    mkdir -p "$HOME/.ssh"
    chmod 700 "$HOME/.ssh"
    local known_hosts="$HOME/.ssh/known_hosts"
    if ssh-keygen -F github.com -f "$known_hosts" >/dev/null 2>&1; then
        return 0
    fi
    local keys
    keys="$(curl --fail --silent --show-error --location https://api.github.com/meta |
        jq -er '.ssh_keys | map("github.com " + .) | join("\n")')"
    if [[ -z "$keys" ]]; then
        echo 'SEW setup: unable to get GitHub SSH host keys' >&2
        exit 1
    fi
    printf '%s\n' "$keys" >>"$known_hosts"
    chmod 600 "$known_hosts"
}

if [[ ! -d "$SEW_DIR/.git" ]]; then
    if [[ -e "$SEW_DIR" ]]; then
        echo "SEW setup: $SEW_DIR exists but is not a Git checkout; refusing to overwrite it" >&2
        exit 1
    fi
    prepare_github_known_hosts
    echo "=== Cloning SEW: $SEW_REPO_URL ==="
    git clone "$SEW_REPO_URL" "$SEW_DIR"
else
    echo "=== Reusing SEW checkout at $SEW_DIR ==="
fi

# Verify that an existing checkout corresponds to the expected upstream.
# Avoid switching an unrelated repository to our deployment commit.
actual_origin="$(git -C "$SEW_DIR" remote get-url origin)"
if [[ "$actual_origin" != "$SEW_REPO_URL" ]]; then
    echo "SEW setup: origin mismatch: $actual_origin (expected $SEW_REPO_URL)" >&2
    exit 1
fi

if ! git -C "$SEW_DIR" cat-file -e "$SEW_REF^{commit}" 2>/dev/null; then
    git -C "$SEW_DIR" fetch origin "$SEW_REF"
fi
# Don't discard manual local changes in the SEW checkout.
if [[ -n "$(git -C "$SEW_DIR" status --porcelain --untracked-files=no)" ]]; then
    echo "SEW setup: checkout has local modifications; refusing to change revisions" >&2
    exit 1
fi
git -C "$SEW_DIR" checkout --detach "$SEW_REF"
git -C "$SEW_DIR" submodule sync --recursive
# Enactic's openarm_can submodule uses git@github.com:... in .gitmodules.
# Prefer HTTPS for all GitHub submodules, including nested ones. Config is
# scoped to this invocation and inherited by Git's child clone processes.
git -c 'url.https://github.com/.insteadOf=git@github.com:' \
    -c 'url.https://github.com/.insteadOf=ssh://git@github.com/' \
    -C "$SEW_DIR" submodule update --init --recursive

printf 'SEW source revision: '
git -C "$SEW_DIR" rev-parse --short HEAD

echo "=== Installing SEW/XRT dependencies using $SEW_PYTHON ==="
(
    cd "$SEW_DIR"
    uv sync --python "$SEW_PYTHON" --extra devices --extra test --inexact
)

case "$(uname -m)" in
x86_64)
    bundle_file='geo_kin-robot-danger-lab-2027-09-17.zip'
    bundle_subdir='robot-danger-lab'
    arch='x86_64'
    wheel_suffix='x86_64.whl'
    ;;
aarch64 | arm64)
    bundle_file='geo_kin-robot-danger-lab-openarm-jetson-arm64-2027-09-17.zip'
    bundle_subdir='jetson-openarm-arm64'
    arch='aarch64'
    wheel_suffix='aarch64.whl'
    ;;
*)
    echo "SEW setup: unsupported CPU architecture: $(uname -m)" >&2
    exit 1
    ;;
esac

# The repo and its open-source deps are installed even if a private wheel has
# not yet been supplied. The physical teleop launch will require provisioning.
if [[ ! -f "$SEW_PRIVATE_DIR/$bundle_file" ]]; then
    echo
    echo "SEW open-source dependencies installed, but the licensed $arch solver was not provisioned."
    echo "Copy $bundle_file into $SEW_PRIVATE_DIR, then rerun:"
    echo "  bash /workspace/scripts/setup_sew.sh"
    exit 0
fi

echo "=== Verifying and provisioning private geo_kin wheel ($arch) ==="
mkdir -p "$SEW_PRIVATE_DIR/extracted/$arch"
# Ensure others cannot read the signed license. This directory is gitignored.
chmod 700 "$SEW_PRIVATE_DIR"
unzip -oq "$SEW_PRIVATE_DIR/$bundle_file" -d "$SEW_PRIVATE_DIR/extracted/$arch"
bundle_dir="$SEW_PRIVATE_DIR/extracted/$arch/$bundle_subdir"
if [[ ! -f "$bundle_dir/SHA256SUMS" || ! -f "$bundle_dir/geo_kin_license.toml" ]]; then
    echo "SEW setup: bundle is incomplete: $bundle_dir" >&2
    exit 1
fi
(
    cd "$bundle_dir"
    sha256sum -c SHA256SUMS
)

wheel=''
for candidate in "$bundle_dir"/geo_kin-*.whl; do
    if [[ "$candidate" == *"$wheel_suffix" ]]; then
        wheel="$candidate"
        break
    fi
done
if [[ -z "$wheel" ]]; then
    echo "SEW setup: no compatible $arch wheel in the bundle" >&2
    exit 1
fi

license_file="$SEW_PRIVATE_DIR/geo_kin_license.toml"
cp "$bundle_dir/geo_kin_license.toml" "$license_file"
chmod 600 "$license_file"

"$SEW_DIR/.venv/bin/geo-kin-provision" register \
    --product openarm \
    --wheel "$wheel" \
    --license "$license_file" \
    --name "robot-danger-lab-$arch" \
    --activate --replace
(
    cd "$SEW_DIR"
    .venv/bin/geo-kin-provision install --product openarm
)

GEO_KIN_LICENSE="$license_file" "$SEW_DIR/.venv/bin/python" -c \
    'import geo_kin; geo_kin.RetargetSession(robot="openarm"); print("SEW licensed solver OK")'
echo 'SEW setup complete. Hardware is NOT started by this installer.'
