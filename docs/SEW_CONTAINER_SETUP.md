# SEW / XRT environment in the ROS 2 devcontainer

This document configures the **container to manage its own** SEW repository,
Python interpreter, XR dependencies, and licensed `geo_kin` solver. Nothing
is imported from the host's Python environment; `/host-home` is not used.

## Architecture

- Git source: `https://github.com/Robin0265/openarm_teleop.git`, pinned by `upstream.repos.lock` (recursive submodules).
- Container checkout: `/home/ubuntu/openarm_teleop` (independent of `/workspace`).
- SEW venv: `/home/ubuntu/openarm_teleop/.venv` using Python **3.12**.
- ROS: `/workspace` using the system ROS 2 Jazzy Python 3.12.
- These are separate Python environments. SEW ↔ ROS communicate on
  loopback UDP (`127.0.0.1`); no `rclpy` package is installed in the SEW venv.
- Private signed solver: `/workspace/.sew_private/` (Git-ignored,
  Docker-build-context-ignored). The installer verifies the ZIP's internal
  SHA256SUMS and registers the matching wheel with `geo-kin-provision`.

## One-time preparation (on the host)

From the **root of your ROS repository**:

```bash
mkdir -p .sew_private
chmod 700 .sew_private
# For Kubuntu x86_64:
cp ~/Downloads/geo_kin-robot-danger-lab-2027-09-17.zip .sew_private/
# For the later aarch64 Jetson, also transfer its separate licensed ZIP:
# cp /path/to/geo_kin-robot-danger-lab-openarm-jetson-arm64-2027-09-17.zip .sew_private/
```

These files are private licensed binaries/credentials, **not** files to
commit to Git. The supplied bundles include an organization-specific license
and expire September 17, 2027. Transfer the ARM64 bundle separately to the
Jetson when migrating; an x86_64 wheel cannot run on ARM64.

The repository is publicly accessible over HTTPS; an SSH agent is not needed.
Both `upstream.repos` and `upstream.repos.lock` list the SEW repository.
`scripts/import_upstream.sh` intentionally excludes it from the ROS `src/`
import; `scripts/setup_sew.sh` installs it separately under `/home/ubuntu/`.
The **lock file** controls its exact commit and submodule versions.
To upgrade, deliberately update the lock commit and recreate/rerun setup.

## Install / rebuild

The `.devcontainer/post-create.sh` now runs `scripts/setup_sew.sh` after
installing `uv`. To install in the **currently running** devcontainer without
a rebuild (if `ssh-keygen`, `git`, `uv`, etc. are available), run:

```bash
cd /workspace
bash scripts/setup_sew.sh
```

On a fresh devcontainer, rebuilding/recreating the container installs the
checkout and its dependencies automatically. The installer checks out the exact commit in `upstream.repos.lock`, including
its pinned submodules, even for an existing checkout. It refuses to overwrite
local changes. To test another revision without editing the lock, explicitly
override with `SEW_REF=<full_git_commit_sha>`; commit the updated lock after
validation for reproducible Jetson deployments.

The installer handles incomplete setup safely: if the appropriate private
bundle ZIP isn't present, it installs SEW and XRT dependencies and prints a
message; it **does not** provision the solver. After adding the ZIP, rerun
`bash scripts/setup_sew.sh`.

Check the installed interpreter and solver **inside the container**:

```bash
/home/ubuntu/openarm_teleop/.venv/bin/python -V
GEO_KIN_LICENSE=/workspace/.sew_private/geo_kin_license.toml \
  /home/ubuntu/openarm_teleop/.venv/bin/python -c \
  'import geo_kin; geo_kin.RetargetSession(robot="openarm"); print("Solver OK")'
```

## Run (two terminals, both inside the devcontainer)

The Linux / Linux NVIDIA profiles use `--network=host`, which exposes the
container's XR receiver to the Quest on the host IP; it also allows the
local SEW worker and ROS bridge to use `127.0.0.1`. **Host networking does
not share the host's filesystem or Python packages.** For another container
profile, ensure the XR TCP/UDP transport is reachable or use host networking.

```bash
# Terminal 1 — physical robot and guarded controllers
ros2 launch mobile_bimanual_bringup supervised_robot.launch.py use_fake_hardware:=false
```

```bash
# Terminal 2 — mode change, solver-provided ready pose, then live XR
ros2 launch mobile_bimanual_teleop sew_teleop.launch.py
```

`sew_teleop.launch.py` defaults to the container-owned checkout in
`~/openarm_teleop` and sets the private license path explicitly for the
solver process. You no longer need `sew_dir:=/host-home/...` or symlinks to
`/home/lukec`.

**Safety:** Terminal 2 can initiate physical arm movement. Do the first test
with a clear workspace, E-stop accessible, and an observer. First validate
that the verified solver pose matches the expected OpenArm joint order and
that the robot enters `manipulation` as intended. Do not run the upstream
`--hardware` mode in parallel with ROS hardware controllers.

## Jetson notes

The arm64 licensed solver is a different wheel, automatically selected by
`uname -m`. The general `Dockerfile` is multi-architecture where dependencies
allow, and the pinned **x86-only ZED SDK install is skipped** on ARM64 to
avoid a known build error. This is **not a validated end-to-end Jetson image**:
JetPack/NVIDIA runtime, USB/CAN access, any required Jetson ZED SDK, and
upstream XRT/OpenArm dependencies still need on-device testing.

Provision the Git checkout and private bundle within the Jetson container,
not from the original laptop's `/home/lukec` files. Network host mode means
the Quest client targets the Jetson's reachable network IP when migrated.
