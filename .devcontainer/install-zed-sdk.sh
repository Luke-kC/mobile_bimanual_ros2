#!/usr/bin/env bash
# Invoked as root during the NVIDIA image build, not on the host.
set -euo pipefail
DEV_USER="${1:-ubuntu}"

if [[ "$(dpkg --print-architecture)" != amd64 ]]; then
    echo 'The pinned ZED SDK installer supports Ubuntu 24.04 amd64 only.' >&2
    exit 1
fi

SDK_URL=https://download.stereolabs.com/zedsdk/5.5.1/cu12_trt10/ubuntu24
SDK_SHA256=0c282d59630cb14b2171b8a92c8ed5de09943c3e05d569782126f1adf26ef87f

curl -fsSL --retry 3 \
    https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb \
    -o /tmp/cuda-keyring.deb
dpkg -i /tmp/cuda-keyring.deb
apt-get update
# No cuda-drivers or host kernel modules. Omit CUDA GUI/profiling tools.
apt-get install -y --no-install-recommends \
    cuda-minimal-build-12-8 cuda-libraries-dev-12-8 \
    zstd wget less file udev libusb-1.0-0-dev libpng-dev libgomp1
rm -f /tmp/cuda-keyring.deb
apt-get clean
rm -rf /var/lib/apt/lists/*

curl -fsSL --retry 3 "$SDK_URL" -o /tmp/zed-sdk.run
echo "$SDK_SHA256  /tmp/zed-sdk.run" | sha256sum -c -
# Verified against the 5.5.1 installer: silent accepts the license and allows
# root in Docker; skip_python avoids pip and the NumPy 2 / SciPy conflict.
# This is an explicit license acceptance when building the NVIDIA profile.
bash /tmp/zed-sdk.run --nox11 --noprogress -- \
    silent skip_tools skip_cuda skip_python skip_drivers
rm /tmp/zed-sdk.run
# SDK 5.5 installs root:zed with mode 770, including its CMake files.
# The installer adds only the installing user (root); grant the development
# user access too, or post-create will silently skip the wrapper build.
usermod -aG zed "$DEV_USER"
sudo -u "$DEV_USER" test -r /usr/local/zed/zed-config.cmake
test -f /usr/local/zed/zed-config.cmake
test -x /usr/local/cuda-12.8/bin/nvcc
echo /usr/local/cuda-12.8/lib64 > /etc/ld.so.conf.d/cuda-12-8.conf
ldconfig
apt-get clean
rm -rf /var/lib/apt/lists/*
