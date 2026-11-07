FROM ros:jazzy-ros-base-noble

ARG USERNAME=ubuntu
ARG NEOVIM_VERSION=v0.12.2
ARG FZF_VERSION=0.74.3
ARG STARSHIP_VERSION=v1.26.0
ARG DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ---------------------------------------------------------------------------
# General development + ROS dependencies
# ---------------------------------------------------------------------------

RUN apt-get update && apt-get install -y --no-install-recommends \
    sudo \
    zsh \
    curl \
    ca-certificates \
    git \
    git-lfs \
    openssh-client \
    nix-bin \
    software-properties-common \
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    python3-dev \
    python3-numpy \
    python3-pip \
    python3-scipy \
    python3-venv \
    python3-vcstool \
    libegl1 \
    libgl1 \
    libglx-mesa0 \
    libosmesa6 \
    ros-dev-tools \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-rosbag2-storage-mcap \
    # RGB-only camera drivers: D455f, OAK-D Pro (DepthAI ROS v2), ZED 2i (UVC).
    # Keep DepthAI v2 to match the already-qualified host configuration.
    ros-jazzy-realsense2-camera \
    ros-jazzy-depthai-ros \
    ros-jazzy-depthai-bridge \
    ros-jazzy-depthai-examples \
    ros-jazzy-usb-cam \
    ros-jazzy-image-transport \
    ros-jazzy-cv-bridge \
    v4l-utils \
    ros-jazzy-mujoco-ros2-control \
    ros-jazzy-mujoco-ros2-control-demos \
    ros-jazzy-tf2-tools \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rqt-graph \
    ros-jazzy-topic-tools \
    can-utils \
    usbutils \
    iproute2 \
    bat \
    eza \
    zoxide \
    ripgrep \
    fd-find \
    clangd \
    cmake-format \
    gdb \
    jq \
    nodejs \
    npm \
    tmux \
    unzip \
    python3-serial \
    libcli11-dev \
    && rm -rf /var/lib/apt/lists/*

RUN python3 -m pip install \
    --break-system-packages \
    --no-cache-dir \
    --root-user-action=ignore \
    --no-deps \
    absl-py==2.5.0 \
    daqp==0.9.1 \
    etils==1.14.0 \
    fsspec==2026.7.0 \
    glfw==2.10.2 \
    mink==1.3.0 \
    mujoco==3.12.0 \
    PyOpenGL==3.1.10 \
    qpsolvers==4.13.0

# ---------------------------------------------------------------------------
# OpenArm CAN dependency
# ---------------------------------------------------------------------------

RUN add-apt-repository -y ppa:openarm/main \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        libopenarm-can-dev \
        openarm-can-utils \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# Development user
# ---------------------------------------------------------------------------

RUN usermod --shell /usr/bin/zsh "${USERNAME}" \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" \
        > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}"

RUN usermod --shell /usr/bin/zsh "${USERNAME}" \
    && usermod -aG dialout "${USERNAME}" \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" \
        > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}"

# Ubuntu calls fd "fdfind"; LazyVim/tools normally expect "fd".
RUN ln -s /usr/bin/fdfind /usr/local/bin/fd

# cmake-format installs the linter as "cmake-lint"; nvim-lint expects
# "cmakelint".
RUN ln -s /usr/bin/cmake-lint /usr/local/bin/cmakelint

# ---------------------------------------------------------------------------
# Neovim
# ---------------------------------------------------------------------------

RUN ARCH="$(dpkg --print-architecture)" \
    && case "${ARCH}" in \
        amd64) NVIM_ARCH="x86_64" ;; \
        arm64) NVIM_ARCH="arm64" ;; \
        *) echo "Unsupported architecture: ${ARCH}" && exit 1 ;; \
    esac \
    && curl -fsSL \
       "https://github.com/neovim/neovim/releases/download/${NEOVIM_VERSION}/nvim-linux-${NVIM_ARCH}.tar.gz" \
       -o /tmp/nvim.tar.gz \
    && mkdir -p /opt/nvim \
    && tar \
       -xzf /tmp/nvim.tar.gz \
       -C /opt/nvim \
       --strip-components=1 \
    && ln -s /opt/nvim/bin/nvim /usr/local/bin/nvim \
    && rm /tmp/nvim.tar.gz

# LazyVim prerequisite.
RUN npm install --global tree-sitter-cli

# XML formatter used by the shared LazyVim config.
RUN npm install --global prettier @prettier/plugin-xml

# Shell tools required by the optional host ZDOTDIR configuration. The stock
# Noble fzf predates `fzf --zsh`, so install a current pinned release.
RUN ARCH="$(dpkg --print-architecture)" \
    && case "${ARCH}" in \
        amd64) FZF_ARCH="amd64"; STARSHIP_ARCH="x86_64" ;; \
        arm64) FZF_ARCH="arm64"; STARSHIP_ARCH="aarch64" ;; \
        *) echo "Unsupported architecture: ${ARCH}" && exit 1 ;; \
    esac \
    && FZF_ASSET="fzf-${FZF_VERSION}-linux_${FZF_ARCH}.tar.gz" \
    && curl -fsSL \
        "https://github.com/junegunn/fzf/releases/download/v${FZF_VERSION}/${FZF_ASSET}" \
        -o "/tmp/${FZF_ASSET}" \
    && curl -fsSL \
        "https://github.com/junegunn/fzf/releases/download/v${FZF_VERSION}/fzf_${FZF_VERSION}_checksums.txt" \
        -o /tmp/fzf-checksums.txt \
    && grep " ${FZF_ASSET}$" /tmp/fzf-checksums.txt | (cd /tmp && sha256sum -c -) \
    && tar -xzf "/tmp/${FZF_ASSET}" -C /usr/local/bin fzf \
    && STARSHIP_ASSET="starship-${STARSHIP_ARCH}-unknown-linux-musl.tar.gz" \
    && curl -fsSL \
        "https://github.com/starship/starship/releases/download/${STARSHIP_VERSION}/${STARSHIP_ASSET}" \
        -o "/tmp/${STARSHIP_ASSET}" \
    && curl -fsSL \
        "https://github.com/starship/starship/releases/download/${STARSHIP_VERSION}/${STARSHIP_ASSET}.sha256" \
        -o "/tmp/${STARSHIP_ASSET}.sha256" \
    && printf '%s  %s\n' "$(< "/tmp/${STARSHIP_ASSET}.sha256")" "${STARSHIP_ASSET}" \
        | (cd /tmp && sha256sum -c -) \
    && tar -xzf "/tmp/${STARSHIP_ASSET}" -C /usr/local/bin starship \
    && rm -f /tmp/fzf-checksums.txt "/tmp/${FZF_ASSET}" "/tmp/${STARSHIP_ASSET}" "/tmp/${STARSHIP_ASSET}.sha256"

# Named volumes mounted at these paths retain the development user's ownership.
RUN mkdir -p \
        "/home/${USERNAME}/.config" \
        "/home/${USERNAME}/.local/share/nvim" \
        "/home/${USERNAME}/.local/state/nvim" \
        "/home/${USERNAME}/.local/state/zsh" \
        "/home/${USERNAME}/.cache/nvim" \
        "/home/${USERNAME}/.cache/zsh" \
    && chown -R "${USERNAME}:${USERNAME}" \
        "/home/${USERNAME}/.config" \
        "/home/${USERNAME}/.local" \
        "/home/${USERNAME}/.cache"

# Mason builds some editor tools, including the Nix nil language server, from
# Rust sources. Ubuntu Noble's rustc is too old for nil, so use Rustup stable.
# nil also calls the `nix` command at build time; nix-bin provides it.
RUN curl -fsSL https://sh.rustup.rs -o /tmp/rustup-init.sh \
    && chmod +x /tmp/rustup-init.sh \
    && sudo -u "${USERNAME}" \
        HOME="/home/${USERNAME}" \
        CARGO_HOME="/home/${USERNAME}/.cargo" \
        RUSTUP_HOME="/home/${USERNAME}/.rustup" \
        /tmp/rustup-init.sh -y --profile minimal --default-toolchain stable \
    && rm /tmp/rustup-init.sh

# ---------------------------------------------------------------------------
# ROS shell setup
# ---------------------------------------------------------------------------

# Only the Linux NVIDIA profile needs CUDA/ZED. Install late so existing
# development-tool layers remain reusable by all profiles.
ARG INSTALL_ZED_SDK=false
COPY .devcontainer/install-zed-sdk.sh /tmp/install-zed-sdk.sh
RUN if [ "${INSTALL_ZED_SDK}" = "true" ]; then \
        if [ "$(dpkg --print-architecture)" = "amd64" ]; then \
            bash /tmp/install-zed-sdk.sh "${USERNAME}"; \
        else \
            echo "Skipping x86-only ZED SDK installer on ARM64; install a Jetson-compatible SDK separately if needed."; \
        fi; \
    fi \
    && rm /tmp/install-zed-sdk.sh

ENV ROS_WS=/workspace
ENV PATH="/home/${USERNAME}/.cargo/bin:/home/${USERNAME}/.local/bin:${PATH}"

RUN cat <<'EOF' >> /etc/zsh/zshrc

# ROS 2 Jazzy
source /opt/ros/jazzy/setup.zsh

# Source the local workspace after it has been built.
if [[ -f "${ROS_WS}/install/setup.zsh" ]]; then
    source "${ROS_WS}/install/setup.zsh"
fi
EOF

USER ${USERNAME}

WORKDIR /workspace
