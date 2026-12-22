FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    FSDS_TAG=v2.2.0 \
    FSDS_ROOT=/root/Formula-Student-Driverless-Simulator \
    FSDS_SIM_ROOT=/opt/fsds \
    FSDS_HOST=host.docker.internal \
    COLCON_WS=/workspaces/fsds_ros2/ws

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        ccache \
        gdb \
        libboost-dev \
        clang-12 \
        cmake \
        ninja-build \
        git \
        git-lfs \
        libc++-12-dev \
        libc++abi-12-dev \
        libcurl4-openssl-dev \
        libeigen3-dev \
        libopencv-dev \
        libyaml-cpp-dev \
        pkg-config \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        python3-vcstool \
        rsync \
        sudo \
        unzip \
        wget \
        ros-humble-ament-cmake \
        ros-humble-ament-cmake-auto \
        ros-humble-cv-bridge \
        ros-humble-geometry-msgs \
        ros-humble-rosidl-default-generators \
        ros-humble-rosidl-default-runtime \
        ros-humble-image-transport \
        ros-humble-joy \
        ros-humble-nav-msgs \
        ros-humble-rclcpp \
        curl \
        mesa-utils \
        libgl1-mesa-dri \
        libglx-mesa0 \
        ros-humble-rqt \
        ros-humble-rqt-graph \
        ros-humble-rqt-image-view \
        ros-humble-rviz2 \
        ros-humble-sensor-msgs \
        ros-humble-tf2-geometry-msgs \
        ros-humble-tf2-ros \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init || true \
    && rosdep update

# numpy stays on 1.x so it matches the ROS 2 Humble modules.
# Torch is the CPU build: this container has no GPU.
# ultralytics depends on opencv-python; replace that with the headless build.
# setuptools 71+ calls packaging.canonicalize_version(strip_trailing_zero=...),
# which Ubuntu 22.04's packaging 21.3 does not accept. ament_cmake_python then
# fails while building message packages. Pin setuptools after the other installs.
RUN pip3 install --no-cache-dir \
        "numpy<2" \
        msgpack-rpc-python \
        pillow \
        PyYAML \
        pandas \
        matplotlib \
        tqdm \
        scipy \
        opencv-python-headless \
    && pip3 install --no-cache-dir torch torchvision --index-url https://download.pytorch.org/whl/cpu \
    && pip3 install --no-cache-dir open3d ultralytics \
    && pip3 uninstall -y opencv-python opencv-contrib-python || true \
    && pip3 install --no-cache-dir msgpack-rpc-python \
    && pip3 install --no-cache-dir opencv-python-headless \
    && pip3 install --no-cache-dir 'setuptools==70.3.0'

# Official desktop-lite 1.2.10 (Fluxbox + TigerVNC + noVNC).
# https://github.com/devcontainers/features/tree/main/src/desktop-lite
ARG DESKTOP_LITE_REF=f15b529848d77c462d1bf8004c0ff465e124fdd3
ADD https://raw.githubusercontent.com/devcontainers/features/${DESKTOP_LITE_REF}/src/desktop-lite/install.sh /tmp/desktop-lite-install.sh
RUN chmod +x /tmp/desktop-lite-install.sh \
    && USERNAME=root PASSWORD=vscode WEBPORT=6080 VNCPORT=5901 /tmp/desktop-lite-install.sh \
    && rm -f /tmp/desktop-lite-install.sh

ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1 \
    VNC_RESOLUTION=1440x768x16 \
    VNC_PASSWORD=vscode \
    XDG_RUNTIME_DIR=/tmp/runtime-root

RUN printf '%s\n' \
        'source /opt/ros/humble/setup.bash' \
        '[ -f /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash ] && source /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash' \
        '[ -f /workspaces/fsds_ros2/ws/install/setup.bash ] && source /workspaces/fsds_ros2/ws/install/setup.bash' \
        'export FSDS_HOST="${FSDS_HOST:-host.docker.internal}"' \
        'export DISPLAY="${DISPLAY:-:1}"' \
        'export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/tmp/runtime-root}"' \
        'mkdir -p "$XDG_RUNTIME_DIR"' \
        'chmod 700 "$XDG_RUNTIME_DIR"' \
        'export PYTHONPATH="/root/Formula-Student-Driverless-Simulator/python${PYTHONPATH:+:$PYTHONPATH}"' \
        >> /root/.bashrc

COPY scripts/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh

COPY scripts/install-slam.sh /tmp/install-slam.sh
RUN bash /tmp/install-slam.sh

WORKDIR /workspaces/fsds_ros2

ENTRYPOINT ["/usr/local/share/desktop-init.sh", "/ros_entrypoint.sh"]
CMD ["sleep", "infinity"]
