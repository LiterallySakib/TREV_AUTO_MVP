#!/usr/bin/env bash
# Clone FSDS v2.2.0 onto the fsds-src volume, build AirLib and the ROS 2 bridge,
# then initialize the empty colcon workspace on the ws build volumes.
set -euo pipefail

FSDS_ROOT="${FSDS_ROOT:-/root/Formula-Student-Driverless-Simulator}"
FSDS_TAG="${FSDS_TAG:-v2.2.0}"
FSDS_REPO="${FSDS_REPO:-https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator.git}"
SETTINGS_SRC="/workspaces/fsds_ros2/sim/settings.json"
WS="/workspaces/fsds_ros2/ws"

mkdir -p "${WS}/src" "${FSDS_ROOT}"

BRIDGE_BIN="${FSDS_ROOT}/ros2/install/fsds_ros2_bridge/lib/fsds_ros2_bridge/fsds_ros2_bridge"
if [ -x "${BRIDGE_BIN}" ] && [ -f "${WS}/install/setup.bash" ]; then
  echo "Initial setup is already on Docker volumes:"
  echo "  fsds_ros2_fsds_src   ${FSDS_ROOT}"
  echo "  fsds_ros2_ws_install ${WS}/install"
  echo "Nothing to build."
  exit 0
fi

if [ ! -d "${FSDS_ROOT}/.git" ]; then
  if [ -n "$(ls -A "${FSDS_ROOT}")" ]; then
    echo "FSDS volume is not empty and is not a git checkout: ${FSDS_ROOT}" >&2
    echo "Remove the Docker volume fsds_ros2_fsds_src and create the container again." >&2
    exit 1
  fi
  echo "Cloning FSDS ${FSDS_TAG} into ${FSDS_ROOT}"
  GIT_LFS_SKIP_SMUDGE=1 git clone --branch "${FSDS_TAG}" --depth 1 "${FSDS_REPO}" "${FSDS_ROOT}"
fi

if [ ! -d "${FSDS_ROOT}/AirSim/external/rpclib/include" ] || [ ! -f "${FSDS_ROOT}/ros2/src/fs_msgs/package.xml" ]; then
  echo "Fetching AirSim rpclib and ros2 fs_msgs submodules"
  git -C "${FSDS_ROOT}" submodule update --init AirSim/external/rpclib ros2/src/fs_msgs
fi

if [ ! -f "${FSDS_ROOT}/settings.json" ]; then
  cp "${SETTINGS_SRC}" "${FSDS_ROOT}/settings.json"
fi

if [ ! -f "${FSDS_ROOT}/AirSim/AirLib/lib/libAirLib.a" ]; then
  echo "Building AirLib (this is the slow step)"
  pushd "${FSDS_ROOT}/AirSim" >/dev/null
  ./setup.sh --no-full-poly-car
  ./build.sh
  popd >/dev/null
fi

# humble's setup.bash reads unset variables. nounset must be off while sourcing it.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u

if [ ! -x "${BRIDGE_BIN}" ]; then
  echo "Building fsds_ros2_bridge"
  pushd "${FSDS_ROOT}/ros2" >/dev/null
  rosdep update
  rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
  colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  popd >/dev/null
fi

if [ ! -f "${WS}/install/setup.bash" ] || [ ! -x "${BRIDGE_BIN}" ]; then
  echo "Initializing workspace at ${WS}"
  set +u
  # shellcheck disable=SC1091
  source "${FSDS_ROOT}/ros2/install/setup.bash"
  set -u
  pushd "${WS}" >/dev/null
  # The copy under ws/src expects AirSim at a different path. The running bridge is built above.
  colcon build --symlink-install --packages-skip fsds_ros2_bridge
  popd >/dev/null
fi

echo
echo "Ready. Initial setup is stored on Docker volumes and is kept across restarts:"
echo "  fsds_ros2_fsds_src   ${FSDS_ROOT}"
echo "  fsds_ros2_ws_build   ${WS}/build"
echo "  fsds_ros2_ws_install ${WS}/install"
echo "  fsds_ros2_ws_log     ${WS}/log"
echo "Simulator host: ${FSDS_HOST:-host.docker.internal}:41451"
echo "Launch the bridge with: bash /workspaces/fsds_ros2/.devcontainer/scripts/launch-fsds-bridge.sh"
