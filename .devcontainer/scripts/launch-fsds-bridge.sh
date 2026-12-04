#!/usr/bin/env bash
# Connect the ROS 2 bridge to a running FSDS simulator.
# Usage: launch-fsds-bridge [host]
set -euo pipefail

# humble's setup.bash reads unset variables. nounset must be off while sourcing it.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash
set -u

HOST="${1:-${FSDS_HOST:-host.docker.internal}}"

exec ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py "host:=${HOST}"
