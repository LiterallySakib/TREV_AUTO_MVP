#!/usr/bin/env bash
set -e

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [ -f /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash
fi

if [ -f /workspaces/fsds_ros2/ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /workspaces/fsds_ros2/ws/install/setup.bash
fi

export FSDS_HOST="${FSDS_HOST:-host.docker.internal}"
export PYTHONPATH="/root/Formula-Student-Driverless-Simulator/python${PYTHONPATH:+:$PYTHONPATH}"

exec "$@"
