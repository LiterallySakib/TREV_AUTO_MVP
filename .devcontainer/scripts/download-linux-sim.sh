#!/usr/bin/env bash
# Download the FSDS v2.2.0 Linux binary onto the fsds-sim volume.
# On this Windows machine, run fsds-v2.2.0-windows.zip on the host instead.
# The Unreal sim needs a GPU and a display the ROS container does not provide.
set -euo pipefail

DEST="${FSDS_SIM_ROOT:-/opt/fsds}"
URL="https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator/releases/download/v2.2.0/fsds-v2.2.0-linux.zip"
SETTINGS_SRC="/workspaces/fsds_ros2/sim/settings.json"

mkdir -p "${DEST}"

if [ ! -x "${DEST}/fsds-v2.2.0-linux/FSDS.sh" ]; then
  echo "Downloading ${URL}"
  wget -O /tmp/fsds-linux.zip "${URL}"
  unzip -q /tmp/fsds-linux.zip -d "${DEST}"
  rm -f /tmp/fsds-linux.zip
fi

if [ ! -f "${DEST}/settings.json" ]; then
  cp "${SETTINGS_SRC}" "${DEST}/settings.json"
fi

echo "Linux sim is on ${DEST}"
find "${DEST}" -maxdepth 2 -name 'FSDS.sh' -print
