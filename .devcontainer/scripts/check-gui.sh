#!/usr/bin/env bash
# Confirm the container can talk to the Windows display.
set -euo pipefail

echo "DISPLAY=${DISPLAY:-unset}"
echo "QT_QPA_PLATFORM=${QT_QPA_PLATFORM:-unset}"
echo "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-unset}"

if [ ! -S /tmp/.X11-unix/X0 ]; then
  echo "No X11 socket at /tmp/.X11-unix/X0." >&2
  echo "WSLg is not mounted. On the host, check 'wsl -l' and set WSLG_X11_SOCKET in .devcontainer/.env, then recreate the container." >&2
  exit 1
fi

xdpyinfo >/tmp/xdpyinfo.out
head -n 5 /tmp/xdpyinfo.out
echo
echo "Display is open. Next:"
echo "  xclock"
echo "  rqt_graph"
echo "  rviz2"
