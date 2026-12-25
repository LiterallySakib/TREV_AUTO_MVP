#!/usr/bin/env bash
set -euo pipefail

exec 9>/tmp/trev-fsds-session.lock
if ! flock -n 9; then
    echo 'An FSDS session is already running. Use its terminal or stop it with Ctrl+C.' >&2
    exit 1
fi

if (echo >/dev/tcp/127.0.0.1/8765) 2>/dev/null; then
    echo 'Foxglove port 8765 is already in use. Stop the previous SLAM launch before starting this session.' >&2
    exit 1
fi

slam_log=$(mktemp)
slam_pid=
bridge_pid=

cleanup() {
    if [[ -n $bridge_pid ]]; then
        kill -TERM "$bridge_pid" 2>/dev/null || true
        wait "$bridge_pid" 2>/dev/null || true
    fi
    if [[ -n $slam_pid ]]; then
        kill -TERM "$slam_pid" 2>/dev/null || true
        wait "$slam_pid" 2>/dev/null || true
    fi
    rm -f -- "$slam_log"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ros2 launch fsds_slam slam.launch.py foxglove:=true > >(tee "$slam_log") 2>&1 &
slam_pid=$!

for ((attempt = 0; attempt < 30; attempt++)); do
    if grep -Fq 'Waiting for /testing_only/track' "$slam_log" &&
        grep -Fq 'Server listening on port 8765' "$slam_log"; then
        break
    fi
    if ! kill -0 "$slam_pid" 2>/dev/null || ((attempt == 29)); then
        echo 'SLAM or Foxglove did not become ready. Check the launch output above.' >&2
        exit 1
    fi
    sleep 1
done

host=${FSDS_HOST:-host.docker.internal}
echo "Waiting for FSDS on $host:41451. Click Run simulation in the FSDS window."
while ! timeout 2 bash -c 'exec 3<>"/dev/tcp/$1/41451"' _ "$host" 2>/dev/null; do
    if ! kill -0 "$slam_pid" 2>/dev/null; then
        echo 'SLAM stopped while waiting for FSDS.' >&2
        exit 1
    fi
    sleep 1
done

echo 'FSDS is reachable. Starting the ROS bridge.'
ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py "host:=$host" manual_mode:=true competition_mode:=false &
bridge_pid=$!
wait -n "$slam_pid" "$bridge_pid"
