#!/usr/bin/env bash
# Start a local Foxglove bridge before running the ROS 2 printer-cell simulation.
set -eo pipefail
scripts=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy is missing in Ubuntu 24.04.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
if ! bridge_prefix=$(ros2 pkg prefix foxglove_bridge 2>/dev/null); then
  echo 'Foxglove Bridge is missing. In Ubuntu run: sudo apt install ros-jazzy-foxglove-bridge' >&2
  exit 1
fi
if [[ ! -t 0 ]]; then
  echo 'Run this script in an interactive Ubuntu terminal.' >&2
  exit 1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-79}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
port=8766
listening() {
  ( : >"/dev/tcp/127.0.0.1/$port" ) 2>/dev/null
}
if listening; then
  echo "Port $port is already listening in Ubuntu. Close the previous demo and try again." >&2
  exit 1
fi
"$bridge_prefix/lib/foxglove_bridge/foxglove_bridge" --ros-args \
  -p address:=127.0.0.1 -p port:=$port \
  -p "topic_whitelist:=['^/cell/events$', '^/printer/status$']" \
  -p "capabilities:=['connectionGraph']" &
bridge_pid=$!
trap 'kill "$bridge_pid" 2>/dev/null || true; wait "$bridge_pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
deadline=$((SECONDS + 15))
until listening; do
  if ! kill -0 "$bridge_pid" 2>/dev/null || ((SECONDS >= deadline)); then
    echo 'Foxglove Bridge did not open its WebSocket. Check the error above.' >&2
    exit 1
  fi
  sleep 0.2
done
echo "ROS domain $ROS_DOMAIN_ID. In Foxglove, open a Foxglove WebSocket connection to ws://127.0.0.1:$port"
read -r -p 'Once Foxglove says Connected, press Enter here to run the simulation. '
bash "$scripts/build_and_run.sh" "$@"
