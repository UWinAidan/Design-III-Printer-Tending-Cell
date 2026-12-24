#!/usr/bin/env bash
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
repo=$(cd -- "$workspace/../.." && pwd)
build_root="${DESIGN3_ROS_BUILD_ROOT:-$HOME/design3_ros2_build}"
scenario="${1:-normal}"
case "$scenario" in
  normal|stuck|missing|hot|printer-fault|estop|unseated) ;;
  *) echo "Unknown simulation scenario: $scenario" >&2; exit 2 ;;
esac
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "Install ROS 2 first: bash '$workspace/scripts/install_ros_jazzy.sh'" >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
# Use a Linux build directory without Windows path spaces.
mkdir -p "$build_root"
cd "$build_root"
rosdep install --from-paths "$repo/code/cell_control" "$workspace/src" --ignore-src --rosdistro jazzy -y
colcon --log-base "$build_root/log" build --base-paths "$repo/code/cell_control" "$workspace/src" \
  --build-base "$build_root/build" --install-base "$build_root/install"
source "$build_root/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-79}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "Starting ROS 2 SIMULATION; scenario=$scenario; domain=$ROS_DOMAIN_ID"
exec ros2 launch printer_tending_demo demo.launch.py "scenario:=$scenario"
