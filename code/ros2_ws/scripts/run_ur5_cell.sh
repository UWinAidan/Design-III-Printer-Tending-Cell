#!/usr/bin/env bash
# Run inside Ubuntu 24.04. Linux build products stay outside OneDrive.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
repo=$(cd -- "$workspace/../.." && pwd)
build_root="${DESIGN3_ROS_BUILD_ROOT:-$HOME/design3_ros2_build}"
scenario="${1:-normal}"
case "$scenario" in
  normal|missing|stuck|hot|estop|printer-fault|unseated) ;;
  *) echo "Unknown scenario: $scenario" >&2; exit 2 ;;
esac
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS Jazzy missing. Run scripts/install_ros_jazzy.sh first." >&2; exit 1
fi
source /opt/ros/jazzy/setup.bash
for package in ur_simulation_gz ur_moveit_config ur_robot_driver ros2controlcli; do
  if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "Missing $package. Run: bash scripts/setup_ur5_cell.sh" >&2; exit 1
  fi
done
if ! command -v gz >/dev/null; then
  echo "Gazebo gz command missing. Check the Gazebo Harmonic installation." >&2; exit 1
fi
mkdir -p "$build_root"
cd "$build_root"
colcon --log-base "$build_root/log" build \
  --base-paths "$repo/code/cell_control" "$workspace/src" \
  --build-base "$build_root/build" --install-base "$build_root/install"
source "$build_root/install/setup.bash"
export ROS_DOMAIN_ID=79
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=design3_ur5_79
echo "UR5 SIMULATION: scenario=$scenario. Close other Gazebo sessions first."
echo "After the UR5 appears, in another Ubuntu terminal:"
echo "bash '$workspace/scripts/ur5_cell_command.sh' start"
exec ros2 launch ur5_printer_cell cell.launch.py "scenario:=$scenario"
