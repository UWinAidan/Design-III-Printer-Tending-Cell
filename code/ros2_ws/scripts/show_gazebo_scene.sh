#!/usr/bin/env bash
# Presentation layout only. No colcon build, MoveIt or autonomous cell required.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS Jazzy is missing. Open Ubuntu 24.04 and install ROS first.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
if ! ros2 pkg prefix ur_simulation_gz >/dev/null 2>&1; then
  echo 'UR Gazebo package missing. Run in Ubuntu:' >&2
  echo 'sudo apt update && sudo apt install ros-jazzy-ur-simulation-gz' >&2
  exit 1
fi
export ROS_DOMAIN_ID=79
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=design3_ur5_79
export PYTHONPATH="$workspace/src/ur5_printer_cell${PYTHONPATH:+:$PYTHONPATH}"
scene_dir="$HOME/.ros/ur5_printer_cell/presentation"
mkdir -p "$scene_dir"
python3 -m ur5_printer_cell.presentation "$scene_dir/cell.sdf"
echo 'Opening UR5 + X1C CONCEPT cell in Gazebo. Close older Gazebo sessions first.'
echo 'Layout presentation only: no autonomous motions or physical hardware.'
echo 'If graphics fail under WSL, retry: bash scripts/show_gazebo_scene.sh software'
if [[ "${1:-}" == software ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
elif [[ -n "${1:-}" ]]; then
  echo "Unknown option: $1 (allowed: software)" >&2
  exit 2
fi
exec ros2 launch ur_simulation_gz ur_sim_control.launch.py \
  ur_type:=ur5 "world_file:=$scene_dir/cell.sdf" launch_rviz:=false
