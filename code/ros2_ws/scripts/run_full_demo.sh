#!/usr/bin/env bash
# Complete kinematic Gazebo walkthrough; no colcon, MoveIt or real-device drivers.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
repo=$(cd -- "$workspace/../.." && pwd)
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  source /opt/ros/jazzy/setup.bash
fi
if ! command -v gz >/dev/null; then
  echo "Gazebo is missing. In Ubuntu run: bash '$workspace/scripts/setup_ur5_cell.sh'" >&2
  exit 1
fi
if ! python3 -c 'import numpy' >/dev/null 2>&1; then
  echo 'NumPy is missing. In Ubuntu run: sudo apt install python3-numpy' >&2
  exit 1
fi
if ! command -v xacro >/dev/null || ! ur_description=$(ros2 pkg prefix --share ur_description); then
  echo "UR5 meshes or xacro are missing. In Ubuntu run: bash '$workspace/scripts/setup_ur5_cell.sh'" >&2
  exit 1
fi
# Independent from the MoveIt run; only this partition receives visual commands.
export GZ_PARTITION=design3_full_walkthrough
export PYTHONPATH="$repo/code/cell_control:$workspace/src/ur5_printer_cell:${PYTHONPATH:-}"
if [[ "${1:-}" == software ]]; then
  export LIBGL_ALWAYS_SOFTWARE=1
  shift
fi
output="$HOME/.ros/ur5_printer_cell/walkthrough/$(date +%Y%m%d-%H%M%S)"
cad_args=()
if [[ -d "$repo/code/gazebo/local_cad" ]]; then
  cad_args=(--printer-cad "$repo/code/gazebo/local_cad")
fi
echo 'FULL SCRIPTED GAZEBO WALKTHROUGH: starts automatically after compilation.'
echo 'No physical devices. Synthetic print, vision, grasping and flexing.'
echo "Run evidence: $output"
exec python3 -m ur5_printer_cell.walkthrough \
  --jobs "$repo/code/cell_control/examples/jobs.json" --output "$output" \
  --ur5-description "$ur_description" "${cad_args[@]}" "$@"
