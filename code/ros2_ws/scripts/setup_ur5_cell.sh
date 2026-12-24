#!/usr/bin/env bash
set -euo pipefail
. /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 24.04 || $EUID -eq 0 ]]; then
  echo "Run as your regular user inside Ubuntu 24.04." >&2; exit 1
fi
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "Install ROS Jazzy with scripts/install_ros_jazzy.sh first." >&2; exit 1
fi
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-jazzy-ros-gz \
  ros-jazzy-ur-simulation-gz ros-jazzy-ur-moveit-config ros-jazzy-ur-robot-driver \
  ros-jazzy-ros2controlcli ros-dev-tools python3-numpy
echo "Dependencies installed. Next: bash scripts/run_ur5_cell.sh"
