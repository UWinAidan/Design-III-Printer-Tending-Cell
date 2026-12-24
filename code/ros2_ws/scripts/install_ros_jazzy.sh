#!/usr/bin/env bash
# Run INSIDE Ubuntu 24.04 as your regular user; sudo prompts stay interactive.
set -euo pipefail
if [[ $EUID -eq 0 ]]; then
  echo "Run as your regular Ubuntu user, not root. This script uses sudo when needed." >&2
  exit 1
fi
. /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 24.04 ]]; then
  echo "This installer targets Ubuntu 24.04 and ROS 2 Jazzy only." >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y curl locales software-properties-common
sudo locale-gen en_US en_US.UTF-8
export LANG=en_US.UTF-8
export LC_ALL=en_US.UTF-8
sudo add-apt-repository -y universe
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
  # Official ROS repository configuration package, as documented by ROS.
  version=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
  [[ "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Unexpected repository package version" >&2; exit 1; }
  temp_dir=$(mktemp -d)
  trap 'rm -f "$temp_dir/ros2-apt-source.deb"; rmdir "$temp_dir"' EXIT
  curl -fL --retry 3 "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb" -o "$temp_dir/ros2-apt-source.deb"
  sudo dpkg -i "$temp_dir/ros2-apt-source.deb"
fi
sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-launch-ros ros-dev-tools python3-pytest
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update --rosdistro jazzy
echo "ROS 2 installed. Next run: bash scripts/build_and_run.sh"
