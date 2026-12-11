#!/usr/bin/env bash
# Stage 1: ROS 2 Jazzy (ros-base + dev tools) + Foxglove bridge on Ubuntu 24.04 arm64.
# Follows https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
set -euo pipefail

# 1. Universe repo + prerequisites
sudo apt-get update
sudo apt-get install -y software-properties-common curl
sudo add-apt-repository -y universe

# 2. Official ROS apt source (ros2-apt-source package manages key + repo entry)
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F\" '{print $4}')
echo "ros2-apt-source version: ${ROS_APT_SOURCE_VERSION}"
. /etc/os-release
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME}_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# 3. ROS packages
sudo apt-get update
# (No blanket 'apt upgrade' here: on Jetson that would also pull NVIDIA L4T/JetPack updates.)
sudo apt-get install -y \
  ros-jazzy-ros-base \
  ros-dev-tools \
  python3-rosdep \
  python3-colcon-common-extensions \
  ros-jazzy-foxglove-bridge \
  ros-jazzy-control-msgs

# 4. rosdep (system-wide init; per-user update is done afterwards without sudo)
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi

echo
echo "Stage 1 root steps done."
