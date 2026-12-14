#!/usr/bin/env bash
# Install everything AETHER needs on Ubuntu 24.04: ROS 2 Jazzy, Gazebo Harmonic
# and the build/test tools.
#
# The Docker image runs this same script, so the native and containerised
# environments cannot drift apart. It is safe to run more than once.
#
# Usage: ./scripts/install_dependencies.sh
set -euo pipefail

# shellcheck source=/dev/null
. /etc/os-release
if [[ "${VERSION_CODENAME:-}" != "noble" ]]; then
  echo "ERROR: ROS 2 Jazzy binaries require Ubuntu 24.04 (noble); found '${PRETTY_NAME:-unknown}'." >&2
  exit 1
fi

SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
  SUDO="sudo"
fi
export DEBIAN_FRONTEND=noninteractive

apt_install() {
  $SUDO apt-get install -y --no-install-recommends "$@"
}

echo "==> Base tools and UTF-8 locale"
$SUDO apt-get update
apt_install ca-certificates curl gnupg locales software-properties-common
$SUDO locale-gen en_US.UTF-8
$SUDO add-apt-repository -y universe

echo "==> ROS 2 apt source"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  release_url="$(curl -fsSL -o /dev/null -w '%{url_effective}' \
    https://github.com/ros-infrastructure/ros-apt-source/releases/latest)"
  version="${release_url##*/}"
  deb="$(mktemp --suffix=.deb)"
  curl -fsSL -o "$deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb"
  $SUDO dpkg -i "$deb"
  rm -f "$deb"
fi
$SUDO apt-get update

echo "==> ROS 2 Jazzy, Gazebo Harmonic and RViz2"
# ros-jazzy-ros-gz pulls in Gazebo Harmonic through the gz_*_vendor packages,
# so the separate packages.osrfoundation.org repository is not needed.
apt_install \
  ros-jazzy-ros-base \
  ros-jazzy-ros-gz \
  ros-jazzy-rviz2 \
  ros-jazzy-rviz-default-plugins \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-ros-py \
  ros-jazzy-tf2-tools \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-launch-testing \
  ros-jazzy-launch-testing-ament-cmake \
  ros-jazzy-launch-testing-ros \
  ros-jazzy-ament-cmake-pytest

echo "==> Navigation: Nav2 and SLAM Toolbox"
apt_install \
  ros-jazzy-ament-cmake-gtest \
  ros-jazzy-diagnostic-msgs \
  ros-jazzy-nav2-amcl \
  ros-jazzy-nav2-behaviors \
  ros-jazzy-nav2-bt-navigator \
  ros-jazzy-nav2-controller \
  ros-jazzy-nav2-costmap-2d \
  ros-jazzy-nav2-dwb-controller \
  ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-msgs \
  ros-jazzy-nav2-navfn-planner \
  ros-jazzy-nav2-planner \
  ros-jazzy-rclcpp-components \
  ros-jazzy-slam-toolbox

echo "==> Build and test tools"
apt_install \
  build-essential \
  libgl1-mesa-dri \
  mesa-utils \
  python3-colcon-common-extensions \
  python3-numpy \
  python3-pytest \
  python3-rosdep \
  python3-yaml

echo "==> Done. Run: source /opt/ros/jazzy/setup.bash && ./scripts/verify_environment.sh"
