#!/usr/bin/env bash
# Check that this machine or container can run AETHER.
# Prints one line per check and exits with an error if a required one fails.
set -uo pipefail

failures=0
pass() { printf '  [ ok ] %s\n' "$1"; }
fail() { printf '  [FAIL] %s\n' "$1"; failures=$((failures + 1)); }
warn() { printf '  [warn] %s\n' "$1"; }

if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/jazzy/setup.bash
  set -u
fi

echo "Operating system"
# shellcheck source=/dev/null
. /etc/os-release
if [[ "${VERSION_CODENAME:-}" == "noble" ]]; then
  pass "$PRETTY_NAME"
else
  fail "Ubuntu 24.04 is required, found ${PRETTY_NAME:-unknown}"
fi

echo "ROS 2"
if [[ "${ROS_DISTRO:-}" == "jazzy" ]]; then
  pass "ROS 2 Jazzy"
else
  fail "ROS 2 Jazzy is not sourced (ROS_DISTRO='${ROS_DISTRO:-}')"
fi
for package in ros_gz_sim ros_gz_bridge robot_state_publisher xacro rviz2 tf2_ros launch_testing_ros \
    nav2_amcl nav2_bt_navigator nav2_controller nav2_planner dwb_core slam_toolbox; do
  if ros2 pkg prefix "$package" >/dev/null 2>&1; then
    pass "package $package"
  else
    fail "package $package is missing"
  fi
done
if command -v colcon >/dev/null; then pass "colcon"; else fail "colcon is missing"; fi

echo "Gazebo"
gz_version="$(gz sim --versions 2>/dev/null | head -n 1)"
if [[ "$gz_version" == 8.* ]]; then
  pass "Gazebo Harmonic (gz-sim $gz_version)"
else
  fail "Gazebo Harmonic (gz-sim 8) is required, found '${gz_version:-none}'"
fi
if command -v gazebo >/dev/null; then
  warn "Gazebo Classic is also installed; AETHER does not use it"
fi

echo "Graphics"
if [[ -n "${DISPLAY:-}" ]] && renderer="$(glxinfo -B 2>/dev/null | sed -n 's/^OpenGL renderer string: //p')" \
    && [[ -n "$renderer" ]]; then
  pass "display $DISPLAY, renderer: $renderer"
  if [[ "$renderer" == *llvmpipe* ]]; then warn "software rendering: works, but slowly"; fi
else
  warn "no display: use gui:=false rviz:=false"
fi

echo
if (( failures > 0 )); then
  echo "$failures check(s) failed. Run scripts/install_dependencies.sh, then try again."
  exit 1
fi
echo "Environment ready."
