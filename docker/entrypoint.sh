#!/usr/bin/env bash
# Source ROS 2 and, once it has been built, the AETHER workspace overlay.
set -e
source /opt/ros/jazzy/setup.bash
if [[ -f /aether/aether_ws/install/setup.bash ]]; then
  source /aether/aether_ws/install/setup.bash
fi
exec "$@"
