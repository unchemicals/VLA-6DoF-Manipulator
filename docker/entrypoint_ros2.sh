#!/usr/bin/env bash
set -e

# source base ros2 and local overlay if already built
source /opt/ros/humble/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi

exec "$@"
