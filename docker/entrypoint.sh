#!/usr/bin/env bash
# Sources ROS (and the workspace overlay, once it has been built) before
# handing control to whatever command was given to `docker run`.
set -e

source /opt/ros/noetic/setup.bash
if [ -f /catkin_ws/devel/setup.bash ]; then
  source /catkin_ws/devel/setup.bash
fi

exec "$@"
