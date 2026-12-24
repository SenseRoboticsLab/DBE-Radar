#!/bin/bash
# Sources ROS and the workspace, then runs the given command.
source /opt/ros/noetic/setup.bash
source /opt/ws/devel_isolated/setup.bash
source /opt/ws/devel_isolated/rio/setup.bash --extend
exec "$@"
