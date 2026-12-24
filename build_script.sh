#!/usr/bin/env bash
# Builds the packages needed for the robot and the simulation.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
colcon build --packages-select \
  air_hockey_robot_msgs pc_node air_hockey_sim abb_resources abb_irb1200_support
