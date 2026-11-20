#!/usr/bin/env bash
# Source from an interactive shell or the container entrypoint.
export IST_WORKSPACE="${IST_WORKSPACE:-/home/ist/ist_drive}"
source /opt/ros/humble/setup.bash
if [[ -f "$IST_WORKSPACE/install/local_setup.bash" ]]; then
    source "$IST_WORKSPACE/install/local_setup.bash"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$IST_WORKSPACE/log/ros}"
