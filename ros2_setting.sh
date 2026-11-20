#!/usr/bin/env bash
# Source from an interactive shell or the container entrypoint.
export IST_WORKSPACE="${IST_WORKSPACE:-/home/ist/ist_drive}"
alias sr='source "$IST_WORKSPACE/ros2_setting.sh"'
alias ri='rosdep install --from-paths "$IST_WORKSPACE/src" --ignore-src -r -y'
alias cb='cd "$IST_WORKSPACE" && colcon build --symlink-install --parallel-workers 4 --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Release'
alias cbp='cb --packages-up-to'

source /opt/ros/humble/setup.bash
if [[ -f "$IST_WORKSPACE/install/local_setup.bash" ]]; then
    source "$IST_WORKSPACE/install/local_setup.bash"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-28}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$IST_WORKSPACE/log/ros}"
