#!/usr/bin/env bash
# Release startup. The develop container opens the image's default Bash shell.
set -eo pipefail
cd -- "${IST_WORKSPACE:-/home/ist/ist_drive}"
source ./ros2_setting.sh
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash

args=("enable_motor:=${ENABLE_MOTOR:-false}")
if [[ -n "${SBUS_PORT:-}" ]]; then args+=("sbus_port:=$SBUS_PORT"); fi
if [[ -n "${MOTOR_PORT:-}" ]]; then args+=("motor_port:=$MOTOR_PORT"); fi
exec ros2 launch ist_drive_bringup drive.launch.py "${args[@]}"
