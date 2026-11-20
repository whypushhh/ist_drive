#!/usr/bin/env bash
set -eo pipefail
cd -- "${IST_WORKSPACE:-/home/ist/ist_drive}"
source ./ros2_setting.sh
mode="${1:-joy-test}"
case "$mode" in
    joy-test|drive)
        colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
        source install/local_setup.bash
        motor=false
        if [[ "$mode" == drive ]]; then motor=true; fi
        args=("enable_motor:=$motor")
        if [[ -n "${SBUS_PORT:-}" ]]; then args+=("sbus_port:=$SBUS_PORT"); fi
        if [[ -n "${MOTOR_PORT:-}" ]]; then args+=("motor_port:=$MOTOR_PORT"); fi
        exec ros2 launch ist_drive_bringup drive.launch.py "${args[@]}"
        ;;
    *) exec "$@" ;;
esac
