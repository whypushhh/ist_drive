#!/usr/bin/env bash
# BUILD_TYPE selects shell-only development or launch from a prebuilt install.
set -eo pipefail

case "${BUILD_TYPE:-develop}" in
    develop)
        if [[ $# -eq 0 ]]; then set -- bash; fi
        exec "$@"
        ;;
    release) ;;
    *) echo 'BUILD_TYPE must be develop or release.' >&2; exit 2 ;;
esac

cd -- "${IST_WORKSPACE:-/home/ist/ist_drive}"
if [[ ! -r install/local_setup.bash ]]; then
    echo "Missing $PWD/install/local_setup.bash. Copy the locally built install directory before starting release." >&2
    exit 1
fi
source ./ros2_setting.sh
source install/local_setup.bash

args=("enable_motor:=${ENABLE_MOTOR:-false}" "enable_gpio:=${ENABLE_GPIO:-true}")
if [[ -n "${SBUS_PORT:-}" ]]; then args+=("sbus_port:=$SBUS_PORT"); fi
if [[ -n "${MOTOR_PORT:-}" ]]; then args+=("motor_port:=$MOTOR_PORT"); fi
exec ros2 launch ist_drive_bringup drive.launch.py "${args[@]}"
