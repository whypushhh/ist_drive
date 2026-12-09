#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace=/home/ist/ist_drive
mode="${1:-develop}"
motor="${ENABLE_MOTOR:-false}"
gpio="${ENABLE_GPIO:-true}"

case "$mode" in
    develop|release) ;;
    *) echo 'Usage: ./run.sh [develop|release]' >&2; exit 2 ;;
esac
if [[ $# -gt 1 ]]; then echo 'Usage: ./run.sh [develop|release]' >&2; exit 2; fi
if [[ "$motor" != true && "$motor" != false ]]; then
    echo 'ENABLE_MOTOR must be true or false.' >&2
    exit 2
fi
if [[ "$gpio" != true && "$gpio" != false ]]; then
    echo 'ENABLE_GPIO must be true or false.' >&2
    exit 2
fi

container="ist_drive_${mode}_humble"
if docker container inspect "$container" >/dev/null 2>&1; then
    echo "Container $container already exists." >&2
    if [[ "$mode" == develop ]]; then
        echo "Reuse it with: docker start -ai $container" >&2
    else
        echo "Reuse it with: docker start $container" >&2
    fi
    echo 'To use a different image or settings, stop and remove that container before running this script.' >&2
    exit 1
fi

args=(--name "$container" --hostname "$(hostname)" --privileged --network host --ipc host
      --workdir "$workspace" --volume "$root:$workspace" --volume /dev:/dev
      --env "BUILD_TYPE=$mode"
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-28}" --env "SBUS_PORT=${SBUS_PORT:-}"
      --env "MOTOR_PORT=${MOTOR_PORT:-}" --env "ENABLE_MOTOR=$motor"
      --env "ENABLE_GPIO=$gpio")
# Share the host timezone as well as its clock. Docker images otherwise use UTC.
host_timezone="${TZ:-}"
if [[ -z "$host_timezone" ]]; then
    timezone_path="$(readlink /etc/localtime 2>/dev/null || true)"
    case "$timezone_path" in
        */zoneinfo/*) host_timezone="${timezone_path#*/zoneinfo/}" ;;
    esac
fi
if [[ -z "$host_timezone" && -r /etc/timezone ]]; then
    host_timezone="$(</etc/timezone)"
fi
if [[ -n "$host_timezone" ]]; then args+=(--env "TZ=$host_timezone"); fi
if [[ "$(uname -s)" == Linux ]]; then
    for file in /etc/localtime /etc/timezone; do
        if [[ -f "$file" ]]; then args+=(--volume "$file:$file:ro"); fi
    done
fi
for dir in /etc/udev/rules.d /run/lock; do
    if [[ -d "$dir" ]]; then args+=(--volume "$dir:$dir"); fi
done

# Match host GIDs even when devices appear after the container has started.
for group in dialout plugdev gpio; do
    if entry="$(getent group "$group")"; then
        IFS=: read -r _ _ gid _ <<< "$entry"
        args+=(--group-add "$gid")
    fi
done
for dev in /dev/ttyUSB* /dev/ttyACM* "${SBUS_PORT:-}" "${MOTOR_PORT:-}"; do
    if [[ -c "$dev" ]]; then args+=(--group-add "$(stat -Lc %g "$dev")"); fi
done

if [[ "$mode" == develop ]]; then
    # Explicit Bash entrypoint: development never builds or launches automatically.
    exec docker run -it "${args[@]}" --entrypoint /bin/bash ist_drive:humble
fi

docker run -d --restart unless-stopped "${args[@]}" \
    --entrypoint "$workspace/entrypoint.sh" ist_drive:humble bash
echo "Started $container (release, enable_motor=$motor, enable_gpio=$gpio). Follow with: docker logs -f $container"
