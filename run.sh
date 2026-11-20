#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
mode="${1:-joy-test}"
case "$mode" in
    joy-test|drive) ;;
    *) echo 'Usage: ./run.sh [joy-test|drive]' >&2; exit 2 ;;
esac
if [[ "$#" -gt 1 ]]; then echo 'Usage: ./run.sh [joy-test|drive]' >&2; exit 2; fi

if docker container inspect ist_drive >/dev/null 2>&1; then
    echo 'ist_drive already exists. Use docker start ist_drive to reuse its settings.' >&2
    echo 'To change settings: docker stop ist_drive && docker rm ist_drive, then run this script again.' >&2
    exit 1
fi

# Use host group IDs, including dialout when adapters are plugged in after startup.
groups=()
if line="$(getent group dialout)"; then
    IFS=: read -r _ _ dialout_gid _ <<< "$line"
    groups+=(--group-add "$dialout_gid")
fi
for dev in /dev/ttyUSB* /dev/ttyACM* "${SBUS_PORT:-}" "${MOTOR_PORT:-}"; do
    if [[ -c "$dev" ]]; then groups+=(--group-add "$(stat -Lc %g "$dev")"); fi
done

args=(--detach --name ist_drive --hostname "$(hostname)" --restart unless-stopped
      --privileged --network host --ipc host --user "${SUDO_UID:-$(id -u)}:${SUDO_GID:-$(id -g)}"
      --volume /dev:/dev --volume "$root:/home/ist/ist_drive"
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-7}" --env "SBUS_PORT=${SBUS_PORT:-}"
      --env "MOTOR_PORT=${MOTOR_PORT:-}")
if [[ -d /etc/udev/rules.d ]]; then args+=(--volume /etc/udev/rules.d:/etc/udev/rules.d); fi
docker run "${args[@]}" "${groups[@]}" ist_drive:humble "$mode"
echo "Started ist_drive ($mode). Follow the build and launch with: docker logs -f ist_drive"
