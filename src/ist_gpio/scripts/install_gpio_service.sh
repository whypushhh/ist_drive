#!/usr/bin/env bash
# ist_gpio/scripts/install_gpio_service.sh
# Run from any directory on the Raspberry Pi host.
set -euo pipefail

gpio_install_root=/home/ist/ist_drive/install

usage() {
  echo "Usage: ./install_gpio_service.sh [ROS_USER] [ROS_SYSTEM_SERVICE]"
  echo "Default ROS_USER: ist. Install directory: $gpio_install_root"
  echo 'Run from any directory; sudo is requested automatically when needed.'
  echo 'Optional ROS_SYSTEM_SERVICE adds Requires/After to an existing system service.'
}
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  usage
  exit 0
fi
if [[ $# -gt 2 ]]; then
  usage >&2
  exit 1
fi
if [[ $(uname -s) != Linux || ! -d /run/systemd/system ]]; then
  echo 'Run this installer on the Raspberry Pi host running systemd.' >&2
  exit 1
fi
if [[ $EUID -ne 0 ]]; then
  script_path="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)/$(basename -- "${BASH_SOURCE[0]}")"
  exec sudo -- /bin/bash "$script_path" "$@"
fi

gpio_user=${1:-ist}
ros_service=${2:-}
service_name=ist-gpio-setup.service
[[ "$gpio_user" =~ ^[a-zA-Z_][a-zA-Z0-9_.-]*$ && "$gpio_user" != root ]] || {
  echo 'Specify the normal Linux account that runs ROS, e.g. ist.' >&2
  exit 1
}
for cmd in python3 systemctl install flock udevadm getent groupadd usermod; do
  command -v "$cmd" >/dev/null || { echo "Missing command: $cmd" >&2; exit 1; }
done
getent passwd "$gpio_user" >/dev/null || { echo "Unknown user: $gpio_user" >&2; exit 1; }
if [[ -n "$ros_service" ]]; then
  [[ "$ros_service" =~ ^[a-zA-Z0-9_.@:-]+\.service$ && "$ros_service" != "$service_name" ]] || {
    echo 'ROS_SYSTEM_SERVICE must name a different system .service unit.' >&2
    exit 1
  }
  [[ $(systemctl show --property=LoadState --value "$ros_service") == loaded ]] || {
    echo "System service not found: $ros_service" >&2
    exit 1
  }
fi

# A dependency drop-in is optional and can be added without restarting ROS/GPIO.
ensure_ros_dependency() {
  [[ -n "$ros_service" ]] || return 0
  local dropin_dir="/etc/systemd/system/${ros_service}.d"
  local dropin_file="$dropin_dir/50-ist-gpio.conf"
  local expected
  expected=$(printf '[Unit]\nRequires=ist-gpio-setup.service\nAfter=ist-gpio-setup.service\n')
  if [[ -f "$dropin_file" ]] && [[ "$(cat "$dropin_file")" == "$expected" ]]; then
    echo "✔ ROS dependency already configured: $dropin_file"
  else
    install -d -m 0755 "$dropin_dir"
    printf '%s\n' "$expected" > "$dropin_file"
    chmod 0644 "$dropin_file"
    systemctl daemon-reload
    echo "✅ ROS dependency added: $dropin_file (ROS service not restarted)"
  fi
}

# Existing service: never reinstall or restart an active GPIO oneshot.
# 'active (exited)' is expected for Type=oneshot/RemainAfterExit=yes.
if systemctl cat "$service_name" >/dev/null 2>&1; then
  echo "✔ $service_name already installed (skip installation)"
  ensure_ros_dependency
  if ! systemctl is-enabled --quiet "$service_name"; then
    systemctl enable "$service_name"
    echo "✅ $service_name enabled"
  else
    echo "✔ $service_name already enabled"
  fi
  if systemctl is-active --quiet "$service_name"; then
    echo "✔ $service_name already active (exited) → skip start/restart"
    exit 0
  fi
  case "$(systemctl show --property=ActiveState --value "$service_name")" in
    activating|deactivating)
      echo "✔ $service_name state is changing → skip while it settles"
      exit 0
      ;;
  esac
  # Avoid re-running a successful old-style oneshot in the same boot.
  if [[ "$(systemctl show --property=Type --value "$service_name")" == oneshot ]] &&
     [[ "$(systemctl show --property=Result --value "$service_name")" == success ]] &&
     [[ "$(systemctl show --property=ExecMainStartTimestampMonotonic --value "$service_name")" =~ ^[1-9][0-9]*$ ]]; then
    echo "✔ $service_name already completed successfully this boot → skip"
    exit 0
  fi
else
  echo "▶ $service_name not installed; installing"
fi

# Support both isolated install and --merge-install at the fixed absolute path.
gpio_prefix="$gpio_install_root/ist_gpio"
if [[ ! -f "$gpio_prefix/lib/ist_gpio/setup_gpio.sh" ]]; then
  gpio_prefix="$gpio_install_root"
fi
setup_script="$gpio_prefix/lib/ist_gpio/setup_gpio.sh"
for file in "$setup_script" "$gpio_prefix/share/ist_gpio/package.xml"; do
  [[ -f "$file" ]] || {
    echo "Missing installed file: $file" >&2
    echo "Copy the built install directory to $gpio_install_root first." >&2
    exit 1
  }
done

# Do not run preparation while a node/setup is using the shared lock.
exec 8>/run/lock/ist_gpio_install.lock
flock -n 8 || { echo 'Another GPIO service installer is running.' >&2; exit 1; }
if [[ -e /run/lock/ist_gpio.lock ]]; then
  flock -n /run/lock/ist_gpio.lock true || {
    echo 'Stop ist_gpio and any running GPIO setup before installation.' >&2
    exit 1
  }
fi
case "$(systemctl show --property=ActiveState --value "$service_name" 2>/dev/null || true)" in
  activating|deactivating)
    echo 'GPIO setup service is changing state; retry after it finishes.' >&2
    exit 1
    ;;
esac

if ! systemctl cat "$service_name" >/dev/null 2>&1; then
  gpio_install_tmp=$(mktemp -d)
  trap 'rm -rf -- "$gpio_install_tmp"' EXIT
  cat > "$gpio_install_tmp/$service_name" <<UNIT
[Unit]
Description=Prepare IST Raspberry Pi GPIO permissions for J24/J25 relays
After=local-fs.target systemd-udev-trigger.service
Before=systemd-user-sessions.service
RequiresMountsFor="$gpio_prefix"

[Service]
Type=oneshot
RemainAfterExit=yes
User=root
Environment="PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
ExecStart=/bin/bash "$setup_script" "$gpio_user"
TimeoutStartSec=60

[Install]
WantedBy=multi-user.target
UNIT
  install -m 0644 "$gpio_install_tmp/$service_name" "/etc/systemd/system/$service_name"
  systemctl daemon-reload
fi
ensure_ros_dependency
if ! systemctl is-enabled --quiet "$service_name"; then
  systemctl enable "$service_name"
fi
# No restart: inactive/first-time services are started, active ones are skipped.
if ! systemctl is-active --quiet "$service_name"; then
  if ! systemctl start "$service_name"; then
    echo "GPIO preparation failed. Read: sudo journalctl -u $service_name -b --no-pager" >&2
    exit 1
  fi
else
  echo "✔ $service_name already active → skip"
fi
systemctl --no-pager --full status "$service_name"
echo "Installed/checked $service_name using $gpio_prefix"
echo 'active (exited) is normal: preparation runs once and leaves no background loop.'
echo 'Keep this install directory. The service uses its installed setup script.'
echo "If $gpio_user was just added to gpio, log in again or run: newgrp gpio"
if [[ -z "$ros_service" ]]; then
  echo 'For ROS boot ordering, rerun with its system service name as the second argument.'
else
  echo "$ros_service will wait for successful GPIO setup at boot; it was not restarted here."
fi
