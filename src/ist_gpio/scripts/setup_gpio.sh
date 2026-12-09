#!/usr/bin/env bash
# Run on the Raspberry Pi 5 host once per boot, before starting ist_gpio.
# Prepare permissions only; this script does not drive any GPIO line.
set -euo pipefail
if [[ $EUID -ne 0 ]]; then
    echo "Run with sudo: $0 [ROS user, e.g. ist]" >&2
    exit 1
fi
gpio_user=${1:-${SUDO_USER:-ist}}
[[ "$gpio_user" =~ ^[a-zA-Z_][a-zA-Z0-9_.-]*$ && "$gpio_user" != root ]] || {
    echo 'Specify the normal Linux account that runs ROS, e.g. ist.' >&2
    exit 1
}
for cmd in python3 flock udevadm getent groupadd usermod; do
    command -v "$cmd" >/dev/null || { echo "Missing command: $cmd" >&2; exit 1; }
done
getent passwd "$gpio_user" >/dev/null || { echo "Unknown user: $gpio_user" >&2; exit 1; }
getent group gpio >/dev/null || groupadd --system gpio
touch /run/lock/ist_gpio.lock
chown root:gpio /run/lock/ist_gpio.lock
chmod 0660 /run/lock/ist_gpio.lock
exec 9<>/run/lock/ist_gpio.lock
flock -n 9 || { echo 'ist_gpio is running; stop it before setup.' >&2; exit 1; }

gpio_device=$(python3 - <<'PY'
from pathlib import Path
import fcntl
import os
import struct
import time

deadline = time.monotonic() + 20
while True:
    for path in sorted(Path('/dev').glob('gpiochip*')):
        try:
            fd = os.open(path, os.O_RDONLY | os.O_CLOEXEC)
        except OSError:
            continue
        try:
            data = bytearray(68)
            fcntl.ioctl(fd, 0x8044b401, data)  # GPIO_GET_CHIPINFO_IOCTL, Linux arm64
            _, label, _ = struct.unpack('32s32sI', data)
            if label.split(b'\0')[0] == b'pinctrl-rp1':
                print(path)
                raise SystemExit(0)
        except OSError:
            pass
        finally:
            os.close(fd)
    if time.monotonic() >= deadline:
        raise SystemExit('pinctrl-rp1 GPIO chip missing after 20 seconds; Raspberry Pi 5 required')
    time.sleep(0.1)
PY
)
udevadm settle --timeout=10
chown root:gpio "$gpio_device"
chmod 0660 "$gpio_device"
case " $(id -nG "$gpio_user") " in
    *' gpio '*) ;;
    *) usermod -a -G gpio "$gpio_user" ;;
esac
echo "Prepared $gpio_device and /run/lock/ist_gpio.lock; no relay outputs changed."
echo "User $gpio_user must log in again (or use newgrp gpio) if the gpio group was just added."
echo 'Prepared for this boot. ist-gpio-setup.service repeats this after reboot.'
