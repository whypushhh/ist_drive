#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
docker build --build-arg "IST_UID=${SUDO_UID:-$(id -u)}" --build-arg "IST_GID=${SUDO_GID:-$(id -g)}" \
    --tag ist_drive:humble .
