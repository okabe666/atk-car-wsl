#!/usr/bin/env bash
# Run each suite in a fresh interpreter. Do not inherit a live controller session.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
unset CAR_WS ATK_FIRE_CONFIG
export ROS_DOMAIN_ID=112 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="atk_offline_$$" ATK_SERIAL_PORT=NONE
for suite in "$here"/offline/test_*.py; do
    printf '\n== %s ==\n' "${suite##*/}"
    python3 -I -B "$suite"
done
