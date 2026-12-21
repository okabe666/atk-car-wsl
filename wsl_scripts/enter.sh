#!/bin/bash
# Called by wsl.exe via unshare -m, not in the host mount namespace.
set -eo pipefail
root=/opt/atk-car/noble
here=$(cd "$(dirname "$0")" && pwd)
[[ -e /opt/atk-car/installed ]] || { printf 'Run car.cmd setup first.\n' >&2; exit 1; }
source "$here/mount.sh"
mkdir -p "$root/project"
mount --bind "$(dirname "$here")" "$root/project"
mount -o remount,bind,ro "$root/project"
exec chroot --userspec=car:car "$root" /usr/bin/env -i \
    HOME=/home/car USER=car LOGNAME=car LANG=C.UTF-8 DISPLAY="${DISPLAY:-:0}" \
    PATH=/usr/local/bin:/usr/bin:/bin LD_LIBRARY_PATH=/usr/lib/wsl/lib \
    ATK_SERIAL_PORT="${3:-NONE}" BOARD_BRIDGE_PORT="${2:-15555}" QT_QPA_PLATFORM=xcb \
    bash /project/wsl_scripts/session.sh "$@"
