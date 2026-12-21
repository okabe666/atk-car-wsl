#!/usr/bin/env bash
# WSL entry point. Keep the Windows path as a single argument even on DrvFS.
set -euo pipefail
case "${1:-}" in
    '')      args=(console) ;;
    --pc)    args=(console --pc) ;;
    stop)    args=(stop) ;;
    *)       printf '用法：%s [--pc | stop]\n' "$0" >&2; exit 2 ;;
esac
(( $# <= 1 )) || { printf '用法：%s [--pc | stop]\n' "$0" >&2; exit 2; }
root=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
command -v python.exe >/dev/null || { printf '未找到 Windows python.exe，请检查 WSL 互操作和 Windows PATH。\n' >&2; exit 1; }
launcher=$(wslpath -w "$root/wsl_scripts/car.py")
# systemd-based WSL may have an interop socket but no binfmt_misc registration.
python=("$(command -v python.exe)")
if [[ -n ${WSL_INTEROP:-} && -x /init ]]; then
    # /init consumes the executable path AND argv[0]. Without the second
    # argument '-I' becomes argv[0] and Windows Python silently runs unisolated.
    python=(/init "${python[0]}" "${python[0]}")
fi
exec "${python[@]}" -I -X utf8 "$launcher" "${args[@]}"
