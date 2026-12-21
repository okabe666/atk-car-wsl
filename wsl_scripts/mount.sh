# Sourced inside unshare -m --propagation private; mounts expire with the process tree.
for dir in /dev /sys /proc /mnt/wslg /usr/lib/wsl /tmp/.X11-unix; do
    mkdir -p "$root$dir"
    mount --rbind "$dir" "$root$dir"
done
if [[ -L $root/etc/resolv.conf ]]; then unlink "$root/etc/resolv.conf"; fi
touch "$root/etc/resolv.conf"
mount --bind /etc/resolv.conf "$root/etc/resolv.conf"
