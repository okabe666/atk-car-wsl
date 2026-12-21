#!/bin/bash
# Run with bash in Ubuntu-22.04, inside a private mount namespace.
set -eo pipefail
base=/opt/atk-car
root=$base/noble
mkdir -p "$base"
exec 8>"$base/install.lock"
flock -n 8 || exit 1
if [[ ! -e $base/base-ready ]]; then
    tmp=$(mktemp -d "$base/download.XXXXXX")
    file=ubuntu-base-24.04.5-base-amd64.tar.gz
    curl -fLsS --retry 3 "https://mirrors.tuna.tsinghua.edu.cn/ubuntu-cdimage/ubuntu-base/releases/24.04/release/$file" -o "$tmp/$file" || curl -fLsS --retry 3 "https://cdimage.ubuntu.com/ubuntu-base/releases/24.04/release/$file" -o "$tmp/$file"
    printf 'e77b6f10c2590cef872b33ee9f635a0e3fd1f57fb074c0e52b5c7f56147a0c86  %s\n' "$tmp/$file" | sha256sum -c -
    mkdir "$root"
    tar --numeric-owner -xzf "$tmp/$file" -C "$root"
    touch "$base/base-ready"
fi
if [[ ! -s $root/usr/share/keyrings/ros.gpg ]]; then
    tmp=$(mktemp -d "$base/key.XXXXXX")
    curl -fsSL --retry 3 https://cdn.jsdelivr.net/gh/ros/rosdistro@master/ros.key -o "$tmp/ros.key"
    [[ $(gpg --show-keys --with-colons "$tmp/ros.key" | awk -F: '$1=="fpr"{print $10;exit}') == C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654 ]]
    install -m644 "$tmp/ros.key" "$root/usr/share/keyrings/ros.gpg"
fi
source "$(dirname "$0")/mount.sh"
if [[ ! -f $base/sources-ready ]]; then
    if [[ -e $root/etc/apt/sources.list.d/ubuntu.sources ]]; then
        mv "$root/etc/apt/sources.list.d/ubuntu.sources" "$base/ubuntu.sources.original"
    fi
    install -D -m644 /etc/ssl/certs/ca-certificates.crt "$root/etc/ssl/certs/ca-certificates.crt"
    printf 'deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ %s main universe\n' noble noble-updates noble-security > "$root/etc/apt/sources.list.d/atk.list"
    printf 'deb [signed-by=/usr/share/keyrings/ros.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/ noble main\n' >> "$root/etc/apt/sources.list.d/atk.list"
    printf '#!/bin/sh\nexit 101\n' > "$root/usr/sbin/policy-rc.d"
    chmod 755 "$root/usr/sbin/policy-rc.d"
    touch "$base/sources-ready"
fi
chroot "$root" /usr/bin/env -i HOME=/root PATH=/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 DEBIAN_FRONTEND=noninteractive bash -e <<'INSTALL'
if ! id -u car >/dev/null 2>&1; then useradd -m -s /bin/bash car; fi
apt-get -o Acquire::Retries=3 -o APT::Update::Error-Mode=any update
apt-get -o Acquire::Retries=3 install -y --no-install-recommends make ca-certificates python3-colcon-common-extensions ros-jazzy-ament-cmake ros-jazzy-ros2launch ros-jazzy-ros2run ros-jazzy-ros2topic ros-jazzy-ros2node ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-robot-state-publisher ros-jazzy-rclpy python3-serial python3-numpy python3-pil.imagetk python3-tk fonts-wqy-zenhei libgl1-mesa-dri libqt5svg5 mesa-utils x11-utils xauth
apt-get clean
INSTALL
touch "$base/installed"
