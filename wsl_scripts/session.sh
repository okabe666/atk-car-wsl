#!/bin/bash
set -eo pipefail
cd "$HOME"
export CAR_WS="$HOME/work-collision"
mkdir -p "$CAR_WS" runtime
chmod 700 runtime
export XDG_RUNTIME_DIR=$HOME/runtime
export ROS_DOMAIN_ID=103 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=atk_car_103
export GZ_SIM_RESOURCE_PATH=/project/models:/project
export SDF_PATH=$GZ_SIM_RESOURCE_PATH
export GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash
if [[ $1 == stop ]]; then
    exec 9>"$HOME/session.lock"
    if ! flock -n 9; then
        touch "$HOME/stop.request"
        flock -w 16 9 || { printf '仍在停止，请查看 simulation.log。\n' >&2; exit 1; }
    fi
    rm -f "$HOME/stop.request"
    exit 0
fi
if [[ $1 == check ]]; then
    source "$CAR_WS/install/setup.bash"
    shift 3
    exec "$@"
fi
exec 9>"$HOME/session.lock"
flock -n 9 || { printf 'Simulator is already running.\n' >&2; exit 1; }
# Clear stale requests only after taking ownership, never after the build:
# a stop received while colcon runs must cancel the forthcoming launch.
rm -f "$HOME/stop.request" "$HOME/scene.request" "$HOME/scene.new"
cd "$CAR_WS"
colcon build --base-paths /project/car_sim --packages-select car_sim --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
map_dir=$(ros2 pkg prefix --share car_sim)/config
cmp /project/car_sim/config/warehouse_map.pgm "$map_dir/warehouse_map.pgm"
sha256sum "$map_dir/warehouse_map.pgm"
if [[ $1 == build ]]; then exit 0; fi
cd "$HOME"
exec python3 -I -u /project/wsl_scripts/supervisor.py "$1"
