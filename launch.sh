#!/bin/bash
# Usage: ./launch.sh [api] [control] [memory] [lidar] [viz]   (no arguments starts everything)
set -e
set -o pipefail

SUBSYSTEMS=(api control memory lidar viz)

source /opt/ros/humble/setup.bash
[[ -f /workspace/install/setup.bash ]] && source /workspace/install/setup.bash
[[ -f ./install/setup.bash ]] && source ./install/setup.bash

for arg in "$@"; do
    [[ " ${SUBSYSTEMS[*]} " == *" $arg "* ]] || { echo "Unknown subsystem '$arg'. Choose from: ${SUBSYSTEMS[*]}"; exit 1; }
done

flags=()
for s in "${SUBSYSTEMS[@]}"; do
    if [[ $# -eq 0 || " $* " == *" $s "* ]]; then flags+=("$s:=true"); else flags+=("$s:=false"); fi
done

echo "Launching: ${flags[*]}"
exec ros2 launch rover_bringup rover_system.launch.py "${flags[@]}"
