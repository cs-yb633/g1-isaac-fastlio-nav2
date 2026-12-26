#!/usr/bin/env bash
# All nodes and the simulator must share a single --network none container.
set -eo pipefail
cd -- "$(dirname -- "$0")"
[[ -e /.dockerenv && $(ls -1 /sys/class/net) == lo ]] || { echo "Nav2 lab requires docker --network none" >&2; exit 64; }
[[ -s /runlab/grid/map.yaml ]] || { echo "Missing /runlab/grid/map.yaml" >&2; exit 66; }
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1
exec env --default-signal=INT python3 -B nav2_lab.py
