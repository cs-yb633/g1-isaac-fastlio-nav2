#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
if [[ -f /opt/unitree_ros2/cyclonedds_ws/install/setup.bash ]]; then
  source /opt/unitree_ros2/cyclonedds_ws/install/setup.bash
fi
if [[ -f /opt/fast_lio_ws/install/setup.bash ]]; then
  source /opt/fast_lio_ws/install/setup.bash
fi

if [[ -n "${G1_NETWORK_INTERFACE:-}" ]]; then
  if [[ -d "/sys/class/net/${G1_NETWORK_INTERFACE}" ]]; then
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${G1_NETWORK_INTERFACE}\" priority=\"default\" multicast=\"default\" /></Interfaces></General></Domain></CycloneDDS>"
  else
    echo "[g1-nav-entrypoint] WARNING: G1_NETWORK_INTERFACE=${G1_NETWORK_INTERFACE} not found on this host; using CycloneDDS default interface selection." >&2
  fi
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

if [[ -f /workspace/install/setup.bash ]]; then
  source /workspace/install/setup.bash
fi

set -u

exec "$@"
