#!/usr/bin/env bash
# Save both Nav2 2D occupancy map (.yaml/.pgm) and SLAM Toolbox posegraph (.posegraph/.data).
set -euo pipefail

MAP_NAME="${1:-default}"
MAP_DIR="/workspace/maps/${MAP_NAME}"
mkdir -p "${MAP_DIR}"

echo "[save_map] Saving Nav2 occupancy grid to ${MAP_DIR}/map.{yaml,pgm} ..."
ros2 run nav2_map_server map_saver_cli -f "${MAP_DIR}/map" --ros-args -p save_map_timeout:=10.0

echo "[save_map] Serializing SLAM Toolbox posegraph to ${MAP_DIR}/slam_toolbox.{posegraph,data} ..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '${MAP_DIR}/slam_toolbox'}" || {
  echo "WARNING: /slam_toolbox/serialize_map failed (AMCL map.yaml/.pgm was still saved)." >&2
}

echo "[save_map] Done! Files in ${MAP_DIR}:"
ls -lh "${MAP_DIR}"
