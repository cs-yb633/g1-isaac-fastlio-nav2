#!/usr/bin/env bash
# Save FAST-LIO2 3D PCD map and project it into a clean Nav2 2D occupancy map (.yaml/.pgm).
# Usage: ./scripts/save_map_3d.sh my_lab [optional_existing_pcd_path]
set -euo pipefail

MAP_NAME="${1:-default}"
CUSTOM_PCD="${2:-}"
MAP_DIR="/workspace/maps/${MAP_NAME}"
PCD_PATH="${CUSTOM_PCD:-${MAP_DIR}/map_3d.pcd}"
mkdir -p "${MAP_DIR}"

if [[ -z "${CUSTOM_PCD}" ]]; then
  echo "[save_map_3d] Triggering FAST-LIO2 /map_save service..."
  ros2 service call /map_save std_srvs/srv/Trigger "{}" || {
    echo "WARNING: /map_save call returned non-zero; checking if ${PCD_PATH} already exists..." >&2
  }
fi

if [[ ! -f "${PCD_PATH}" ]]; then
  echo "ERROR: 3D PCD file not found at ${PCD_PATH}" >&2
  exit 1
fi

echo "[save_map_3d] Projecting ${PCD_PATH} -> ${MAP_DIR}/map.{yaml,pgm} ..."
ros2 run g1_nav_localization g1_pcd_to_nav2_map \
  --pcd "${PCD_PATH}" \
  --output-dir "${MAP_DIR}" \
  --resolution 0.05 \
  --min-z 0.18 \
  --max-z 1.55 \
  --min-points 2

echo "[save_map_3d] Ready for V2 3D navigation! Files in ${MAP_DIR}:"
ls -lh "${MAP_DIR}"
