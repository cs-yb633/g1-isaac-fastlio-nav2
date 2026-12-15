#!/usr/bin/env bash
# Launch V2 Flagship Real-Robot Navigation:
#   FAST-LIO2 + 3D ICP Localizer + STVL 3D Obstacle Avoidance + MPPI Omnidirectional Nav2
# Usage:
#   ./scripts/start_navigation_3d.sh my_lab                  # Safe dry-run planning check
#   ./scripts/start_navigation_3d.sh my_lab --live           # Real G1 autonomous navigation
#   ./scripts/start_navigation_3d.sh my_lab --odom dog_odom --live
set -euo pipefail

MAP_NAME="${1:-default}"
shift || true

ODOM_SOURCE="fast_lio"
PROFILE="g1_29dof_rev_1_0_inverted"
USE_RVIZ="true"
DRY_RUN="true"
ENABLE_MOTION="false"
MAX_VX="0.35"
MAX_VY="0.14"
MAX_WZ="0.55"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --odom) ODOM_SOURCE="$2"; shift 2 ;;
    --profile) PROFILE="$2"; shift 2 ;;
    --no-rviz) USE_RVIZ="false"; shift ;;
    --live) DRY_RUN="false"; ENABLE_MOTION="true"; shift ;;
    --max-vx) MAX_VX="$2"; shift 2 ;;
    --max-vy) MAX_VY="$2"; shift 2 ;;
    --max-wz) MAX_WZ="$2"; shift 2 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

MAP_YAML="/workspace/maps/${MAP_NAME}/map.yaml"
PCD_MAP="/workspace/maps/${MAP_NAME}/map_3d.pcd"

exec ros2 launch g1_nav_bringup navigation_3d.launch.py \
  odom_source:="${ODOM_SOURCE}" \
  map:="${MAP_YAML}" \
  pcd_map:="${PCD_MAP}" \
  extrinsic_profile:="${PROFILE}" \
  use_rviz:="${USE_RVIZ}" \
  dry_run:="${DRY_RUN}" \
  enable_motion:="${ENABLE_MOTION}" \
  max_vx:="${MAX_VX}" \
  max_vy:="${MAX_VY}" \
  max_wz:="${MAX_WZ}"
