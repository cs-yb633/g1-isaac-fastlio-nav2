#!/usr/bin/env bash
# Launch real-robot G1 localization + Nav2 point-to-point navigation.
# Safety default: dry_run=true, enable_motion=false. Pass --live to arm real G1 motion.
# Usage:
#   ./scripts/start_navigation.sh default                          # Dry-run planning check (AMCL)
#   ./scripts/start_navigation.sh default --live                   # Real G1 navigation (AMCL)
#   ./scripts/start_navigation.sh default --mode slam_toolbox --live
set -euo pipefail

MAP_NAME="${1:-default}"
shift || true

LOC_MODE="amcl"
PROFILE="g1_29dof_rev_1_0_inverted"
USE_RVIZ="true"
DRY_RUN="true"
ENABLE_MOTION="false"
MAX_VX="0.30"
MAX_WZ="0.50"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode) LOC_MODE="$2"; shift 2 ;;
    --profile) PROFILE="$2"; shift 2 ;;
    --no-rviz) USE_RVIZ="false"; shift ;;
    --live) DRY_RUN="false"; ENABLE_MOTION="true"; shift ;;
    --max-vx) MAX_VX="$2"; shift 2 ;;
    --max-wz) MAX_WZ="$2"; shift 2 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

MAP_YAML="/workspace/maps/${MAP_NAME}/map.yaml"
SLAM_MAP="/workspace/maps/${MAP_NAME}/slam_toolbox"

exec ros2 launch g1_nav_bringup navigation.launch.py \
  localization_mode:="${LOC_MODE}" \
  map:="${MAP_YAML}" \
  slam_map:="${SLAM_MAP}" \
  extrinsic_profile:="${PROFILE}" \
  use_rviz:="${USE_RVIZ}" \
  dry_run:="${DRY_RUN}" \
  enable_motion:="${ENABLE_MOTION}" \
  max_vx:="${MAX_VX}" \
  max_wz:="${MAX_WZ}"
