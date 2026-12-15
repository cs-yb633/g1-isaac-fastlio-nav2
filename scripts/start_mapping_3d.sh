#!/usr/bin/env bash
# Launch V2 real-robot 3D FAST-LIO2 mapping on Unitree G1.
# Usage:
#   ./scripts/start_mapping_3d.sh my_lab
#   ./scripts/start_mapping_3d.sh my_lab --profile g1_29dof_rev_1_0_upright
#   ./scripts/start_mapping_3d.sh my_lab --keyboard-live
set -euo pipefail

MAP_NAME="${1:-default}"
shift || true

PROFILE="g1_29dof_rev_1_0_inverted"
USE_RVIZ="true"
ENABLE_EXECUTOR="false"
DRY_RUN="true"
ENABLE_MOTION="false"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --profile) PROFILE="$2"; shift 2 ;;
    --no-rviz) USE_RVIZ="false"; shift ;;
    --keyboard-dry-run) ENABLE_EXECUTOR="true"; DRY_RUN="true"; ENABLE_MOTION="false"; shift ;;
    --keyboard-live) ENABLE_EXECUTOR="true"; DRY_RUN="false"; ENABLE_MOTION="true"; shift ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

MAP_DIR="/workspace/maps/${MAP_NAME}"
mkdir -p "${MAP_DIR}"

exec ros2 launch g1_nav_bringup mapping_3d.launch.py \
  extrinsic_profile:="${PROFILE}" \
  pcd_output_path:="${MAP_DIR}/map_3d.pcd" \
  use_rviz:="${USE_RVIZ}" \
  enable_executor:="${ENABLE_EXECUTOR}" \
  dry_run:="${DRY_RUN}" \
  enable_motion:="${ENABLE_MOTION}"
