#!/usr/bin/env bash
# Launch real-robot G1 online mapping (SLAM Toolbox).
# Usage:
#   ./scripts/start_mapping.sh                          # Hand-controller teleop (recommended)
#   ./scripts/start_mapping.sh --profile g1_29dof_rev_1_0_upright
#   ./scripts/start_mapping.sh --keyboard-live          # Enable guarded /cmd_vel executor for keyboard teleop
set -euo pipefail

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

exec ros2 launch g1_nav_bringup mapping.launch.py \
  extrinsic_profile:="${PROFILE}" \
  use_rviz:="${USE_RVIZ}" \
  enable_executor:="${ENABLE_EXECUTOR}" \
  dry_run:="${DRY_RUN}" \
  enable_motion:="${ENABLE_MOTION}"
