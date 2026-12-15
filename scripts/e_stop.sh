#!/usr/bin/env bash
# Immediately latch (default) or clear (/g1/e_stop) software emergency stop.
set -euo pipefail

if [[ "${1:-}" == "clear" ]]; then
  echo "[e_stop] Clearing software E-STOP (/g1/e_stop -> false)"
  exec ros2 topic pub --once /g1/e_stop std_msgs/msg/Bool "{data: false}"
else
  echo "[e_stop] ENGAGING SOFTWARE E-STOP (/g1/e_stop -> true)"
  exec ros2 topic pub --once /g1/e_stop std_msgs/msg/Bool "{data: true}"
fi
