#!/usr/bin/env bash
# Run in the Orin image, or in an equivalent sourced ROS 2 Humble overlay.
set -eo pipefail
dir=$(cd -- "$(dirname -- "$0")" && pwd)
if [[ -z ${ROS_DISTRO:-} ]]; then
  source /opt/ros/humble/setup.bash
fi
source "$dir/../orin_arm64/dds_env.sh"
params=$dir/../orin_arm64/foxglove_bridge_params.yaml
bridge=$(ros2 pkg prefix foxglove_bridge)/lib/foxglove_bridge/foxglove_bridge
[[ -x $bridge && -r $params ]] || { echo "Missing bridge or parameters" >&2; exit 1; }
# Avoid a ros2 run intermediary so Docker's stop reaches both processes.
"$bridge" --ros-args --params-file "$params" &
bridge_pid=$!
python3 -u "$dir/wireless_gateway.py" &
gateway_pid=$!
cleanup() {
  kill -TERM "$gateway_pid" "$bridge_pid" 2>/dev/null || true
  wait "$gateway_pid" "$bridge_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM
wait -n "$bridge_pid" "$gateway_pid"
# Unexpected clean termination of either child also requires a restart.
exit 1
