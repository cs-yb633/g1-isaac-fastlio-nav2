#!/usr/bin/env bash
# Read-only diagnostics. No ROS participants, Docker builds, clock or power changes.
set -euo pipefail
cd -- "$(dirname -- "$0")"
mode=${1:-}
[[ -z $mode || $mode == --service ]] || { echo "Usage: $0 [--service]" >&2; exit 2; }
failed=0
problem() { echo "ERROR: $*" >&2; failed=1; }

echo "Host $(uname -m) / $(uname -r) / $(nproc) CPUs"
[[ $(uname -m) == aarch64 ]] || problem "ARM64 host required"
if [[ -r /etc/nv_tegra_release ]]; then head -1 /etc/nv_tegra_release; fi
free -h
df -h .
if command -v nvpmodel >/dev/null; then
  nvpmodel -q || echo "WARN: cannot query Jetson power mode"
else
  echo "WARN: nvpmodel unavailable"
fi
for cpu in /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor; do
  [[ -r $cpu ]] && echo "$cpu: $(cat "$cpu")"
done
if command -v chronyc >/dev/null; then
  chronyc -n tracking || echo "WARN: chronyd unreachable"
fi
for unit in chrony ptp4l phc2sys systemd-timesyncd; do
  if systemctl is-active --quiet "$unit" 2>/dev/null; then echo "$unit active"; fi
done
if [[ $(timedatectl show -p NTPSynchronized --value 2>/dev/null || true) != yes ]]; then
  echo "WARN: verify clock offset with chronyc or the PTP master before data collection"
fi

docker compose version
docker info --format 'Docker {{.ServerVersion}} / {{.Architecture}}'
env_file=.env
if [[ ! -f $env_file && -z $mode ]]; then env_file=.env.orin.example; fi
# Inspect what Compose will actually launch. Never execute a user-supplied .env as shell.
config=$(docker compose --env-file "$env_file" -f compose.orin.yaml config --format json)
settings=$(python3 -c '
import json, re, sys
services = json.load(sys.stdin)["services"]
nav = services["navigation"]
cmd = nav["command"]
for key, value in (("dry_run", "true"), ("enable_motion", "false"), ("use_collision_monitor", "true")):
    if [a for a in cmd if a.startswith(key + ":=")] != [key + ":=" + value]:
        sys.exit("Unsafe launch argument: " + key)
env = nav["environment"]
for key in ("G1_NETWORK_INTERFACE", "G1_DDS_PEER", "ROS_DOMAIN_ID"):
    if env[key] != services["foxglove"]["environment"][key]:
        sys.exit("DDS mismatch: " + key)
maps = [a for a in cmd if a.startswith("map:=")]
match = (re.fullmatch(r"map:=/workspace/maps/([A-Za-z0-9_.-]+)/map[.]yaml", maps[0])
         if len(maps) == 1 else None)
if not match or match[1] in (".", ".."):
    sys.exit("Invalid MAP_NAME")
if [a for a in cmd if a.startswith("pcd_map:=")] != [f"pcd_map:=/workspace/maps/{match[1]}/map_3d.pcd"]:
    sys.exit("Expected exactly one pcd_map in the selected map directory")
print(env["G1_NETWORK_INTERFACE"], env["ROS_DOMAIN_ID"], match[1], env["G1_DDS_PEER"])
' <<< "$config")
read -r G1_NETWORK_INTERFACE ROS_DOMAIN_ID map_name G1_DDS_PEER <<< "$settings"
source ./dds_env.sh
echo "DDS domain=$ROS_DOMAIN_ID iface=$G1_NETWORK_INTERFACE local=$G1_DDS_LOCAL peer=$G1_DDS_PEER"
ip -br addr show dev "$G1_NETWORK_INTERFACE"
if ! python3 -B ./validate_map.py "../../maps/$map_name"; then
  if [[ $mode == --service ]]; then
    problem "invalid navigation map: $map_name"
  else
    echo "WARN: prepare a valid navigation map before starting the service"
  fi
fi
for path in ../../waypoints ../../recordings; do
  [[ -d $path && -w $path ]] || problem "$path must exist and be writable by the deployment user"
done
exit "$failed"
