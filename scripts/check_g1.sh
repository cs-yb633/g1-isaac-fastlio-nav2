#!/usr/bin/env bash
# Read-only preflight check for real Unitree G1 connectivity, sensors, LiDAR orientation, and FSM.
set -euo pipefail

G1_IP="${G1_IP:-192.168.123.164}"
IFACE="${G1_NETWORK_INTERFACE:-enp6s0}"

echo "=== 1. Network Interface & Ping ==="
ip -brief address show dev "${IFACE}" || {
  echo "ERROR: Interface ${IFACE} not found. Set G1_NETWORK_INTERFACE=<iface>." >&2
  exit 1
}
ping -c 3 -W 2 "${G1_IP}"

echo ""
echo "=== 2. ROS 2 Sensor Topics ==="
ros2 topic list -t | grep -E "(/dog_odom|/dog_imu_raw|/utlidar/cloud_livox_mid360|/lowstate)" || {
  echo "WARNING: Expected G1 topics not all visible yet." >&2
}

echo ""
echo "=== 3. Mid-360 Orientation & Extrinsic Check ==="
ros2 run g1_nav_adapter g1_lidar_check --frames 5 --timeout-sec 8.0 || true

echo ""
echo "=== 4. Read-Only G1 FSM Status ==="
ros2 run g1_nav_control g1_fsm_tool status --network-interface "${IFACE}" || true
