#!/usr/bin/env bash
# Used both by the navigation process and the standalone bridge launcher.
set -euo pipefail
fail() { echo "DDS: $*" >&2; exit 2; }
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export G1_NETWORK_INTERFACE=${G1_NETWORK_INTERFACE:-lo}
iface=$G1_NETWORK_INTERFACE
if [[ $iface == lo ]]; then
  # Humble rmw_cyclonedds_cpp adds a second lo selector for ROS_LOCALHOST_ONLY=1.
  unset ROS_LOCALHOST_ONLY
  G1_DDS_LOCAL=127.0.0.1
  [[ ${G1_DDS_PEER:-127.0.0.1} == 127.0.0.1 ]] || fail "external peer on lo"
else
  [[ ${ROS_LOCALHOST_ONLY:-0} != 1 ]] || fail "wired interface conflicts with ROS_LOCALHOST_ONLY"
  [[ $iface =~ ^(eth|en)[a-zA-Z0-9_.-]+$ && -d /sys/class/net/$iface &&
     ! -e /sys/class/net/$iface/wireless && ! -e /sys/class/net/$iface/phy80211 ]] ||
    fail "expected lo or a wired eth*/en* interface, got $iface"
  G1_DDS_LOCAL=$(ip -o -4 addr show dev "$iface" scope global | awk 'NR==1 {split($4,a,"/"); print a[1]}')
  [[ -n $G1_DDS_LOCAL ]] || fail "no IPv4 address on $iface"
  if [[ -n ${G1_DDS_PEER:-} ]]; then
    [[ $G1_DDS_PEER =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || fail "expected peer IPv4"
    route=$(ip -4 route get "$G1_DDS_PEER") || fail "no route to peer"
    [[ $route == "$G1_DDS_PEER dev $iface "* ]] || fail "peer must be unicast on-link via $iface"
  fi
fi
export G1_DDS_LOCAL G1_DDS_PEER=${G1_DDS_PEER:-$G1_DDS_LOCAL}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-85}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="file://$here/cyclonedds_orin.xml"
[[ -r $here/cyclonedds_orin.xml ]] || fail "missing CycloneDDS configuration"
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
  exec "$@"
fi
