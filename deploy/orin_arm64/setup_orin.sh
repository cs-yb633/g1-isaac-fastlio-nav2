#!/usr/bin/env bash
# Initialize the host as the unprivileged Docker user. Never starts navigation.
set -euo pipefail
cd -- "$(dirname -- "$0")"
case "${1:-}" in
  ""|--install-service) ;;
  *) echo "Usage: $0 [--install-service]" >&2; exit 2 ;;
esac
if [[ $(uname -m) != aarch64 || $EUID -eq 0 ]]; then
  echo "Run on the ARM64 Orin as the intended non-root Docker user." >&2
  exit 1
fi
umask 027
mkdir -p ../../maps/default ../../waypoints ../../recordings
if [[ ! -e .env ]]; then
  sed -e "s/^LOCAL_UID=.*/LOCAL_UID=$(id -u)/" -e "s/^LOCAL_GID=.*/LOCAL_GID=$(id -g)/" \
    .env.orin.example > .env
fi
./check_orin_env.sh
docker compose --env-file .env -f compose.orin.yaml build navigation
if [[ ${1:-} == --install-service ]]; then
  # Keep the installed unit independent of the calling shell and working directory.
  [[ $PWD =~ ^/[a-zA-Z0-9._/-]+$ ]] || { echo "Use a simple absolute deployment path" >&2; exit 1; }
  sed -e "s|^User=.*|User=$(id -un)|" -e "s|/opt/g1-nav/deploy/orin_arm64|$PWD|g" \
    g1-nav-orin.service | sudo tee /etc/systemd/system/g1-nav-orin.service >/dev/null
  sudo systemctl daemon-reload
  echo "Unit installed. Enable it separately after map and dry-run checks."
fi
echo "Image ready. No container or service started."
