#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
base=$(docker image inspect nvgear/gr00t_wbc:latest --format '{{.Id}}')
[[ $base == sha256:729f75e342b21b261cd6fa55a1b39d852efb3df6b8f1217728df6165167715d4 ]] || { echo "基础镜像与本次验收记录不符" >&2; exit 1; }
[[ -s artifacts/SHA256SUMS ]] || ./download.sh
docker build --network none --progress plain --pull=false -t g1lab-nav:humble .
docker image inspect g1lab-nav:humble --format '{{.Id}}'
