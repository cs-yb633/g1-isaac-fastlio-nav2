#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p artifacts
docker run --rm --entrypoint bash -v "$PWD:/src:ro" -v "$PWD/artifacts:/out" -e OUT_UID="$(id -u)" -e OUT_GID="$(id -g)" nvgear/gr00t_wbc:latest /src/fetch.sh
