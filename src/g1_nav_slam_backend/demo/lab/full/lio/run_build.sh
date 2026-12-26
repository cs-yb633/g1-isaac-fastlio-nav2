#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
docker run --rm --network none -v "$PWD:/lio" -w /lio -u "$(id -u):$(id -g)" -e HOME=/tmp --entrypoint bash nvgear/gr00t_wbc:latest /lio/build_ros.sh 2>&1 | tee ros-build.log | tail -40
