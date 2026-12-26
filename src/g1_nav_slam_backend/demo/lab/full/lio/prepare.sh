#!/usr/bin/env bash
# Run from a writable directory containing this script and build_ros.sh.
# Extraction and compilation are confined to this directory; /opt/ros is unmodified.
set -euo pipefail
cd -- "$(dirname -- "$0")"
mkdir -p dist src install build
fetch() {
    local url=$1 cache=$2 expected=$3
    if [[ ! -f $cache ]]; then
        curl -fLsS --retry 3 --connect-timeout 12 --max-time 360 "$url" -o "$cache.partial"
        mv "$cache.partial" "$cache"
    fi
    printf '%s  %s\n' "$expected" "$cache" | sha256sum -c -
}
source_tree() {
    local repo=$1 commit=$2 expected=$3 target=$4 file="dist/$2.tar.gz"
    fetch "https://codeload.github.com/$repo/tar.gz/$commit" "$file" "$expected"
    mkdir -p "$target"
    tar -xf "$file" -C "$target" --strip-components=1
}
source_tree Livox-SDK/Livox-SDK2 c0796f04c143143899c87a773d9f6b7136453c0b \
    f88bbe396d258e8ff786d42a2f00063c671405d680488a57822ba24ce88b9b35 src/Livox-SDK2
source_tree Livox-SDK/livox_ros_driver2 21445540f0d100dc86a7e6df312dd70bbdb4afdf \
    b0f25c87ce8be7bc2edcf5f81fd0e2c3a4c0f55a5f8a1a7f44bbc7ffe7fda664 src/livox_ros_driver2
source_tree hku-mars/FAST_LIO cc3c9e8b1469b33b8072764d6db2348ed6dc597f \
    41c977a17c12e4589e673c80eced92eb7b7ecb00d85a2524202c3a6d72e3f0f6 src/FAST_LIO
# Gitlink at FAST_LIO@cc3c9e8/include/ikd-Tree.
source_tree hku-mars/ikd-Tree e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4 \
    74f6e20d5b8e369bd20fede7bef2735d0e263658ee0b912a1f126dc5f63f7d59 src/FAST_LIO/include/ikd-Tree
cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml
fetch https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/pool/main/r/ros-humble-pcl-ros/ros-humble-pcl-ros_2.4.5-2jammy.20261110.105658_amd64.deb \
    dist/pcl_ros.deb 8c8fcec593520e4c7d57c3c72830ff7f42d3b03ce6097e17ccf55a3ed2dc3a96
dpkg-deb -x dist/pcl_ros.deb build/ros-pcl
cp -a build/ros-pcl/opt/ros/humble/. install/
docker run --rm --network none -v "$PWD:/lio" -w /lio -u "$(id -u):$(id -g)" -e HOME=/tmp \
    --entrypoint bash nvgear/gr00t_wbc:latest -ec '
    cmake -S src/Livox-SDK2 -B build/sdk -DCMAKE_INSTALL_PREFIX=/lio/install -DCMAKE_BUILD_TYPE=Release
    cmake --build build/sdk --parallel 5 --target install' >sdk-build.log 2>&1
./run_build.sh
