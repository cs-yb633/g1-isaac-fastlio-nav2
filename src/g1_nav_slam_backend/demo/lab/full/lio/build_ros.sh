#!/usr/bin/env bash
set -eo pipefail
cd /lio
source /opt/ros/humble/setup.bash
export LD_LIBRARY_PATH=/lio/install/lib:${LD_LIBRARY_PATH:-}
export CMAKE_PREFIX_PATH=/lio/install:${CMAKE_PREFIX_PATH:-}
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
colcon build --merge-install --executor sequential --paths src/FAST_LIO src/livox_ros_driver2 \
   --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
   -DROS_EDITION=ROS2 -DDISTRO_ROS=humble "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG"
