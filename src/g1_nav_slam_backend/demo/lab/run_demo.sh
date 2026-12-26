#!/usr/bin/env bash
# Run the simulated command loop, ROS 2 mapping, then synchronized rendering.
set -euo pipefail
D=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export NAV_WS=$(cd "$D/../../../.." && pwd)
: "${LAB_TWIN:?Specify the Lab Digital Twin repository}"
: "${UNITREE_SDK:?Specify the pinned unitree_sdk2_python repository}"
: "${WBC_ROOT:?Specify the directory containing upstream/decoupled_wbc}"
export LAB_XML="$LAB_TWIN/releases/lab_full-1.2.0/mujoco/lab_full.xml"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYNPUT_BACKEND=dummy MUJOCO_GL=egl
unset PYTHONOPTIMIZE SCENE FLOOR
WBC_PY=${WBC_PY:-"$WBC_ROOT/.venv/bin/python"}
RENDER_PY=${RENDER_PY:-python3}
WORK=$(mktemp -d "${TMPDIR:-/tmp}/g1-lab.XXXXXXXX")
echo "Output directory: $WORK"
mkdir "$WORK/walk"
(
    cd "$WORK/walk"
    "$WBC_PY" "$D/walking/compose.py" scene.xml
    strace -f -qq -e trace=network -e signal=none -o self_test.net \
        "$WBC_PY" "$D/walking/sdk_adapter.py" > self_test.json
    strace -f -qq -e trace=network -e signal=none -o walk.net \
        "$WBC_PY" "$D/walking/run.py" walk > walk.log
    "$WBC_PY" "$D/walking/verify_sdk.py" | tee verify_sdk.json
    "$WBC_PY" "$D/walking/verify_walk.py" | tee verify_walk.json
)
cd "$WORK"
"$RENDER_PY" "$D/capture.py" walk/scene.xml walk/walk.npz "$LAB_TWIN" scans.npz \
    --extrinsics "$NAV_WS/src/g1_nav_bringup/config/g1_extrinsics.yaml"

# Keep all ROS participants on loopback. Build outside the source tree.
docker run --rm -i --network none -u "$(id -u):$(id -g)" \
    -e ROS_DOMAIN_ID=96 -e ROS_LOCALHOST_ONLY=1 -e HOME=/tmp/ros \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 \
    -v "$NAV_WS/src:/ws/src:ro" -v "$WORK:/runlab" -w /tmp \
    --entrypoint bash "${ROS_IMAGE:-nvgear/gr00t_wbc:latest}" -s <<'ROS'
set -eo pipefail
mkdir -p "$HOME"
cd "$HOME"
cp -R /ws/src .
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose | tee /runlab/test-result.log
python3 src/g1_nav_slam_backend/demo/lab/replay.py /runlab/scans.npz /runlab/pgo | tee /runlab/pgo.log
ros2 run g1_nav_slam_backend g1_offline_pgo --keyframes /runlab/pgo/keyframes \
    --output-dir /runlab/offline --min-keyframe-gap 32 --max-range 8.0 > /runlab/offline.log
for f in map_3d_pgo.pcd trajectory_pgo.csv pgo_report.json; do
    cmp "/runlab/pgo/$f" "/runlab/offline/$f"
done
ros2 run g1_nav_localization g1_pcd_to_nav2_map --pcd /runlab/pgo/map_3d_pgo.pcd \
    --trajectory /runlab/pgo/trajectory_pgo.csv --output-dir /runlab/nav2 | tee /runlab/nav2.json
ROS

"$RENDER_PY" "$D/film.py" walk frames
"$RENDER_PY" "$D/overlay.py" pgo scans.npz walk frames g1_lab_t1.mp4
ffmpeg -v error -xerror -i g1_lab_t1.mp4 -f null -
echo "Verified video: $WORK/g1_lab_t1.mp4"
