#!/usr/bin/env bash
# Isolated, accelerated simulation. No hardware backend or host ROS networking.
set -euo pipefail
base=
scenario=
unset G1_LAB_CONTINUOUS
if [[ $# != 0 ]]; then
    if [[ $# != 2 ]]; then
        echo "Usage: $0 [--cart-from | --people-from | --people-stress-from] COMPLETED_RUN" >&2
        exit 2
    fi
    case "$1" in
        --cart-from) scenario=cart ;;
        --people-from) scenario=people ;;
        --people-stress-from) scenario=people; export G1_LAB_CONTINUOUS=1 ;;
        *) echo "Unknown scenario: $1" >&2; exit 2 ;;
    esac
    base=$(realpath "$2")
fi
D=$(cd -- "$(dirname -- "$0")" && pwd)
export WALKING_DIR=$(cd "$D/../walking" && pwd)
export NAV_WS=$(cd "$D/../../../../.." && pwd)
: "${LAB_TWIN:?Lab Digital Twin directory required}"
: "${WBC_ROOT:?GR00T WBC root required}"
: "${UNITREE_SDK:?Pinned unitree_sdk2_python source required}"
export LAB_XML="$LAB_TWIN/releases/lab_full-1.2.0/mujoco/lab_full.xml"
export WBC_PY=${WBC_PY:-"$WBC_ROOT/.venv/bin/python"}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYNPUT_BACKEND=dummy
export MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1 G1_SETTLE_SEC=6
unset PYTHONOPTIMIZE SCENE FLOOR
PY=${RENDER_PY:-python3}
LIO=${LIO_WS:-"$D/lio"}
test -x "$LIO/install/lib/fast_lio/fastlio_mapping"
R=$(mktemp -d "${TMPDIR:-/tmp}/g1-full.XXXXXXXX")
echo "Output directory: $R"
export WORK=$R/nav
mkdir "$R/survey" "$WORK"
cd "$R"
isolated=(unshare --user --map-root-user --net --)
wbc_env=(env PYTHONPATH="${ORT_DIR:-}${PYTHONPATH:+:$PYTHONPATH}")
"${isolated[@]}" "${wbc_env[@]}" "$WBC_PY" -c 'import onnxruntime as ort; assert ort.__version__=="1.22.1", "Use the audited ONNX Runtime 1.22.1 for this demo"'
ros=(docker run --rm -i --network none -u "$(id -u):$(id -g)" --shm-size=512m
    -e HOME=/tmp -e ROS_DOMAIN_ID=84 -e ROS_LOCALHOST_ONLY=1 -e OPENBLAS_NUM_THREADS=1
    -e PYTHONDONTWRITEBYTECODE=1 -e OMP_NUM_THREADS=1 -v "$NAV_WS/src:/ws/src:ro"
    -v "$D:/scripts:ro" -v "$LIO:/lio:ro" --tmpfs /lio/src/FAST_LIO/Log:rw,mode=1777
    -e LAB_SCENARIO="$scenario" -v "$R:/runlab" -w /tmp --entrypoint bash "${ROS_IMAGE:-g1lab-nav:humble}" -s)
if [[ -n $base ]]; then
    # Add moving actors only to navigation. Copy reference poses only after navigation.
    mkdir survey/pgo
    cp -r "$base/grid" "$base/grid.json" .
    cp "$base/survey/pgo/map_3d_pgo.pcd" survey/pgo/
    if [[ $scenario == people ]]; then
        generator=pedestrians/people.py
        verifier=pedestrians/verify_people.py
        report=pedestrians.json
    else
        generator=avoidance/cart.py
        verifier=avoidance/verify_avoidance.py
        report=avoidance.json
    fi
    "$PY" "$D/$generator" "$base/survey/scene.xml" nav/scene.xml
    ln -s "$(realpath "$base/survey/meshes")" nav/meshes
    export SCENE="$R/nav/scene.xml"
else
    (
        cd survey
        "${isolated[@]}" "${wbc_env[@]}" bash -se <<'WALK'
set -eo pipefail
"$WBC_PY" "$WALKING_DIR/compose.py" scene.xml
strace -f -qq -e trace=network -e signal=none -o self_test.net "$WBC_PY" "$WALKING_DIR/sdk_adapter.py" > self_test.json
strace -f -qq -e trace=network -e signal=none -o walk.net "$WBC_PY" "$WALKING_DIR/run.py" walk > walk.log
"$WBC_PY" "$WALKING_DIR/verify_sdk.py" | tee verify_sdk.json
"$WBC_PY" "$WALKING_DIR/verify_walk.py" | tee verify_walk.json
WALK
    )
    "${isolated[@]}" "${wbc_env[@]}" "$WBC_PY" "$D/sensors.py" integrate survey
    "${isolated[@]}" "$PY" -u "$D/sensors.py" survey survey | tee survey/capture.log
    "${ros[@]}" <<'MAP'
set -eo pipefail
source /lio/install/setup.bash
for p in /ws/src/*; do export PYTHONPATH=$p:$PYTHONPATH; done
cd /runlab
python3 -u /scripts/mapping.py | tee survey/map.log
python3 -m g1_nav_slam_backend.g1_offline_pgo --keyframes survey/pgo/keyframes \
    --output-dir survey/rebuilt --min-keyframe-gap 32 --max-range 8.0 > survey/offline.log
for f in map_3d_pgo.pcd trajectory_pgo.csv pgo_report.json; do
    cmp "survey/pgo/$f" "survey/rebuilt/$f"
done
python3 -c 'from g1_nav_localization.g1_pcd_to_nav2_map import main; raise SystemExit(main())' \
    --pcd survey/pgo/map_3d_pgo.pcd --trajectory survey/pgo/trajectory_pgo.csv --output-dir grid | tee grid.json
MAP
    export SCENE="$R/survey/scene.xml"
    ln -s ../survey/scene.xml nav/scene.xml
    ln -s ../survey/meshes nav/meshes
fi
wait_for_pipe() {
    for ((n=0;n<300;n++)); do
        [[ -p "$1" ]] && return 0
        kill -0 "$2" || { cat "$3"; return 1; }
        sleep 0.1
    done
    echo "Timeout waiting for $1" >&2
    return 1
}
cleanup() {
    for pid in "${sensor:-}" "${worker:-}"; do
        if [[ -n $pid ]]; then kill -TERM -- "-$pid" 2>/dev/null || true; fi
    done
}
trap cleanup EXIT
setsid "${isolated[@]}" "${wbc_env[@]}" bash "$D/start_sim.sh" > nav/sim.log 2>&1 &
worker=$!
wait_for_pipe nav/request.fifo "$worker" nav/sim.log
setsid "${isolated[@]}" "$PY" -u "$D/sensors.py" serve nav "$SCENE" > nav/sense.log 2>&1 &
sensor=$!
wait_for_pipe nav/sense.out "$sensor" nav/sense.log
"${ros[@]}" <<'NAV'
set -eo pipefail
source /lio/install/setup.bash
for p in /ws/src/*; do export PYTHONPATH=$p:$PYTHONPATH; done
bash /scripts/navstart/start_nav.sh > /runlab/nav/nav2.log 2>&1 &
navpid=$!
trap 'kill -INT "$navpid" 2>/dev/null || true; wait "$navpid" || true' EXIT
args=()
case "$LAB_SCENARIO" in
    cart) args=(--goal 3.30 -0.85 -0.28) ;;
    people) args=(--goal 3.22 -0.25 0.0) ;;
esac
if ! timeout 360 python3 -u /scripts/navigation.py "${args[@]}" 2>&1 | tee /runlab/nav/client.log; then
    if [[ -f /runlab/nav/failure.json ]]; then cat /runlab/nav/failure.json; fi
    exit 1
fi
NAV
wait "$sensor" || { cat nav/sense.log; exit 1; }
sensor=
wait "$worker" || { cat nav/sim.log; exit 1; }
worker=
trap - EXIT
if [[ -n $base ]]; then
    cp "$base/survey/evaluation_only.npy" survey/
    "$PY" "$D/evaluate.py" --root "$R" --stage nav --out "$R/metrics.json"
    "${isolated[@]}" "${wbc_env[@]}" "$WBC_PY" "$D/$verifier" \
        --root "$R" --out "$R/$report"
else
    "$PY" "$D/evaluate.py" --root "$R" --out "$R/metrics.json"
fi
echo "Completed simulation: $R"
