#!/usr/bin/env bash
# Run one offline MuJoCo worker. Only local FIFOs cross the process boundary.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
: "${WORK:?Set WORK to a new IPC and recording directory}"
mkdir -p "$WORK"
export WORK=$(cd "$WORK" && pwd)
export WALKING_DIR=${WALKING_DIR:-"$here/../walking"}
export NAV_WS=${NAV_WS:-"$(cd "$WALKING_DIR/../../../../.." && pwd)"}
: "${UNITREE_SDK:?Specify the locked Unitree Python SDK}"
: "${WBC_ROOT:?Specify the GR00T WBC asset root}"
: "${SCENE:?Specify the original furnished scene.xml with G1}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYNPUT_BACKEND=dummy MUJOCO_GL=egl
unset PYTHONOPTIMIZE
py=${WBC_PY:-"$WBC_ROOT/.venv/bin/python"}
cd "$WORK"
if [[ -e walk.npz || -e walk.rpc.jsonl ]]; then
    echo "Recording exists. Choose a new WORK directory." >&2
    exit 2
fi
strace -f -qq -e trace=network -e signal=none -o self_test.net     "$py" "$WALKING_DIR/sdk_adapter.py" > self_test.json
strace -f -qq -e trace=network -e signal=none -o walk.net     "$py" -u "$here/step_sim.py"
"$py" "$here/verify_step.py" > verify_step.json
cat verify_step.json
