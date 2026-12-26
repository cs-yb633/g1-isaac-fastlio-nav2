#!/usr/bin/env bash
# Render a previously verified run_full.sh recording on the visualization host.
set -euo pipefail
root=${1:?Usage: render_full.sh RUN_DIRECTORY [OUTPUT_DIRECTORY]}
out=${2:-"$root/film"}
here=$(cd -- "$(dirname -- "$0")" && pwd)
py=${RENDER_PY:-python3}
export MUJOCO_GL=${MUJOCO_GL:-egl}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONOPTIMIZE
mkdir -p "$out"
"$py" - "$root/nav" <<'PY'
import json, sys
from pathlib import Path
nav = Path(sys.argv[1])
goals = json.loads((nav / "result.json").read_text())["goals"]
audit = json.loads((nav / "verify_step.json").read_text())
assert [g["status"] for g in goals] == [4] * 4
assert audit["max_error_time_qpos_qvel"] == [0] * 3
assert audit["network_syscalls"] == 0
assert not audit["fallen"] and not audit["unexpected_contact"]
PY
"$py" -u "$here/follow.py" "$root/survey" "$out/mapping" --adaptive --speed 1.5
"$py" -u "$here/movie.py" "$root/survey" "$out/mapping" "$out/mapping.mp4"
"$py" -u "$here/follow.py" "$root/nav" "$out/navigation" --adaptive --speed 2
"$py" -u "$here/movie.py" "$root/survey" "$out/navigation" "$out/navigation.mp4" \
    --nav "$root/nav" --grid "$root/grid"
"$py" -u "$here/join_film.py" "$out/mapping.mp4" "$out/navigation.mp4" "$out"
