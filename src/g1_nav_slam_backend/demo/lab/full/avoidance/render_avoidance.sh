#!/usr/bin/env bash
# Offline visualization of a successful run. Needs EGL, MuJoCo, OpenCV, Pillow,
# NumPy, SciPy, PyYAML, DejaVu Sans and FFmpeg with libx264.
set -euo pipefail
root=${1:?Usage: render_avoidance.sh RUN_DIRECTORY [OUTPUT_DIRECTORY] [AUDIT_JSON]}
out=${2:-"$root/media"}
report=${3:-"$root/avoidance.json"}
here=$(cd -- "$(dirname -- "$0")" && pwd)
py=${RENDER_PY:-python3}
export MUJOCO_GL=${MUJOCO_GL:-egl}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
mkdir -p "$out"
tmp=$(mktemp -d "$out/.cart-film.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

# Both replays use the same recorded interval. The on-screen speed label is
# rendered into each frame before encoding or changing GIF frame rate.
"$py" -u "$here/sequence.py" "$root" "$out" --report "$report" --speed 1
"$py" -u "$here/sequence.py" "$root" "$tmp" --report "$report" --speed 2
gif="$out/avoidance.gif"
for width in 864 800 768; do
    ffmpeg -nostdin -y -v error -i "$tmp/avoidance.mp4" -filter_complex_threads 4 \
        -filter_complex "fps=12,scale=$width:-2:flags=lanczos,split[p][v];[p]palettegen=stats_mode=full[pal];[v][pal]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" \
        -loop 0 "$gif"
    [[ $(stat -c %s "$gif") -lt 9000000 ]] && break
done
[[ $(stat -c %s "$gif") -lt 9000000 ]] || { echo 'Preview too large' >&2; exit 1; }
for video in "$out/avoidance.mp4" "$gif"; do
    ffprobe -v error -show_entries stream=codec_name,width,height,duration,r_frame_rate,nb_frames:format=size -of json "$video"
    ffmpeg -nostdin -v error -xerror -i "$video" -f null -
done
