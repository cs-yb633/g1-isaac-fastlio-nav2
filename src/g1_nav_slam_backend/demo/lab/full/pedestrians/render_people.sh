#!/usr/bin/env bash
# Convert a verified offline crossing run to a video and a looping README preview.
set -euo pipefail
root=${1:?Usage: render_people.sh RUN_DIRECTORY [OUTPUT_DIRECTORY] [AUDIT_JSON]}
out=${2:-"$root/media"}
report=${3:-"$root/pedestrians.json"}
here=$(cd -- "$(dirname -- "$0")" && pwd)
py=${RENDER_PY:-python3}
export MUJOCO_GL=${MUJOCO_GL:-egl}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
mkdir -p "$out"
tmp=$(mktemp -d "$out/.people-film.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

# The same interval and the same camera cuts are used at each playback rate.
"$py" -u "$here/film.py" "$root" "$out" --report "$report" --speed 1
"$py" -u "$here/film.py" "$root" "$tmp" --report "$report" --speed "${GIF_SPEED:-2}"
gif="$out/pedestrians.gif"
for width in 864 800 768 720 640; do
    ffmpeg -nostdin -y -v error -i "$tmp/pedestrians.mp4" -filter_complex_threads 4 \
        -filter_complex "fps=12,scale=$width:-2:flags=lanczos,split[p][v];[p]palettegen=stats_mode=full[pal];[v][pal]paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle" \
        -loop 0 "$gif"
    [[ $(stat -c %s "$gif") -lt 9000000 ]] && break
done
[[ $(stat -c %s "$gif") -lt 9000000 ]] || { echo 'Preview too large' >&2; exit 1; }
for file in "$out/pedestrians.mp4" "$gif"; do
    ffprobe -v error -show_entries stream=codec_name,width,height,duration,r_frame_rate,nb_frames:format=size -of json "$file"
    ffmpeg -nostdin -v error -xerror -i "$file" -f null -
done
