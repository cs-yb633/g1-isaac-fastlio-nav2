"""Join 25 fps inspection clips, verify decoding and make a short unretimed preview."""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path


def run(*args):
    subprocess.run(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", *map(str, args)],
        check=True,
    )


def inspect(path):
    data = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-select_streams",
                "v:0",
                "-show_entries",
                "stream=codec_name,width,height,r_frame_rate,nb_frames,duration,pix_fmt",
                "-of",
                "json",
                str(path),
            ]
        )
    )["streams"][0]
    assert (
        data["codec_name"],
        data["pix_fmt"],
        data["width"],
        data["height"],
        data["r_frame_rate"],
    ) == ("h264", "yuv420p", 1600, 900, "25/1")
    return data


def preview(src, dst, a, b):
    # Sample different moments, leaving simulation time and replay speed intact.
    windows = [
        (a * 0.09, 2.2),
        (a * 0.50, 1.7),
        (a - 2.5, 2.5),
        (a + b * 0.11, 2.1),
        (a + b * 0.55, 2.1),
        (a + b - 3, 3),
    ]
    clips = ";".join(
        f"[0:v]trim=start={t:.4f}:duration={dt:.4f},setpts=PTS-STARTPTS[c{i}]"
        for i, (t, dt) in enumerate(windows)
    )
    clips += (
        ";"
        + "".join(f"[c{i}]" for i in range(len(windows)))
        + f"concat=n={len(windows)}:v=1:a=0,"
    )
    for width, fps in [(560, 9), (496, 8), (448, 7), (384, 6)]:
        filters = (
            clips + f"fps={fps},scale={width}:-2:flags=lanczos,split[p][v];"
            "[p]palettegen=max_colors=192:stats_mode=full[pal];"
            "[v][pal]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle"
        )
        run(
            "-threads",
            4,
            "-i",
            src,
            "-filter_complex_threads",
            4,
            "-filter_complex",
            filters,
            "-loop",
            0,
            dst,
        )
        if dst.stat().st_size < 8_000_000:
            run("-xerror", "-i", dst, "-f", "null", "-")
            return {
                "width": width,
                "fps": fps,
                "bytes": dst.stat().st_size,
                "cuts": windows,
            }
    raise RuntimeError("GIF exceeded the preview limit")


def join(first, second, dest):
    a, b = inspect(first), inspect(second)
    t1, t2 = float(a["duration"]), float(b["duration"])
    dest.mkdir(exist_ok=True, parents=True)
    out = dest / "g1_lab_full.mp4"
    gif = dest / "preview.gif"
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        index = Path(tmp) / "clips.txt"
        index.write_text(
            "".join(
                "file '" + str(p.resolve()).replace("'", "'\\''") + "'\n"
                for p in (first, second)
            )
        )
        run(
            "-f",
            "concat",
            "-safe",
            0,
            "-i",
            index,
            "-c:v",
            "copy",
            "-an",
            "-movflags",
            "+faststart",
            out,
        )
        if out.stat().st_size >= 50_000_000:
            rate = int(46_500_000 * 8 / (t1 + t2) / 1000)
            run(
                "-f",
                "concat",
                "-safe",
                0,
                "-i",
                index,
                "-c:v",
                "libx264",
                "-crf",
                "18",
                "-maxrate",
                f"{rate}k",
                "-bufsize",
                f"{2 * rate}k",
                "-threads",
                6,
                "-preset",
                "medium",
                "-an",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                out,
            )
    result = inspect(out)
    assert int(result["nb_frames"]) == int(a["nb_frames"]) + int(b["nb_frames"])
    result["bytes"] = out.stat().st_size
    assert result["bytes"] < 50_000_000
    run("-xerror", "-i", out, "-f", "null", "-")
    result["split_seconds"] = t1
    result["preview"] = preview(out, gif, t1, t2)
    run(
        "-i",
        out,
        "-vf",
        f"fps={12 / (t1 + t2):.9f},scale=480:270:flags=lanczos,tile=3x4:padding=4:color=black",
        "-frames:v",
        1,
        "-q:v",
        2,
        dest / "frames.jpg",
    )
    (dest / "video_meta.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mapping", type=Path)
    parser.add_argument("navigation", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    join(args.mapping, args.navigation, args.dest)
