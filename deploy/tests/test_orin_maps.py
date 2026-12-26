"""Offline map checks, including the actual --service path with host tools stubbed."""

import importlib.util
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess

import numpy as np
from PIL import Image
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[2]
ORIN = ROOT / "deploy/orin_arm64"
spec = importlib.util.spec_from_file_location("validate_map", ORIN / "validate_map.py")
validator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(validator)

GRID = dict(image="map.pgm", resolution=0.05, origin=[0, 0, 0], negate=0,
            occupied_thresh=0.65, free_thresh=0.196)
PGM = b"P5\n# grid\n2 2\n255\n\n #\xfe"
HEADER = (b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
          b"WIDTH 12\nHEIGHT 1\nPOINTS 12\nDATA ")
ASCII = HEADER + b"ascii\n" + b"".join(f"{x} 0 0\n".encode() for x in range(12))
BINARY = HEADER + b"binary\n" + b"".join(struct.pack("<fff", x, 0, 0) for x in range(12))


@pytest.fixture
def maps(tmp_path):
    directory = tmp_path / "maps/probe"
    directory.mkdir(parents=True)
    (directory / "map.yaml").write_text(yaml.safe_dump(GRID))
    (directory / "map.pgm").write_bytes(PGM)
    (directory / "map_3d.pcd").write_bytes(BINARY)
    return directory


@pytest.mark.parametrize("binary", [True, False])
def test_project_map_writers(maps, binary, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "src/g1_nav_localization"))
    from g1_nav_localization.pcd_io import save_pcd_xyz
    from g1_nav_localization.pcd_map_logic import write_nav2_map

    write_nav2_map(maps, np.array([[254, 205], [0, 0]], dtype=np.uint8), GRID)
    save_pcd_xyz(maps / "map_3d.pcd", np.arange(30).reshape(-1, 3), binary=binary)
    assert validator.main(maps) == 0


def test_p2_relative_path_and_extra_pcd_fields(maps):
    (maps / "sub").mkdir()
    (maps / "sub/grid.pgm").write_bytes(b"P2\n2 2\n255\n0 1 # row\n205 254\n")
    (maps / "map.yaml").write_text(yaml.safe_dump(dict(GRID, image="sub/grid.pgm")))
    header = (b"VERSION .7\nFIELDS intensity y x z\nSIZE 2 4 4 4\nTYPE U F F F\n"
              b"WIDTH 4\nHEIGHT 3\nPOINTS 12\nDATA binary\n")
    body = b"".join(struct.pack("<Hfff", 65000, -1000, x, 1000) for x in range(12))
    (maps / "map_3d.pcd").write_bytes(header + body)
    assert validator.main(maps) == 0


@pytest.mark.parametrize("name", ["map.yaml", "map.pgm", "map_3d.pcd"])
def test_missing_map_input(maps, name):
    (maps / name).unlink()
    assert validator.main(maps) == 1


def test_image_must_remain_inside_map_directory(maps):
    image = maps / "map.pgm"
    image.rename(maps.parent / "external.pgm")
    image.symlink_to("../external.pgm")
    assert validator.main(maps) == 1
    image.unlink()
    (maps / "actual.pgm").write_bytes(PGM)
    image.symlink_to(maps / "actual.pgm")
    assert validator.main(maps) == 1
    image.unlink()
    image.symlink_to("actual.pgm")
    assert validator.main(maps) == 0


def test_png_checks_crc_and_decodes(maps):
    (maps / "map.yaml").write_text(yaml.safe_dump(dict(GRID, image="other.png")))
    png = maps / "other.png"
    Image.new("L", (3, 5)).save(png)
    assert validator.check_grid(maps) == (3, 5)
    data = bytearray(png.read_bytes())
    png.write_bytes(data[:-1])
    assert validator.main(maps) == 1
    data[data.index(b"IDAT") + 4] ^= 1
    png.write_bytes(data)
    assert validator.main(maps) == 1


@pytest.mark.parametrize("bad", [
    "image: [", "---\n", "[]", "image: map.pgm", yaml.safe_dump(GRID) + "resolution: 0.1\n",
    {"image": "missing.pgm"}, {"image": "../probe/map.pgm"}, {"image": "/tmp/map.pgm"},
    {"resolution": 0}, {"resolution": 1.e-100}, {"resolution": float("inf")}, {"origin": [0, 0]},
    {"origin": [0, float("nan"), 0]}, {"origin": [4.01e24, 0, 0]}, {"negate": 2},
    {"mode": "invalid"}, {"free_thresh": 0.9}, {"occupied_thresh": 1.1},
])
def test_bad_yaml_or_image_path(maps, bad):
    (maps / "map.yaml").write_text(bad if isinstance(bad, str) else yaml.safe_dump({**GRID, **bad}))
    assert validator.main(maps) == 1


@pytest.mark.parametrize("payload", [
    b"", b"not a raster", PGM[:-1], PGM + b"\x00", b"P5\n0 1\n255\n",
    b"P2\n2 1\n255\n1", b"P2\n1 1\n10\n11", b"P5\n1 1\n100\n\xff",
])
def test_bad_grid(maps, payload):
    (maps / "map.pgm").write_bytes(payload)
    assert validator.main(maps) == 1


@pytest.mark.parametrize("payload", [
    BINARY.replace(b"POINTS 12\n", b""),
    b"", b"invalid PCD\n", b"garbage header\n" + BINARY, HEADER, BINARY[:-1],
    BINARY[:-12], BINARY + b"\x00",
    BINARY.replace(b"POINTS 12", b"POINTS 0"), BINARY.replace(b"WIDTH 12", b"WIDTH 11"),
    BINARY.replace(b"x y z", b"x y i"), BINARY.replace(b"4 4 4", b"4 4"),
    BINARY.replace(b"F F F", b"F F X"), BINARY.replace(b"1 1 1", b"1 1 2"),
    BINARY.replace(b"DATA binary", b"DATA binary_compressed"),
    BINARY[:-4] + struct.pack("<f", float("inf")), BINARY[:-4] + struct.pack("<f", -1001),
    ASCII.replace(b"11 0 0", b"11 0 nan"), ASCII.replace(b"11 0 0", b"4.01e24 0 0"),
    ASCII.replace(b"11 0 0", b"11 0"), ASCII.replace(b"11 0 0", b"foo 0 0"),
    ASCII[:-7], ASCII + b"25 0 0\n",
    HEADER + b"ascii\n" + b"0 0 0\n" * 12,
    b"WIDTH 1\nHEIGHT 1\nPOINTS 1\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nDATA ascii\n0 0 0\n",
])
def test_bad_pcd_with_valid_grid(maps, payload):
    (maps / "map_3d.pcd").write_bytes(payload)
    assert validator.main(maps) == 1


def test_late_bad_point_in_another_binary_block(maps):
    count = 400000
    header = HEADER.replace(b"12", str(count).encode()) + b"binary\n"
    points = np.zeros((count, 3), dtype="<f4")
    points[:20, 0] = np.arange(20)
    points[-1, 1] = np.nan
    (maps / "map_3d.pcd").write_bytes(header + points.tobytes())
    assert validator.main(maps) == 1


@pytest.fixture
def run_check(tmp_path, maps):
    # Exercise all shell decisions, including Compose selection, without Docker or systemd.
    base = tmp_path / "deploy/orin_arm64"
    shutil.copytree(ORIN, base, ignore=shutil.ignore_patterns(".env"))
    for name in ("waypoints", "recordings", "bin"):
        (tmp_path / name).mkdir()
    for tool, script in {
        "uname": "echo aarch64", "ip": "exit 0", "chronyc": "exit 0", "nvpmodel": "exit 0",
        "systemctl": "exit 1", "timedatectl": "echo yes",
        "docker": 'case "$1 $2" in "compose --env-file") echo "$CONFIG";; '
                  '"compose version"|"info --format") exit 0;; *) exit 99;; esac',
    }.items():
        path = tmp_path / "bin" / tool
        path.write_text("#!/bin/sh\n" + script + "\n")
        path.chmod(0o755)

    def run(*args, pcd_name="probe"):
        env = dict(G1_NETWORK_INTERFACE="lo", ROS_DOMAIN_ID="85", G1_DDS_PEER="")
        command = ["dry_run:=true", "enable_motion:=false", "use_collision_monitor:=true",
                   "map:=/workspace/maps/probe/map.yaml", f"pcd_map:=/workspace/maps/{pcd_name}/map_3d.pcd"]
        config = dict(services=dict(navigation=dict(command=command, environment=env),
                                    foxglove=dict(environment=env)))
        return subprocess.run(["bash", base / "check_orin_env.sh", *args], text=True, capture_output=True,
                              env=dict(os.environ, CONFIG=json.dumps(config),
                                       PATH=f"{tmp_path}/bin:{os.environ['PATH']}"))
    return run


def test_service_gate(maps, run_check):
    result = run_check("--service")
    assert result.returncode == 0 and "PCD=12 points" in result.stdout, result.stderr
    mismatch = run_check("--service", pcd_name="other")
    assert mismatch.returncode != 0 and "pcd_map" in mismatch.stderr
    (maps / "map_3d.pcd").write_bytes(BINARY[:-1])
    bad = run_check("--service")
    assert bad.returncode == 1 and "payload length" in bad.stderr
    diagnostic = run_check()
    assert diagnostic.returncode == 0 and "WARN: prepare" in diagnostic.stdout


def test_acceptance_probe(maps, run_check):
    (maps / "map.yaml").write_text(yaml.safe_dump(dict(GRID, image="absent.pgm")))
    (maps / "map_3d.pcd").write_text("invalid PCD\n")
    missing = run_check("--service")
    assert missing.returncode == 1 and "absent.pgm" in missing.stderr
    (maps / "map.pgm").rename(maps / "absent.pgm")
    for payload in (b"invalid PCD\n", b""):
        (maps / "map_3d.pcd").write_bytes(payload)
        invalid = run_check("--service")
        assert invalid.returncode == 1 and "PCD" in invalid.stderr
