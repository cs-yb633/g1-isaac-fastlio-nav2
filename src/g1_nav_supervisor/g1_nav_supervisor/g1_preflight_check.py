"""Read-only G1 preflight. Offline mode does not import ROS."""

import argparse
import json
import math
import os
from pathlib import Path
import sys


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Check G1 V2 navigation inputs, the live ROS graph, or both."
    )
    parser.add_argument("--offline", action="store_true", help="check local files (default)")
    parser.add_argument("--online", action="store_true", help="sample ROS 2 topics and TF")
    parser.add_argument("--map-yaml", type=Path, default=Path("maps/default/map.yaml"))
    parser.add_argument("--pcd", type=Path, help="default: map_3d.pcd next to --map-yaml")
    parser.add_argument("--waypoints", type=Path, default=Path("waypoints/default.yaml"))
    parser.add_argument("--params", type=Path, help="effective Nav2 parameters including overlays")
    parser.add_argument("--duration-sec", type=float, default=4.0, help="online sampling time")
    parser.add_argument("--json-out", type=Path, help="write a new JSON file (never overwrite)")
    options = parser.parse_args(args)
    if not math.isfinite(options.duration_sec) or options.duration_sec <= 0:
        parser.error("--duration-sec must be finite and positive")

    checks = []
    if options.offline or not options.online:
        from .preflight_checker import check_offline

        if options.params is None:
            options.params = Path("src/g1_nav_bringup/config/nav2_mppi_stvl_params.yaml")
        checks.extend(check_offline(
            options.map_yaml, options.pcd or options.map_yaml.parent / "map_3d.pcd",
            options.waypoints, options.params,
        ))
    if options.online:
        try:
            from .online_checker import check_online

            checks.extend(check_online(options.duration_sec, options.params))
        except Exception as exc:
            # Include ROS import, discovery and runtime failures in the same report.
            checks.append({"name": "ROS 2", "ok": False, "detail": f"{type(exc).__name__}: {exc}"})

    color = sys.stdout.isatty() and "NO_COLOR" not in os.environ
    for check in checks:
        tag = "[PASS]" if check["ok"] else "[FAIL]"
        if color:
            tag = f"\033[{32 if check['ok'] else 31}m{tag}\033[0m"
        print(f"{tag} {check['name']}  {check['detail']}")

    passed = bool(checks) and all(check["ok"] for check in checks)
    if options.json_out:
        try:
            with options.json_out.open("x", encoding="utf-8") as report:
                json.dump({"ok": passed, "checks": checks}, report, indent=2, ensure_ascii=False)
                report.write("\n")
        except OSError as exc:
            print(f"Cannot write JSON report: {exc}", file=sys.stderr)
            return 2
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
