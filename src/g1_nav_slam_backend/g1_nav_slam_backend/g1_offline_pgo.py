"""Replay recorded local keyframes, re-detect loops and export the optimized map."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

from .backend import LoopClosureBackend, PgoConfig
from .keyframe_store import KeyframeStore


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--keyframes", type=Path, required=True, help="Recorded keyframes/ directory")
    parser.add_argument("--output-dir", type=Path, required=True, help="Destination for PCD, CSV and JSON")
    defaults = asdict(PgoConfig())
    for name, value in defaults.items():
        parser.add_argument(
            "--" + name.replace("_", "-"), default=value, type=type(value),
            help=name.replace("_", " "), choices=("huber", "cauchy") if name == "kernel" else None,
        )
    opts = parser.parse_args(args)

    try:
        if not opts.keyframes.is_dir():
            raise FileNotFoundError(f"Missing keyframes directory: {opts.keyframes}")
        config = PgoConfig(**{name: getattr(opts, name) for name in defaults})
        store = KeyframeStore(opts.keyframes)
        backend = LoopClosureBackend(store, config)
        for frame in store:
            backend.process(frame)
        report = backend.snapshot().save(opts.output_dir)
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0
    except (OSError, ValueError, ArithmeticError, RuntimeError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
