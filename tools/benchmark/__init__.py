"""Permit offline use from a source checkout without sourcing ROS or colcon."""

from importlib.util import find_spec
from pathlib import Path
import sys

SRC = Path(__file__).resolve().parents[2] / "src"
for package in ("g1_nav_adapter", "g1_nav_localization", "g1_nav_control"):
    if find_spec(package) is None:
        sys.path.insert(0, str(SRC / package))
