"""Pure LaserScan filtering for G1 self-body removal and speckle suppression."""

from dataclasses import dataclass
import math
from typing import List, Sequence


@dataclass(frozen=True)
class ScanFilterConfig:
    """Parameters for removing robot self-hits and isolated speckle rays."""

    min_range: float = 0.38
    max_range: float = 20.0
    self_box_x_min: float = -0.30
    self_box_x_max: float = 0.30
    self_box_y_min: float = -0.36
    self_box_y_max: float = 0.36
    enable_speckle_filter: bool = True
    speckle_max_jump_m: float = 0.50
    use_inf: bool = True

    def __post_init__(self):
        if not math.isfinite(self.min_range) or self.min_range < 0.0:
            raise ValueError("min_range must be finite and >= 0")
        if not math.isfinite(self.max_range) or self.max_range <= self.min_range:
            raise ValueError("max_range must be finite and > min_range")
        if self.self_box_x_min > self.self_box_x_max:
            raise ValueError("self_box_x_min must be <= self_box_x_max")
        if self.self_box_y_min > self.self_box_y_max:
            raise ValueError("self_box_y_min must be <= self_box_y_max")
        if not math.isfinite(self.speckle_max_jump_m) or self.speckle_max_jump_m <= 0.0:
            raise ValueError("speckle_max_jump_m must be finite and positive")


def filter_scan_ranges(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    config: ScanFilterConfig,
) -> List[float]:
    """Return filtered scan ranges preserving beam count and ordering."""
    invalid_fill = math.inf if config.use_inf else (config.max_range + 1.0)
    count = len(ranges)
    stage1: List[float] = [invalid_fill] * count

    for idx, raw_value in enumerate(ranges):
        r = float(raw_value)
        if not math.isfinite(r):
            continue
        if r < config.min_range or r > config.max_range:
            continue
        angle = angle_min + idx * angle_increment
        x = r * math.cos(angle)
        y = r * math.sin(angle)
        if (
            config.self_box_x_min <= x <= config.self_box_x_max
            and config.self_box_y_min <= y <= config.self_box_y_max
        ):
            continue
        stage1[idx] = r

    if not config.enable_speckle_filter or count < 3:
        return stage1

    # Remove single isolated beams whose immediate left and right neighbors are
    # both invalid or far away in range (typical Livox dust / swinging-hand hits).
    filtered = list(stage1)
    jump_limit = config.speckle_max_jump_m
    for idx in range(count):
        r = stage1[idx]
        if not math.isfinite(r) or r > config.max_range:
            continue
        left = stage1[(idx - 1) % count]
        right = stage1[(idx + 1) % count]
        left_close = math.isfinite(left) and abs(left - r) <= jump_limit
        right_close = math.isfinite(right) and abs(right - r) <= jump_limit
        if not left_close and not right_close:
            filtered[idx] = invalid_fill

    return filtered
