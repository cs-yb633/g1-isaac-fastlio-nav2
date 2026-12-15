"""Pure point-cloud orientation analyzer for Unitree G1 Livox Mid-360."""

import math
from typing import Dict, Sequence, Tuple


def analyze_lidar_points(
    points_xyz: Sequence[Tuple[float, float, float]],
    max_horizontal_radius_m: float = 5.0,
) -> Dict[str, object]:
    """Infer whether Mid-360 points are inverted (roll=pi) or upright (roll=0).

    When the G1 stands normally (~1.15-1.25 m LiDAR height above floor):
    - Raw inverted Mid-360 (`roll=pi`) sees the floor near z = +1.1 .. +1.3 m.
    - Firmware-rectified upright Mid-360 (`roll=0`) sees the floor near z = -1.1 .. -1.3 m.
    """
    near_z = []
    valid_count = 0
    for x, y, z in points_xyz:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        valid_count += 1
        horiz = math.hypot(x, y)
        if 0.45 <= horiz <= max_horizontal_radius_m:
            near_z.append(z)

    if len(near_z) < 20:
        return {
            "valid_points": valid_count,
            "near_points": len(near_z),
            "status": "insufficient_points",
            "recommended_profile": None,
        }

    near_z.sort()
    n = len(near_z)
    p05 = near_z[int(0.05 * (n - 1))]
    p10 = near_z[int(0.10 * (n - 1))]
    p50 = near_z[int(0.50 * (n - 1))]
    p90 = near_z[int(0.90 * (n - 1))]
    p95 = near_z[int(0.95 * (n - 1))]

    # Count dense horizontal slabs near expected floor distance (0.85..1.55 m).
    neg_floor_hits = sum(1 for z in near_z if -1.55 <= z <= -0.85)
    pos_floor_hits = sum(1 for z in near_z if 0.85 <= z <= 1.55)

    if pos_floor_hits > neg_floor_hits * 1.5 and pos_floor_hits >= 15:
        orientation = "inverted"
        recommended_profile = "g1_29dof_rev_1_0_inverted"
        floor_z_candidates = [z for z in near_z if 0.85 <= z <= 1.55]
        estimated_floor_z = floor_z_candidates[len(floor_z_candidates) // 2]
        estimated_sensor_height_m = abs(estimated_floor_z)
    elif neg_floor_hits > pos_floor_hits * 1.5 and neg_floor_hits >= 15:
        orientation = "upright"
        recommended_profile = "g1_29dof_rev_1_0_upright"
        floor_z_candidates = [z for z in near_z if -1.55 <= z <= -0.85]
        estimated_floor_z = floor_z_candidates[len(floor_z_candidates) // 2]
        estimated_sensor_height_m = abs(estimated_floor_z)
    else:
        orientation = "ambiguous"
        recommended_profile = None
        estimated_floor_z = None
        estimated_sensor_height_m = None

    return {
        "valid_points": valid_count,
        "near_points": n,
        "status": "ok" if recommended_profile else "ambiguous",
        "detected_orientation": orientation,
        "recommended_profile": recommended_profile,
        "estimated_floor_z_m": estimated_floor_z,
        "estimated_sensor_height_m": estimated_sensor_height_m,
        "positive_floor_slab_points": pos_floor_hits,
        "negative_floor_slab_points": neg_floor_hits,
        "z_percentiles_m": {
            "p05": round(p05, 4),
            "p10": round(p10, 4),
            "p50": round(p50, 4),
            "p90": round(p90, 4),
            "p95": round(p95, 4),
        },
    }
