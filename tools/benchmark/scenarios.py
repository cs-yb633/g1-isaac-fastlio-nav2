"""Repeatable 10 Hz replays in SI units. Maps and truth are in map, returns in base_footprint."""

from dataclasses import dataclass
import math

import numpy as np

from g1_nav_localization.pcd_io import save_pcd_xyz


NAMES = (
    "nominal_multiroom",
    "degenerate_corridor",
    "backwards_reloc_150deg",
    "sensor_fault_burst",
    "omni_vel_and_estop",
)
DT = 0.1
Pose = tuple[float, float, float]
ANGLES = np.linspace(-math.pi, math.pi, 540, endpoint=False)


@dataclass(frozen=True)
class Frame:
    t: float
    truth: Pose
    odom: Pose
    cloud: np.ndarray | None
    scan: np.ndarray | None
    cmd: tuple[float, float, float] | None = None
    estop: bool = False


@dataclass(frozen=True)
class Scenario:
    name: str
    map_xyz: np.ndarray
    frames: list[Frame]
    initial_pose: Pose | None = None

    def save(self, path):
        save_pcd_xyz(path, self.map_xyz)


# Wall segments (x1, y1, x2, y2). Two staggered 1.4 m doorways and an
# asymmetric rear alcove distinguish the first room from its 180-degree flip.
_ROOMS = (
    (-2.2, -1.9, 7.0, -1.9), (7.0, -1.9, 7.0, 2.5),
    (7.0, 2.5, -1.2, 2.5), (-1.2, 2.5, -1.2, 1.2),
    (-1.2, 1.2, -2.2, 1.2), (-2.2, 1.2, -2.2, -1.9),
    (1.4, -1.9, 1.4, -0.45), (1.4, 0.95, 1.4, 2.5),
    (3.6, -1.9, 3.6, -0.95), (3.6, 0.45, 3.6, 2.5),
)
_CORRIDOR = ((0., -1.3, 20., -1.3), (0., 1.3, 20., 1.3))


def _map(walls):
    """Sample upright walls independently of the sensor's azimuths and heights."""
    layers = np.arange(0.2, 1.71, 0.1)
    points = []
    for x1, y1, x2, y2 in walls:
        n = math.ceil(math.hypot(x2 - x1, y2 - y1) / 0.08) + 1
        xy = np.linspace((x1, y1), (x2, y2), n)
        points.append(np.column_stack((xy.repeat(len(layers), axis=0), np.tile(layers, n))))
    return np.vstack(points).astype(np.float32)


def _observe(walls, previous, truth, rng):
    # Residual rolling distortion after partial deskew: the first beam is
    # 20 ms older than the final beam. Trace each from its own map pose.
    phase = np.linspace(-0.02 / DT, 0.0, len(ANGLES))[:, None]
    x, y, yaw = (truth + phase * np.subtract(truth, previous)).T
    heading = yaw + ANGLES
    dx, dy = np.cos(heading), np.sin(heading)
    ranges = np.full(len(ANGLES), np.inf)
    for x1, y1, x2, y2 in walls:
        # Intersect the ray with the segment's supporting line, then bound
        # the hit to the segment. Only the nearest positive return is visible.
        if x1 == x2:
            offset, direction, origin, tangent, lo, hi = x1 - x, dx, y, dy, *sorted((y1, y2))
        else:
            offset, direction, origin, tangent, lo, hi = y1 - y, dy, x, dx, *sorted((x1, x2))
        dist = np.divide(offset, direction, out=np.full_like(x, np.inf),
                         where=np.abs(direction) > 1e-9)
        along = origin + tangent * dist
        hit = (dist > 0) & (along >= lo) & (along <= hi)
        np.minimum(ranges, dist, out=ranges, where=hit)

    ranges[(ranges > 12.0) | (rng.random(len(ANGLES)) < 0.02)] = np.inf
    valid = np.isfinite(ranges)
    ranges[valid] += rng.normal(0, 0.006 + ranges[valid] * 0.0015)
    azimuth = ANGLES[valid] + rng.normal(0, 0.001, valid.sum())
    r = ranges[valid]
    xyz = np.column_stack((r * np.cos(azimuth), r * np.sin(azimuth),
                           rng.uniform(0.25, 1.6, len(r))))
    # Exercise both body and ground rejection before registration.
    floor = rng.uniform((-1., -1., -0.02), (1., 1., 0.02), (20, 3))
    body = rng.uniform((-0.22, -0.25, 0.3), (0.22, 0.25, 1.4), (8, 3))
    ranges[[30, 270, 450]] = 0.21
    return np.vstack((xyz, floor, body)).astype(np.float32), ranges.astype(np.float32)


def _trajectory(name):
    if name == "nominal_multiroom":
        for x in np.linspace(0, 5, 65):
            phase = 2 * math.pi * x / 5
            y = 0.25 * math.sin(phase) ** 3
            slope = 0.3 * math.pi * math.sin(phase) ** 2 * math.cos(phase)
            yield float(x), y, math.atan(slope)
    elif name == "degenerate_corridor":
        for i in range(201):
            yield i * DT, 0., 0.
    elif name == "backwards_reloc_150deg":
        yield from [(0., 0., math.radians(155))] * 31
    else:
        # Stationary rig: commands test the dry-run executor independently of ICP.
        yield from [(0., 0., 0.)] * (42 if name == "sensor_fault_burst" else 60)


def _step_command(i):
    if 4 <= i < 14:
        return (0.16, 0.09, 0.24)
    if 14 <= i < 24:
        return (-0.12, -0.06, -0.18)
    if 24 <= i < 34 or i >= 41:
        return (0.18, -0.10, 0.26)
    return None  # warmup or 700 ms watchdog gap


def make_scenario(name, seed):
    """Generate one case without consuming the random stream of any other case."""
    rng = np.random.default_rng([seed, NAMES.index(name)])
    walls = _CORRIDOR if name == "degenerate_corridor" else _ROOMS
    initial = (0.3, 0., 0.) if name == "backwards_reloc_150deg" else None
    frames = []
    for i, truth in enumerate(_trajectory(name)):
        previous = frames[-1].truth if frames else truth
        cloud, scan = _observe(walls, previous, truth, rng)
        # Scale and heading drift plus independent odometry jitter. The
        # parallel walls leave the 5 cm longitudinal bias at 20 m unobservable.
        drift = truth[0] * np.array([0.0025, 0.004, 0.001])
        odom = tuple(map(float, truth + drift + rng.normal(0, [0.002, 0.002, 0.001])))
        cmd, estop = None, False
        if name == "sensor_fault_burst":
            if i == 0:
                odom = (4.01e24, 0., 0.)
                cloud = scan = None
            if 9 <= i < 15:
                scan = None
            if 23 <= i < 32:
                cloud = None  # let the localizer expire while /scan stays healthy
            # Wait two frames after each restoration to expose stale command replay.
            if i >= 3 and i not in (15, 16, 32, 33):
                cmd = (0.18, 0.06, 0.15)
        elif name == "omni_vel_and_estop":
            cmd = None if i in (56, 57) else _step_command(i)
            estop = 51 <= i < 56
        frames.append(Frame(i * DT, truth, odom, cloud, scan, cmd, estop))
    return Scenario(name, _map(walls), frames, initial)
