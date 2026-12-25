"""P9 V1 offline sensor simulator: the C3 2D lidar and a depth-column fan, ray-cast against the specs' truth.

Truth-side (V1 only): it reads scenario definitions through `p9_envelope` and is never imported by the stack. It
casts horizontal rays against the static boxes (axis-aligned rectangles) and the obstacle cylinders at a given
simulation time. Gaussian range noise uses a seeded generator, so a run is reproducible.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "specs"))
import p9_envelope as E  # noqa: E402

LIDAR = {"samples": 1080, "half": 2.347468, "range_min": 0.1, "range_max": 30.0, "noise": 0.001}
DEPTH = {"columns": 64, "half": 0.637, "range_min": 0.2, "range_max": 19.1}


class PoseError:
    """The vehicle estimate minus truth at a simulation time, as measured on the accepted P8 flights
    (`p9_pose_drift.py`): |e| p50 0.031 m, and still objects seem to move at p50 0.014 m/s. Smooth and seeded."""

    def __init__(self, seed=None):
        self.waves = []
        if seed is not None:
            rng = np.random.default_rng(seed)
            for f in (0.04, 0.07, 0.11):
                self.waves.append((2 * math.pi * f, 0.0215 * rng.uniform(0.7, 1.3, 2), rng.uniform(0, 2 * math.pi, 2)))

    def __call__(self, sim):
        return sum((a * np.sin(w * sim + p) for w, a, p in self.waves), np.zeros(2))


def ray_rect(ox, oy, dx, dy, box):
    (cx, cy), (sx, sy) = box["center"], box["size"]
    t0, t1 = -np.inf * np.ones_like(dx), np.inf * np.ones_like(dx)
    for o, d, lo, hi in ((ox, dx, cx - sx / 2, cx + sx / 2), (oy, dy, cy - sy / 2, cy + sy / 2)):
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = (lo - o) / d, (hi - o) / d
        par = np.abs(d) < 1e-12
        inside = (lo <= o) & (o <= hi)
        a = np.where(par, np.where(inside, -np.inf, np.inf), a)
        b = np.where(par, np.where(inside, np.inf, -np.inf), b)
        t0, t1 = np.maximum(t0, np.minimum(a, b)), np.minimum(t1, np.maximum(a, b))
    hit = (t0 <= t1) & (t1 > 0)
    return np.where(hit, np.maximum(t0, 0.0), np.inf)


def ray_circle(ox, oy, dx, dy, c, r):
    fx, fy = ox - c[0], oy - c[1]
    b = fx * dx + fy * dy
    cc = fx * fx + fy * fy - r * r
    disc = b * b - cc
    t = -b - np.sqrt(np.maximum(disc, 0.0))
    return np.where((disc >= 0) & (t > 0), t, np.inf)


def cast(origin, angles, scenario, sim, range_max):
    dx, dy = np.cos(angles), np.sin(angles)
    best = np.full(angles.shape, np.inf)
    for b in scenario["boxes"]:
        best = np.minimum(best, ray_rect(origin[0], origin[1], dx, dy, b))
    for ob in scenario["obstacles"]:
        p, _ = E.state(ob, [sim])
        best = np.minimum(best, ray_circle(origin[0], origin[1], dx, dy, p[0], ob["radius"]))
    return np.where(best <= range_max, best, np.inf)


def lidar_scan(scenario, sim, sensor_xy, sensor_yaw, rng):
    n = LIDAR["samples"]
    step = 2 * LIDAR["half"] / (n - 1)
    angles = sensor_yaw - LIDAR["half"] + np.arange(n) * step
    r = cast(sensor_xy, angles, scenario, sim, LIDAR["range_max"])
    finite = np.isfinite(r)
    r[finite] += rng.normal(0.0, LIDAR["noise"], int(finite.sum()))
    return r, -LIDAR["half"], step


def depth_fan(scenario, sim, camera_xy, camera_yaw):
    n = DEPTH["columns"]
    angles = camera_yaw - DEPTH["half"] + (np.arange(n) + 0.5) * (2 * DEPTH["half"] / n)
    return angles, cast(camera_xy, angles, scenario, sim, DEPTH["range_max"])
