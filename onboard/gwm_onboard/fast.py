"""Faster perception with bit-identical results (M1 §11.2). Allowed only as long as the exact tests pass.

Two accepted functions are computed differently; every floating-point operation that reaches a result is the same one,
in the same order:
* `depth_rays` is `extract_scan` plus the ray selection of `_fuse_depth`. It computes horizontal angles only for the image
  rows near the horizon, and distances only for the pixels that can count. It builds arrays, not one dictionary per ray.
* `FastFusionGrid.integrate` samples all rays of a batch in one rectangular array instead of one long index list.
"""
import math

import numpy as np

from gwm_dynamic_navigation.fusion import FusionGrid
from gwm_obstacle_avoidance.perception import camera_transform

from .perception import OnboardProcessor


class DepthRays:
    """Keeps what does not change between frames: the pixel grid of one calibration."""

    def __init__(self, calibration, settings, shape):
        stride = settings["column_stride"]
        height, width = shape
        self.columns = slice(stride // 2, width, stride)
        self.a = (np.arange(stride // 2, width, stride) - calibration["cx"]) / calibration["fx"]
        self.b = ((np.arange(height) - calibration["cy"]) / calibration["fy"])[:, None]
        self.center = int(round(calibration["cy"]))
        self.settings = settings

    def __call__(self, image, extrinsic, position_ned, q_wxyz, near_m, far_m, ground_up):
        """(starts, ends, marks_end) of the rays that go into the grid: free, hit within range, and too close."""
        s = self.settings
        cap, below, above = s["free_cap_m"], s["band_below_m"], s["band_above_m"]
        r, t = camera_transform(extrinsic, position_ned, q_wxyz)
        east, north, up = float(position_ned[1]), float(position_ned[0]), float(-position_ned[2])
        depth = image[:, self.columns].astype(float)
        with np.errstate(invalid="ignore"):
            valid = (depth >= near_m) & (depth < far_m)  # False for NaN and both infinities
        # The direction of each pixel in east-north-up, per unit of depth: x·r0 + y·r1 + r2, as the matrix product adds it.
        dx, dy, dz = (self.a * r[k, 0] + self.b * r[k, 1] + r[k, 2] for k in range(3))
        z = t[2] + dz * np.where(valid, depth, 0.0)
        rel_up = z - up
        in_band = valid & (rel_up >= -below) & (rel_up <= above) & (z - ground_up > s["ground_exclusion_m"])
        # Rows whose direction can lie in the band: chosen with a margin, then decided exactly.
        steep = max(below, above) / cap * (1 + 1e-6)
        rows = np.flatnonzero((dz * dz <= steep * steep * (dx * dx + dy * dy) + 1e-12).any(axis=1))
        r0, r1 = (int(rows[0]), int(rows[-1]) + 1) if rows.size else (0, 0)
        tangent = dz[r0:r1] / np.maximum(np.hypot(dx[r0:r1], dy[r0:r1]), 1e-12)
        band = (tangent >= -below / cap) & (tangent <= above / cap)
        band_depth, band_valid = depth[r0:r1], band & valid[r0:r1]
        with np.errstate(invalid="ignore"):
            too_close = (band & (band_depth < near_m)).any(axis=0)
        unknown = (band & np.isnan(band_depth)).any(axis=0) | ~band.any(axis=0)
        distance = np.full(depth.shape, np.inf)  # only where a pixel can bound a ray
        wanted = in_band.copy()
        wanted[r0:r1] |= band_valid
        v, u = np.nonzero(wanted)
        d = depth[v, u]
        px, py = t[0] + dx[v, u] * d, t[1] + dy[v, u] * d
        distance[v, u] = np.hypot(px - east, py - north)
        has_hit = in_band.any(axis=0)
        nearest = np.argmin(np.where(in_band, distance, np.inf), axis=0)
        limit = np.where(band_valid, distance[r0:r1], np.inf).min(axis=0, initial=np.inf)
        cx, cy = float(t[0]), float(t[1])
        starts, ends, marks = [], [], []
        for k, (dir_x, dir_y, hit) in enumerate(zip(dx[self.center].tolist(), dy[self.center].tolist(), has_hit.tolist())):
            if hit:
                n = nearest[k]
                if not distance[n, k] <= s["max_hit_range_m"]:
                    continue
            elif not too_close[k] and (unknown[k] or min(cap, limit[k]) < near_m):
                continue
            azimuth = math.atan2(dir_y, dir_x)
            c, i = math.cos(azimuth), math.sin(azimuth)
            near = (cx + near_m * c, cy + near_m * i)
            starts.append(near)
            if hit:
                f = depth[n, k]
                ends.append((t[0] + dx[n, k] * f, t[1] + dy[n, k] * f))
            elif too_close[k]:
                ends.append(near)
            else:
                far = min(cap, float(limit[k]))
                ends.append((cx + far * c, cy + far * i))
            marks.append(hit or bool(too_close[k]))
        return np.array(starts).reshape(-1, 2), np.array(ends).reshape(-1, 2), np.array(marks, dtype=bool)


class FastFusionGrid(FusionGrid):
    def integrate(self, origin, ends, hits, sim):
        ends = np.asarray(ends, dtype=float).reshape(-1, 2)
        hits = np.asarray(hits, dtype=bool).reshape(-1)
        if len(ends) == 0:
            self._decay(sim)
            return
        starts = np.broadcast_to(np.asarray(origin, dtype=float).reshape(-1, 2), ends.shape)
        d = ends - starts
        steps = np.maximum(1, np.ceil(np.hypot(d[:, 0], d[:, 1]) / (self.resolution / 2)).astype(np.int64))
        n = np.arange(int(steps.max()) + 1)
        t = n / steps[:, None]
        # Cell numbers along each ray, one row per ray; -1 outside the grid and after the ray's end.
        fi = (starts[:, :1] + t * d[:, :1] - self.x_min) / self.resolution
        fj = (starts[:, 1:] + t * d[:, 1:] - self.y_min) / self.resolution
        cell = fi.astype(np.int32) * self.ny + fj.astype(np.int32)  # truncation is floor for the cells kept below
        cell[~((fi >= 0) & (fi < self.nx) & (fj >= 0) & (fj < self.ny) & (n <= steps[:, None]))] = -1
        new = cell >= 0
        new[:, 1:] &= cell[:, 1:] != cell[:, :-1]  # along a straight ray a repeated cell is the next sample
        crossed = np.bincount(cell[new], minlength=self.L.size)
        i, j, inside = self.index(ends[hits])
        end = np.where(inside, i * self.ny + j, -2)
        reached = end[(cell[hits] == end[:, None]).any(axis=1)]
        marks = np.bincount(reached, minlength=self.L.size).reshape(self.L.shape)
        misses = crossed.reshape(self.L.shape) - marks
        delta = np.where(marks > 0, marks * self.hit, misses * self.miss)
        hit = marks > 0
        self._decay(sim, exclude=np.nonzero(hit))
        self.L = np.clip(self.L + delta, self.lo, self.hi)
        self.L[hit] = np.maximum(self.L[hit], self.occupied_threshold)
        self.observed |= delta != 0
        self.last_hit[hit] = sim
        occupied = self.L >= self.occupied_threshold
        self.occupied_since[occupied & np.isnan(self.occupied_since)] = sim
        self.occupied_since[~occupied] = np.nan


class FastProcessor(OnboardProcessor):
    rays = _fused = None

    @property
    def fused(self):
        return self._fused

    @fused.setter
    def fused(self, grid):
        """P9 creates the accepted grid at the first matched frame; its faster twin takes its place, still empty."""
        if isinstance(grid, FusionGrid):
            grid.__class__ = FastFusionGrid
        self._fused = grid

    def _fuse_depth(self, frame, position, q):
        if self.rays is None:  # the calibration is locked for the whole run
            self.rays = DepthRays(self.calibration.calibration, self.p4["perception"], frame["image"].shape)
        starts, ends, marks = self.rays(frame["image"], self.extrinsic, position, q, self.config["near_m"],
                                        self.config["far_m"], self.ground_up)
        self.fused.integrate(starts, ends, marks, frame["stamp_ns"] / 1e9)
