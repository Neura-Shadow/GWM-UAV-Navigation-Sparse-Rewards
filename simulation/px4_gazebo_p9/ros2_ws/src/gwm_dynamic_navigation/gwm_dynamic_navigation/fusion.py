"""P9 fusion grid (contract §5): depth columns and lidar beams on one log-odds grid in PX4 local ENU.

* Every ray clears the cells it crosses (log-odds `miss`). A hit ray marks its end cell (`hit`). A cell hit in a batch is
  not cleared by the other rays of that batch: at a box edge, more rays pass by than hit. It is OCCUPIED at once, as in
  P4, whatever it was before (both from the V1 static replay). The result does not depend on the ray order. Values are
  clamped.
* Occupied cells without a hit decay toward 0 at `decay_per_s_without_hits`. Free space therefore clears a moving
  obstacle's trail, while a static box keeps being hit.
* Export: the frozen P4 tri-state `Grid`. OCCUPIED needs L ≥ `occupied_threshold`, FREE needs L ≤ `free_threshold`,
  and everything else, including every cell never observed, is UNKNOWN (S3). The frozen P4 L2/L5 checks (S1) then
  run unchanged.
* `persistent_occupied` gives cells continuously occupied for at least `static_persistence_s`. The tracker treats
  them as the static map.
Pure and deterministic: identical inputs give identical grids.
"""
import math

import numpy as np

from gwm_obstacle_avoidance.local_map import FREE, OCCUPIED, UNKNOWN, Grid


class FusionGrid:
    def __init__(self, x_min, y_min, nx, ny, resolution, impl):
        g = impl["grid"]
        self.x_min, self.y_min, self.nx, self.ny, self.resolution = float(x_min), float(y_min), int(nx), int(ny), float(resolution)
        self.hit, self.miss = float(g["log_odds_hit"]), float(g["log_odds_miss"])
        self.lo, self.hi = float(g["clamp"][0]), float(g["clamp"][1])
        self.occupied_threshold, self.free_threshold = float(g["occupied_threshold"]), float(g["free_threshold"])
        self.decay = float(g["decay_per_s_without_hits"])
        self.persistence = float(impl["tracker"]["static_persistence_s"])
        self.structure_hold = float(impl["tracker"]["structure_hold_s"])
        self.L = np.zeros((self.nx, self.ny), dtype=np.float64)
        self.last_hit = np.full((self.nx, self.ny), -np.inf)
        self.occupied_since = np.full((self.nx, self.ny), np.nan)
        self.observed = np.zeros((self.nx, self.ny), dtype=bool)
        self.last_sim = None

    @classmethod
    def around(cls, anchor_xy, geofence, margin, impl):
        resolution = float(impl["grid"]["resolution_m"])
        g = Grid.around(anchor_xy, geofence, margin, resolution)
        return cls(g.x_min, g.y_min, g.nx, g.ny, resolution, impl)

    # ---- integration ----------------------------------------------------------------------------------------------
    def _cells(self, starts, ends):
        """(ray index, i, j, is_end) samples every half cell along each ray, each cell once per ray. Along a straight ray
        both indices are monotonic, so a repeated cell is always the next sample."""
        starts, ends = np.asarray(starts, dtype=float).reshape(-1, 2), np.asarray(ends, dtype=float).reshape(-1, 2)
        if len(starts) == 0:
            return (np.zeros(0, dtype=np.int64),) * 3 + (np.zeros(0, dtype=bool),)
        d = ends - starts
        half = self.resolution / 2
        steps = np.maximum(1, np.ceil(np.hypot(d[:, 0], d[:, 1]) / half).astype(np.int64))
        ray = np.repeat(np.arange(len(starts)), steps + 1)
        n = np.arange(ray.size) - np.repeat(np.cumsum(steps + 1) - (steps + 1), steps + 1)
        t = n / steps[ray]
        i = np.floor((starts[ray, 0] + t * d[ray, 0] - self.x_min) / self.resolution).astype(np.int64)
        j = np.floor((starts[ray, 1] + t * d[ray, 1] - self.y_min) / self.resolution).astype(np.int64)
        ei = np.floor((ends[:, 0] - self.x_min) / self.resolution).astype(np.int64)
        ej = np.floor((ends[:, 1] - self.y_min) / self.resolution).astype(np.int64)
        keep = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        ray, i, j = ray[keep], i[keep], j[keep]
        new = np.ones(len(ray), dtype=bool)
        new[1:] = (ray[1:] != ray[:-1]) | (i[1:] != i[:-1]) | (j[1:] != j[:-1])
        ray, i, j = ray[new], i[new], j[new]
        return ray, i, j, (i == ei[ray]) & (j == ej[ray])

    def integrate(self, origin, ends, hits, sim):
        """One batch of rays from `origin` (or one origin per ray) to `ends`; `hits[k]` marks end k occupied."""
        ends = np.asarray(ends, dtype=float).reshape(-1, 2)
        hits = np.asarray(hits, dtype=bool).reshape(-1)
        if len(ends) == 0:
            self._decay(sim)
            return
        origins = np.broadcast_to(np.asarray(origin, dtype=float).reshape(-1, 2), ends.shape)
        ray, i, j, is_end = self._cells(origins, ends)
        hit_cell = is_end & hits[ray]
        cell = i * self.ny + j
        misses, marks = (np.bincount(cell[m], minlength=self.L.size).reshape(self.L.shape) for m in (~hit_cell, hit_cell))
        delta = np.where(marks > 0, marks * self.hit, misses * self.miss)
        self._decay(sim, exclude=(i[hit_cell], j[hit_cell]))
        touched = delta != 0
        self.L = np.clip(self.L + delta, self.lo, self.hi)
        self.L[marks > 0] = np.maximum(self.L[marks > 0], self.occupied_threshold)
        self.observed |= touched
        self.last_hit[i[hit_cell], j[hit_cell]] = sim
        occ = self.L >= self.occupied_threshold
        newly = occ & np.isnan(self.occupied_since)
        self.occupied_since[newly] = sim
        self.occupied_since[~occ] = np.nan

    def _decay(self, sim, exclude=None):
        if self.last_sim is not None and sim > self.last_sim and self.decay > 0:
            dt = sim - self.last_sim
            mask = self.L > 0
            if exclude is not None and len(exclude[0]):
                hit = np.zeros_like(mask)
                hit[exclude] = True
                mask &= ~hit
            self.L[mask] = np.maximum(self.L[mask] - self.decay * dt, 0.0)
        self.last_sim = sim if self.last_sim is None else max(self.last_sim, sim)

    # ---- queries -------------------------------------------------------------------------------------------------
    def tri_state(self):
        cells = np.full((self.nx, self.ny), UNKNOWN, dtype=np.uint8)
        cells[self.L <= self.free_threshold] = FREE
        cells[self.L >= self.occupied_threshold] = OCCUPIED
        return Grid(self.x_min, self.y_min, self.nx, self.ny, self.resolution, cells)

    def persistent_occupied(self, sim):
        with np.errstate(invalid="ignore"):
            return (self.L >= self.occupied_threshold) & (sim - self.occupied_since >= self.persistence)

    def static_points(self, points, sim):
        """Returns explained by structure: a cell persistent now, or persistent within `structure_hold_s`, or a
        neighbour of one (one cell). A box edge whose log-odds flickers around the threshold stays structure."""
        pers = self.persistent_occupied(sim)
        self.structure_until = getattr(self, "structure_until", np.full((self.nx, self.ny), -np.inf))
        self.structure_until[pers] = sim + self.structure_hold
        s = self.structure_until > sim
        d = s.copy()
        d[1:, :] |= s[:-1, :]
        d[:-1, :] |= s[1:, :]
        d[:, 1:] |= s[:, :-1]
        d[:, :-1] |= s[:, 1:]
        i, j, inside = self.index(points)
        out = np.zeros(len(i), dtype=bool)
        out[inside] = d[i[inside], j[inside]]
        return out

    def index(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        i = np.floor((xy[:, 0] - self.x_min) / self.resolution).astype(np.int64)
        j = np.floor((xy[:, 1] - self.y_min) / self.resolution).astype(np.int64)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return i, j, inside


def lidar_rays(ranges, angle_min, angle_step, sensor_xy, sensor_yaw, range_min, range_max, free_cap):
    """(ends, hits) for one 2D scan in the world frame: finite in-range returns are hits; no-return beams clear to
    `free_cap`; returns below `range_min` and NaN are skipped (unknown)."""
    r = np.asarray(ranges, dtype=float)
    a = sensor_yaw + angle_min + np.arange(r.size) * angle_step
    finite = np.isfinite(r)
    hit = finite & (r >= range_min) & (r <= range_max)
    clear = (np.isposinf(r) | (finite & (r > range_max)))
    use = hit | clear
    length = np.where(hit, r, min(free_cap, range_max))
    ends = np.stack([sensor_xy[0] + length * np.cos(a), sensor_xy[1] + length * np.sin(a)], axis=1)
    return ends[use], hit[use], a[use], r[use]


def bearing(origin, points):
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    return np.arctan2(p[:, 1] - origin[1], p[:, 0] - origin[0])


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi
