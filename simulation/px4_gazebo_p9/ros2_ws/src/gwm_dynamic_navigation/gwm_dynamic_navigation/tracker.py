"""P9 obstacle tracker (contract §5, E-10, S3): lidar returns that the static map does not explain become tracked
cylinders, each with a constant-velocity Kalman filter.

Per scan:
1. A return is **static** if its cell has been continuously occupied for `static_persistence_s`, unless it lies on a
   live track that has moved or keeps fitting a declared cylinder (within `live_margin_m` of its surface). An obstacle
   that stops, or has not started yet, therefore keeps its returns and is recognised as soon as it moves.
2. The remaining returns are clustered: connected within `cluster_eps_m`, in a deterministic order, with at least
   `cluster_min_points` points.
3. Each cluster gives a centre and a radius. The radius comes from a circle fit (Kasa, refined by Gauss–Newton) when
   the arc supports it and the radius is one of the envelope's declared radii (E-1, within `radius_tolerance_m`),
   otherwise the default; the centre is then pushed away from the sensor by the radius.
4. Clusters are associated with tracks, greedily in increasing distance within `association_gate_m`, and the
   filters are updated. An unassociated cluster starts a tentative track only if its circle fit succeeded: the
   envelope's obstacles are cylinders of the declared radii (E-1), and a wall or a box corner is structure. A track
   counts as moved only if most of its recent updates were such fits (`moved_fit_ratio_min`).
5. Confirmation: `confirm_hits` within `confirm_window_s`. A confirmed track predicted inside lidar coverage but
   unseen for `coast_in_coverage_s` is deleted. One predicted in a blind zone, or hidden behind a nearer return, is
   kept as BLIND for `track_lost_in_blind_zone_keep_s` (S3).
A track is flagged `reachable` (S2 grows its footprint by the E-2/E-3 reachable set) when it is at rest, BLIND, or its
velocity changed by more than `velocity_change_threshold_m_s` within `velocity_change_window_s`.
6. A confirmed track that never moved for `static_persistence_s` and does not keep fitting a declared cylinder is part
   of the static world: it is dropped, and its cells, persistent by then, stay in the grid for S1. A cylinder that has
   not moved yet is kept, but S1 alone protects it: only tracks that have moved are given to S2.
"""
import math

import numpy as np

TENTATIVE, CONFIRMED, BLIND = "TENTATIVE", "CONFIRMED", "BLIND"


def cluster(points, eps, min_points):
    """Connected components under distance <= eps (grid hashing); deterministic order by smallest point index."""
    n = len(points)
    if n == 0:
        return []
    cell = np.floor(points / eps).astype(np.int64)
    buckets = {}
    for k, c in enumerate(map(tuple, cell)):
        buckets.setdefault(c, []).append(k)
    label = -np.ones(n, dtype=np.int64)
    out = []
    for seed in range(n):
        if label[seed] >= 0:
            continue
        label[seed] = len(out)
        members, stack = [seed], [seed]
        while stack:
            k = stack.pop()
            cx, cy = cell[k]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for m in buckets.get((cx + dx, cy + dy), ()):
                        if label[m] < 0 and (points[m, 0] - points[k, 0]) ** 2 + (points[m, 1] - points[k, 1]) ** 2 <= eps * eps:
                            label[m] = label[seed]
                            members.append(m)
                            stack.append(m)
        out.append(sorted(members))
    return [m for m in out if len(m) >= min_points]


def fit_circle(points, sensor, impl):
    """(centre, radius, fitted) for the visible arc of a cylinder."""
    t = impl["tracker"]
    lo, hi = t["radius_bounds_m"]
    p = np.asarray(points, dtype=float)
    centroid = p.mean(axis=0)
    away = centroid - np.asarray(sensor, dtype=float)
    away /= max(np.hypot(*away), 1e-9)
    if len(p) >= t["fit_min_points"]:
        A = np.c_[2 * p, np.ones(len(p))]
        b = (p ** 2).sum(axis=1)
        try:
            sol, *_ = np.linalg.lstsq(A, b, rcond=None)
            c = sol[:2]
            r = math.sqrt(max(sol[2] + c @ c, 0.0))
            for _ in range(5):  # Gauss-Newton on the geometric distance
                d = np.hypot(p[:, 0] - c[0], p[:, 1] - c[1])
                d = np.maximum(d, 1e-9)
                J = np.c_[(c[0] - p[:, 0]) / d, (c[1] - p[:, 1]) / d, -np.ones(len(p))]
                res = d - r
                step, *_ = np.linalg.lstsq(J, -res, rcond=None)
                c, r = c + step[:2], r + step[2]
            rms = float(np.sqrt(np.mean((np.hypot(p[:, 0] - c[0], p[:, 1] - c[1]) - r) ** 2)))
            # the centre must lie beyond the arc, seen from the sensor
            declared = any(abs(r - r_o) <= t["radius_tolerance_m"] for r_o in t["obstacle_radii_m"])
            if lo <= r <= hi and declared and rms <= t["fit_max_rms_m"] and (c - centroid) @ away > 0:
                return c, float(r), True
        except np.linalg.LinAlgError:
            pass
    r = t["radius_default_m"]
    nearest = p[np.argmin(np.hypot(*(p - sensor).T))]
    return nearest + away * r, float(r), False


def fit_centre_fixed_radius(points, sensor, radius, guess):
    """The centre of a circle of known radius through the visible arc (Gauss–Newton from `guess`). The circle through an
    arc has a mirror image on the sensor's side; if the fit ends there, it starts again from behind the arc."""
    p = np.asarray(points, dtype=float)
    centroid = p.mean(axis=0)
    away = centroid - np.asarray(sensor, dtype=float)
    away /= max(np.hypot(*away), 1e-9)
    behind = p[np.argmin(np.hypot(*(p - sensor).T))] + away * radius
    guess = np.asarray(guess, dtype=float)
    c = behind
    for start in (behind if np.hypot(*(guess - behind)) > 2 * radius else guess, behind):
        c = start.copy()
        for _ in range(8):
            d = np.maximum(np.hypot(p[:, 0] - c[0], p[:, 1] - c[1]), 1e-9)
            J = np.c_[(c[0] - p[:, 0]) / d, (c[1] - p[:, 1]) / d]
            step, *_ = np.linalg.lstsq(J, -(d - radius), rcond=None)
            c = c + step
        if (c - centroid) @ away > 0:
            break
    return c


class Track:
    def __init__(self, tid, sim, centre, radius, params):
        self.id, self.status = tid, TENTATIVE
        self.x = np.array([centre[0], centre[1], 0.0, 0.0])
        s = params["impl"]["tracker"]["measurement_sigma_m"]
        self.P = np.diag([s * s, s * s, 1.0, 1.0])
        self.radius = radius
        self.created = self.last_update = self.last_predict = sim
        self.hits = [sim]
        self.history = [(sim, 0.0, 0.0)]
        self.confirmed_sim = None
        self.blind_since = None
        self.centres = [(sim, float(centre[0]), float(centre[1]))]  # measured, so without the filter's lag
        self.moved = False
        self.motion_direction = None  # the last direction of motion while moving (E-5)
        self.steady_since = None  # since when its velocity has not changed
        self.cylinder = False
        self.fits = []  # (sim, fitted) of the last updates: a ghost on structure fits a cylinder only now and then

    def predict(self, sim, accel_noise):
        dt = sim - self.last_predict
        if dt <= 0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = accel_noise ** 2
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ (q * np.eye(2)) @ G.T
        self.last_predict = sim

    def update(self, sim, centre, radius, sigma, fitted=True):
        self.fits = [f for f in self.fits if sim - f[0] <= 3.0] + [(sim, bool(fitted))]
        self.centres = [c for c in self.centres if sim - c[0] <= 8.0] + [(sim, float(centre[0]), float(centre[1]))]
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        R = sigma * sigma * np.eye(2)
        y = np.asarray(centre) - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        self.radius = 0.8 * self.radius + 0.2 * radius
        self.last_update = sim
        self.hits.append(sim)
        self.history.append((sim, float(self.x[2]), float(self.x[3])))
        self.history = [h for h in self.history if sim - h[0] <= 5.0]
        speed = float(np.hypot(self.x[2], self.x[3]))
        if speed >= 0.1:
            self.motion_direction = (self.x[2:] / speed).tolist()
        self.blind_since = None
        if self.status == BLIND:  # seen again
            self.status = CONFIRMED

    def position(self):
        return self.x[:2].copy()

    def velocity(self):
        return self.x[2:].copy()


class Tracker:
    def __init__(self, params):
        self.p = params
        self.t = {**params["impl"]["tracker"]}
        self.c = params["contract"]
        self.tracks = []
        self.next_id = 1

    def _in_coverage(self, point, sensor_xy, sensor_yaw):
        dx, dy = point[0] - sensor_xy[0], point[1] - sensor_xy[1]
        rng = math.hypot(dx, dy)
        lo, hi = self.c["blind_zones"]["lidar_range_m"]
        ang = math.atan2(dy, dx) - sensor_yaw
        ang = (ang + math.pi) % (2 * math.pi) - math.pi
        return lo <= rng <= hi and abs(ang) <= self.c["blind_zones"]["lidar_half_angle_rad"]

    def _moving(self, tr):
        """The measured centre's mean speed over the window is above what localisation drift can fake."""
        t = self.t
        now = tr.centres[-1]
        old = next(c for c in tr.centres if now[0] - c[0] <= t["moved_speed_window_s"] + 1e-9)
        span = now[0] - old[0]
        return span >= t["moved_speed_span_min_s"] - 1e-9 \
            and math.hypot(now[1] - old[1], now[2] - old[2]) / span >= t["moved_speed_min_m_s"]

    def _steady_velocity(self, tr):
        """The slope of the measured centres over up to `steady_window_s` of unchanged motion, or None if too short.
        S2 extrapolates the velocity over 18 s, and localisation drift fakes up to 0.05 m/s over 1 s but averages out
        over several."""
        t = self.t
        if tr.steady_since is None:
            return None
        c = np.array([x for x in tr.centres if x[0] >= max(tr.steady_since, tr.last_update - t["steady_window_s"])])
        if len(c) < 5 or c[-1, 0] - c[0, 0] < t["steady_span_min_s"]:
            return None
        s = c[:, 0] - c[:, 0].mean()
        return (s @ (c[:, 1:] - c[:, 1:].mean(axis=0))) / (s @ s)

    def _cylinder(self, tr):
        """Most of the track's recent updates fit a declared cylinder (E-1). With too few to judge, as when it comes back
        into view, the last judgement stands."""
        t = self.t
        if len(tr.fits) >= t["moved_min_fits"]:
            tr.cylinder = float(np.mean([f for _, f in tr.fits])) >= t["moved_fit_ratio_min"]
        return tr.cylinder

    def _hidden(self, tr, returns, sensor_xy):
        """Do at least half of the returns toward the track's predicted disc come from something nearer?"""
        if not len(returns):
            return False
        d = tr.position() - np.asarray(sensor_xy, dtype=float)
        dist = float(np.hypot(*d))
        if dist <= tr.radius:
            return False
        rel = returns - np.asarray(sensor_xy, dtype=float)
        off = np.arctan2(rel[:, 1], rel[:, 0]) - math.atan2(d[1], d[0])
        off = np.abs((off + math.pi) % (2 * math.pi) - math.pi)
        window = np.hypot(*rel[off <= math.asin(tr.radius / dist)].T)
        return len(window) > 0 and float(np.mean(window < dist - tr.radius - 0.2)) >= 0.5

    def update(self, sim, points, sensor_xy, sensor_yaw, static_cell=None):
        """`points`: (N, 2) world returns of one scan; `static_cell(points) -> bool array` marks persistent static."""
        t = self.t
        for tr in self.tracks:
            tr.predict(sim, t["accel_noise_m_s2"])
        pts = returns = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(pts) and static_cell is not None:
            static = np.asarray(static_cell(pts), dtype=bool)
            live = [tr for tr in self.tracks if tr.moved or self._cylinder(tr)]  # BLIND too: it may come back into view
            if live:
                near = np.zeros(len(pts), dtype=bool)
                for tr in live:
                    near |= np.hypot(*(pts - tr.position()).T) <= tr.radius + t["live_margin_m"]
                static &= ~near
            pts = pts[~static]
        clusters = cluster(pts, t["cluster_eps_m"], t["cluster_min_points"])
        meas = []
        for m in clusters:
            c, r, fitted = fit_circle(pts[m], sensor_xy, self.p["impl"])
            meas.append((c, r, fitted, pts[m]))
        # greedy association by distance. A BLIND track's gate widens by how far it could have gone since it was
        # last seen (E-2), so a re-emerging obstacle is re-acquired, not duplicated. In so wide a gate, only a cylinder
        # of its own radius can be it; a wall cannot.
        vmax = self.c["envelope_assumed"]["obstacle_speed_max_m_s"]

        def gate(tr):
            g = t["association_gate_m"]
            return g + vmax * (sim - tr.last_update) if tr.status == BLIND else g
        pairs = sorted((float(np.hypot(*(c - tr.position()))), k, n)
                       for k, (c, _, _, _) in enumerate(meas) for n, tr in enumerate(self.tracks))
        used_m, used_t = set(), set()
        for d, k, n in pairs:
            if k in used_m or n in used_t or d > gate(self.tracks[n]):
                continue
            if self.tracks[n].status == BLIND and not (
                    meas[k][2] and abs(meas[k][1] - self.tracks[n].radius) <= 2 * t["radius_tolerance_m"]):
                continue
            used_m.add(k)
            used_t.add(n)
            tr = self.tracks[n]
            centre = meas[k][0]
            if tr.status != TENTATIVE:  # a confirmed track's radius is known: refit the centre with it (partial arcs)
                centre = fit_centre_fixed_radius(meas[k][3], sensor_xy, tr.radius, tr.position())
            tr.update(sim, centre, meas[k][1] if meas[k][2] else tr.radius, t["measurement_sigma_m"], meas[k][2])
        for k, (c, r, fitted, _) in enumerate(meas):
            if k not in used_m and fitted:  # only cylinder-shaped clusters (E-1) start tracks; the rest is structure
                self.tracks.append(Track(self.next_id, sim, c, r, self.p))
                self.next_id += 1
        keep = []
        for tr in self.tracks:
            tr.hits = [h for h in tr.hits if sim - h <= t["confirm_window_s"]] if tr.status == TENTATIVE else tr.hits[-1:]
            if tr.status == TENTATIVE and len(tr.hits) >= t["confirm_hits"]:
                tr.status, tr.confirmed_sim = CONFIRMED, sim
            if not tr.moved:
                tr.moved = self._cylinder(tr) and self._moving(tr)
            if tr.status == CONFIRMED and not tr.moved and not self._cylinder(tr) \
                    and sim - tr.created >= t["static_persistence_s"]:
                continue  # it never moved: static world (S1), not a track
            unseen = sim - tr.last_update
            if tr.status == TENTATIVE:
                if unseen > t["tentative_drop_s"]:
                    continue
            elif tr.status == CONFIRMED and unseen > 0:
                if self._in_coverage(tr.position(), sensor_xy, sensor_yaw) and not self._hidden(tr, returns, sensor_xy):
                    if unseen > t["coast_in_coverage_s"]:
                        continue
                elif unseen > t["coast_in_coverage_s"]:
                    tr.status, tr.blind_since = BLIND, tr.last_update
                    if not tr.moved or float(np.hypot(*tr.velocity())) < t["at_rest_speed_m_s"]:
                        # it stood still: keep it where it was seen, or drift carries it off while it is out of sight
                        tr.x = np.array([tr.centres[-1][1], tr.centres[-1][2], 0.0, 0.0])
            elif tr.status == BLIND:
                if sim - tr.blind_since > self.c["blind_zones"]["track_lost_in_blind_zone_keep_s"]:
                    continue
            keep.append(tr)
        self.tracks = keep
        return self.snapshot(sim)

    def snapshot(self, sim):
        """Confirmed and BLIND tracks that have moved, as plain records for the safety check. A cluster never seen to
        move is static structure: the grid holds it for S1, and S2 does not predict it (it would otherwise grow as a
        reachable set around every box seen for the first time)."""
        t = self.t
        out = []
        for tr in self.tracks:
            if tr.status == TENTATIVE or not tr.moved:
                continue
            v = tr.velocity()
            speed = float(np.hypot(*v))
            # velocity change: the mean filtered velocity over the last `velocity_change_smoothing_s` against the
            # mean over the same span `velocity_change_window_s` earlier (averaging keeps filter noise out)
            w, sm = t["velocity_change_window_s"], t["velocity_change_smoothing_s"]
            # (relative to the last observation: a BLIND track keeps the judgement it had when it was lost)
            ref = tr.last_update if tr.status == BLIND else sim
            recent = [h for h in tr.history if ref - h[0] <= sm]
            old = [h for h in tr.history if w <= ref - h[0] <= w + sm]
            if recent and old:
                dv = np.mean([h[1:] for h in recent], axis=0) - np.mean([h[1:] for h in old], axis=0)
                changed = float(np.hypot(*dv)) > t["velocity_change_threshold_m_s"]
            else:
                changed = True  # too young to know: treat as changing (conservative)
            if changed:
                tr.steady_since = None
            elif tr.steady_since is None:
                tr.steady_since = ref - w  # the velocity was compared over this window and had not changed
            steady = self._steady_velocity(tr)
            if steady is not None:
                v = steady
                speed = float(np.hypot(*v))
            at_rest = speed < t["at_rest_speed_m_s"]
            if at_rest:  # what is left is localisation drift, and S2 would extrapolate it over 18 s
                v = np.zeros(2)
            out.append({"id": tr.id, "status": tr.status, "sim_s": sim, "position": tr.position().tolist(), "velocity": v.tolist(),
                        "radius": float(tr.radius), "last_update_sim_s": tr.last_update,
                        "confirmed_sim_s": tr.confirmed_sim, "blind_since_sim_s": tr.blind_since,
                        "reachable": bool(at_rest or changed or tr.status == BLIND),
                        "at_rest": bool(at_rest), "velocity_changed": bool(changed),
                        "motion_direction": tr.motion_direction})
        return out
