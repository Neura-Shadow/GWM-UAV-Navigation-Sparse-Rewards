"""P9-M1 scenario model and the avoidability-envelope checker (contract `p9-dynamic-fusion-v1` §3, amendment A1).

Truth-side only: it reads scenario definitions (static boxes, obstacle trajectories) and never imports P9 stack code
(B4). Every quantity is the contract's.

**Trajectory model.** An obstacle is a vertical cylinder with `legs`, each `{"t0", "p0", "v0", "a", "dur"}`: from
`t0`, p(t) = p0 + v0 τ + ½ a τ². The legs are contiguous (each starts where and how the previous ended), the first
starts at t = 0, and after the last the obstacle keeps its final velocity. Positions are world ENU metres. The
vehicle starts at the origin, facing +x.

**Free space** (E-9, the oracle): inside the fence shrunk by `r_infl` (the P4 fence rule), at least `r_infl` from
every static box surface, and at least `r_o + r_infl` from every obstacle centre.
"""
import math

import numpy as np

C = {  # contract constants (§2 B3, §3 with A1)
    "v_v": 0.2, "r_infl": 1.0, "r_body": 0.39, "radii": (0.20, 0.40), "height": 4.0, "v_max": 0.40, "a_max": 0.25,
    "t_warn": 12.0, "t_react": 1.5, "t_brake": 2.5, "t_h": 18.0, "reach": 1.6, "gap_min": 24.0, "gap_window": 60.0,
    "oracle_max": 100.0, "protect": 2.0, "zc_margin": 1.0, "lidar_half_rad": 2.347468, "lidar_range": 30.0,
    "d4_offset": 2.0, "deadline": 150.0, "goal": (8.0, 0.0), "start": (0.0, 0.0),
    "fence": {"x_min": -1.0, "x_max": 9.5, "y_abs": 3.0}, "grid": 0.1, "dt_escape": 0.5, "dt_dynamic": 0.1,
    "v2_hover_clearance": 2.4, "a3_margin": 0.30,
}
EPS = 1e-9


# ---- trajectories -----------------------------------------------------------------------------------------------------
def leg(t0, p0, v0, a, dur):
    return {"t0": float(t0), "p0": [float(p0[0]), float(p0[1])], "v0": [float(v0[0]), float(v0[1])],
            "a": [float(a[0]), float(a[1])], "dur": float(dur)}


def leg_end(lg):
    t = lg["dur"]
    p = [lg["p0"][k] + lg["v0"][k] * t + 0.5 * lg["a"][k] * t * t for k in (0, 1)]
    v = [lg["v0"][k] + lg["a"][k] * t for k in (0, 1)]
    return p, v


def chain(start, segments):
    """Contiguous legs from `start` = (p, v) at t = 0 and `segments` = [(a, dur), ...]."""
    p, v, t, legs = list(start[0]), list(start[1]), 0.0, []
    for a, dur in segments:
        lg = leg(t, p, v, a, dur)
        legs.append(lg)
        p, v = leg_end(lg)
        t += dur
    return legs


def state(obstacle, t):
    """(position, velocity) arrays at simulation times t (array)."""
    t = np.atleast_1d(np.asarray(t, dtype=float))
    legs = obstacle["legs"]
    pos, vel = np.zeros((t.size, 2)), np.zeros((t.size, 2))
    for i, lg in enumerate(legs):
        last = i == len(legs) - 1
        m = (t >= lg["t0"]) & ((t < lg["t0"] + lg["dur"]) if not last else np.ones_like(t, dtype=bool))
        tau = t[m] - lg["t0"]
        if last:  # past its end, keep the final velocity
            over = np.clip(tau - lg["dur"], 0, None)
            tau = np.minimum(tau, lg["dur"])
        else:
            over = 0.0
        p0, v0, a = np.array(lg["p0"]), np.array(lg["v0"]), np.array(lg["a"])
        pos[m] = p0 + np.outer(tau, v0) + 0.5 * np.outer(tau * tau, a)
        vel[m] = v0 + np.outer(tau, a)
        if last:
            pos[m] += vel[m] * np.asarray(over)[:, None]
    return pos, vel


def accel(obstacle, t):
    t = np.atleast_1d(np.asarray(t, dtype=float))
    out = np.zeros((t.size, 2))
    for i, lg in enumerate(obstacle["legs"]):
        last = i == len(obstacle["legs"]) - 1
        m = (t >= lg["t0"]) & (t < lg["t0"] + lg["dur"])
        out[m] = lg["a"]
        if last:
            pass  # after the last leg the velocity is constant
    return out


# ---- geometry ---------------------------------------------------------------------------------------------------------
def grid():
    g, f, r = C["grid"], C["fence"], C["r_infl"]
    xs = np.round(np.arange(f["x_min"] + r, f["x_max"] - r + EPS, g), 6)
    ys = np.round(np.arange(-(f["y_abs"] - r), f["y_abs"] - r + EPS, g), 6)
    return xs, ys


def box_distance(px, py, box):
    (cx, cy), (sx, sy) = box["center"], box["size"]
    dx = np.maximum(np.abs(px - cx) - sx / 2, 0.0)
    dy = np.maximum(np.abs(py - cy) - sy / 2, 0.0)
    return np.hypot(dx, dy)


def static_free(scenario, xs, ys):
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    free = np.ones_like(X, dtype=bool)
    for b in scenario["boxes"]:
        free &= box_distance(X, Y, b) >= C["r_infl"] - EPS
    return free


def dynamic_free(scenario, xs, ys, times):
    """[time, x, y] booleans: every obstacle centre at least r_o + r_infl away."""
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    free = np.ones((len(times),) + X.shape, dtype=bool)
    for ob in scenario["obstacles"]:
        p, _ = state(ob, times)
        rr = ob["radius"] + C["r_infl"]
        for k in range(len(times)):
            free[k] &= (X - p[k, 0]) ** 2 + (Y - p[k, 1]) ** 2 >= (rr - EPS) ** 2
    return free


def in_zone(p, margin):
    f = C["fence"]
    return (f["x_min"] - margin <= p[:, 0]) & (p[:, 0] <= f["x_max"] + margin) & (np.abs(p[:, 1]) <= f["y_abs"] + margin)


def runs(mask):
    """[(start, end)] index runs of True (end exclusive)."""
    m = np.concatenate([[False], mask, [False]]).astype(int)
    d = np.diff(m)
    return list(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0]))


# ---- the checks -------------------------------------------------------------------------------------------------------
def check(scenario, oracle_result=None):
    """{item: {passed, ...}} for E-1..E-9 (and the V2 hover clearance for V2 worlds)."""
    out = {}
    obs, kind = scenario["obstacles"], scenario["kind"]
    t_ts = scenario["transit_start_s"]
    t_end = t_ts + C["deadline"]
    ts = np.round(np.arange(0.0, t_end + EPS, C["dt_dynamic"]), 6)
    fam = scenario["family"]

    # E-1 shape; legs contiguous
    bad = []
    for ob in obs:
        if not (any(abs(ob["radius"] - r) < EPS for r in C["radii"]) and abs(ob["height"] - C["height"]) < EPS):
            bad.append(ob["id"] + ":shape")
        if ob["legs"][0]["t0"] != 0.0:
            bad.append(ob["id"] + ":first_leg")
        for a, b in zip(ob["legs"], ob["legs"][1:]):
            p, v = leg_end(a)
            if abs(a["t0"] + a["dur"] - b["t0"]) > 1e-6 or np.hypot(*np.subtract(p, b["p0"])) > 1e-6 \
                    or np.hypot(*np.subtract(v, b["v0"])) > 1e-6:
                bad.append(ob["id"] + ":discontinuous")
    out["E-1"] = {"passed": not bad, "failures": bad}

    # E-2 speed, E-3 acceleration, E-4 regularity inside Z_c, E-5 no reversal inside Z_c, one passage
    e2, e3, e4, e5 = [], [], [], []
    for ob in obs:
        p, v = state(ob, ts)
        a = accel(ob, ts)
        speed = np.hypot(v[:, 0], v[:, 1])
        if speed.max() > C["v_max"] + 1e-9:
            e2.append("%s:%.3f" % (ob["id"], speed.max()))
        amax = max(np.hypot(*lg["a"]) for lg in ob["legs"])
        if amax > C["a_max"] + 1e-9:
            e3.append("%s:%.3f" % (ob["id"], amax))
        inside = in_zone(p, C["zc_margin"])
        if fam != "D3" and np.any(np.hypot(a[inside, 0], a[inside, 1]) > 1e-12):
            e4.append(ob["id"])
        vin = v[inside & (speed > 1e-9)]
        if len(vin) and np.min(vin @ vin.T) < -1e-12:
            e5.append(ob["id"] + ":reversal")
        changed = np.nonzero(inside & (np.hypot(a[:, 0], a[:, 1]) > 1e-12))[0]
        if len(changed) and v[changed[0]:, 0].min() < -1e-9:  # A2-5: no motion toward the start after a change
            e5.append(ob["id"] + ":toward_start")
        if len(runs(in_zone(p, 0.0))) > 1:
            e5.append(ob["id"] + ":passes")
    out["E-2"] = {"passed": not e2, "failures": e2}
    out["E-3"] = {"passed": not e3, "failures": e3}
    out["E-4"] = {"passed": not e4, "failures": e4, "exempt": fam == "D3"}
    out["E-5"] = {"passed": not e5, "failures": e5, "open_loop": True}

    # E-6 protected zones (V2: the hover clearance instead)
    e6, near = [], {}
    for ob in obs:
        p, _ = state(ob, ts)
        foot = ob["radius"] + C["r_infl"]
        d_goal = np.hypot(p[:, 0] - C["goal"][0], p[:, 1] - C["goal"][1]) - foot
        d_start = np.hypot(p[:, 0] - C["start"][0], p[:, 1] - C["start"][1]) - foot
        if kind == "v2":  # V3 scenarios are checked like V4 ones
            m = float(d_start.min())
            near[ob["id"]] = m
            if m < C["v2_hover_clearance"] - 1e-9:
                e6.append("%s:hover:%.3f" % (ob["id"], m))
        else:
            if d_goal.min() < C["protect"] - 1e-9:
                e6.append("%s:goal:%.3f" % (ob["id"], d_goal.min()))
            before = ts <= t_ts
            if np.any(before) and d_start[before].min() < C["protect"] - 1e-9:
                e6.append("%s:start:%.3f" % (ob["id"], d_start[before].min()))
            near[ob["id"]] = {"goal_m": float(d_goal.min()),
                              "start_before_transit_m": float(d_start[before].min()) if np.any(before) else None}
    out["E-6"] = {"passed": not e6, "failures": e6, "minimum_footprint_distance": near}

    # E-8 visibility: entering Z_c only after >= t_warn inside lidar coverage (from the nearest nominal line point);
    # rear approaches only in D4, with |y| >= 2.0 while inside Z_c
    e8 = []
    for ob in obs:
        p, _ = state(ob, ts)
        inside = in_zone(p, C["zc_margin"])
        if ob.get("rear_approach"):
            if fam != "D4":
                e8.append(ob["id"] + ":rear_outside_D4")
            elif np.any(np.abs(p[inside, 1]) < C["d4_offset"] - 1e-9):
                e8.append(ob["id"] + ":d4_offset")
            continue
        for s, _e in runs(inside):
            t_entry = ts[s]
            w = (ts >= t_entry - C["t_warn"] - 1e-9) & (ts <= t_entry + 1e-9)
            if t_entry < C["t_warn"] - 1e-9:
                # present from the start: it must be at rest and covered through the warning time
                _, v = state(ob, ts[ts <= C["t_warn"]])
                if np.hypot(v[:, 0], v[:, 1]).max() > 1e-12:
                    e8.append(ob["id"] + ":moving_at_start")
                w = ts <= C["t_warn"]
            q = p[w]
            nx = np.clip(q[:, 0], C["start"][0], C["goal"][0])
            bearing = np.arctan2(q[:, 1], q[:, 0] - nx)
            rng = np.hypot(q[:, 0] - nx, q[:, 1])
            if np.any(np.abs(bearing) > C["lidar_half_rad"] + 1e-9) or np.any(rng > C["lidar_range"] + 1e-9):
                e8.append(ob["id"] + ":not_covered_before_entry@%.1f" % t_entry)
    out["E-8"] = {"passed": not e8, "failures": e8}

    if kind == "v2":
        out["E-7"] = out["E-9"] = {"passed": True, "not_applicable": "V2 world (passive hover)"}
        return out

    xs, ys = grid()
    sfree = static_free(scenario, xs, ys)

    # E-7 passability (specs interpretation I-1): at every static-free cell, every blocked period lasts at most
    # gap_window - gap_min = 36 s, and consecutive blocked periods are separated by at least gap_min = 24 s free;
    # and the oracle reaches the goal within oracle_max
    tg = np.round(np.arange(t_ts, t_end + EPS, C["dt_escape"]), 6)
    dfree = dynamic_free(scenario, xs, ys, tg)
    dt = C["dt_escape"]
    # blocked periods separated by less than gap_min are merged (a gap too short to cross is no gap)
    max_block, worst_block = 0.0, None
    need = int(round(C["gap_min"] / dt))
    for i, j in np.argwhere(sfree):
        blocked = runs(~dfree[:, i, j])
        merged = []
        for a, b in blocked:
            if merged and a - merged[-1][1] < need:
                merged[-1] = (merged[-1][0], b)
            else:
                merged.append((a, b))
        for a, b in merged:
            if (b - a) * dt > max_block:
                max_block, worst_block = (b - a) * dt, [float(xs[i]), float(ys[j]), float(tg[a])]
    e7_cells = max_block <= C["gap_window"] - C["gap_min"] + 1e-9
    e7_oracle = oracle_result is not None and oracle_result.get("reached") and oracle_result["transit_s"] <= C["oracle_max"] + 1e-9
    out["E-7"] = {"passed": bool(e7_cells and e7_oracle), "interpretation": "I-1",
                  "longest_unavailable_s": max_block, "longest_unavailable_at": worst_block,
                  "limit_s": C["gap_window"] - C["gap_min"],
                  "oracle_transit_s": None if oracle_result is None else oracle_result.get("transit_s")}

    # E-9 escape (specs interpretation I-4): from every free cell at t, a cell free over [t, t + t_h] lies within
    # `reach` by the octile geodesic through cells free at t (8-connected, steps of 1 and sqrt 2 cells). The octile
    # length is never shorter than the Euclidean one, so the check is at least as strict as the contract's.
    horizon = int(round(C["t_h"] / C["dt_escape"]))
    fails = []
    for k in range(len(tg)):
        now = sfree & dfree[k]
        if not now.any():
            continue
        last = min(k + horizon, len(tg) - 1)
        safe = now & dfree[k:last + 1].all(axis=0)
        dist = geodesic(safe, now, C["reach"] / C["grid"])
        missing = now & ~(dist <= C["reach"] / C["grid"] + 1e-9)
        if missing.any():
            i, j = np.argwhere(missing)[0]
            fails.append([float(tg[k]), float(xs[i]), float(ys[j]), int(missing.sum())])
    out["E-9"] = {"passed": not fails, "failures": fails[:20], "failure_count": len(fails), "interpretation": "I-4",
                  "metric": "octile geodesic through cells free at t (never shorter than Euclidean)"}
    return out


def geodesic(sources, passable, limit):
    """Octile distance (in cells) from `sources` through `passable` cells, computed up to `limit`."""
    d = np.where(sources, 0.0, np.inf)
    steps = [((1, 0), 1.0), ((-1, 0), 1.0), ((0, 1), 1.0), ((0, -1), 1.0),
             ((1, 1), 2 ** 0.5), ((1, -1), 2 ** 0.5), ((-1, 1), 2 ** 0.5), ((-1, -1), 2 ** 0.5)]
    for _ in range(int(math.ceil(limit)) + 2):
        new = d.copy()
        for (di, dj), w in steps:
            shifted = np.full_like(d, np.inf)
            si = slice(max(di, 0), d.shape[0] + min(di, 0))
            sj = slice(max(dj, 0), d.shape[1] + min(dj, 0))
            ti = slice(max(-di, 0), d.shape[0] + min(-di, 0))
            tj = slice(max(-dj, 0), d.shape[1] + min(-dj, 0))
            shifted[si, sj] = d[ti, tj] + w
            new = np.minimum(new, shifted)
        new = np.where(passable | sources, new, np.inf)
        if np.array_equal(new, d):
            break
        d = new
    return d
