"""P9 dynamic safety check (contract S2, S4; envelope E-2, E-3, E-5, E-10, E-12).

A **plan** is the target's positions q(τ) at τ = 0, Δ, …, T_h (Δ = `prediction.step_s`, T_h = 18 s): a straight
segment at the transit speed, then a hold at its end. HOLD in place is the plan q(τ) = target.

Every track predicts, at each τ, a set of possible centres and a body radius:
* **centre:** p + v t, with t = τ + lag, where `lag` is the time since the track was last observed;
* **body:** r̂ + `e_p` + `e_v` g, with g the growth time;
* **reachable tracks** (S2: at rest, or the velocity changed within 2 s; S3: BLIND): the centre may be anywhere the
  E-2/E-3 limits allow after t. That set is convex, and it is bounded here by its support function in `DIRECTIONS`
  directions: the speed along n starts at v·n and rises by at most `a_max` per second, up to `v_max`. The distance
  to the polygon is a lower bound of the distance to the set, so the check never underestimates it.

The plan is clear when q(τ) keeps at least `r_infl` from the footprint (the centres grown by the body) at every τ. The
margin is the smallest (distance − `r_infl`), so ≥ 0 means clear.

**Amendment A2** gives the terms that a flight uses. `flight_terms` reads them from the bound parameters:
* `growth_hold_s`, `growth_move_s`: the growth time is g = lag + min(τ, limit) instead of τ + lag, for `e_v` and for
  the reachable set; the limit depends on whether the plan holds or moves;
* `settle_s`: a holding plan adds `e_p` only until the target has been still for `settle_s`. `r_infl` allows 0.30 m
  for the tracking error of a vehicle in transit; a settled one is within 0.15 m, and the difference covers `e_p`;
* `last_resort_best`: when no action passes S2, move toward the S1-valid point with the largest S2 margin instead of
  holding (S4). The `no_safe_action` event is raised either way;
* `blind_path`: a BLIND track stays on its last line of motion, ahead of where it was last seen, at any speed from 0
  to `v_max` (E-2, E-4, E-5), instead of the reachable set.

`PRE_A2` is the text before A2, for the study's comparison only.
"""
import math

import numpy as np

PRE_A2 = {"growth_hold_s": None, "growth_move_s": None, "settle_s": None, "blind_path": False, "last_resort_best": False}
DIRECTIONS = 48
_ANG = np.arange(DIRECTIONS) * (2 * math.pi / DIRECTIONS)
N = np.stack([np.cos(_ANG), np.sin(_ANG)], axis=1)


def flight_terms(params):
    c = params["contract"]
    pr = c["prediction"]
    return {"growth_hold_s": pr["growth_hold_s"], "growth_move_s": pr["growth_move_s"], "settle_s": pr["settle_s"],
            "blind_path": c["blind_zones"]["lost_track_stays_on_its_line"],
            "last_resort_best": c["safety_events"]["last_resort_is_largest_margin"]}


def taus(params):
    c = params["contract"]["prediction"]
    return np.round(np.arange(0.0, c["horizon_s"] + 1e-9, c["step_s"]), 6)


def plan_positions(start, end, tau, speed):
    """Positions along start -> end at `speed`, then holding at end."""
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    length = float(np.hypot(*(end - start)))
    if length < 1e-12:
        return np.broadcast_to(start, (len(tau), 2)).copy()
    s = np.minimum(speed * tau, length) / length
    return start + np.outer(s, end - start)


def reach_support(v, t, a, vmax):
    """(D, T) support h(n, t) of the displacements reachable with initial velocity `v` (E-2, E-3)."""
    vn = N @ np.asarray(v, dtype=float)
    top = np.maximum(vmax, vn)  # an estimated speed above the limit is kept, never cut
    rise = np.minimum(t[None, :], ((top - vn) / a)[:, None])
    return vn[:, None] * rise + 0.5 * a * rise ** 2 + top[:, None] * (t[None, :] - rise)


class Predictions:
    """The footprints of one tick's tracks, prepared once for every candidate plan."""

    def __init__(self, tracks, tau, params, now, terms=None, still_s=0.0):
        """`still_s`: how long the target has not moved."""
        self.terms = flight_terms(params) if terms is None else terms
        c = params["contract"]
        self.tau, self.speed, self.r_infl = tau, c["transit_speed_m_s"], c["r_infl_m"]
        settled = np.zeros(len(tau), dtype=bool)
        if self.terms["settle_s"] is not None:
            settled = tau + still_s >= self.terms["settle_s"] - 1e-9
        self.holding = [self._item(tr, c, now, self.terms["growth_hold_s"], settled) for tr in tracks or []]
        self.moving = [self._item(tr, c, now, self.terms["growth_move_s"]) for tr in tracks or []]
        self.stopped = [self._stopped(tr, c) for tr in tracks or [] if tr["status"] != "BLIND"]

    def _item(self, tr, c, now, growth_s, settled=False):
        pr, env = c["prediction"], c["envelope_assumed"]
        p, v = np.asarray(tr["position"], dtype=float), np.asarray(tr["velocity"], dtype=float)
        lag = max(0.0, now - tr["last_update_sim_s"])
        t = self.tau + lag
        g = t if growth_s is None else lag + np.minimum(self.tau, growth_s)
        body = tr["radius"] + np.where(settled, 0.0, pr["e_p_m"]) + pr["e_v_m_s"] * g
        support = None
        if self.terms["blind_path"] and tr["status"] == "BLIND" and tr.get("motion_direction") is not None:
            ahead = N @ np.asarray(tr["motion_direction"], dtype=float)
            support = np.outer(np.maximum(ahead, 0.0), env["obstacle_speed_max_m_s"] * t)
        elif tr.get("reachable"):
            support = reach_support(v, g, env["obstacle_accel_max_m_s2"], env["obstacle_speed_max_m_s"])
            support = support + (N @ v)[:, None] * (t - g)[None, :]
        # the tracker predicted `position` to its own time `sim_s`, at most one snapshot before `now`: undo that, so that
        # the set starts where the track was last seen
        ahead = tr.get("sim_s", now) - tr["last_update_sim_s"]
        return {"id": tr["id"], "origin": p - v * ahead, "v": v, "t": t, "body": body, "support": support}

    def _stopped(self, tr, c):
        """Where the track rests if it brakes now, and its footprint for a holding plan then."""
        pr, env = c["prediction"], c["envelope_assumed"]
        v, g = np.asarray(tr["velocity"], dtype=float), self.terms["growth_hold_s"] or 0.0
        a, vmax = env["obstacle_accel_max_m_s2"], env["obstacle_speed_max_m_s"]
        reach = float(reach_support((0.0, 0.0), np.array([g]), a, vmax)[0, 0])
        return {"position": np.asarray(tr["position"], dtype=float) + v * float(np.hypot(*v)) / (2 * a),
                "radius": tr["radius"] + pr["e_p_m"] + pr["e_v_m_s"] * g + reach}

    def distances(self, positions, moving=True):
        """(K, T) distance from q(τ) to each track's footprint (negative inside)."""
        items = self.moving if moving else self.holding
        out = np.zeros((len(items), len(self.tau)))
        for k, it in enumerate(items):
            rel = positions - it["origin"]
            if it["support"] is None:
                d = np.hypot(*(rel - np.outer(it["t"], it["v"])).T)
            else:
                d = np.maximum((N @ rel.T - it["support"]).max(axis=0), 0.0)
            out[k] = d - it["body"]
        return out

    def check(self, positions, moving=True):
        """S2 for one plan: {clear, margin, worst_track, worst_tau}."""
        if not self.moving:
            return {"clear": True, "margin": None, "worst_track": None, "worst_tau": None}
        margin = self.distances(positions, moving) - self.r_infl
        k, t = np.unravel_index(int(np.argmin(margin)), margin.shape)
        m = float(margin[k, t])
        return {"clear": m >= 0.0, "margin": m, "worst_track": self.moving[k]["id"], "worst_tau": float(self.tau[t])}

    def hold(self, target, moving=False):
        """`moving` judges the hold with a moving plan's footprints, to compare it with one."""
        return self.check(plan_positions(target, target, self.tau, 0.0), moving)

    def segment(self, start, end):
        return self.check(plan_positions(start, end, self.tau, self.speed))

    def stop_clear(self, start, end, commit_s):
        """Progress only, and stricter than S2: if any observed moving track brakes to rest now (stop-and-go, E-4), is
        holding at every point the plan reaches within `commit_s` still S2-clear? Without it, S2 lets the vehicle come
        so close behind a passing obstacle that a stop leaves no safe action."""
        if self.terms["growth_hold_s"] is None:
            return True  # before A2, no hold near a stopped obstacle was ever clear
        q = plan_positions(start, end, self.tau, self.speed)[self.tau <= commit_s + 1e-9]
        return all(np.hypot(*(q - s["position"]).T).min() >= s["radius"] + self.r_infl for s in self.stopped)


def near_obstacle(vehicle, tracks, distance):
    """S5: is any track centre within `distance` of the vehicle?"""
    v = np.asarray(vehicle, dtype=float)
    return any(math.hypot(*(np.asarray(t["position"]) - v)) <= distance for t in tracks)
