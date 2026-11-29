"""P9 dynamic safety check (contract S2, S4; envelope E-2, E-3, E-5, E-10, E-12).

A **plan** is the target's positions q(τ) at τ = 0, Δ, …, T_h (Δ = `prediction.step_s`, T_h = 18 s): a straight
segment at the transit speed, then a hold at its end. HOLD in place is the plan q(τ) = target.

Every track predicts, at each τ, a set of possible centres and a body radius:
* **centre:** p + v τ (constant velocity). For a BLIND track, τ counts from when it was last seen;
* **body:** r̂ + `e_p` + `e_v` τ;
* **reachable tracks** (at rest, velocity changed within 2 s, or BLIND): the centre may also be displaced by up to
  D(τ) = min(½ a τ², (v_max + |v|) τ), the E-2/E-3 reachable distance.

The plan is clear when q(τ) keeps at least `r_infl` from the footprint (the displaced centres grown by the body) at
every τ. The margin returned is the smallest (distance − `r_infl`), so ≥ 0 means clear.

`mode` selects the reachable displacement:
* `"contract"` (the default): isotropic over the whole horizon, S2 as written;
* `"capped"`: isotropic up to τ = `cap_s`, constant after;
* `"directional"`: like capped, but within 90° of the last direction of motion only (E-5: no reversal inside Z_c);
* `"a2"`: directional, and the `e_v` growth also stops at τ = `ev_cap_s`.
`"capped"`, `"directional"` and `"a2"` are M2 study variants for an amendment proposal, never used in a flight
without one.
"""
import math

import numpy as np


def taus(params):
    c = params["contract"]["prediction"]
    return np.round(np.arange(0.0, c["horizon_s"] + 1e-9, c["step_s"]), 6)


def _track_terms(tr, tau, params, mode, cap_s, ev_cap_s=None):
    c = params["contract"]
    pr, env = c["prediction"], c["envelope_assumed"]
    a, vmax = env["obstacle_accel_max_m_s2"], env["obstacle_speed_max_m_s"]
    p, v = np.asarray(tr["position"], dtype=float), np.asarray(tr["velocity"], dtype=float)
    lag = 0.0
    if tr["status"] == "BLIND" and tr.get("now_sim_s") is not None:
        lag = max(0.0, tr["now_sim_s"] - tr["last_update_sim_s"])
    t_eff = tau + lag
    centre = p + np.outer(t_eff, v)
    t_ev = t_eff if mode != "a2" or ev_cap_s is None else np.minimum(t_eff, ev_cap_s)
    body = tr["radius"] + pr["e_p_m"] + pr["e_v_m_s"] * t_ev
    reach = np.zeros_like(t_eff)
    if tr.get("reachable"):
        speed = float(np.hypot(*v))
        t_r = t_eff if mode == "contract" else np.minimum(t_eff, cap_s + lag)
        reach = np.minimum(0.5 * a * t_r * t_r, (vmax + speed) * t_r)
    direction = None
    if mode in ("directional", "a2") and tr.get("motion_direction") is not None:
        d = np.asarray(tr["motion_direction"], dtype=float)
        n = float(np.hypot(*d))
        direction = d / n if n > 0 else None
    return centre, body, reach, direction


def distances(positions, tau, tracks, params, mode="contract", cap_s=4.0, ev_cap_s=None):
    """(K, T) distance from q(τ) to each track's footprint (negative inside)."""
    out = np.zeros((len(tracks), len(tau)))
    for k, tr in enumerate(tracks):
        centre, body, reach, u = _track_terms(tr, tau, params, mode, cap_s, ev_cap_s)
        rel = positions - centre
        dist_c = np.hypot(rel[:, 0], rel[:, 1])
        if u is None:
            d_set = np.maximum(dist_c - reach, 0.0)
        else:  # the forward half-disc of radius `reach`
            along = rel @ u
            n = np.array([-u[1], u[0]])
            across = np.abs(rel @ n)
            ahead = np.maximum(dist_c - reach, 0.0)
            behind = np.hypot(-along, np.maximum(across - reach, 0.0))  # to the flat edge
            d_set = np.where(along >= 0, ahead, behind)
        out[k] = d_set - body
    return out


def plan_positions(start, end, tau, speed):
    """Positions along start -> end at `speed`, then holding at end."""
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    length = float(np.hypot(*(end - start)))
    if length < 1e-12:
        return np.broadcast_to(start, (len(tau), 2)).copy()
    s = np.minimum(speed * tau, length) / length
    return start + np.outer(s, end - start)


def check(positions, tau, tracks, params, now_sim=None, mode="contract", cap_s=4.0, ev_cap_s=None):
    """S2 for one plan: {clear, margin, worst_track, worst_tau}."""
    if not tracks:
        return {"clear": True, "margin": None, "worst_track": None, "worst_tau": None}
    if now_sim is not None:
        tracks = [dict(tr, now_sim_s=now_sim) for tr in tracks]
    margin = distances(positions, tau, tracks, params, mode, cap_s, ev_cap_s) - params["contract"]["r_infl_m"]
    k, t = np.unravel_index(int(np.argmin(margin)), margin.shape)
    m = float(margin[k, t])
    return {"clear": m >= 0.0, "margin": m, "worst_track": tracks[k]["id"], "worst_tau": float(tau[t])}


def hold_check(target, tau, tracks, params, now_sim=None, mode="contract", cap_s=4.0, ev_cap_s=None):
    return check(plan_positions(target, target, tau, 0.0), tau, tracks, params, now_sim, mode, cap_s, ev_cap_s)


def segment_check(start, end, tau, tracks, params, now_sim=None, mode="contract", cap_s=4.0, ev_cap_s=None):
    speed = params["contract"]["transit_speed_m_s"]
    return check(plan_positions(start, end, tau, speed), tau, tracks, params, now_sim, mode, cap_s, ev_cap_s)


def near_obstacle(vehicle, tracks, distance):
    """S5: is any track centre within `distance` of the vehicle?"""
    v = np.asarray(vehicle, dtype=float)
    return any(math.hypot(*(np.asarray(t["position"]) - v)) <= distance for t in tracks)
