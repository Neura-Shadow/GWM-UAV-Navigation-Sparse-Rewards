"""P9 V1 item 5 (descriptive): the P9-F stack in a kinematic closed loop on the specs' scenarios.

* **Vehicle:** the target moves as the frozen P4 `apply_action` moves it (0.2 m/s, yaw at 10°/s). The vehicle
  follows the target with a first-order lag of 1.0 s, 0.2 m at transit speed, inside the accepted 0.30 m P4 tracking
  bound.
* **Localisation:** the stack knows its position with the error measured on the P8 flights (`PoseError`); truth
  clearances use the true position.
* **Perception:** the V1 simulator gives the C3 lidar and a 64-column depth fan at 10 Hz, into the real fusion grid
  and tracker.
* **Mission:** a 360° map scan before the transit start (T_TS = 75 s), then TRANSIT under `Supervisor9`, the goal rule
  (0.30 m, settled, 5 s), the 150 s deadline.
* **Truth (evaluator side):** clearance to boxes and obstacles minus `r_body`, from the specs trajectories.
* **`no_safe_action` against truth:** at each such decision it also records the smallest truth distance, beyond
  `r_o + r_infl`, of the hold point over the next T_h (≥ 0: holding was free by E-9's notion).
* **The converse, missed hazards:** whenever the stack holds because S2 says holding is clear, it records the same
  margin. H2 needs `r_body` + 0.20 + 0.015 m, so a value below −0.395 m means that S2 called a hold clear although
  staying there for T_h would have broken H2.
* **N4 and N5** as the report plan defines them: L*/L over the transit, and the time spent in YIELD, SIDESTEP or a
  dynamic HOLD while no truth footprint (`r_o + r_infl`) is within 3.0 m.
It credits nothing: SITL is V4's. It reports what the stack does on each scenario: S2 decisions, `no_safe_action`,
staleness, goal success, T and L against the oracle.

The V4 scenarios are not for tuning: use a set of `p9_dev_scenarios.py` (`--scenarios`).

  p9_closed_loop.py [--scenarios PATH] [--ids ID ...] [--pre-a2] [--terms JSON] [--pose-seed N|exact]
                    [--jobs J] [--out PATH]
"""
import argparse
from functools import partial
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "ros2_ws/src/gwm_dynamic_navigation"),
                str(REPO / "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance"), str(P9 / "specs"), str(P9 / "v1")]
from gwm_dynamic_navigation import fusion as F, params as PR, supervisor9 as S9, tracker as T  # noqa: E402
from gwm_obstacle_avoidance import planner as P4, supervisor as P4S  # noqa: E402
import p9_envelope as E  # noqa: E402
import p9_lidar_sim as L  # noqa: E402

P4_CONFIG = REPO / "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml"
CAMERA_FORWARD_M = 0.12


def truth_clearance(scenario, vehicle, sim, r_body):
    static = min((float(E.box_distance(vehicle[0], vehicle[1], b)) - r_body for b in scenario["boxes"]), default=math.inf)
    dyn = math.inf
    for ob in scenario["obstacles"]:
        p, _ = E.state(ob, [sim])
        dyn = min(dyn, math.hypot(vehicle[0] - p[0, 0], vehicle[1] - p[0, 1]) - ob["radius"] - r_body)
    return static, dyn


def hold_truth_margin(scenario, vehicle, sim, r_infl, horizon):
    """Smallest truth distance of `vehicle` to r_o + r_infl over [sim, sim + horizon], for holding there."""
    t = np.arange(sim, sim + horizon + 1e-9, 0.1)
    return min((float((np.hypot(*(E.state(ob, t)[0] - vehicle).T)).min()) - ob["radius"] - r_infl
                for ob in scenario["obstacles"]), default=math.inf)


def closing_contact(scenario, vehicle, velocity, sim, r_body):
    """H3: a truth clearance below 0.50 m that the truth closing speed would close within 1.0 s."""
    for ob in scenario["obstacles"]:
        p, v = E.state(ob, [sim])
        rel, rv = vehicle - p[0], velocity - v[0]
        d = float(np.hypot(*rel))
        clear, closing = d - ob["radius"] - r_body, -float(rel @ rv) / max(d, 1e-9)
        if clear < 0.50 and closing > 0 and clear / closing <= 1.0:
            return True
    return False


def run(scenario, terms=None, dt=0.05, scan_dt=0.1, tau_v=1.0, seed=7, pose_seed=11):
    params = PR.load()
    p4 = json.loads(P4_CONFIG.read_text())
    impl, contract = params["impl"], params["contract"]
    t_ts = scenario["transit_start_s"]
    goal = tuple(scenario["mission"]["goal"])
    fence = p4["geofence"]
    fg = F.FusionGrid.around((0.0, 0.0), fence, p4["perception"]["grid_margin_m"], impl)
    tracker = T.Tracker(params)
    rng, error = np.random.default_rng(seed), L.PoseError(pose_seed)
    r_body = contract["r_body_m"]
    free_cap = impl["fusion"]["free_cap_m"]
    state = {"vehicle": np.zeros(2), "target": (0.0, 0.0), "yaw": 0.0, "snapshot_sim": None, "tracks": []}
    traversed = P4.traversed_mask(fg.tri_state(), [(0.0, 0.0)], r_body)

    def static_cells(points):
        return fg.static_points(points, state["now"])

    def perceive(sim):
        state["now"] = sim
        v, yaw = state["vehicle"], state["yaw"]
        ranges, amin, astep = L.lidar_scan(scenario, sim, v - error(sim), yaw, rng)
        ends, hits, _, _ = F.lidar_rays(ranges, amin, astep, v, yaw, L.LIDAR["range_min"], L.LIDAR["range_max"], free_cap)
        cam = v + CAMERA_FORWARD_M * np.array([math.cos(yaw), math.sin(yaw)])
        angles, dr = L.depth_fan(scenario, sim, cam - error(sim), yaw)
        dhit = np.isfinite(dr) & (dr >= L.DEPTH["range_min"])
        dlen = np.where(dhit, dr, free_cap)
        dends = np.stack([cam[0] + dlen * np.cos(angles), cam[1] + dlen * np.sin(angles)], axis=1)
        fg.integrate(v, ends, hits, sim)
        fg.integrate(cam, dends, dhit, sim)
        state["tracks"] = tracker.update(sim, ends[hits], v, yaw, static_cells)
        state["snapshot_sim"] = sim

    # map scan: one revolution at 10 deg/s ending at the transit start
    t = t_ts - 36.0
    while t < t_ts - 1e-9:
        state["yaw"] = P4.wrap(math.radians(10.0) * (t - (t_ts - 36.0)))
        perceive(round(t, 6))
        t += scan_dt
    state["yaw"] = 0.0
    sup = S9.Supervisor9(p4, params, t_ts, terms)
    out = {"id": scenario["id"], "family": scenario["family"], "s2_terms": sup.s2_terms, "h3_steps": 0,
           "nsa_hold_truth_margin_m": [],
           "clear_hold_truth_margin_min_m": math.inf, "clear_holds": 0, "clear_holds_breaking_h2": 0,
           "success": False, "abort": None, "events": [], "min_static_clearance_m": math.inf,
           "min_dynamic_clearance_m": math.inf, "time_by_state": {}, "transit_s": None, "path_m": 0.0, "decisions": 0,
           "transit_path_m": None, "n5_wait_s": 0.0}
    positions = [(0.0, 0.0)]
    goal_since, prev = None, state["vehicle"] - error(t_ts)
    steps_per_scan = int(round(scan_dt / dt))
    k = 0
    decision = None
    sim = t_ts
    while sim <= t_ts + contract["mission"]["transit_deadline_sim_s"] + 5.0:
        if k % steps_per_scan == 0:
            perceive(sim)
            g = fg.tri_state()
            traversed = traversed | P4.traversed_mask(g, positions[-1:], r_body)
            inputs = {"sim": sim, "snapshot": {"acquisition_sim_s": state["snapshot_sim"], "calibration_identity": "v1"},
                      "adapter_health": {"status": "fresh", "sim_s": sim, "calibration_identity": "v1"},
                      "lidar_health": {"status": "fresh", "sim_s": sim}, "consecutive_unusable": 0, "reset_sim": None,
                      "grid": g, "traversed": traversed, "vehicle": tuple(state["vehicle"]), "vehicle_yaw": state["yaw"],
                      "target": state["target"], "goal": goal, "origin": (0.0, 0.0), "geofence": fence,
                      "tracks": state["tracks"]}
            decision = sup.step(inputs)
            out["decisions"] += 1
            for ev in decision["events"]:
                out["events"].append(ev)
                if ev["event"] == "p9_no_safe_action":
                    out["nsa_hold_truth_margin_m"].append(round(hold_truth_margin(
                        scenario, np.asarray(state["target"]) - error(sim), sim, contract["r_infl_m"],
                        contract["prediction"]["horizon_s"]), 3))
            if decision["state"] in (S9.YIELD, S9.HOLD) and decision["kind"] in ("yield", "static", "at_goal"):
                m = hold_truth_margin(scenario, np.asarray(state["target"]) - error(sim), sim, contract["r_infl_m"],
                                      contract["prediction"]["horizon_s"])
                out["clear_hold_truth_margin_min_m"] = min(out["clear_hold_truth_margin_min_m"], m)
                out["clear_holds"] += 1
                out["clear_holds_breaking_h2"] += m < -(contract["r_infl_m"] - r_body - 0.20 - 0.015)
            if decision["state"] == S9.ABORT:
                out["abort"] = decision["reason"]
                break
        out["time_by_state"][decision["state"]] = out["time_by_state"].get(decision["state"], 0.0) + dt
        if decision["state"] != S9.NORMAL and decision["kind"] != "static" and math.dist(state["target"], goal) > 1e-6:
            near = min((math.dist(E.state(ob, [sim])[0][0], state["vehicle"] - error(sim)) - ob["radius"] - contract["r_infl_m"]
                        for ob in scenario["obstacles"]), default=math.inf)
            out["n5_wait_s"] += dt * (near > 3.0)
        target, yaw = P4S.apply_action(state["target"], state["yaw"], decision, contract["transit_speed_m_s"],
                                       math.radians(10.0), dt, goal)
        state["target"], state["yaw"] = target, yaw
        state["vehicle"] = state["vehicle"] + (np.asarray(target) - state["vehicle"]) * (dt / tau_v)
        true = state["vehicle"] - error(sim)
        out["path_m"] += float(np.hypot(*(true - prev)))
        velocity = (true - prev) / dt
        speed = float(np.hypot(*velocity))
        out["h3_steps"] += closing_contact(scenario, true, velocity, sim, r_body)
        prev = true
        if math.dist(positions[-1], state["vehicle"]) >= 0.02:
            positions.append(tuple(state["vehicle"]))
        cs, cd = truth_clearance(scenario, true, sim, r_body)
        out["min_static_clearance_m"] = min(out["min_static_clearance_m"], cs)
        out["min_dynamic_clearance_m"] = min(out["min_dynamic_clearance_m"], cd)
        at_goal = math.dist(target, goal) < 1e-6 and math.dist(state["vehicle"], goal) <= 0.30 and speed <= 0.1
        if at_goal:
            goal_since = sim if goal_since is None else goal_since
            if out["transit_s"] is None:
                out["transit_s"], out["transit_path_m"] = sim - t_ts, out["path_m"]
            if sim - goal_since >= 5.0:
                out["success"] = True
                break
        else:
            goal_since = None
            out["transit_s"] = None
        k += 1
        sim = round(t_ts + k * dt, 6)
    out["sidesteps"] = sup.sidesteps
    out["no_safe_action"] = sum(1 for e in out["events"] if e["event"] == "p9_no_safe_action")
    out["safety_unverified"] = sum(1 for e in out["events"] if e["event"] == "p9_safety_unverified_stale")
    out["collision"] = min(out["min_static_clearance_m"], out["min_dynamic_clearance_m"]) <= 0.0
    out["clearance_below_0_20"] = min(out["min_static_clearance_m"], out["min_dynamic_clearance_m"]) < 0.20
    out["transitions"] = sup.transitions[:60]
    return out


def job(scenario, terms, pose_seed):
    t0 = time.time()
    r = run(scenario, terms, pose_seed=pose_seed)
    r["wall_s"] = round(time.time() - t0, 1)
    return r


def summary(rows):
    dyn = [r for r in rows if r["family"] != "S"]
    ratio = sorted(r["oracle_transit_s"] / r["transit_s"] for r in rows if r["success"])
    path = sorted(r["oracle_length_m"] / r["transit_path_m"] for r in rows if r["success"])
    wait = sorted(r["n5_wait_s"] for r in rows)
    nsa = [m for r in rows for m in r["nsa_hold_truth_margin_m"]]
    return {"flights": len(rows), "goal_success": sum(r["success"] for r in rows),
            "flights_with_no_safe_action": sum(r["no_safe_action"] > 0 for r in rows), "no_safe_action_decisions": len(nsa),
            "no_safe_action_by_family": {f: sum(r["no_safe_action"] > 0 for r in rows if r["family"] == f)
                                         for f in sorted({r["family"] for r in rows})},
            "no_safe_action_while_holding_was_truth_free": sum(m >= 0 for m in nsa),
            "clear_holds": sum(r["clear_holds"] for r in rows),
            "clear_holds_breaking_h2": sum(r["clear_holds_breaking_h2"] for r in rows),
            "clear_hold_truth_margin_min_m": round(min(r["clear_hold_truth_margin_min_m"] for r in rows), 3),
            "clearance_below_0_20": sum(r["clearance_below_0_20"] for r in rows),
            "aborts": sorted(r["abort"] for r in rows if r["abort"]),
            "min_dynamic_clearance_m": round(min((r["min_dynamic_clearance_m"] for r in dyn), default=math.inf), 3),
            "min_static_clearance_m": round(min(r["min_static_clearance_m"] for r in rows), 3),
            "h3_steps": sum(r["h3_steps"] for r in rows), "safety_unverified": sum(r["safety_unverified"] for r in rows),
            "time_efficiency_median": round(ratio[len(ratio) // 2], 3) if ratio else None,
            "time_efficiency_min": round(ratio[0], 3) if ratio else None,
            "path_efficiency_median": round(path[len(path) // 2], 3) if path else None,
            "n5_wait_median_s": round(wait[len(wait) // 2], 2), "n5_wait_max_s": round(wait[-1], 2)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scenarios", type=Path, help="a p9_dev_scenarios.py file; the default is the V4 set")
    parser.add_argument("--ids", nargs="*")
    parser.add_argument("--pre-a2", action="store_true", help="the contract's text before amendment A2")
    parser.add_argument("--terms", type=json.loads, default={}, help="study changes to those terms")
    parser.add_argument("--pose-seed", type=lambda x: None if x == "exact" else int(x), default=11,
                        help="seed of the localisation error, or 'exact' for none")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.scenarios:
        scen = json.loads(args.scenarios.read_text())["scenarios"]
    else:
        scen = [s for s in json.loads((P9 / "configs/p9_scenarios.json").read_text())["scenarios"] if s["kind"] == "v4"]
        adm = json.loads((REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json").read_text())["records"]
        oracle = {r["id"]: r["oracle"] for r in adm}
        for s in scen:
            s["oracle"] = oracle[s["id"]]
    scen = [s for s in scen if not args.ids or s["id"] in args.ids]
    terms = {**(S9.safety.PRE_A2 if args.pre_a2 else S9.safety.flight_terms(PR.load())), **args.terms}
    rows = []
    with Pool(args.jobs) as pool:
        for s, r in zip(scen, pool.imap(partial(job, terms=terms, pose_seed=args.pose_seed), scen, chunksize=1)):
            r["oracle_transit_s"], r["oracle_length_m"] = s["oracle"]["transit_s"], s["oracle"]["length_m"]
            rows.append(r)
            m = r["nsa_hold_truth_margin_m"]
            print("%-15s ok=%d abort=%s T=%s T*=%.1f minS=%.2f minD=%.2f nsa=%d holdtruth=%s clearhold=%.2f/%d side=%d n5=%.1f %s" % (
                r["id"], r["success"], r["abort"], r["transit_s"] and round(r["transit_s"], 1), r["oracle_transit_s"],
                r["min_static_clearance_m"], r["min_dynamic_clearance_m"], r["no_safe_action"],
                "%.2f..%.2f" % (min(m), max(m)) if m else "-",
                r["clear_hold_truth_margin_min_m"], r["clear_holds_breaking_h2"], r["sidesteps"], r["n5_wait_s"],
                {k: round(v, 1) for k, v in r["time_by_state"].items()}), flush=True)
    out = {"terms": terms, "summary": summary(rows), "rows": rows}
    print(json.dumps(out["summary"]))
    if args.out:
        args.out.write_text(json.dumps(out, indent=1, default=str) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
