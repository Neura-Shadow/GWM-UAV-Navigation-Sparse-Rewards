"""P9 V1 item 5 (descriptive): the P9-F stack in a kinematic closed loop on the specs' scenarios.

* **Vehicle:** the target moves as the frozen P4 `apply_action` moves it (0.2 m/s, yaw at 10°/s). The vehicle
  follows the target with a first-order lag of 1.0 s, 0.2 m at transit speed, inside the accepted 0.30 m P4 tracking
  bound.
* **Perception:** the V1 simulator gives the C3 lidar and a 64-column depth fan at 10 Hz, into the real fusion grid
  and tracker.
* **Mission:** a 360° map scan before the transit start (T_TS = 75 s), then TRANSIT under `Supervisor9`, the goal rule
  (0.30 m, settled, 5 s), the 150 s deadline.
* **Truth (evaluator side):** clearance to boxes and obstacles minus `r_body`, from the specs trajectories.
It credits nothing: SITL is V4's. It reports what the stack does on each scenario: S2 decisions, `no_safe_action`,
staleness, goal success, T and L against the oracle.

  p9_closed_loop.py [--ids ID ...] [--s2-mode contract|capped|directional] [--s2-cap S] [--out PATH]
"""
import argparse
import json
import math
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


def run(scenario, s2_mode="contract", s2_cap_s=4.0, s2_ev_cap_s=None, dt=0.05, scan_dt=0.1, tau_v=1.0, seed=7):
    params = PR.load()
    p4 = json.loads(P4_CONFIG.read_text())
    impl, contract = params["impl"], params["contract"]
    t_ts = scenario["transit_start_s"]
    goal = tuple(scenario["mission"]["goal"])
    fence = p4["geofence"]
    fg = F.FusionGrid.around((0.0, 0.0), fence, p4["perception"]["grid_margin_m"], impl)
    tracker = T.Tracker(params)
    rng = np.random.default_rng(seed)
    r_body = contract["r_body_m"]
    free_cap = impl["fusion"]["free_cap_m"]
    state = {"vehicle": np.zeros(2), "target": (0.0, 0.0), "yaw": 0.0, "snapshot_sim": None, "tracks": []}
    traversed = P4.traversed_mask(fg.tri_state(), [(0.0, 0.0)], r_body)

    def static_cells(points):
        return fg.static_points(points, state["now"])

    def perceive(sim):
        state["now"] = sim
        v, yaw = state["vehicle"], state["yaw"]
        ranges, amin, astep = L.lidar_scan(scenario, sim, v, yaw, rng)
        ends, hits, _, _ = F.lidar_rays(ranges, amin, astep, v, yaw, L.LIDAR["range_min"], L.LIDAR["range_max"], free_cap)
        cam = v + CAMERA_FORWARD_M * np.array([math.cos(yaw), math.sin(yaw)])
        angles, dr = L.depth_fan(scenario, sim, cam, yaw)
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
    sup = S9.Supervisor9(p4, params, t_ts, s2_mode, s2_cap_s, s2_ev_cap_s)
    out = {"id": scenario["id"], "family": scenario["family"], "s2_mode": s2_mode, "s2_cap_s": s2_cap_s,
           "success": False, "abort": None, "events": [], "min_static_clearance_m": math.inf,
           "min_dynamic_clearance_m": math.inf, "time_by_state": {}, "transit_s": None, "path_m": 0.0, "decisions": 0}
    positions = [(0.0, 0.0)]
    goal_since, prev = None, state["vehicle"].copy()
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
            if decision["state"] == S9.ABORT:
                out["abort"] = decision["reason"]
                break
        out["time_by_state"][decision["state"]] = out["time_by_state"].get(decision["state"], 0.0) + dt
        target, yaw = P4S.apply_action(state["target"], state["yaw"], decision, contract["transit_speed_m_s"],
                                       math.radians(10.0), dt, goal)
        state["target"], state["yaw"] = target, yaw
        state["vehicle"] = state["vehicle"] + (np.asarray(target) - state["vehicle"]) * (dt / tau_v)
        out["path_m"] += float(np.hypot(*(state["vehicle"] - prev)))
        speed = float(np.hypot(*(state["vehicle"] - prev))) / dt
        prev = state["vehicle"].copy()
        if math.dist(positions[-1], state["vehicle"]) >= 0.02:
            positions.append(tuple(state["vehicle"]))
        cs, cd = truth_clearance(scenario, state["vehicle"], sim, r_body)
        out["min_static_clearance_m"] = min(out["min_static_clearance_m"], cs)
        out["min_dynamic_clearance_m"] = min(out["min_dynamic_clearance_m"], cd)
        at_goal = math.dist(target, goal) < 1e-6 and math.dist(state["vehicle"], goal) <= 0.30 and speed <= 0.1
        if at_goal:
            goal_since = sim if goal_since is None else goal_since
            if out["transit_s"] is None:
                out["transit_s"] = sim - t_ts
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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ids", nargs="*")
    parser.add_argument("--s2-mode", choices=("contract", "capped", "directional", "a2"), default="contract")
    parser.add_argument("--s2-cap", type=float, default=4.0)
    parser.add_argument("--ev-cap", type=float, default=None)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    scen = json.loads((P9 / "configs/p9_scenarios.json").read_text())["scenarios"]
    adm = {r["id"]: r for r in json.loads((REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json").read_text())["records"]}
    rows = []
    for s in scen:
        if s["kind"] != "v4" or (args.ids and s["id"] not in args.ids):
            continue
        t0 = time.time()
        r = run(s, args.s2_mode, args.s2_cap, args.ev_cap)
        o = adm[s["id"]]["oracle"]
        r["oracle_transit_s"], r["oracle_length_m"] = o["transit_s"], o["length_m"]
        r["wall_s"] = time.time() - t0
        rows.append(r)
        print("%-5s success=%s abort=%s T=%s T*=%.1f minS=%.2f minD=%.2f nsa=%d side=%d states=%s %.0fs" % (
            r["id"], r["success"], r["abort"], r["transit_s"] and round(r["transit_s"], 1), o["transit_s"],
            r["min_static_clearance_m"], r["min_dynamic_clearance_m"], r["no_safe_action"], r["sidesteps"],
            {k: round(v, 1) for k, v in r["time_by_state"].items()}, r["wall_s"]), flush=True)
    if args.out:
        args.out.write_text(json.dumps(rows, indent=1, default=str) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
