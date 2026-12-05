"""P9 H10: offline re-check of every executed action (contract §4 S1–S5, S9; FC-5).

Read-only. For one run it reads `p9/decision-ledger.jsonl`, `p4/local_map.jsonl` and `p4/decisions.jsonl`, and for every
decision:
* **S1:** a translation is re-checked by the frozen P4 `collision_check`, on the grid snapshot that the decision names and
  the traversed cells rebuilt from the logged positions. In-place yaw is re-checked by the frozen `yaw_permitted`.
* **S2, S3:** the executed plan, holding included, keeps `r_infl` from every logged track. **This check is written here
  from the contract's text (with A2) and uses no P9 stack code,** so that it can find an error in the stack's own check.
  The stack bounds each uncertainty set by a polygon, so its margin may be smaller than this one, never larger.
* **S4:** an action that fails S2 is executed only as `no_safe_action`, with its event.
* **S5:** nothing translates on a stale tick.
* **S9:** every decision the controller published has its ledger record, and the reverse.
A missing or unparseable ledger is a failure. The result is one JSON value, `ok` only if nothing is violated.

  p9_h10_check.py RUN [--output PATH]
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path.insert(0, str(REPO / "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance"))

from gwm_obstacle_avoidance import planner  # noqa: E402  (frozen P4)
from gwm_obstacle_avoidance.local_map import Grid  # noqa: E402

CONTRACT = "p9-h10-record-v1"
TOLERANCE = 1e-6
POLYGON_SLACK = 0.05  # the most the stack's polygon bound may fall below the exact set's distance
FINE = np.arange(192) * (2 * math.pi / 192)


def jsonl(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]


# ---- S2 from the contract ---------------------------------------------------------------------------------------------
def segment_distance(q, a, b):
    """Distance of the points q[k] to the segments a[k]–b[k]."""
    d = b - a
    t = np.clip(np.sum((q - a) * d, axis=1) / np.maximum(np.sum(d * d, axis=1), 1e-12), 0.0, 1.0)
    return np.hypot(*(q - a - t[:, None] * d).T)


def reachable_distance(q, v, t, a_max, v_max):
    """A lower bound of the distance of q[k] to everything reachable from rest offset 0 after t[k] (E-2, E-3)."""
    best = np.zeros(len(q))
    for angle in FINE:
        n = np.array([math.cos(angle), math.sin(angle)])
        speed = float(v @ n)
        top = max(v_max, speed)
        rising = np.minimum(t, (top - speed) / a_max)
        best = np.maximum(best, q @ n - (speed * rising + 0.5 * a_max * rising ** 2 + top * (t - rising)))
    return best


def s2_margin(record, end, params):
    """The smallest distance, beyond `r_infl`, from the planned positions to the predicted footprints. `end` None means
    holding in place."""
    c = params["contract_derived"]
    pr, env = c["prediction"], c["envelope_assumed"]
    tau = np.arange(0.0, pr["horizon_s"] + 1e-9, pr["step_s"])
    start = np.array(record["target"], dtype=float)
    moving = end is not None
    stop = np.array(end if moving else start, dtype=float)
    length = float(np.hypot(*(stop - start)))
    done = np.minimum(c["transit_speed_m_s"] * tau, length)
    q = start + (np.outer(done / length, stop - start) if length > 1e-12 else np.zeros((len(tau), 2)))
    still = record["sim_s"] - record["still_since_sim_s"]
    worst = math.inf
    for tr in record["tracks"]:
        v = np.array(tr["velocity"], dtype=float)
        lag = record["sim_s"] - tr["last_update_sim_s"]
        seen = np.array(tr["position"], dtype=float) - v * (tr["sim_s"] - tr["last_update_sim_s"])  # where it was last seen
        t = tau + lag
        g = lag + np.minimum(tau, pr["growth_move_s"] if moving else pr["growth_hold_s"])
        if tr["status"] == "BLIND" and tr.get("motion_direction") is not None:
            ahead = np.outer(env["obstacle_speed_max_m_s"] * t, np.array(tr["motion_direction"]))
            d = segment_distance(q, np.broadcast_to(seen, q.shape), seen + ahead)
        elif tr["at_rest"] or tr["velocity_changed"] or tr["status"] == "BLIND":
            carried = seen + np.outer(t - g, v)
            d = reachable_distance(q - carried, v, g, env["obstacle_accel_max_m_s2"], env["obstacle_speed_max_m_s"])
        else:
            d = np.hypot(*(q - seen - np.outer(t, v)).T)
        e_p = np.where((not moving) & (tau + still >= pr["settle_s"] - 1e-9), 0.0, pr["e_p_m"])
        worst = min(worst, float((d - tr["radius"] - e_p - pr["e_v_m_s"] * g).min()) - c["r_infl_m"])
    return worst


# ---- the run ------------------------------------------------------------------------------------------------------------
def check_run(run, p4_config, params):
    run = Path(run)
    out = {"contract": CONTRACT, "run": run.name, "decisions": 0, "translations": 0, "holds": 0, "yaws": 0,
           "no_safe_action": 0, "reproduced": 0, "violations": [], "ok": False}
    bad = out["violations"].append
    try:
        ledger = jsonl(run / "p9/decision-ledger.jsonl")
        if not ledger or ledger[0].get("kind") != "header":
            raise ValueError("no header")
    except (OSError, ValueError) as exc:
        bad("ledger_unreadable:" + type(exc).__name__)
        return out
    snapshots = {(s.get("observation_id"), s.get("acquisition_sim_s")): s for s in jsonl(run / "p4/local_map.jsonl")
                 if s.get("usable") and s.get("grid")}
    settings, envelope = p4_config["planner"], p4_config["envelope"]
    max_age = p4_config["perception"]["snapshot_max_age_sim_s"]
    traversed, seen = None, []
    for k, r in enumerate(ledger[1:], 1):
        d = r["decision"]
        out["decisions"] += 1
        where = "record %d (sim %.3f)" % (k, r["sim_s"])
        events = {e["event"] for e in d["events"]}
        seen += [tuple(p) for p in r["positions_added"]]
        if d["state"] == "ABORT":
            continue
        if d["stale"]:
            if d["action"] != planner.HOLD or not d["frozen_yaw"]:
                bad(where + ": an action on a stale tick (S5)")
            continue
        snap = snapshots.get((r["snapshot"]["observation_id"], r["snapshot"]["acquisition_sim_s"]))
        if snap is None:
            bad(where + ": its snapshot is not in the map ledger")
            continue
        grid = Grid.decode(snap["grid"])
        if traversed is None or traversed.shape != grid.cells.shape:
            traversed = planner.traversed_mask(grid, seen, envelope["r_body_m"])
        else:
            traversed = traversed | planner.traversed_mask(grid, [tuple(p) for p in r["positions_added"]], envelope["r_body_m"])
        ctx = planner.Context(tuple(r["target"]), tuple(r["vehicle"]), r["vehicle_yaw"], tuple(r["goal"]), tuple(r["origin"]),
                              r["sim_s"] - r["snapshot"]["acquisition_sim_s"], p4_config["geofence"])
        unsafe = d["kind"] == "no_safe_action"
        if unsafe:
            out["no_safe_action"] += 1
            if "p9_no_safe_action" not in events:
                bad(where + ": no_safe_action without its event (S4)")
        if d["action"] == planner.TRANSLATE:
            out["translations"] += 1
            valid, reason, _, _ = planner.collision_check(grid, traversed, tuple(r["target"]), tuple(d["end"]), ctx, settings, max_age)
            if not valid:
                bad(where + ": a translation fails S1 (%s)" % reason)
            margin, logged = s2_margin(r, d["end"], params), (d["s2"] or {}).get("margin")
        else:
            if d["action"] == planner.HOLD:
                out["holds"] += 1
            else:
                out["yaws"] += 1
                permitted, reason = planner.yaw_permitted(grid, traversed, ctx, settings, envelope, max_age)
                if not permitted:
                    bad(where + ": a yaw that the frozen rule refuses (%s)" % reason)
            margin, logged = s2_margin(r, None, params), (d["hold_s2"] or {}).get("margin")
        if not unsafe and margin < -TOLERANCE:
            bad(where + ": an executed action fails S2 by %.3f m" % -margin)
        if logged is not None and not -TOLERANCE <= margin - logged <= POLYGON_SLACK:
            bad(where + ": the S2 margin does not reproduce (%.3f here, %.3f logged)" % (margin, logged))
        else:
            out["reproduced"] += 1
    published = [round(x["sim_s"], 6) for x in jsonl(run / "p4/decisions.jsonl") if x.get("event") == "p4_decision"]
    if published != [round(r["sim_s"], 6) for r in ledger[1:]]:
        bad("the published decisions and the ledger differ (S9)")
    out["ok"] = not out["violations"]
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    p4_config = json.loads((args.run / "p4_avoidance.yaml").read_text(encoding="utf-8"))
    params = json.loads((P9 / "configs/p9_stack_params.json").read_text(encoding="utf-8"))
    value = check_run(args.run, p4_config, params)
    if args.output:
        with open(args.output, "x", encoding="utf-8") as stream:
            stream.write(json.dumps(value, indent=1, sort_keys=True) + "\n")
    print(json.dumps({k: v for k, v in value.items() if k != "violations"}), "violations:", len(value["violations"]))
    return 0 if value["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
