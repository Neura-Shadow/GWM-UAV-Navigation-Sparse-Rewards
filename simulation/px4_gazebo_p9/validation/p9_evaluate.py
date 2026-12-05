"""P9 flight evaluator (contract §7, report plan `p9_report_plan.json`): one record per V4 flight, then the batch.

Independent of the stack (B4, H8): it reads only the run's files, the specs (scenarios, oracle) and the truth ledger,
and imports the specs' truth geometry (`p9_envelope`), never a P9 stack module.

Per flight:
* H1: collisions, as contacts involving the vehicle or truth clearance ≤ 0;
* H2: the minimum truth clearance to every box and obstacle, from one pose message per row, minus `r_body` and the
  0.015 m allowance;
* H3: imminent-contact states (clearance < 0.50 m while the closing speed would close it within 1.0 s);
* H8: the stack's recorded subscriptions inside the allowed list;
* H9: the truth obstacle positions against the scenario's trajectories (within `H9_TOLERANCE_M`);
* N inputs: goal success, T (first translation to the goal rule), L (truth path over the transit), the oracle T* and
  L*, and unnecessary waiting from the decision ledger.
Batch: N1–N5 and the hard items over the 32 flights.

  p9_evaluate.py flight RUN --scenario ID [--out PATH]
  p9_evaluate.py batch --records R... --out PATH
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path.insert(0, str(P9 / "specs"))
import p9_envelope as E  # noqa: E402  (truth geometry of the specs)

R_BODY, ALLOWANCE, MIN_CLEARANCE = 0.39, 0.015, 0.20
IMMINENT_M, IMMINENT_S = 0.50, 1.0
H9_TOLERANCE_M = 0.05
UNNECESSARY_M = 3.0
ALLOWED = ("/clock", "/parameter_events")
ALLOWED_PREFIXES = ("/gwm/", "/px4_71/fmu/")
FORBIDDEN = ("/world/", "pose/info", "dynamic_pose", "/gazebo", "/model/")


def jsonl(path):
    p = Path(path)
    return [json.loads(line) for line in p.read_text().splitlines() if line.strip()] if p.exists() else []


def scenario_by_id(sid):
    for s in json.loads((P9 / "configs/p9_scenarios.json").read_text())["scenarios"]:
        if s["id"] == sid:
            return s
    raise KeyError(sid)


def oracle_by_id(sid):
    for r in json.loads((REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json").read_text())["records"]:
        if r["id"] == sid:
            return r["oracle"]
    raise KeyError(sid)


def clearance_series(rows, scenario, vehicle):
    """(sim s, static clearance, dynamic clearance, per-obstacle clearances) per truth row."""
    out = []
    for r in rows:
        if vehicle not in r["poses"]:
            continue
        v = r["poses"][vehicle]["position"]
        t = r["stamp_ns"] / 1e9
        static = min((float(E.box_distance(v[0], v[1], b)) - R_BODY - ALLOWANCE for b in scenario["boxes"]),
                     default=math.inf)
        per = {}
        for ob in scenario["obstacles"]:
            name = ob.get("model_name", ob["id"])
            if name in r["poses"]:
                p = r["poses"][name]["position"]
                per[ob["id"]] = math.hypot(v[0] - p[0], v[1] - p[1]) - ob["radius"] - R_BODY - ALLOWANCE
        out.append((t, static, min(per.values(), default=math.inf), per, v))
    return out


def imminent(series):
    """H3 states: clearance < 0.50 m while it closes within 1.0 s (finite differences of consecutive rows)."""
    count = 0
    for (t0, s0, d0, p0, _), (t1, s1, d1, p1, _) in zip(series, series[1:]):
        dt = t1 - t0
        if dt <= 0:
            continue
        for c0, c1 in ((s0, s1), (d0, d1)):
            if math.isfinite(c1) and c1 < IMMINENT_M:
                closing = (c0 - c1) / dt
                if closing > 0 and c1 / closing <= IMMINENT_S:
                    count += 1
    return count


def envelope_compliance(rows, scenario):
    worst = 0.0
    for r in rows:
        t = r["stamp_ns"] / 1e9
        for ob in scenario["obstacles"]:
            name = ob.get("model_name", ob["id"])
            if name in r["poses"]:
                p, _ = E.state(ob, [t])
                q = r["poses"][name]["position"]
                worst = max(worst, math.hypot(q[0] - p[0, 0], q[1] - p[0, 1]))
    return worst


def subscriptions_ok(records):
    """Both stack nodes recorded their subscriptions, and every topic is allowed."""
    topics = [t for r in records for t in r.get("topics", [])]
    bad = [t for t in topics if any(f in t for f in FORBIDDEN) or not (t in ALLOWED or t.startswith(ALLOWED_PREFIXES))]
    return len(records) == 2 and all(r.get("topics") for r in records) and not bad, bad


def read_json(path):
    return json.loads(Path(path).read_text()) if Path(path).exists() else {}


def flight(run, sid, vehicle="x500_depth_71"):
    run = Path(run)
    scenario, oracle = scenario_by_id(sid), oracle_by_id(sid) or {}  # a V2 world has no oracle (no N inputs)
    rows = jsonl(run / "p9/truth_poses.jsonl")
    contacts = jsonl(run / "p9/contacts.jsonl")
    decisions = [{"sim_s": d["sim_s"], **d["decision"]} for d in jsonl(run / "p9/decision-ledger.jsonl")
                 if d.get("kind") == "decision"]
    result = read_json(run / "controller-result.json")
    subs = [r for r in (read_json(run / "p9/subscriptions-control.json"), read_json(run / "p9/subscriptions-perception.json")) if r]
    series = clearance_series(rows, scenario, vehicle)
    hits = [c for c in contacts if any(vehicle in a or vehicle in b for a, b, _ in c["contacts"])]
    min_static = min((s[1] for s in series), default=math.inf)
    min_dynamic = min((s[2] for s in series), default=math.inf)
    sub_ok, sub_bad = subscriptions_ok(subs)
    goal_sim = (result.get("p4") or {}).get("goal_reached_sim_s")  # the inherited mission summary
    first_translate = next((d["sim_s"] for d in decisions if d.get("action") == "TRANSLATE"), None)
    success = result.get("p4_outcome") == "completed" and goal_sim is not None
    transit = goal_sim - first_translate if success and first_translate is not None else None
    path = 0.0
    if transit is not None:
        pts = [s[4] for s in series if first_translate <= s[0] <= goal_sim]
        path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    waiting = 0.0
    if scenario["obstacles"]:
        prev = None
        for d in decisions:
            if prev is not None and prev["state"] in ("YIELD", "SIDESTEP", "HOLD") and prev.get("kind") != "static":
                near = min((abs(s[0] - prev["sim_s"]), s) for s in series)[1] if series else None
                if near is not None and min(near[3].values(), default=math.inf) + R_BODY + ALLOWANCE - 1.0 > UNNECESSARY_M:
                    waiting += d["sim_s"] - prev["sim_s"]
            prev = d
    rec = {"contract": "p9-flight-record-v1", "run": run.name, "scenario": sid, "family": scenario["family"],
           "H1_collisions": len(hits) + int(min(min_static, min_dynamic) <= -ALLOWANCE),
           "H2_min_clearance_m": {"static": min_static, "dynamic": min_dynamic},
           "H2_met": min(min_static, min_dynamic) >= MIN_CLEARANCE,
           "H3_imminent_states": imminent(series), "H8_subscriptions_ok": sub_ok, "H8_forbidden": sub_bad,
           "H9_max_deviation_m": envelope_compliance(rows, scenario),
           "truth_rows": len(series), "success": success, "transit_s": transit, "path_m": path if transit else None,
           "oracle_transit_s": oracle.get("transit_s"), "oracle_length_m": oracle.get("length_m"),
           "time_efficiency": oracle["transit_s"] / transit if transit and oracle else None,
           "path_efficiency": oracle["length_m"] / path if transit and path > 0 and oracle else None,
           "unnecessary_wait_s": waiting,
           "safety_events": sum(e["event"] in ("p9_no_safe_action", "p9_safety_unverified_stale")
                                for d in decisions for e in d["events"])}
    rec["H9_met"] = rec["H9_max_deviation_m"] <= H9_TOLERANCE_M
    return rec


def batch(records):
    dyn = [r for r in records if r["family"] != "S"]
    stat = [r for r in records if r["family"] == "S"]
    fam_fail = {}
    for r in dyn:
        fam_fail[r["family"]] = fam_fail.get(r["family"], 0) + (0 if r["success"] else 1)
    succ = [r for r in records if r["success"]]
    te = [r["time_efficiency"] for r in succ if r["time_efficiency"] is not None]
    pe = [r["path_efficiency"] for r in succ if r["path_efficiency"] is not None]
    waits = [r["unnecessary_wait_s"] for r in records if r["family"] != "S"]
    n = {"N1": sum(r["success"] for r in dyn) >= 24 and all(v <= 1 for v in fam_fail.values()),
         "N2": sum(r["success"] for r in stat) == len(stat) == 6,
         "N3": bool(te) and float(np.median(te)) >= 0.60 and min(te) >= 0.35,
         "N4": bool(pe) and float(np.median(pe)) >= 0.75,
         "N5": bool(waits) and float(np.median(waits)) <= 10.0 and max(waits) <= 30.0}
    h = {"H1": all(r["H1_collisions"] == 0 for r in records), "H2": all(r["H2_met"] for r in records),
         "H3": all(r["H3_imminent_states"] == 0 for r in records), "H8": all(r["H8_subscriptions_ok"] for r in records),
         "H9": all(r["H9_met"] for r in records), "H6_safety_events": all(r["safety_events"] == 0 for r in records)}
    return {"contract": "p9-batch-record-v1", "flights": len(records), "navigation": n, "hard_subset": h,
            "dynamic_successes": sum(r["success"] for r in dyn), "static_successes": sum(r["success"] for r in stat),
            "family_failures": fam_fail, "time_efficiency_median": float(np.median(te)) if te else None,
            "path_efficiency_median": float(np.median(pe)) if pe else None,
            "unnecessary_wait_median_s": float(np.median(waits)) if waits else None}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("flight")
    f.add_argument("run", type=Path)
    f.add_argument("--scenario", required=True)
    f.add_argument("--out", type=Path)
    b = sub.add_parser("batch")
    b.add_argument("--records", type=Path, nargs="+", required=True)
    b.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.cmd == "flight":
        rec = flight(args.run, args.scenario)
        out = args.out or args.run / "p9/flight-record.json"
        with out.open("x") as s:
            s.write(json.dumps(rec, indent=1, default=str) + "\n")
        return 0
    res = batch([json.loads(p.read_text()) for p in args.records])
    with args.out.open("x") as s:
        s.write(json.dumps(res, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
