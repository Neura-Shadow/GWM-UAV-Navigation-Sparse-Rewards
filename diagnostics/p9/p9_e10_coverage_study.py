"""E-10 coverage study: the V1 E-10 measurement before and after the drafted coverage fix. Offline and diagnostic.

**Why it exists.** The V1 record r2 (seed 7781) missed E-10's 1.0 s confirmation once, in V1-D1-4, while the open-loop
nominal sensor was inside the obstacle or within 0.1 m of its surface (92.1 to 93.3 s). E-10 holds "in lidar coverage",
and E-8 declares everything nearer than 0.1 m a lidar blind zone, but `p9_tracking_accuracy.visible` had no minimum
range. The draft (`docs/v3_sim_p9_e10_coverage_fix_draft.md`) adds it; this tool shows what that changes.

**What it does not do.** It uses no new seed: it rebuilds the two V1 held-out sets already used (r1: 7771, r2: 7781). It
is not part of any candidate, compiles no record, and credits nothing: a rule found on the r2 sample cannot be shown to
pass on that sample. Whether the fix is adopted is the operator's decision; if it is, a fresh seed decides (r3).

**Per used set:**
* the held-out scenarios rebuilt with the bound generator, and their SHA-256 against the one the record bound;
* `p9_tracking_accuracy.run` on every measured scenario twice: with the rule as accepted with M2 (`visible_before`, a
  verbatim copy) and as drafted (`p9_tracking_accuracy.visible`);
* that the "before" run reproduces the record's tracking file (every family's statistics, exactly);
* both through the record's own E-10 gate (`p9_v1_record.e10_gate`);
* every tick the fix stops counting (counted before, not after), with the obstacle's surface distance;
* how near the counted obstacles still come (ticks with the surface within `r_body`, a contact a real vehicle could not
  be in, which the fix keeps counting).

The output is written once (exclusive create).

  Usage (WSL): /usr/bin/python3 -B p9_e10_coverage_study.py [--jobs J] [--out PATH]
"""
import argparse
import hashlib
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
P9 = REPO / "simulation/px4_gazebo_p9"
sys.path[:0] = [str(P9 / "v1"), str(P9 / "scripts")]
import p9_dev_scenarios as DS  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_tracking_accuracy as TA  # noqa: E402
import p9_v1_record as V1R  # noqa: E402
from p9_tracking_accuracy import E, L  # noqa: E402

RECORDS = {"r1": "docs/evidence/v3_sim_p9_v1_record.json", "r2": "docs/evidence/v3_sim_p9_v1_record_r2.json"}
ACCEPTED_SHA256 = "c5ca26c552f4dd3a45d119e65af9495857f279d23da754ffde7f66bc38a60212"  # what r1 and r2 ran
DRAFTED = TA.visible
INPUTS = ("simulation/px4_gazebo_p9/v1/p9_tracking_accuracy.py", "simulation/px4_gazebo_p9/v1/p9_dev_scenarios.py",
          "simulation/px4_gazebo_p9/v1/p9_lidar_sim.py", "simulation/px4_gazebo_p9/v1/p9_closed_loop.py",
          "simulation/px4_gazebo_p9/v1/p9_v1_record.py", "simulation/px4_gazebo_p9/configs/p9_stack_params.json",
          "simulation/px4_gazebo_p9/configs/p9_impl_params.json")


def visible_before(scenario, ob, k, sim, sensor, yaw, limits):
    """The rule accepted with M2 (`p9_tracking_accuracy.py` c5ca26c5), verbatim: no minimum range."""
    p, _ = E.state(ob, [sim])
    d = p[0] - sensor
    rng = float(np.hypot(*d))
    bearing = math.atan2(d[1], d[0])
    off = (bearing - yaw + math.pi) % (2 * math.pi) - math.pi
    if rng > 15.0 or abs(off) > limits["lidar_half_angle_rad"]:
        return False
    hit = L.cast(sensor, np.array([bearing]), scenario, sim, L.LIDAR["range_max"])[0]
    return hit > rng - ob["radius"] - 0.05


def surface(ob, sim, sensor):
    p, _ = E.state(ob, [sim])
    return float(np.hypot(*(p[0] - sensor))) - ob["radius"]


def job(item):
    """One scenario under one rule; under the drafted rule, also the ticks it stops counting and how near counted
    obstacles come."""
    scenario, rule, r_body = item
    excluded, near = [], {"ticks": 0, "within_r_body": 0, "min_surface_m": math.inf}

    def drafted(sc, ob, k, sim, sensor, yaw, limits):
        now = DRAFTED(sc, ob, k, sim, sensor, yaw, limits)
        s = surface(ob, sim, sensor)
        if now:
            near["ticks"] += 1
            near["within_r_body"] += s < r_body
            near["min_surface_m"] = min(near["min_surface_m"], s)
        elif visible_before(sc, ob, k, sim, sensor, yaw, limits):
            excluded.append({"obstacle": k, "sim_s": round(float(sim), 6), "surface_m": round(s, 4)})
        return now
    TA.visible = visible_before if rule == "before" else drafted
    try:
        res = TA.run(scenario)
    finally:
        TA.visible = DRAFTED
    res.update(rule=rule, excluded=excluded, near=near)
    return res


def by_family(res):
    out = {}
    for f in sorted({r["family"] for r in res}) + ["ALL"]:
        out[f] = TA.stats([r for r in res if f in (r["family"], "ALL")])
    return json.loads(json.dumps(out))  # as the tracking file holds them


def study(name, jobs, limits, r_body):
    record = json.loads((REPO / RECORDS[name]).read_text())
    e10 = record["items"]["2_e10"]
    held = e10["heldout"]
    doc = DS.build(held["seed"], held["prefix"], held["static_from"], jobs)
    text = json.dumps(doc, indent=1, sort_keys=True) + "\n"
    scen = [s for s in doc["scenarios"] if s["obstacles"] and "turn" not in s["id"]]
    with Pool(jobs) as pool:
        res = pool.map(job, [(s, rule, r_body) for rule in ("before", "drafted") for s in scen], chunksize=1)
    before = [r for r in res if r["rule"] == "before"]
    after = [r for r in res if r["rule"] == "drafted"]
    fam_before, fam_after = by_family(before), by_family(after)
    stored = json.loads((REPO / e10["file"]).read_text())
    changed = [{"id": a["id"], "family": a["family"], "confirm_before_s": b["confirm"], "confirm_after_s": a["confirm"],
                "samples_before": len(b["rows"]), "samples_after": len(a["rows"]), "excluded_ticks": len(a["excluded"]),
                "excluded": a["excluded"]}
               for b, a in zip(before, after) if a["excluded"] or b["confirm"] != a["confirm"] or len(b["rows"]) != len(a["rows"])]
    excluded = [x for a in after for x in a["excluded"]]
    nears = [a["near"] for a in after]
    families = {}
    for f in fam_after:
        sel = [a for a in after if f in (a["family"], "ALL")]
        ex = [x for a in sel for x in a["excluded"]]
        families[f] = {
            "before": {k: fam_before[f][k] for k in ("samples", "confirmations", "confirmation_p95_s", "confirmation_max_s")}
            | {"all": fam_before[f]["all"]},
            "after": {k: fam_after[f][k] for k in ("samples", "confirmations", "confirmation_p95_s", "confirmation_max_s")}
            | {"all": fam_after[f]["all"]},
            "excluded_ticks": len(ex), "excluded_inside": sum(x["surface_m"] < 0 for x in ex),
            "counted_ticks_after": sum(a["near"]["ticks"] for a in sel),
            "counted_within_r_body_after": sum(a["near"]["within_r_body"] for a in sel),
            "min_counted_surface_m_after": round(min((a["near"]["min_surface_m"] for a in sel), default=math.inf), 4)}
    return {
        "record": {"path": RECORDS[name], "sha256": M.digest(REPO / RECORDS[name]), "passed": record["summary"]["passed"],
                   "e10_failures": e10["failures"]},
        "heldout": {"seed": held["seed"], "scenarios": len(doc["scenarios"]), "measured": len(scen),
                    "sha256": hashlib.sha256(text.encode()).hexdigest(),
                    "matches_record": hashlib.sha256(text.encode()).hexdigest() == held["sha256"]},
        "before_reproduces_record": fam_before == stored["by_family"],
        "gate_before": V1R.e10_gate({"limits": limits, "by_family": fam_before}),
        "gate_after": V1R.e10_gate({"limits": limits, "by_family": fam_after}),
        "by_family": families,
        "excluded": {"ticks": len(excluded), "inside": sum(x["surface_m"] < 0 for x in excluded),
                     "surface_min_m": min((x["surface_m"] for x in excluded), default=None),
                     "surface_max_m": max((x["surface_m"] for x in excluded), default=None),
                     "scenarios": len(changed)},
        "counted_after": {"ticks": sum(n["ticks"] for n in nears), "within_r_body": sum(n["within_r_body"] for n in nears),
                          "min_surface_m": round(min(n["min_surface_m"] for n in nears), 4)},
        "changed_scenarios": changed}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.out and args.out.exists():
        parser.error(f"{args.out} exists")
    params = TA.PR.load()
    limits, zones = params["contract"]["tracking_requirement"], params["contract"]["blind_zones"]
    r_body = params["contract"]["r_body_m"]
    sets = {}
    for name in RECORDS:
        sets[name] = study(name, args.jobs, limits, r_body)
        print(name, json.dumps({k: v for k, v in sets[name].items() if k not in ("by_family", "changed_scenarios")}), flush=True)
    out = {"contract": "p9-e10-coverage-study-v1", "draft": "docs/v3_sim_p9_e10_coverage_fix_draft.md",
           "diagnostic": True, "credits_nothing": True,
           "rule_before": "within 15 m, inside the lidar half angle, own first surface (M2, p9_tracking_accuracy.py "
                          + ACCEPTED_SHA256[:8] + ")",
           "rule_drafted": "the same, and the surface toward the sensor at least blind_zones.lidar_range_m[0] away",
           "lidar_range_m": zones["lidar_range_m"], "r_body_m": r_body, "limits": limits,
           "tool_sha256": M.digest(Path(__file__)), "inputs_sha256": {n: M.digest(REPO / n) for n in INPUTS},
           "sets": sets}
    out = V1R.finite(out)
    if args.out:
        with args.out.open("x") as stream:
            stream.write(json.dumps(out, indent=1, sort_keys=True, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
