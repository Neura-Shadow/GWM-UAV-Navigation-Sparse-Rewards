"""P9-M2 hold-position measurement on the accepted P8 flights (evidence for amendment A2; read-only).

`r_infl` contains 0.30 m for horizontal tracking, the bound of a vehicle in transit (P4 plan §4). S2 also checks plans
that hold in place, where the vehicle is at its target. This measures how far from its target a holding vehicle is.

Rule, fixed before the measurement:
* flights: those of `specs/p9_braking.py` (every accepted P8 flight run with decisions and truth poses);
* a hold sample is a supervisor decision whose target has not moved (≤ 1 mm) for at least 2.5 s, the E-11 braking time;
* `truth_m`: the horizontal distance between the target and the vehicle's Gazebo truth at that simulation time
  (control and localisation error together); `estimate_m`: the same with the vehicle estimate the stack used.

  p9_hold_error.py [--runs DIR] [--out PATH]
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

SETTLE_S, MOVE_M, MODEL = 2.5, 1e-3, "x500_depth_71"


def samples_of(run):
    decisions = [json.loads(x) for x in (run / "p4/decisions.jsonl").read_text().splitlines() if x.strip()]
    truth = [json.loads(x) for x in (run / "p4/truth_poses.jsonl").read_text().splitlines() if x.strip()]
    t = np.array([r["stamp_ns"] / 1e9 for r in truth])
    xy = np.array([r["poses"][MODEL]["position"][:2] for r in truth])
    out, anchor, since = [], None, None
    for d in decisions:
        if d.get("target_enu") is None or d.get("vehicle_enu") is None:
            continue
        target, sim = np.array(d["target_enu"][:2]), d["sim_s"]
        if anchor is None or np.hypot(*(target - anchor)) > MOVE_M:
            anchor, since = target, sim
        if sim - since < SETTLE_S:
            continue
        i = min(int(np.searchsorted(t, sim)), len(t) - 1)
        out.append((float(np.hypot(*(xy[i] - target))), float(np.hypot(*(np.array(d["vehicle_enu"][:2]) - target)))))
    return out


def measure(root):
    runs = sorted(p for p in Path(root).glob("*-p8-p8_*") if (p / "p4/truth_poses.jsonl").exists()
                  and (p / "p4/decisions.jsonl").exists())
    per = [samples_of(r) for r in runs]
    a = np.array([s for p in per for s in p])

    def dist(v):
        return {"p50": float(np.percentile(v, 50)), "p95": float(np.percentile(v, 95)), "max": float(v.max())}
    return {"contract": "p9-m2-hold-error-record-v1", "rule": {"settle_s": SETTLE_S, "target_still_m": MOVE_M},
            "flights": len(runs), "flights_with_holds": sum(bool(p) for p in per), "samples": len(a),
            "truth_m": dist(a[:, 0]), "estimate_m": dist(a[:, 1]),
            "method_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=Path.home() / "uav_autonomy/runs")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    record = measure(args.runs)
    print(json.dumps(record, indent=1))
    if args.out:
        with args.out.open("x") as stream:
            stream.write(json.dumps(record, indent=1, sort_keys=True) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
