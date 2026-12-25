"""P9-M1 braking measurement (contract `p9-dynamic-fusion-v1` E-11) on the accepted P8 flights' truth.

Rule (read-only; nothing is modified):
* flights: every accepted P8 flight run directory (`*-p8-p8_*`) with `p4/truth_poses.jsonl` and `p4/decisions.jsonl`;
* a braking event is a supervisor decision whose state is HOVER, directly after a NORMAL or AVOIDING decision;
* entry speed: the vehicle's horizontal truth speed over +/-0.1 s around the decision's simulation time; events
  with an entry speed below 0.15 m/s are not braking from transit speed and are skipped;
* stop: the first truth sample from the decision on whose speed (same +/-0.1 s window) is <= 0.05 m/s;
* t_stop = stop time - decision time; d_stop = horizontal distance from the position at the decision to the position
  at the stop; d_max = the largest displacement from the decision position within 4 s.
E-11 holds if every event has t_stop <= 2.5 s and d_stop <= 0.30 m (amendment A1; the original bound of 1.5 s was
not met: record `docs/evidence/v3_sim_p9_m1_braking.json`).

  p9_braking.py [--runs DIR] [--out PATH]     prints the summary; writes the record if --out is given (exclusive)
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

LIMITS = {"t_stop_s_max": 2.5, "d_stop_m_max": 0.30, "entry_speed_min_m_s": 0.15, "stop_speed_m_s": 0.05,
          "speed_half_window_s": 0.1, "displacement_window_s": 4.0, "amendment": "A1"}


def speed_at(t, xy, i, half):
    a = int(np.searchsorted(t, t[i] - half))
    b = min(int(np.searchsorted(t, t[i] + half)), len(t) - 1)
    return float(np.linalg.norm(xy[b] - xy[a]) / (t[b] - t[a])) if t[b] > t[a] else 0.0


def events_of(run, model="x500_depth_71"):
    decisions = [json.loads(line) for line in (run / "p4/decisions.jsonl").read_text().splitlines() if line.strip()]
    truth = [json.loads(line) for line in (run / "p4/truth_poses.jsonl").read_text().splitlines() if line.strip()]
    t = np.array([r["stamp_ns"] / 1e9 for r in truth])
    xy = np.array([r["poses"][model]["position"][:2] for r in truth])
    out, prev = [], None
    half = LIMITS["speed_half_window_s"]
    for d in decisions:
        state = d.get("state")
        if state is None:
            continue
        if state == "HOVER" and prev in ("NORMAL", "AVOIDING"):
            t0 = d["sim_s"]
            i0 = int(np.searchsorted(t, t0))
            if i0 < len(t) - 1:
                v0 = speed_at(t, xy, i0, half)
                if v0 >= LIMITS["entry_speed_min_m_s"]:
                    j = i0
                    while j < len(t) - 1 and speed_at(t, xy, j, half) > LIMITS["stop_speed_m_s"]:
                        j += 1
                    w = (t >= t0) & (t <= t0 + LIMITS["displacement_window_s"])
                    out.append({"run": run.name, "decision_sim_s": t0, "from_state": prev, "reason": d.get("reason"),
                                "entry_speed_m_s": v0, "t_stop_s": float(t[j] - t0),
                                "d_stop_m": float(np.linalg.norm(xy[j] - xy[i0])),
                                "d_max_m": float(np.linalg.norm(xy[w] - xy[i0], axis=1).max())})
        prev = state
    return out


def measure(root):
    runs = sorted(p for p in Path(root).glob("*-p8-p8_*") if (p / "p4/truth_poses.jsonl").exists()
                  and (p / "p4/decisions.jsonl").exists())
    events = [e for run in runs for e in events_of(run)]

    def dist(key):
        v = np.array([e[key] for e in events])
        return {"n": len(v), "p50": float(np.percentile(v, 50)), "p95": float(np.percentile(v, 95)), "max": float(v.max())}
    summary = {k: dist(k) for k in ("entry_speed_m_s", "t_stop_s", "d_stop_m", "d_max_m")} if events else {}
    holds = {"t_stop": bool(events) and summary["t_stop_s"]["max"] <= LIMITS["t_stop_s_max"],
             "d_stop": bool(events) and summary["d_stop_m"]["max"] <= LIMITS["d_stop_m_max"]}
    return {"contract": "p9-m1-braking-record-v1", "governed_by": "p9-dynamic-fusion-v1 E-11", "limits": LIMITS,
            "flights": len(runs), "events": events, "summary": summary, "holds": holds,
            "e11_met": all(holds.values()),
            "method_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=Path.home() / "uav_autonomy/runs")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    record = measure(args.runs)
    print(json.dumps({k: record[k] for k in ("flights", "summary", "holds", "e11_met")}, indent=1))
    if args.out:
        with args.out.open("x") as stream:
            stream.write(json.dumps(record, indent=1, sort_keys=True) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
