"""P9-M2 localisation drift on the accepted P8 flights (read-only): how fast do still objects seem to move?

The stack maps returns from its own position estimate, so a drift of that estimate moves every still object. This
measures e(t) = estimate − Gazebo truth at the supervisor's decisions, and the apparent speed |e(t + w) − e(t)| / w
over the windows the tracker uses. The V1 simulator's pose error (`p9_lidar_sim.PoseError`) is sized to it.

  p9_pose_drift.py [--runs DIR] [--out PATH]
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

WINDOWS_S, MODEL = (0.5, 0.8, 1.0), "x500_depth_71"


def measure(root):
    runs = sorted(p for p in Path(root).glob("*-p8-p8_*") if (p / "p4/truth_poses.jsonl").exists())
    size, speed, used = [], {w: [] for w in WINDOWS_S}, 0
    for run in runs:
        rows = [json.loads(x) for x in (run / "p4/decisions.jsonl").read_text().splitlines() if x.strip()]
        a = np.array([(d["sim_s"], *d["vehicle_enu"][:2]) for d in rows if d.get("vehicle_enu")])
        if len(a) < 20:  # a flight that ended before the supervisor started
            continue
        used += 1
        truth = [json.loads(x) for x in (run / "p4/truth_poses.jsonl").read_text().splitlines() if x.strip()]
        t = np.array([r["stamp_ns"] / 1e9 for r in truth])
        xy = np.array([r["poses"][MODEL]["position"][:2] for r in truth])
        e = a[:, 1:] - np.stack([np.interp(a[:, 0], t, xy[:, k]) for k in (0, 1)], axis=1)
        size += list(np.hypot(*e.T))
        for w in WINDOWS_S:
            j = np.searchsorted(a[:, 0], a[:, 0] + w)
            i = np.nonzero(j < len(a))[0]
            j = j[i]
            dt = a[j, 0] - a[i, 0]
            speed[w] += list((np.hypot(*(e[j] - e[i]).T) / dt)[np.abs(dt - w) < 0.1])

    def dist(v):
        return {k: round(float(np.percentile(v, q)), 4) for k, q in (("p50", 50), ("p95", 95), ("p99_9", 99.9), ("max", 100))}
    return {"contract": "p9-m2-pose-drift-record-v1", "flights": used, "samples": len(size), "error_m": dist(size),
            "apparent_speed_m_s": {str(w): dist(v) for w, v in speed.items()},
            "method_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=Path.home() / "uav_autonomy/runs")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    record = measure(args.runs)
    print(json.dumps(record, indent=1))
    if args.out:
        args.out.write_text(json.dumps(record, indent=1, sort_keys=True) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
