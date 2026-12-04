"""P9 V1 item 2: the tracker against E-10, on every dynamic family.

For each scenario of a `p9_dev_scenarios.py` file, the sensor moves as the nominal vehicle (the 360° scan at the start,
then 0.2 m/s along y = 0, whatever the obstacles do) and the simulated C3 lidar and depth fan feed the real fusion
grid and tracker. Truth comes from the specs' trajectories. An obstacle counts while it is within 15 m, in lidar
coverage and not hidden behind a box or another obstacle (E-10's condition).

* **Errors:** each track against the truth obstacle nearest to it (within 1 m): position, velocity and radius. They are
  also split by whether the truth acceleration was zero for the last 2 s ("steady") or not.
* **Latency:** from the moment a moving obstacle (≥ 0.05 m/s) first counts until a track follows it.

  p9_tracking_accuracy.py --scenarios PATH [--jobs J] [--out PATH]
"""
import argparse
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p9_closed_loop as CL  # noqa: E402
from p9_closed_loop import E, F, L, T, PR  # noqa: E402

DT = 0.1


def visible(scenario, ob, k, sim, sensor, yaw, limits):
    """Within 15 m, inside the lidar's angles, and the nearest surface toward it is its own."""
    p, _ = E.state(ob, [sim])
    d = p[0] - sensor
    rng = float(np.hypot(*d))
    bearing = math.atan2(d[1], d[0])
    off = (bearing - yaw + math.pi) % (2 * math.pi) - math.pi
    if rng > 15.0 or abs(off) > limits["lidar_half_angle_rad"]:
        return False
    hit = L.cast(sensor, np.array([bearing]), scenario, sim, L.LIDAR["range_max"])[0]
    return hit > rng - ob["radius"] - 0.05


def run(scenario, seed=7):
    params = PR.load()
    p4 = json.loads(CL.P4_CONFIG.read_text())
    impl, limits = params["impl"], params["contract"]["blind_zones"]
    grid = F.FusionGrid.around((0.0, 0.0), p4["geofence"], p4["perception"]["grid_margin_m"], impl)
    tracker, rng = T.Tracker(params), np.random.default_rng(seed)
    t_ts = scenario["transit_start_s"]
    rows, latency, since = [], [], {}
    for sim in np.round(np.arange(t_ts - 36.0, t_ts + 45.0, DT), 6):
        v = np.array([max(0.0, 0.2 * (sim - t_ts)), 0.0])
        yaw = math.radians(10.0) * (sim - (t_ts - 36.0)) if sim < t_ts else 0.0
        yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        ranges, amin, astep = L.lidar_scan(scenario, sim, v, yaw, rng)
        ends, hits, _, _ = F.lidar_rays(ranges, amin, astep, v, yaw, L.LIDAR["range_min"], L.LIDAR["range_max"],
                                        impl["fusion"]["free_cap_m"])
        grid.integrate(v, ends, hits, sim)
        tracks = [t for t in tracker.update(sim, ends[hits], v, yaw, lambda p: grid.static_points(p, sim))
                  if t["status"] == "CONFIRMED"]
        for k, ob in enumerate(scenario["obstacles"]):
            if not visible(scenario, ob, k, sim, v, yaw, limits):
                since.pop(k, None)
                continue
            p, vel = E.state(ob, [sim])
            near = [t for t in tracks if math.dist(t["position"], p[0]) <= 1.0]
            if near:
                tr = min(near, key=lambda t: math.dist(t["position"], p[0]))
                accel = np.hypot(*E.accel(ob, np.arange(sim - 2.0, sim + 1e-9, 0.1)).T).max()
                rows.append((math.dist(tr["position"], p[0]), math.dist(tr["velocity"], vel[0]),
                             abs(tr["radius"] - ob["radius"]), accel < 1e-9))
            if np.hypot(*vel[0]) >= 0.05:
                if k not in since:
                    since[k] = [sim, False]
                if near and not since[k][1]:
                    since[k][1] = True
                    latency.append(float(sim - since[k][0]))
    return {"id": scenario["id"], "family": scenario["family"], "rows": rows, "latency": latency}


def stats(rows, latency):
    def p95(a):
        return round(float(np.percentile(a, 95)), 4) if len(a) else None
    a = np.array([r[:3] for r in rows]).reshape(-1, 3)
    steady = np.array([r[3] for r in rows], dtype=bool)
    out = {"samples": len(rows), "latency_p95_s": p95(latency), "latency_max_s": max(latency, default=None),
           "acquisitions": len(latency)}
    for name, m in (("all", np.ones(len(a), dtype=bool)), ("steady", steady)):
        out[name] = {"position_p95_m": p95(a[m, 0]), "velocity_p95_m_s": p95(a[m, 1]), "radius_p95_m": p95(a[m, 2])}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--scenarios", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    scen = [s for s in json.loads(args.scenarios.read_text())["scenarios"] if s["obstacles"]]
    with Pool(args.jobs) as pool:
        res = pool.map(run, scen, chunksize=1)
    out = {"limits": PR.load()["contract"]["tracking_requirement"], "by_family": {}}
    for f in sorted({r["family"] for r in res}) + ["ALL"]:
        sel = [r for r in res if f in (r["family"], "ALL")]
        out["by_family"][f] = stats([x for r in sel for x in r["rows"]], [x for r in sel for x in r["latency"]])
        print(f, json.dumps(out["by_family"][f]))
    if args.out:
        args.out.write_text(json.dumps(out, indent=1) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
