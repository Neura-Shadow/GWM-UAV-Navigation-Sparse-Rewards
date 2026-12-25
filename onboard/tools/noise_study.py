"""The accepted perception and navigation with the noise of real sensors, offline (P10-M3A, scope amendment §3).

  noise_study.py recorded RUN_DIR [RUN_DIR ...] --out FILE [--jobs 12]
  noise_study.py closed-loop SCENARIOS.json --out FILE [--count 60] [--jobs 18]

**recorded:** recorded flights again, with noise added to every depth image and lidar scan. The new tracks are judged against the
simulator's truth by P9's own evaluation, with P9's limits. For a flight with static boxes that evaluation does not apply
(it ignores that a box can hide an obstacle), so only the other numbers are given.
**closed-loop:** P9's offline closed loop with the same noise on its simulated sensors. There the vehicle reacts.

The vehicle in a recording does not react, and the real sensors have more faults than these (reflections, missing
returns, sunlight). The study shows which way things go. It does not replace a test with real sensors.

| Case | Lidar | Depth camera |
|---|---|---|
| none | the recording as it is | as it is |
| random | 10 mm up to 10 m, 30 mm beyond, for each beam | 2 % up to 3 m, 4 % up to 6 m, 6 % beyond, for each block of 8 x 8 pixels |
| random, far | random, and everything 30 mm (beyond 10 m: 50 mm) too far | random, and everything too far by the same percentage |
| random, near | the same, too near | the same, too near |
| lidar only, camera only | one sensor with "random", the other as it is | |
| lidar 3, 5, 15, 20 mm | "lidar only" with 0.3, 0.5, 1.5 and 2 times both sizes, to find where a problem begins | as it is |

Sizes: Hokuyo UTM-30LX-EW specification (repeated accuracy, accuracy); Luxonis, "Depth accuracy", 480P with 75 mm baseline (the
OAK-D Lite, the camera that the simulated one copies). Luxonis gives one error for the whole distance, not its random and its
constant part. Using the full size for both is on the safe side.
"""
import argparse
from functools import partial
import json
import math
from multiprocessing import Pool
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

REPO = Path(__file__).resolve().parents[2]
P9 = REPO / "simulation/px4_gazebo_p9"
CASES = {"none": None, "random": (1, 1, 0), "random, far": (1, 1, 1), "random, near": (1, 1, -1), "lidar only": (1, 0, 0),
         "camera only": (0, 1, 0), "lidar 3 mm": (0.3, 0, 0), "lidar 5 mm": (0.5, 0, 0), "lidar 15 mm": (1.5, 0, 0),
         "lidar 20 mm": (2, 0, 0)}  # times the lidar's size, times the camera's size, constant part
BLOCK = 8
SLOW_M_S, MATCH_M = (0.05, 0.15), 1.0


class Noise:
    def __init__(self, case, seed=1):
        (self.lidar_size, self.depth_size, self.constant), self.rng = CASES[case], np.random.default_rng(seed)

    def lidar(self, r):
        near = r <= 10.0
        out = r + self.lidar_size * self.rng.normal(0.0, 1.0, r.shape) * np.where(near, 0.010, 0.030) \
            + self.constant * np.where(near, 0.030, 0.050)
        return np.where(np.isfinite(r), np.maximum(out, 0.0), r)

    def depth(self, d, block=BLOCK):
        share = np.where(d < 3.0, 0.02, np.where(d < 6.0, 0.04, 0.06))
        if d.ndim == 2:
            rows, columns = (-(-n // block) for n in d.shape)
            unit = np.repeat(np.repeat(self.rng.normal(0.0, 1.0, (rows, columns)), block, 0), block, 1)[:d.shape[0], :d.shape[1]]
        else:
            unit = self.rng.normal(0.0, 1.0, d.shape)
        with np.errstate(invalid="ignore"):
            return np.where(np.isfinite(d), np.maximum(d * (1 + share * (self.depth_size * unit + self.constant)), 0.0), d)

    def __call__(self, kind, distances):
        return getattr(self, kind)(distances)


def slow_obstacles(outputs, truth, obstacles, velocity):
    """How long an obstacle that really moves at about 0.1 m/s is reported as standing still."""
    still, total, run, longest, last = 0, 0, 0.0, 0.0, None
    for tau, tracks in outputs:
        for ob in obstacles:
            if not SLOW_M_S[0] <= float(np.hypot(*velocity(ob, tau))) <= SLOW_M_S[1]:
                continue
            centre = truth.obstacle(ob["id"], tau)
            near = [t for t in tracks if t["status"] == "CONFIRMED" and math.dist(t["position"], centre) <= MATCH_M]
            if not near:
                continue
            speed = math.hypot(*min(near, key=lambda t: math.dist(t["position"], centre))["velocity"])
            total += 1
            still += speed == 0.0
            run = run + (tau - last if last is not None and tau - last < 0.3 else 0.0) if speed == 0.0 else 0.0
            longest, last = max(longest, run), tau
    return {"tracker_outputs": total, "reported_as_standing": still, "longest_s": longest}


def recorded(job):
    run, case = job
    sys.path[:0] = [str(REPO / "onboard"), str(P9 / "analysis"), str(P9 / "validation"), str(P9 / "scripts"), str(P9 / "v1")]
    import gwm_onboard  # noqa: F401
    from gwm_onboard import config, replay
    import p9_report as report
    import p9_v2_evaluate as V2
    flight, settings = replay.Flight(run), config.load(replay.REPLAY_CONFIG, "replay")
    texts, same = replay.replay_maps(flight, settings, alter=None if case == "none" else Noise(case))
    maps = [json.loads(t) for t in texts.values()]
    item = json.loads((run / "summary.json").read_text())["p9"]["item"]
    offset = json.loads((run / "p9-evaluation.json").read_text())["safety"]["local_to_world_offset_m"]
    scenario = V2.scenario_by_id(item)
    obstacles, truth = scenario["obstacles"], V2.Truth(run, scenario["obstacles"])
    out = {"run": run.name, "scenario": item, "case": case, "maps": len(maps), "identical_to_the_recording": same["different"] == 0,
           "usable": sum(m["usable"] for m in maps), "confirmed_tracks": len({t["id"] for m in maps for t in m.get("tracks", [])
                                                                             if t["status"] == "CONFIRMED"}), "obstacles": len(obstacles)}
    if obstacles and not scenario["boxes"]:
        # P9 judged the time of the navigation: before it, the vehicle takes off and its position estimate is still settling.
        times = [t for t, _ in V2.tracker_outputs(V2.decisions_of(run))]
        during = [m for m in maps if times[0] <= ((m.get("lidar_health") or {}).get("sim_s") or 0.0) <= times[-1]]
        out["tracking"] = V2.tracking(run, obstacles, truth, during, V2.contract_params())
        whole = V2.tracking(run, obstacles, truth, maps, V2.contract_params())
        out["whole_recording"] = {k: whole[k] for k in ("intervals", "missed_intervals", "confirmation_max_s")}
    out["slow"] = slow_obstacles(V2.tracker_outputs(maps), truth, obstacles, lambda ob, t: V2.E.state(ob, [t])[1][0])
    with tempfile.TemporaryDirectory() as tmp:  # P9's measure of phantom cells reads a run directory
        (Path(tmp) / "p4").mkdir()
        (Path(tmp) / "p9").symlink_to(run / "p9")
        (Path(tmp) / "p4/local_map.jsonl").write_text("\n".join(texts.values()) + "\n")
        view = report.phantom_view([report.phantom(Path(tmp), scenario, offset)])
    out["phantom"] = {k: view[k] for k in ("phantom_cells", "phantom_cells_inside_the_fence", "persistence_s",
                                           "cells_before_any_obstacle_came_near")}
    return out


def closed_loop(case, scenario):
    """One scenario in P9's closed loop. Its sensors are replaced here, in memory; its file is not changed."""
    sys.path[:0] = [str(P9 / "v1")]
    import p9_closed_loop as loop
    sensors = loop.L
    if not hasattr(sensors, "_plain"):
        sensors._plain = (sensors.lidar_scan, sensors.depth_fan)
    scan, fan = sensors._plain
    noise = None if case == "none" else Noise(case, seed=int(scenario["sha256"][:8], 16))

    def lidar_scan(*args):
        ranges, first, step = scan(*args)
        return (noise.lidar(ranges) if noise else ranges), first, step

    def depth_fan(*args):
        angles, ranges = fan(*args)
        return angles, (noise.depth(ranges) if noise else ranges)
    sensors.lidar_scan, sensors.depth_fan = lidar_scan, depth_fan
    row = loop.run(scenario, loop.S9.safety.flight_terms(loop.PR.load()))
    states = [t for t in row["transitions"]]
    return {"id": scenario["id"], "case": case, **{k: row[k] for k in (
        "success", "abort", "transit_s", "min_static_clearance_m", "min_dynamic_clearance_m", "sidesteps", "no_safe_action", "n5_wait_s",
        "clearance_below_0_20")}, "returns_to_normal": sum(t["from"] == "YIELD" and t["to"] == "NORMAL" for t in states)}


def compare(rows):
    out = {}
    for case in dict.fromkeys(x["case"] for x in rows):
        r = [x for x in rows if x["case"] == case]
        times = sorted(x["transit_s"] for x in r if x["success"])
        out[case] = {"scenarios": len(r), "goal": sum(x["success"] for x in r), "aborts": sorted(x["abort"] for x in r if x["abort"]),
                     "smallest_clearance_m": min(min(x["min_static_clearance_m"], x["min_dynamic_clearance_m"]) for x in r),
                     "closer_than_0_20_m": sum(x["clearance_below_0_20"] for x in r), "with_sidestep": sum(x["sidesteps"] > 0 for x in r),
                     "with_no_safe_action": sum(x["no_safe_action"] > 0 for x in r), "transit_median_s": times[len(times) // 2],
                     "returns_to_normal": sum(x["returns_to_normal"] for x in r),
                     "returns_to_normal_max": max(x["returns_to_normal"] for x in r)}
    return out


def spread(items, count):
    """That many items, evenly from the first to the last. The scenarios are sorted by family, so this takes every family."""
    count = min(count, len(items))
    return [items[i * len(items) // count] for i in range(count)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("part", choices=("recorded", "closed-loop"))
    parser.add_argument("inputs", nargs="+", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--count", type=int, default=60)
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    args = parser.parse_args(argv)
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    with Pool(args.jobs, maxtasksperchild=1) as pool:
        if args.part == "recorded":
            rows = []
            for r in pool.imap(recorded, [(run, case) for run in args.inputs for case in args.cases], chunksize=1):
                rows.append(r)
                t = r.get("tracking")
                print(r["scenario"], r["case"], "same" if r["identical_to_the_recording"] else "", "tracks %d/%d" % (
                        r["confirmed_tracks"], r["obstacles"]), t and (t["met"], t["confirmation_max_s"], t["missed_intervals"], t["all"],
                                                                   r["whole_recording"]["missed_intervals"]), r["slow"],
                      r["phantom"]["phantom_cells"], r["phantom"]["persistence_s"], flush=True)
            result = {"rows": rows}
        else:
            scenarios = [s for f in args.inputs for s in json.loads(f.read_text())["scenarios"] if "-D3-turn-" not in s["id"]]
            scenarios = spread(scenarios, args.count)
            rows = [r for case in args.cases for r in pool.imap(partial(closed_loop, case), scenarios, chunksize=1)]
            result = {"summary": compare(rows), "rows": rows}
            print(json.dumps(result["summary"], indent=1))
    args.out.write_text(json.dumps(result, indent=1, default=str) + "\n")


if __name__ == "__main__":
    main()
