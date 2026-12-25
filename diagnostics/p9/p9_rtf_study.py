"""RTF study (finding F-V2-4): why the V2-D5 flight ran at RTF 0.9407 (< 0.95) while D1-D4 ran at 0.970-0.978.
Offline and read-only.

**What it tests.** Two explanations:
* the stack's own cost of D5's two obstacles (more work per simulated second);
* a slower host during part of the flight (each fixed unit of work taking longer).

**Per V2 flight** (the five runs of the V2 result):
* the inherited RTF (`p3_stream_eval.native_rtf`'s rule on `source/clock.jsonl`), and the wall time lost in start-up
  stalls (clock intervals below RTF 0.5);
* per 10 s of simulation (20-220 s, past the start-up): the RTF, and a **host-speed index**. The index is the median
  wall duration of `cdr_serialize:/clock` in the P2 controller's `timing-trace.jsonl`: the same message serialized
  about 250 times a second, whose cost does not depend on the obstacles, the phase or the stack's load;
* per window (20-60, 60-140, 140-220 s): each owned process's CPU (cores, from `resources.jsonl`) and the VM's
  1-minute load average;
* when the first obstacle starts to move (the scenario's legs).

**Across flights:** a linear fit of the window RTF on the index, pooled and without D5, with each flight's residual.
It also checks that no file read changed (size and mtime).

It is not part of any candidate, changes no run, no frozen file and no accepted record, and sets or relaxes no threshold.
The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_rtf_study.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import statistics
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
P9 = REPO / "simulation/px4_gazebo_p9"
CONTRACT = "p9-rtf-study-v1"
V2_MANIFEST = "e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b"
OUT = "docs/evidence/v3_sim_p9_rtf_study.json"
INDEX_OPERATION = "cdr_serialize:/clock"
WINDOW_S, FIRST_S, LAST_S = 10.0, 20.0, 220.0
PHASES = ((20.0, 60.0), (60.0, 140.0), (140.0, 220.0))
STALL_RTF = 0.5
MIN_INDEX_SAMPLES = 50
FILES = ("source/clock.jsonl", "timing-trace.jsonl", "resources.jsonl")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def jsonl(path):
    with open(path) as stream:
        return [json.loads(line) for line in stream if line.strip()]


def stats(values):
    return None if not values else round(float(statistics.median(values)), 4)


def clock_rows(run):
    return [r for r in jsonl(Path(run) / "source/clock.jsonl") if r["sim_s"] > 0]


def native_rtf(rows):
    """The inherited rule: simulation progress over monotonic time, first to last positive sample."""
    sim = rows[-1]["sim_s"] - rows[0]["sim_s"]
    wall = (rows[-1]["receipt_monotonic_ns"] - rows[0]["receipt_monotonic_ns"]) / 1e9
    return sim / wall if wall > 0 else None


def intervals(rows):
    """[(sim_from, sim advance, wall)] between consecutive clock samples."""
    return [(a["sim_s"], b["sim_s"] - a["sim_s"], (b["receipt_monotonic_ns"] - a["receipt_monotonic_ns"]) / 1e9)
            for a, b in zip(rows, rows[1:])]


def stalls(steps):
    bad = [(s0, ds, dw) for s0, ds, dw in steps if dw > 0 and ds / dw < STALL_RTF]
    return {"count": len(bad), "lost_wall_s": round(sum(dw - ds for _, ds, dw in bad), 3),
            "largest": [{"sim_s": round(s0, 3), "sim_advance_s": round(ds, 3), "wall_s": round(dw, 3)}
                        for s0, ds, dw in sorted(bad, key=lambda x: x[1] - x[2])[:3]]}


def window_rtf(steps):
    acc = collections.defaultdict(lambda: [0.0, 0.0])
    for s0, ds, dw in steps:
        k = int(s0 // WINDOW_S)
        acc[k][0] += ds
        acc[k][1] += dw
    return {k: v[0] / v[1] for k, v in acc.items() if v[1] > 0}


def index_windows(run):
    """{window: median wall duration (us) of the index operation}, with the sample counts."""
    acc = collections.defaultdict(list)
    with open(Path(run) / "timing-trace.jsonl") as stream:
        for line in stream:
            if INDEX_OPERATION not in line:
                continue
            r = json.loads(line)
            if r["operation"] == INDEX_OPERATION:
                acc[int(r["sim_s"] // WINDOW_S)].append(1e6 * r["duration_wall_s"])
    return {k: (statistics.median(v), len(v)) for k, v in acc.items()}


def sim_at(rows):
    wall = np.array([r["receipt_monotonic_ns"] / 1e9 for r in rows])
    sim = np.array([r["sim_s"] for r in rows])
    return lambda w: float(np.interp(w, wall, sim))


def process_cpu(run, rows):
    """Per phase window: each process's CPU in cores (cpu_s per wall second) and the mean 1-minute load average."""
    to_sim = sim_at(rows)
    res = jsonl(Path(run) / "resources.jsonl")
    out = {}
    for lo, hi in PHASES:
        inside = [r for r in res if lo <= to_sim(r["monotonic_s"]) <= hi]
        if len(inside) < 2:
            out["%d-%d" % (lo, hi)] = None
            continue
        a, b = inside[0], inside[-1]
        dt = b["monotonic_s"] - a["monotonic_s"]
        cores = {n: round((b["processes"][n]["cpu_s"] - a["processes"][n]["cpu_s"]) / dt, 4)
                 for n in sorted(b["processes"]) if n in a["processes"]}
        out["%d-%d" % (lo, hi)] = {"cores": cores, "total_cores": round(sum(cores.values()), 3),
                                   "loadavg_1min": round(sum(r["loadavg"][0] for r in inside) / len(inside), 2)}
    return out


def first_motion_s(scenario):
    """When the first obstacle leaves rest: the first leg with a velocity or an acceleration."""
    starts = [lg["t0"] for ob in scenario["obstacles"] for lg in ob["legs"]
              if any(abs(v) > 0 for v in list(lg["v0"]) + list(lg["a"]))]
    return min(starts) if starts else None


def scenario_of(item):
    doc = json.loads((P9 / "configs/p9_scenarios.json").read_text())
    return next(s for s in doc["scenarios"] if s["id"] == item)


def snapshot(run):
    out = {}
    for rel in FILES:
        st = (Path(run) / rel).stat()
        out[rel] = (st.st_size, st.st_mtime_ns)
    return out


def measure(run, item):
    before = snapshot(run)
    rows = clock_rows(run)
    steps = intervals(rows)
    rtf_w, index_w = window_rtf(steps), index_windows(run)
    windows = []
    for k in sorted(rtf_w):
        sim = k * WINDOW_S
        if FIRST_S <= sim < LAST_S and k in index_w and index_w[k][1] >= MIN_INDEX_SAMPLES:
            windows.append({"sim_s": sim, "rtf": round(rtf_w[k], 4), "index_us": round(index_w[k][0], 2),
                            "index_samples": index_w[k][1]})
    out = {"run": Path(run).name, "item": item, "rtf": round(native_rtf(rows), 4), "stalls": stalls(steps),
           "first_obstacle_motion_sim_s": first_motion_s(scenario_of(item)), "windows": windows,
           "phases": process_cpu(run, rows),
           "files_sha256": {rel: digest(Path(run) / rel) for rel in FILES}}
    out["unchanged"] = snapshot(run) == before
    return out


def fit(points):
    """(intercept, slope, r) of RTF on the index, or None."""
    if len(points) < 3:
        return None
    x, y = np.array([p[0] for p in points]), np.array([p[1] for p in points])
    slope, intercept = np.polyfit(x, y, 1)
    return float(intercept), float(slope), float(np.corrcoef(x, y)[0, 1])


def residuals(flights, line):
    a, b, _ = line
    out = {}
    for f in flights:
        res = [w["rtf"] - (a + b * w["index_us"]) for w in f["windows"]]
        out[f["item"]] = round(float(np.mean(res)), 4) if res else None
    return out


def summarise(flights, slow_item="V2-D5"):
    points = [(w["index_us"], w["rtf"]) for f in flights for w in f["windows"]]
    others = [(w["index_us"], w["rtf"]) for f in flights if f["item"] != slow_item for w in f["windows"]]
    pooled, without = fit(points), fit(others)
    out = {"rtf": {f["item"]: f["rtf"] for f in flights},
           "startup_stall_lost_wall_s": {f["item"]: f["stalls"]["lost_wall_s"] for f in flights},
           "index_us_median": {f["item"]: stats([w["index_us"] for w in f["windows"]]) for f in flights},
           "pooled_fit": None if pooled is None else {"intercept": round(pooled[0], 4), "slope_per_us": round(pooled[1], 5),
                                                      "r": round(pooled[2], 3), "windows": len(points)},
           "fit_without_%s" % slow_item: None if without is None else {"intercept": round(without[0], 4),
                                                                      "slope_per_us": round(without[1], 5),
                                                                      "r": round(without[2], 3), "windows": len(others)},
           "files_unchanged": all(f["unchanged"] for f in flights)}
    if pooled:
        out["pooled_residual_mean"] = residuals(flights, pooled)
    if without:
        out["residual_mean_against_the_others"] = residuals(flights, without)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The RTF study is written once; %s exists" % args.out)
    result_path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % V2_MANIFEST)
    result = json.loads(result_path.read_text())
    if result.get("manifest_sha256") != V2_MANIFEST:
        raise SystemExit("The V2 result is not of candidate %s" % V2_MANIFEST[:8])
    flights = [measure(Path(f["run"]), f["layout"]) for f in result["flights"]]
    doc = {"contract": CONTRACT, "tool_sha256": digest(__file__), "candidate_manifest_sha256": V2_MANIFEST,
           "v2_result": {"path": str(result_path), "sha256": digest(result_path)},
           "index_operation": INDEX_OPERATION, "window_s": WINDOW_S, "range_sim_s": [FIRST_S, LAST_S],
           "flights": flights, "summary": summarise(flights)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(doc["summary"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
