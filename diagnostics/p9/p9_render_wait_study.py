"""Render-wait study (findings F-V2-10 and F-V2-11, option Z1): where the r7 V2 flights (candidate `7bcd4783`, V2
record r7) lost their real-time factor. They ran at RTF 0.919-0.943, under V2-7's 0.95, although the host-speed index
was the fastest of any V2 sequence and every process used less CPU per simulated second. Offline and read-only.

**What it measures,** per flight of six V2 sequences (r1 `e2d28887`, r2 `2937b0da`, r4 `7e51333e`, r5 `c6a8964c`,
r6 `ab38d1e6`, r7 `7bcd4783`), over 60-140 s simulated:
* **Gazebo's steps.** The P2 controller serializes every `/clock` message (`cdr_serialize:/clock` in
  `timing-trace.jsonl`), one per 4 ms physics step. The wall time between consecutive records is a step's duration
  as delivered; delivery jitter moves time between neighbouring steps but not out of the sum.
* **The lidar's render steps.** Each scan in `p9/lidar-scans.jsonl` is stamped with the step it was rendered for
  (30 Hz: every 8 or 9 steps). The *render-wait step* is the step right after a scan's step. The study splits the
  window's wall time into render-wait steps and all other steps, and reports each one's mean, the render-wait steps'
  excess over 4 ms per simulated second, and their share of all the window's excess.
* **The scan latency:** a scan's receipt by the lidar recorder minus the controller's receipt of its step's clock
  (both monotonic): render, publication and delivery.
* **Context:** the host-speed index (the median `cdr_serialize:/clock` duration, as in the RTF studies), Gazebo's CPU
  in cores per wall second (`resources.jsonl`), and the guest's monotonic clock against real time between consecutive
  runs of a sequence (each run's `summary.json` pairs `started_unix_ns` with `startup.origin_monotonic_ns`).
* **F-V2-11:** r7 V2-D3's slowest perception frame (acquired 150.616 s simulated) with its neighbours in
  `p4/local_map.jsonl`: wall and thread CPU time, involuntary switches, and the frame's size (counts, tracks, grid).

It is not part of any candidate. It changes no run, no frozen file and no accepted record, and it sets or relaxes no
threshold. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_render_wait_study.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import bisect
import json
import os
from pathlib import Path
import statistics
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import p9_rtf_study as RS  # noqa: E402  (the first RTF study: digest, jsonl and the index operation, unchanged)

REPO = RS.REPO
CONTRACT = "p9-render-wait-study-v1"
OUT = "docs/evidence/v3_sim_p9_render_wait_study.json"
SEQUENCES = {"r1": "e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b",
             "r2": "2937b0da343d279e14a4e7c9148052e50992258aae3c5159eb01c8fee54ac6ee",
             "r4": "7e51333ee61fdd3089e3da2ba83f181d9a32aedea8e87ce5573aa2c24b59ffa8",
             "r5": "c6a8964c05929572a33bdf672ea05ab9272b4bd21003816643755f10a075d6eb",
             "r6": "ab38d1e6b83d096a7ec5019a49f69c2c245dc13ffc6862401f040d279ec451ba",
             "r7": "7bcd47835ce1186dbe6f3ac945c313ae92c920070dde76ab75dfa836b764eecc"}
WINDOW = (60.0, 140.0)
STEP_S = 0.004
LONG_S = 0.005
FRAME = ("r7", "V2-D3", 150.616)
FILES = ("timing-trace.jsonl", "p9/lidar-scans.jsonl", "resources.jsonl", "summary.json")


def step_of(sim_s):
    return int(round(sim_s / STEP_S))


def clock_steps(run, lo=WINDOW[0], hi=WINDOW[1]):
    """{step: the controller's monotonic receipt (s)} for the clock records inside [lo, hi) simulated."""
    out = {}
    with open(Path(run) / "timing-trace.jsonl") as stream:
        for line in stream:
            if RS.INDEX_OPERATION not in line:
                continue
            r = json.loads(line)
            if r["operation"] == RS.INDEX_OPERATION and lo <= r["sim_s"] < hi:
                out[step_of(r["sim_s"])] = r["start_wall_s"]
    return out


def index_us(run, lo=WINDOW[0], hi=WINDOW[1]):
    values = []
    with open(Path(run) / "timing-trace.jsonl") as stream:
        for line in stream:
            if RS.INDEX_OPERATION in line:
                r = json.loads(line)
                if r["operation"] == RS.INDEX_OPERATION and lo <= r["sim_s"] < hi:
                    values.append(1e6 * r["duration_wall_s"])
    return round(statistics.median(values), 2) if values else None


def scan_steps(run):
    """{step: the lidar recorder's monotonic receipt (s)} for every scan."""
    out = {}
    for r in RS.jsonl(Path(run) / "p9/lidar-scans.jsonl"):
        out[step_of(r["stamp_ns"] / 1e9)] = r["receipt_monotonic_ns"] / 1e9
    return out


def split(clock, scans):
    """(render-wait step durations, other step durations): one-step intervals; a render-wait step is the step right
    after a scan's step."""
    marks = sorted(scans)
    wait, other = [], []
    for k in sorted(clock):
        if k - 1 not in clock:
            continue
        d = clock[k] - clock[k - 1]
        i = bisect.bisect_right(marks, k) - 1
        (wait if i >= 0 and k - marks[i] == 1 else other).append(d)
    return wait, other


def quantile(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * len(values)))]


def gazebo_cores(run, clock):
    """Gazebo's CPU in cores per wall second between the first and last resource samples inside the clock window."""
    lo, hi = min(clock.values()), max(clock.values())
    inside = [r for r in RS.jsonl(Path(run) / "resources.jsonl") if lo <= r["monotonic_s"] <= hi and "gazebo" in r["processes"]]
    if len(inside) < 2:
        return None
    a, b = inside[0], inside[-1]
    return round((b["processes"]["gazebo"]["cpu_s"] - a["processes"]["gazebo"]["cpu_s"]) / (b["monotonic_s"] - a["monotonic_s"]), 3)


def snapshot(run):
    return {rel: ((Path(run) / rel).stat().st_size, (Path(run) / rel).stat().st_mtime_ns) for rel in FILES}


def measure(run, item, sequence):
    run = Path(run)
    before = snapshot(run)
    clock, scans = clock_steps(run), scan_steps(run)
    wait, other = split(clock, scans)
    ks = sorted(clock)
    sim = (ks[-1] - ks[0]) * STEP_S
    wall = clock[ks[-1]] - clock[ks[0]]
    excess_wait = sum(max(0.0, d - STEP_S) for d in wait)
    excess_all = excess_wait + sum(max(0.0, d - STEP_S) for d in other)
    latency = [rec - clock[k] for k, rec in scans.items() if k in clock]
    summary = json.loads((run / "summary.json").read_text())
    out = {"run": run.name, "item": item, "sequence": sequence,
           "rtf_window": round(sim / wall, 4), "steps": len(wait) + len(other),
           "render_wait": {"steps": len(wait), "mean_ms": round(1e3 * statistics.mean(wait), 3),
                           "median_ms": round(1e3 * statistics.median(wait), 3), "p90_ms": round(1e3 * quantile(wait, 0.9), 3),
                           "long_share": round(sum(d > LONG_S for d in wait) / len(wait), 4),
                           "excess_ms_per_sim_s": round(1e3 * excess_wait / sim, 2),
                           "share_of_positive_excess": round(excess_wait / excess_all, 4) if excess_all else None},
           "other_steps": {"steps": len(other), "mean_ms": round(1e3 * statistics.mean(other), 4),
                           "long_share": round(sum(d > LONG_S for d in other) / len(other), 4)},
           "scan_latency_ms": {"median": round(1e3 * statistics.median(latency), 2), "p90": round(1e3 * quantile(latency, 0.9), 2)}
           if latency else None,
           "index_us": index_us(run), "gazebo_cores": gazebo_cores(run, clock),
           "clock_pair": {"started_unix_ns": summary["started_unix_ns"],
                          "origin_monotonic_ns": summary["startup"]["origin_monotonic_ns"]},
           "files_sha256": {rel: RS.digest(run / rel) for rel in FILES}}
    out["unchanged"] = snapshot(run) == before
    return out


def clock_ratios(flights):
    """Real time over monotonic time between consecutive runs of a sequence (same VM boot: monotonic increasing and
    under an hour apart)."""
    out = []
    for a, b in zip(flights, flights[1:]):
        if a["sequence"] != b["sequence"]:
            continue
        du = (b["clock_pair"]["started_unix_ns"] - a["clock_pair"]["started_unix_ns"]) / 1e9
        dm = (b["clock_pair"]["origin_monotonic_ns"] - a["clock_pair"]["origin_monotonic_ns"]) / 1e9
        if dm > 0 and du < 3600:
            out.append({"sequence": a["sequence"], "from": a["item"], "to": b["item"], "ratio": round(du / dm, 4)})
    return out


def frame(run, acquisition_sim_s, around=2):
    rows = [r for r in RS.jsonl(Path(run) / "p4/local_map.jsonl") if r.get("compute_wall_s") is not None]
    i = next(k for k, r in enumerate(rows) if abs((r.get("acquisition_sim_s") or -1) - acquisition_sim_s) < 1e-6)
    out = []
    for r in rows[max(0, i - around):i + around + 1]:
        grid = r.get("grid") or {}
        out.append({"observation_id": r.get("observation_id"), "acquisition_sim_s": r.get("acquisition_sim_s"),
                    "compute_wall_s": round(r["compute_wall_s"], 5), "compute_thread_cpu_s": round(r["compute_thread_cpu_s"], 5),
                    "involuntary_context_switches": r.get("involuntary_context_switches"), "counts": r.get("counts"),
                    "tracks": len(r.get("tracks") or []), "grid_nx_ny": [grid.get("nx"), grid.get("ny")]})
    others = sorted((r["compute_wall_s"] for k, r in enumerate(rows) if k != i), reverse=True)
    return {"frames": out, "flight_frames": len(rows), "next_largest_compute_wall_s": round(others[0], 5) if others else None}


def summarise(flights):
    by = {}
    for s in sorted({f["sequence"] for f in flights}, key=list(SEQUENCES).index):
        fs = [f for f in flights if f["sequence"] == s]
        by[s] = {"flights": len(fs),
                 "rtf_window_median": RS.stats([f["rtf_window"] for f in fs]),
                 "render_wait_mean_ms_median": RS.stats([f["render_wait"]["mean_ms"] for f in fs]),
                 "render_wait_long_share_median": RS.stats([f["render_wait"]["long_share"] for f in fs]),
                 "render_wait_excess_ms_per_sim_s_median": RS.stats([f["render_wait"]["excess_ms_per_sim_s"] for f in fs]),
                 "render_wait_share_of_positive_excess_median": RS.stats([f["render_wait"]["share_of_positive_excess"] for f in fs]),
                 "other_steps_mean_ms_median": RS.stats([f["other_steps"]["mean_ms"] for f in fs]),
                 "scan_latency_p90_ms_median": RS.stats([f["scan_latency_ms"]["p90"] for f in fs if f["scan_latency_ms"]]),
                 "index_us_median": RS.stats([f["index_us"] for f in fs if f["index_us"] is not None]),
                 "gazebo_cores_median": RS.stats([f["gazebo_cores"] for f in fs if f["gazebo_cores"] is not None])}
    pts = [(f["render_wait"]["excess_ms_per_sim_s"], f["rtf_window"]) for f in flights]
    line = RS.fit(pts)
    ratios = clock_ratios(flights)
    return {"by_sequence": by,
            "rtf_on_render_wait_excess": None if line is None else {"intercept": round(line[0], 4),
                                                                   "slope_per_ms": round(line[1], 6), "r": round(line[2], 3),
                                                                   "flights": len(pts)},
            "clock_ratio_by_sequence": {s: [r["ratio"] for r in ratios if r["sequence"] == s] for s in by},
            "files_unchanged": all(f["unchanged"] for f in flights)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The render-wait study is written once; %s exists" % args.out)
    flights, results, frame_run = [], {}, None
    for sequence, sha in SEQUENCES.items():
        path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % sha)
        result = json.loads(path.read_text())
        if result.get("manifest_sha256") != sha:
            raise SystemExit("The V2 result is not of candidate %s" % sha[:8])
        results[sequence] = {"candidate_manifest_sha256": sha, "path": str(path), "sha256": RS.digest(path)}
        for f in result["flights"]:
            flights.append(measure(Path(f["run"]), f["layout"], sequence))
            if (sequence, f["layout"]) == FRAME[:2]:
                frame_run = Path(f["run"])
    doc = {"contract": CONTRACT, "tool_sha256": RS.digest(__file__), "first_study_tool_sha256": RS.digest(RS.__file__),
           "window_sim_s": list(WINDOW), "step_s": STEP_S, "long_step_s": LONG_S, "v2_results": results,
           "flights": flights, "summary": summarise(flights),
           "f_v2_11_frame": None if frame_run is None else dict(frame(frame_run, FRAME[2]), run=frame_run.name)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps({"summary": doc["summary"], "f_v2_11_frame": doc["f_v2_11_frame"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
