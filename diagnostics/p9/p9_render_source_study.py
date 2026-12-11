"""Render-source study (finding F-V2-10, after option Q1 was chosen): which render makes Gazebo wait, and on which
renderer. Offline and read-only.

The render-wait study (`p9_render_wait_study.py`, record `ec50f097…`, V2 design §32) found the V2 flights' RTF lost
in the step right after each lidar scan's step. This study checks two things that study assumed:
* **Which sensors render on those steps.** The vehicle carries the OakD-Lite depth camera (640 × 480, 30 Hz, bridged
  to ROS since P3) and, since P9, the 2-D lidar (`gpu_lidar`, 1080 samples, 30 Hz). For every V2 flight the study
  compares the steps of the depth frames (`source/depth-headers.jsonl`, P3's native source probe) with the lidar
  scans' steps (`p9/lidar-scans.jsonl`).
* **Whether the depth camera alone makes Gazebo wait.** The retained depth-only flights of P6 (accepted blocks
  A, B, C, S), P7-E and P8 rendered the same depth camera on the same renderer, with no lidar. For them and for the V2
  flights, over 20-100 s simulated, the study splits Gazebo's steps (the P2 controller's `cdr_serialize:/clock`
  records) into the step right after each depth frame's step (the *render-wait step*) and all other steps, with the
  render-wait study's functions, unchanged.
* **The renderer** each flight recorded (`summary.json`: `renderer.strings`, `renderer.software`).

It is not part of any candidate. It changes no run, no frozen file and no accepted record, and it sets or relaxes no
threshold. Timing traces are large: they are checked unchanged by size and modification time, and the smaller files
are hashed. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_render_source_study.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import json
import os
from pathlib import Path
import re
import statistics
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import p9_rtf_study as RS  # noqa: E402  (digest, jsonl, stats, unchanged)
import p9_render_wait_study as RW  # noqa: E402  (clock_steps, split, step_of, quantile, SEQUENCES, unchanged)

REPO = RS.REPO
CONTRACT = "p9-render-source-study-v1"
OUT = "docs/evidence/v3_sim_p9_render_source_study.json"
WINDOW = (20.0, 100.0)
MIN_WINDOW_STEPS = 250 * 40
DEPTH_ONLY = (("P6", r"Z-p6-[ABCS]-"), ("P7-E", r"Z-p7e-p[45]-p7c-"), ("P8", r"Z-p8-p8_"))
HASHED = ("source/depth-headers.jsonl", "summary.json")


def depth_steps(run):
    return {RW.step_of(r["stamp_ns"] / 1e9) for r in RS.jsonl(Path(run) / "source/depth-headers.jsonl")}


def lidar_steps(run):
    return {RW.step_of(r["stamp_ns"] / 1e9) for r in RS.jsonl(Path(run) / "p9/lidar-scans.jsonl")}


def trace_state(run):
    st = (Path(run) / "timing-trace.jsonl").stat()
    return st.st_size, st.st_mtime_ns


def measure(run, group, lidar=False):
    """One flight over WINDOW, or None when it has under 40 s of clock records there."""
    run = Path(run)
    before = trace_state(run)
    clock = RW.clock_steps(run, *WINDOW)
    if len(clock) < MIN_WINDOW_STEPS:
        return None
    depth = depth_steps(run)
    wait, other = RW.split(clock, dict.fromkeys(depth))
    ks = sorted(clock)
    sim, wall = (ks[-1] - ks[0]) * RW.STEP_S, clock[ks[-1]] - clock[ks[0]]
    summary = json.loads((run / "summary.json").read_text())
    renderer = summary.get("renderer") or {}
    out = {"run": run.name, "group": group, "rtf_window": round(sim / wall, 4),
           "render_wait": {"steps": len(wait), "mean_ms": round(1e3 * statistics.mean(wait), 3),
                           "long_share": round(sum(d > RW.LONG_S for d in wait) / len(wait), 4),
                           "excess_ms_per_sim_s": round(1e3 * sum(max(0.0, d - RW.STEP_S) for d in wait) / sim, 2)},
           "other_steps_mean_ms": round(1e3 * statistics.mean(other), 4),
           "renderer": {"strings": renderer.get("strings"), "software": renderer.get("software")},
           "timing_trace": {"bytes": before[0]}, "files_sha256": {rel: RS.digest(run / rel) for rel in HASHED}}
    if lidar:
        inside = {k for k in depth if WINDOW[0] * 250 <= k < WINDOW[1] * 250}
        scans = {k for k in lidar_steps(run) if WINDOW[0] * 250 <= k < WINDOW[1] * 250}
        out["lidar_vs_depth_steps"] = {"lidar": len(scans), "depth": len(inside), "same": len(scans & inside)}
        out["files_sha256"]["p9/lidar-scans.jsonl"] = RS.digest(run / "p9/lidar-scans.jsonl")
    out["unchanged"] = trace_state(run) == before
    return out


def depth_only_runs(root):
    """{group: [run]} for the retained runs whose names match a depth-only phase and that have both files."""
    found = {g: [] for g, _ in DEPTH_ONLY}
    for run in sorted((Path(root) / "runs").iterdir()):
        for group, pattern in DEPTH_ONLY:
            if re.search(pattern, run.name) and (run / "timing-trace.jsonl").is_file() \
                    and (run / "source/depth-headers.jsonl").is_file() and (run / "summary.json").is_file():
                found[group].append(run)
    return found


def summarise(flights):
    by = {}
    for group in dict.fromkeys(f["group"] for f in flights):
        fs = [f for f in flights if f["group"] == group]
        by[group] = {"flights": len(fs),
                     "rtf_window_median": RS.stats([f["rtf_window"] for f in fs]),
                     "rtf_window_min": min(f["rtf_window"] for f in fs),
                     "render_wait_mean_ms_median": RS.stats([f["render_wait"]["mean_ms"] for f in fs]),
                     "render_wait_long_share_median": RS.stats([f["render_wait"]["long_share"] for f in fs]),
                     "render_wait_excess_ms_per_sim_s_median": RS.stats([f["render_wait"]["excess_ms_per_sim_s"] for f in fs]),
                     "render_wait_excess_ms_per_sim_s_max": max(f["render_wait"]["excess_ms_per_sim_s"] for f in fs),
                     "other_steps_mean_ms_median": RS.stats([f["other_steps_mean_ms"] for f in fs]),
                     "renderers": sorted({json.dumps(f["renderer"], sort_keys=True) for f in fs})}
    pairs = [f["lidar_vs_depth_steps"] for f in flights if "lidar_vs_depth_steps" in f]
    return {"by_group": by,
            "v2_lidar_vs_depth_steps": {k: sum(p[k] for p in pairs) for k in ("lidar", "depth", "same")} if pairs else None,
            "files_unchanged": all(f["unchanged"] for f in flights)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The render-source study is written once; %s exists" % args.out)
    flights, skipped, results = [], [], {}
    for group, runs in depth_only_runs(args.root).items():
        for run in runs:
            m = measure(run, group)
            (flights.append(m) if m else skipped.append(run.name))
    for sequence, sha in RW.SEQUENCES.items():
        path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % sha)
        result = json.loads(path.read_text())
        if result.get("manifest_sha256") != sha:
            raise SystemExit("The V2 result is not of candidate %s" % sha[:8])
        results[sequence] = {"candidate_manifest_sha256": sha, "path": str(path), "sha256": RS.digest(path)}
        for f in result["flights"]:
            m = measure(Path(f["run"]), "V2 " + sequence, lidar=True)
            (flights.append(m) if m else skipped.append(Path(f["run"]).name))
    doc = {"contract": CONTRACT, "tool_sha256": RS.digest(__file__), "render_wait_tool_sha256": RS.digest(RW.__file__),
           "first_study_tool_sha256": RS.digest(RS.__file__), "window_sim_s": list(WINDOW),
           "depth_only_selection": {g: p for g, p in DEPTH_ONLY}, "v2_results": results,
           "flights": flights, "skipped_under_40_s": skipped, "summary": summarise(flights)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps({"summary": doc["summary"], "skipped_under_40_s": len(skipped)}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
