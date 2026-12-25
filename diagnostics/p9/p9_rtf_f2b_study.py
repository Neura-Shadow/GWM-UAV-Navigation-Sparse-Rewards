"""RTF study 2 (finding F-V2-8): why the five F2b V2 flights (candidate `7e51333e`, V2 record r4) ran at RTF
0.914-0.945, under V2-7's 0.95, while 8 of the 10 r1 and r2 flights ran at 0.970-0.980. Offline and read-only.

**What it tests.** Two explanations:
* a cost of F2b itself: `sensor_mag_sim` in PX4, and Gazebo without its Magnetometer system;
* a slower host (each fixed unit of work taking longer).

It uses the first RTF study's functions (`p9_rtf_study.py`, F-V2-4, the V2 design §11) unchanged.
* **Per flight** of four V2 sequences (r1 `e2d28887`, r2 `2937b0da`, H1 `95ccfc54` with its one flight, and F2b
  `7e51333e`), it measures:
  * the inherited RTF and the start-up stall;
  * per 10 s of simulation, the RTF and the host-speed index (the P2 controller's median `cdr_serialize:/clock`
    time);
  * each owned process's CPU per *simulated* second over 60-140 s.
* **The line.** Window RTF is fitted on the index using r1 and r2 only: the stack before F2b. F1 changed two EKF2
  parameters, not the processes. Each flight's mean residual against that line is reported.
  * A cost of F2b would put the F2b flights below the line at the same index.
  * A slower host moves them along it.
* **CPU per simulated second**, the F2b median against the r1 and r2 median, per process. F2b could raise PX4's and
  Gazebo's, but not those of the processes it does not touch.

It is not part of any candidate. It changes no run, no frozen file and no accepted record, and it sets or relaxes no
threshold. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_rtf_f2b_study.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import json
import os
from pathlib import Path
import statistics
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import p9_rtf_study as RS  # noqa: E402  (the first RTF study, used unchanged)

REPO = RS.REPO
CONTRACT = "p9-rtf-study-f2b-v1"
OUT = "docs/evidence/v3_sim_p9_rtf_study_f2b.json"
SEQUENCES = {"r1": "e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b",
             "r2": "2937b0da343d279e14a4e7c9148052e50992258aae3c5159eb01c8fee54ac6ee",
             "H1": "95ccfc5432d61017653fcdeaa4f45972824db7dc20b8d633ed2550ec31e40d27",
             "F2b": "7e51333ee61fdd3089e3da2ba83f181d9a32aedea8e87ce5573aa2c24b59ffa8"}
BASELINE, STUDIED = ("r1", "r2"), "F2b"
PHASE = (60.0, 140.0)
F2B_TOUCHES = ("gazebo", "px4")


def cpu_per_sim_s(run, lo=PHASE[0], hi=PHASE[1]):
    """{process: CPU seconds per simulated second}, between the first and last resource samples inside [lo, hi] sim s."""
    to_sim = RS.sim_at(RS.clock_rows(run))
    inside = [r for r in RS.jsonl(Path(run) / "resources.jsonl") if lo <= to_sim(r["monotonic_s"]) <= hi]
    if len(inside) < 2:
        return None
    a, b = inside[0], inside[-1]
    ds = to_sim(b["monotonic_s"]) - to_sim(a["monotonic_s"])
    if ds <= 0:
        return None
    return {n: round((b["processes"][n]["cpu_s"] - a["processes"][n]["cpu_s"]) / ds, 5)
            for n in sorted(b["processes"]) if n in a["processes"]}


def measure(run, item, sequence):
    out = RS.measure(run, item)
    out["sequence"] = sequence
    out["cpu_per_sim_s"] = cpu_per_sim_s(run)
    return out


def _median(values):
    values = [v for v in values if v is not None]
    return None if not values else statistics.median(values)


def compare(flights, baseline=BASELINE, studied=STUDIED):
    """The baseline line, each flight against it, the index by sequence, and the CPU ratios studied / baseline."""
    base = [(w["index_us"], w["rtf"]) for f in flights if f["sequence"] in baseline for w in f["windows"]]
    a, b, r = RS.fit(base)
    per_flight, studied_res = {}, []
    for f in flights:
        res = [w["rtf"] - (a + b * w["index_us"]) for w in f["windows"]]
        if f["sequence"] == studied:
            studied_res += res
        idx = RS.stats([w["index_us"] for w in f["windows"]])
        per_flight["%s %s" % (f["sequence"], f["item"])] = {
            "run": f["run"], "rtf": f["rtf"], "index_us_median": idx, "windows": len(f["windows"]),
            "residual_mean": round(statistics.mean(res), 4) if res else None,
            "rtf_predicted_from_index": round(a + b * idx, 4) if idx is not None else None,
            "startup_stall_lost_wall_s": f["stalls"]["lost_wall_s"]}
    sequences = sorted({f["sequence"] for f in flights})
    index = {s: RS.stats([w["index_us"] for f in flights if f["sequence"] == s for w in f["windows"]]) for s in sequences}
    with_cpu = [f for f in flights if f["cpu_per_sim_s"] and f["sequence"] in tuple(baseline) + (studied,)]
    procs = sorted(set.intersection(*[set(f["cpu_per_sim_s"]) for f in with_cpu])) if with_cpu else []
    ratio = {}
    for p in procs:
        bm = _median([f["cpu_per_sim_s"][p] for f in with_cpu if f["sequence"] in baseline])
        sm = _median([f["cpu_per_sim_s"][p] for f in with_cpu if f["sequence"] == studied])
        ratio[p] = round(sm / bm, 3) if bm and sm is not None else None
    touched = [v for p, v in ratio.items() if p in F2B_TOUCHES]
    untouched = [v for p, v in ratio.items() if p not in F2B_TOUCHES]
    return {"baseline": list(baseline), "studied": studied,
            "baseline_fit": {"intercept": round(a, 4), "slope_per_us": round(b, 5), "r": round(r, 3), "windows": len(base)},
            "flights": per_flight, "index_us_median_by_sequence": index,
            "index_ratio_studied_to_baseline": round(_median([index[s] for s in [studied]]) /
                                                     _median([w["index_us"] for f in flights if f["sequence"] in baseline
                                                              for w in f["windows"]]), 3),
            "studied_residual_mean": round(statistics.mean(studied_res), 4) if studied_res else None,
            "cpu_per_sim_s_ratio": ratio,
            "cpu_ratio_median_touched_by_f2b": _median(touched), "cpu_ratio_median_untouched": _median(untouched),
            "files_unchanged": all(f["unchanged"] for f in flights)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The F2b RTF study is written once; %s exists" % args.out)
    flights, results = [], {}
    for sequence, sha in SEQUENCES.items():
        path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % sha)
        result = json.loads(path.read_text())
        if result.get("manifest_sha256") != sha:
            raise SystemExit("The V2 result is not of candidate %s" % sha[:8])
        results[sequence] = {"candidate_manifest_sha256": sha, "path": str(path), "sha256": RS.digest(path)}
        flights += [measure(Path(f["run"]), f["layout"], sequence) for f in result["flights"]]
    doc = {"contract": CONTRACT, "tool_sha256": RS.digest(__file__), "first_study_tool_sha256": RS.digest(RS.__file__),
           "index_operation": RS.INDEX_OPERATION, "window_s": RS.WINDOW_S, "range_sim_s": [RS.FIRST_S, RS.LAST_S],
           "cpu_phase_sim_s": list(PHASE), "v2_results": results, "flights": flights, "summary": compare(flights)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(doc["summary"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
