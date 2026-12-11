"""Q1′ render-wait measurement, the analysis (V2 design §34): offline and read-only, over the directory that
`p9_q1_render_probe.py run` wrote.

Per setting, inside its 120 s measurement window (the harness's monotonic marks):
* **Gazebo's steps:** the listener's receipts of the world clock, one per 4 ms step. The step right after each render
  step (a depth frame's or a lidar scan's stamp) is the *render-wait step*, as in the render-wait study (whose split
  is used unchanged); the window's RTF is simulated over wall time.
* **The sensors:** depth frames and lidar scans per simulated second, and in how many steps both rendered.
* **The GPU** (`nvidia-smi` every 100 ms): the share of samples in each power state, the graphics clock (median, 10th
  and 90th percentiles), the load and the power.
* **The host:** Gazebo's CPU in cores per wall second, and the share of CPU time stolen from the VM.
* **The renderer** Gazebo reported (`GL_RENDERER` in its `ogre2.log`), and how the setting ended.

In each D3D12 setting, and pooled over the D3D12 settings that render both sensors, 5 s windows pair the render-wait
excess with the GPU's median graphics clock. Each render-wait step is also grouped by the GPU's power state at the
nearest sample. (Both were settled after a preview of the measurement, before this record was written: pooling with
the lidar-only setting mixed in a setting with no wait, and the power state separated the steps more clearly than the
clock; V2 design §35.)

It sets or relaxes no threshold. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_q1_render_analysis.py MEASUREMENT_DIR [--out PATH]
"""
import argparse
import bisect
import json
import os
from pathlib import Path
import re
import statistics
import sys

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import p9_rtf_study as RS  # noqa: E402  (digest, jsonl, fit, unchanged)
import p9_render_wait_study as RW  # noqa: E402  (split, quantile, STEP_S, LONG_S, unchanged)
import p9_q1_render_probe as PROBE  # noqa: E402  (SETTINGS, CONTRACT)

CONTRACT = "p9-q1-render-analysis-v1"
OUT = "docs/evidence/v3_sim_p9_q1_render_measurement.json"
SUBWINDOW_S = 5.0
CLK_TCK = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100


def inside(rows, lo, hi, key="mono_ns"):
    return [r for r in rows if lo <= r[key] <= hi]


def steps_of(rows):
    out = {}
    for r in rows:
        out.setdefault(int(round(r["sim_ns"] / (RW.STEP_S * 1e9))), r["mono_ns"] / 1e9)
    return out


def step_stats(clock, renders):
    wait, other = RW.split(clock, dict.fromkeys(renders))
    ks = sorted(clock)
    if len(ks) < 2 or not wait or not other:
        return None
    sim, wall = (ks[-1] - ks[0]) * RW.STEP_S, clock[ks[-1]] - clock[ks[0]]
    excess = sum(max(0.0, d - RW.STEP_S) for d in wait)
    total = excess + sum(max(0.0, d - RW.STEP_S) for d in other)
    return {"rtf": round(sim / wall, 4), "sim_s": round(sim, 3), "wall_s": round(wall, 3),
            "render_wait": {"steps": len(wait), "mean_ms": round(1e3 * statistics.mean(wait), 3),
                            "median_ms": round(1e3 * statistics.median(wait), 3),
                            "p90_ms": round(1e3 * RW.quantile(wait, 0.9), 3),
                            "long_share": round(sum(d > RW.LONG_S for d in wait) / len(wait), 4),
                            "excess_ms_per_sim_s": round(1e3 * excess / sim, 2),
                            "share_of_positive_excess": round(excess / total, 4) if total else None},
            "other_steps": {"steps": len(other), "mean_ms": round(1e3 * statistics.mean(other), 4),
                            "long_share": round(sum(d > RW.LONG_S for d in other) / len(other), 4)}}


def gpu_stats(rows):
    if not rows:
        return None
    states = {}
    for r in rows:
        states[r["pstate"]] = states.get(r["pstate"], 0) + 1
    clocks = sorted(r["clocks.gr"] for r in rows if r["clocks.gr"] is not None)
    pick = lambda k: [r[k] for r in rows if r[k] is not None]  # noqa: E731
    return {"samples": len(rows), "pstate_share": {k: round(v / len(rows), 4) for k, v in sorted(states.items())},
            "clock_gr_mhz": {"median": statistics.median(clocks), "p10": RW.quantile(clocks, 0.1),
                             "p90": RW.quantile(clocks, 0.9)} if clocks else None,
            "utilization_median": statistics.median(pick("utilization.gpu")) if pick("utilization.gpu") else None,
            "power_w_median": statistics.median(pick("power.draw")) if pick("power.draw") else None}


def host_stats(rows):
    with_gz = [r for r in rows if r.get("gazebo")]
    out = {"samples": len(rows)}
    if len(with_gz) >= 2:
        a, b = with_gz[0], with_gz[-1]
        ticks = (b["gazebo"]["utime"] + b["gazebo"]["stime"]) - (a["gazebo"]["utime"] + a["gazebo"]["stime"])
        out["gazebo_cores"] = round(ticks / CLK_TCK / ((b["mono_ns"] - a["mono_ns"]) / 1e9), 3)
        out["gazebo_threads"] = b["gazebo"]["threads"]
    if len(rows) >= 2:
        a, b = rows[0]["cpu"], rows[-1]["cpu"]
        total = sum(b) - sum(a)
        out["steal_share"] = round((b[7] - a[7]) / total, 5) if total > 0 and len(a) > 7 else None
        out["loadavg_1min_end"] = rows[-1]["loadavg"][0]
    return out


def renderer(path):
    if not Path(path).exists():
        return None
    found = re.findall(r"GL_RENDERER = (.+)", Path(path).read_text(errors="replace"))
    return found[-1].strip() if found else None


def subwindows(clock, renders, gpu, lo, hi):
    """(render-wait excess ms per sim s, median GPU graphics clock) per 5 s of wall time."""
    out, t = [], lo
    while t + SUBWINDOW_S * 1e9 <= hi:
        part = {k: v for k, v in clock.items() if t / 1e9 <= v < t / 1e9 + SUBWINDOW_S}
        s = step_stats(part, renders)
        clocks = [r["clocks.gr"] for r in inside(gpu, t, t + SUBWINDOW_S * 1e9) if r["clocks.gr"] is not None]
        if s and clocks:
            out.append((s["render_wait"]["excess_ms_per_sim_s"], statistics.median(clocks)))
        t += SUBWINDOW_S * 1e9
    return out


def by_gpu_state(clock, renders, gpu):
    """Each render-wait step against the GPU sample nearest its end: {power state: count, mean, long share}."""
    times = [g["mono_ns"] for g in gpu]
    groups = {}
    if not times:
        return groups
    for k in sorted(clock):
        if k - 1 in clock and k - 1 in renders:
            i = bisect.bisect_left(times, clock[k] * 1e9)
            i = min(range(max(0, i - 1), min(len(times), i + 1)), key=lambda j: abs(times[j] - clock[k] * 1e9))
            groups.setdefault(gpu[i]["pstate"], []).append(clock[k] - clock[k - 1])
    return {state: {"steps": len(v), "mean_ms": round(1e3 * statistics.mean(v), 3),
                    "long_share": round(sum(d > RW.LONG_S for d in v) / len(v), 4)} for state, v in sorted(groups.items())}


def line_of(pairs):
    """The render-wait excess (ms per sim s) on the GPU's median graphics clock (MHz) over 5 s windows, or None."""
    if len(pairs) < 3 or len({c for c, _ in pairs}) < 2 or len({e for _, e in pairs}) < 2:
        return None
    line = RS.fit(pairs)
    return {"intercept": round(line[0], 3), "slope_per_mhz": round(line[1], 5), "r": round(line[2], 3),
            "windows": len(pairs)}


def analyse(folder):
    folder = Path(folder)
    meta = json.loads((folder / "meta.json").read_text())
    gpu, host = RS.jsonl(folder / "gpu.jsonl"), RS.jsonl(folder / "host.jsonl")
    settings, pairs = {}, []
    for setting in PROBE.SETTINGS:
        work = folder / setting["name"]
        if not (work / "setting.json").exists():
            settings[setting["name"]] = None
            continue
        record = json.loads((work / "setting.json").read_text())
        out = {"setting": setting, "completed": record.get("completed"), "error": record.get("error"),
               "gazebo_stop": record.get("gazebo_stop"), "left_running": record.get("left_running"),
               "renderer": renderer(work / "ogre2.log")}
        closed = work / "listener-closed.json"
        out["listener"] = json.loads(closed.read_text()) if closed.exists() else None
        if record.get("completed"):
            lo, hi = record["events"]["measure_start"], record["events"]["measure_end"]
            clock = steps_of(inside(RS.jsonl(work / "clock.jsonl"), lo, hi))
            first, last = (min(clock), max(clock)) if clock else (0, -1)
            depth, lidar = ({k for k in steps_of(RS.jsonl(work / (name + ".jsonl"))) if first <= k <= last}
                            for name in ("depth", "lidar"))
            renders = depth | lidar
            out.update(step_stats(clock, renders) or {})
            sim = out.get("sim_s") or 0
            out["sensors"] = {"depth_per_sim_s": round(len(depth) / sim, 2) if sim else None,
                              "lidar_per_sim_s": round(len(lidar) / sim, 2) if sim else None,
                              "both_steps": len(depth & lidar), "render_steps": len(renders)}
            out["gpu"] = gpu_stats(inside(gpu, lo, hi))
            out["host"] = host_stats(inside(host, lo, hi))
            out["render_wait_by_gpu_state"] = by_gpu_state(clock, renders, gpu)
            if setting["renderer"] == "d3d12":
                found = [(c, e) for e, c in subwindows(clock, renders, gpu, lo, hi)]
                out["subwindows"] = [{"excess_ms_per_sim_s": e, "clock_gr_mhz": c} for c, e in found]
                out["excess_on_gpu_clock"] = line_of(found)
                if lidar and depth:
                    pairs.extend(found)
        settings[setting["name"]] = out
    line = line_of(pairs)
    return {"contract": CONTRACT, "measurement_contract": meta.get("contract"), "measurement_dir": str(folder),
            "authorization": meta.get("authorization"), "probe_tool_sha256": meta.get("tool_sha256"),
            "d3d12_libraries_match_profile": meta.get("d3d12_libraries_match_profile"), "copies": meta.get("copies"),
            "uname": meta.get("uname"), "settings": settings,
            "d3d12_both_sensors_excess_on_gpu_clock": line,
            "files_sha256": {rel: RS.digest(folder / rel) for rel in ("meta.json", "gpu.jsonl", "host.jsonl")}}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("folder", type=Path)
    parser.add_argument("--out", type=Path, default=RS.REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The Q1′ measurement record is written once; %s exists" % args.out)
    doc = analyse(args.folder)
    doc["tool_sha256"] = RS.digest(__file__)
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    brief = {k: None if v is None else {x: v.get(x) for x in ("completed", "renderer", "rtf", "render_wait", "render_wait_by_gpu_state", "sensors", "gpu")}
             for k, v in doc["settings"].items()}
    print(json.dumps({"settings": brief, "d3d12_both_sensors_excess_on_gpu_clock": doc["d3d12_both_sensors_excess_on_gpu_clock"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
