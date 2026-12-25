"""Observation-gap study (F-V2-9, the V2 design §25): why the frozen P2 controller aborted on `observation_gap` in
V2-D1 and V2-D2 of V2 record r5, and how often a controller stall has done this before. Offline and read-only.

**What it reads**
* The controller's timing trace, `timing-trace.jsonl`, in every run directory under `runs/` that still has one. The
  controller node (P2, and P4, P5, P8 and P9, which reuse its timing helpers) writes one span per callback and per
  nested operation, with its wall-clock start and duration. A span of at least `SPAN_FLOOR_S` is kept. Overlapping
  kept spans are one **stall**: the controller's single-threaded executor ran nothing else for that long.
* `controller-result.json`: the controller's own failure, if any.
* For the runs of record r5, every run whose controller failed on `observation_gap`, and every run with a stall of
  at least `REPORT_S`:
  * the abort event (`ros-events.jsonl`);
  * the control ticks around it (`mission_tick` spans): the PX4 sample each tick selected, so the jump that the
    P2 rule (`max_sample_gap_sim_s`) saw;
  * across the stall before it: the ROS time and the PX4 time of `vehicle_local_position`, from the subscription
    spans;
  * the other processes that write a record per received message (`WRITERS`): their largest receipt gap that
    overlaps the stall, and when it started and ended relative to the stall's start. A writer whose gap covers at
    least 80 % of the stall and ends within 50 ms of its end was blocked with the controller (`writers_blocked`);
  * the resource sampler's interval and load average around the stall (`resources.jsonl`).

**What a stall means here.** The P2 rule compares the PX4 timestamps of the samples that consecutive control ticks
select. During a stall nothing is received, and nothing is ticked. Afterwards the queued messages drain within a few
milliseconds, so the next tick selects a sample as late as the stall was long. A stall longer than the limit (in
simulated time) therefore ends in `observation_gap` (P6 M3 had predicted this "most likely undetected"; it was never
flown, X-F5.02).

It is not part of any candidate. It changes no run, no frozen file and no accepted record, and it sets or relaxes no
threshold. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_observation_gap_study.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import re
import sys

REPO = Path(__file__).resolve().parents[2]
CONTRACT = "p9-observation-gap-study-v1"
OUT = "docs/evidence/v3_sim_p9_observation_gap_study.json"
RECORD_R5 = "docs/evidence/v3_sim_p9_v2_record_r5.json"
P2_CONTROL = "simulation/px4_gazebo/configs/p2_control.yaml"
SPAN_FLOOR_S = 0.05
REPORT_S = 0.2  # stalls listed one by one in the census (the P2 limit, 0.2 s simulated, read as wall time)
DURATION = re.compile(r'"duration_wall_s":\s*([0-9.eE+-]+)')
RUN_NAME = re.compile(r"^\d{8}T\d{6}Z-([a-z0-9]+)-")
WRITERS = {  # file: (receipt key, scale to seconds); all use the host's CLOCK_MONOTONIC
    "sensors/depth-index.jsonl": ("receipt_wall_s", 1.0),
    "sensors/observations.jsonl": ("receipt_wall_s", 1.0),
    "source/clock.jsonl": ("receipt_monotonic_ns", 1e9),
    "source/depth-headers.jsonl": ("receipt_monotonic_ns", 1e9),
    "source/poses.jsonl": ("receipt_monotonic_ns", 1e9),
    "p9/truth_poses.jsonl": ("receipt_monotonic_ns", 1e9),
    "p9/lidar-scans.jsonl": ("receipt_monotonic_ns", 1e9),
    "mavlink/packets.jsonl": ("monotonic_ns", 1e9),
    "p4/decisions.jsonl": ("monotonic_s", 1.0),
}
WINDOW_S = 1.0
SHARED_COVER, SHARED_END_S = 0.8, 0.05  # see blocked_with


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def family(name):
    match = RUN_NAME.match(name)
    return match.group(1) if match else "other"


def long_spans(path, floor=SPAN_FLOOR_S):
    """Spans of at least `floor` seconds: [operation, start_wall_s, duration_wall_s, sim_s]."""
    out = []
    with open(path, errors="replace") as stream:
        for line in stream:
            match = DURATION.search(line)
            try:
                if not match or float(match.group(1)) < floor:
                    continue
                span = json.loads(line)
            except ValueError:
                continue
            if span.get("duration_wall_s", 0.0) >= floor:
                out.append([span["operation"], span["start_wall_s"], span["duration_wall_s"], span.get("sim_s")])
    return out


def stalls(spans):
    """Overlapping spans merged; each stall lists its operations, longest first."""
    out = []
    for operation, start, duration, sim in sorted(spans, key=lambda s: s[1]):
        end = start + duration
        if out and start <= out[-1]["end_wall_s"]:
            last = out[-1]
            last["end_wall_s"] = max(last["end_wall_s"], end)
            last["operations"].append([operation, round(duration, 4)])
        else:
            out.append({"start_wall_s": start, "end_wall_s": end, "sim_s": sim, "operations": [[operation, round(duration, 4)]]})
    for stall in out:
        stall["duration_wall_s"] = round(stall["end_wall_s"] - stall["start_wall_s"], 4)
        stall["operations"].sort(key=lambda o: -o[1])
    return out


def chain(stall):
    """Where the stall was spent: every operation that lasted at least 90 % of it, outermost first (for example
    `clock_callback > bag_write:/clock`: the time went to the bag write inside the clock callback)."""
    longest = stall["operations"][0][1]
    return " > ".join(name for name, duration in stall["operations"] if duration >= 0.9 * longest)


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def trace_window(path, start, end, operations):
    """Every span of the given operations that starts within [start, end] wall seconds."""
    out = []
    needles = ['"operation":"%s' % o for o in operations] + ['"operation": "%s' % o for o in operations]
    with open(path, errors="replace") as stream:
        for line in stream:
            if not any(n in line for n in needles):
                continue
            span = json.loads(line)
            if start <= span["start_wall_s"] <= end:
                out.append(span)
    return sorted(out, key=lambda s: s["start_wall_s"])


def writer_gaps(run, start, end):
    """Per writer: the largest gap between consecutive receipts that overlaps the stall [start, end]."""
    out = {}
    for name, (key, scale) in WRITERS.items():
        path = run / name
        if not path.is_file():
            continue
        stamps = []
        with open(path, errors="replace") as stream:
            for line in stream:
                try:
                    value = json.loads(line).get(key)
                except ValueError:
                    continue
                if isinstance(value, (int, float)) and not isinstance(value, bool):
                    stamps.append(value / scale)
        stamps.sort()
        best = None
        for a, b in zip(stamps, stamps[1:]):
            if a <= end and b >= start and (best is None or b - a > best[0]):
                best = (b - a, a, b)
        if best:
            out[name] = {"gap_s": round(best[0], 4), "from_s": round(best[1] - start, 4), "to_s": round(best[2] - start, 4)}
    return out


def resources(run, start, end):
    """The resource sampler's samples around the stall: offsets from its start, intervals and load averages."""
    rows = []
    path = run / "resources.jsonl"
    if not path.is_file():
        return rows
    previous = None
    for line in open(path, errors="replace"):
        sample = json.loads(line)
        t = sample["monotonic_s"]
        if start - 3 <= t <= end + 3:
            rows.append({"at_s": round(t - start, 3), "interval_s": round(t - previous, 3) if previous else None,
                         "loadavg_1m": sample.get("loadavg", [None])[0]})
        previous = t
    return rows


def detail(run, run_stalls):
    """The abort (if any), the stall before it, and what the controller and the other writers saw across it."""
    trace = run / "timing-trace.jsonl"
    events = run / "ros-events.jsonl"
    abort = None
    if events.is_file():
        with open(events, errors="replace") as stream:
            for line in stream:
                if '"event": "abort"' in line or '"event":"abort"' in line:
                    abort = json.loads(line)
                    break
    big = [s for s in run_stalls if s["duration_wall_s"] >= REPORT_S]
    if abort:
        before = [s for s in run_stalls if s["end_wall_s"] <= abort["monotonic_s"]]
        focus = before[-1] if before else None
    else:
        focus = max(big, key=lambda s: s["duration_wall_s"]) if big else None
    out = {"abort": None if abort is None else {k: abort.get(k) for k in ("reason", "sim_s", "monotonic_s")},
           "stall": None}
    if focus is None:
        return out
    start, end = focus["start_wall_s"], focus["end_wall_s"]
    stop = abort["monotonic_s"] if abort else end + WINDOW_S
    spans = trace_window(trace, start - WINDOW_S, stop + 0.01,
                         ("mission_tick", "subscription_callback:vehicle_local_position"))
    ticks = [s for s in spans if s["operation"] == "mission_tick" and s.get("selected_source_timestamp") is not None]
    position = [s for s in spans if s["operation"].startswith("subscription_callback")]
    before_pos = [s for s in position if s["start_wall_s"] < start]
    after_pos = [s for s in position if s["start_wall_s"] > end]
    jump = None
    if abort and len(ticks) >= 2:
        last, prior = ticks[-1], ticks[-2]
        jump = {"abort_tick_selected_px4_s": last["selected_source_timestamp"] / 1e6,
                "previous_tick_selected_px4_s": prior["selected_source_timestamp"] / 1e6,
                "jump_s": round((last["selected_source_timestamp"] - prior["selected_source_timestamp"]) / 1e6, 4)}
    across = None
    if before_pos and after_pos:
        a, b = before_pos[-1], after_pos[0]
        across = {"ros_time_before_s": a["sim_s"], "ros_time_after_s": b["sim_s"],
                  "ros_time_advance_s": round(b["sim_s"] - a["sim_s"], 4),
                  "px4_time_before_s": a["source_timestamp"] / 1e6, "px4_time_after_s": b["source_timestamp"] / 1e6,
                  "px4_time_advance_s": round((b["source_timestamp"] - a["source_timestamp"]) / 1e6, 4),
                  "wall_between_s": round(b["start_wall_s"] - a["start_wall_s"], 4)}
    gaps = writer_gaps(run, start, end)
    out["stall"] = {"start_wall_s": start, "duration_wall_s": focus["duration_wall_s"], "operations": focus["operations"],
                    "chain": chain(focus), "sim_s": focus["sim_s"],
                    "stall_end_to_abort_wall_s": round(stop - end, 4) if abort else None,
                    "sample_jump": jump, "across_stall": across, "writer_gaps": gaps,
                    "writers_blocked": sorted(name for name, gap in gaps.items() if blocked_with(gap, focus["duration_wall_s"])),
                    "resources": resources(run, start, end)}
    return out


def blocked_with(gap, duration):
    """A writer was blocked with the controller if its receipt gap covers most of the stall and ends with it."""
    return gap["gap_s"] >= SHARED_COVER * duration and abs(gap["to_s"] - duration) <= SHARED_END_S


def census(runs_root, focus_runs):
    items = []
    for run in sorted(p for p in Path(runs_root).iterdir() if (p / "timing-trace.jsonl").is_file()):
        result = read_json(run / "controller-result.json") or {}
        run_stalls = stalls(long_spans(run / "timing-trace.jsonl"))
        item = {"run": run.name, "family": family(run.name), "controller_failure": result.get("failure"),
                "flight": result.get("flight"), "stalls_over_floor": len(run_stalls),
                "max_stall_wall_s": max((s["duration_wall_s"] for s in run_stalls), default=0.0),
                "stalls_over_report": [{"duration_wall_s": s["duration_wall_s"], "sim_s": s["sim_s"],
                                        "operations": s["operations"][:3]}
                                       for s in run_stalls if s["duration_wall_s"] >= REPORT_S]}
        if run.name in focus_runs or item["controller_failure"] == "observation_gap" or item["stalls_over_report"]:
            item["detail"] = detail(run, run_stalls)
        items.append(item)
    return items


def summarize(items, limit_s):
    families = collections.OrderedDict()
    for item in items:
        row = families.setdefault(item["family"], {"runs": 0, "runs_with_stall_over_report": 0, "max_stall_wall_s": 0.0,
                                                    "observation_gap_failures": 0, "stale_state_failures": 0})
        row["runs"] += 1
        row["runs_with_stall_over_report"] += bool(item["stalls_over_report"])
        row["max_stall_wall_s"] = max(row["max_stall_wall_s"], item["max_stall_wall_s"])
        failure = item["controller_failure"] or ""
        row["observation_gap_failures"] += failure == "observation_gap"
        row["stale_state_failures"] += failure.startswith("stale_state")
    gaps = [i for i in items if i["controller_failure"] == "observation_gap"]
    stalled = [i for i in items if i["stalls_over_report"]]
    operations = collections.Counter(chain(s) for i in stalled for s in i["stalls_over_report"])
    return {
        "runs_with_trace": len(items),
        "p2_max_sample_gap_sim_s": limit_s,
        "runs_with_stall_over_report": len(stalled),
        "stalls_over_report_by_longest_operation": dict(operations.most_common()),
        "observation_gap_failures": [{"run": i["run"], "max_stall_wall_s": i["max_stall_wall_s"],
                                      "stall_before_abort_wall_s": ((i.get("detail") or {}).get("stall") or {}).get("duration_wall_s"),
                                      "sample_jump_s": (((i.get("detail") or {}).get("stall") or {}).get("sample_jump") or {}).get("jump_s")}
                                     for i in gaps],
        "stalled_runs": [{"run": i["run"], "controller_failure": i["controller_failure"],
                          "stalls_wall_s": [s["duration_wall_s"] for s in i["stalls_over_report"]],
                          "chain": ((i.get("detail") or {}).get("stall") or {}).get("chain"),
                          "writers_present": len(((i.get("detail") or {}).get("stall") or {}).get("writer_gaps") or {}),
                          "writers_blocked": len(((i.get("detail") or {}).get("stall") or {}).get("writers_blocked") or [])}
                         for i in stalled],
        "stalls_over_report_ending_in_controller_failure": sum(1 for i in stalled if i["controller_failure"]),
        "families": families,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The observation-gap study is written once; %s exists" % args.out)
    record = json.loads((REPO / RECORD_R5).read_text())
    focus = sorted(set(re.findall(r"\d{8}T\d{6}Z-p9v2-V2-D\d-[0-9a-f]{8}", json.dumps(record))))
    limit_s = json.loads((REPO / P2_CONTROL).read_text())["max_sample_gap_sim_s"]
    items = census(args.root / "runs", set(focus))
    doc = {"contract": CONTRACT, "tool_sha256": digest(__file__), "record_r5_sha256": digest(REPO / RECORD_R5),
           "record_r5_runs": focus, "span_floor_s": SPAN_FLOOR_S, "report_s": REPORT_S, "writers": sorted(WRITERS),
           "runs": items, "summary": summarize(items, limit_s)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in doc["summary"].items() if k != "families"}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
