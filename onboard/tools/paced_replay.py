"""Run the three onboard processes against recorded flights in real time, and judge the result (M1 §11, §12 step 2; P10-M3A).

  paced_replay.py RUN_DIR [RUN_DIR ...] --out DIR [--minutes M] [--small [--slower N]]
                  [--stall-after S --stall-for S] [--drop depth@95+0.5 ...] [--lose 0.1] [--expect OUTCOME]

Everything runs on this machine, in a ROS domain of its own that only this machine can see. No PX4, no simulator.
* **Several flights** follow each other. Perception and the monitor keep running; control flies one mission and ends, as on
  a vehicle, so it starts again for each flight. `--minutes` repeats the list until that much time has passed.
* `--small` limits all onboard processes together to 6 logical processors and 4 GB. `--slower N` also gives each process
  only 1/N of one processor (`limits.py`). **Neither is the speed of a Jetson.**
* `--stall-*` makes every writer of every process stop for that long, as a blocked disk would.
* `--drop` and `--lose` leave out sensor data or PX4's state (`player.py`). The map rate is then reported, not judged, and
  every decision is compared with the rule for old data (M1 §10).
"""
import argparse
import itertools
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import threading
import time

ONBOARD = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ONBOARD), str(ONBOARD / "tools")]
import gwm_onboard  # noqa: E402,F401
from gwm_onboard.perception import percentiles  # noqa: E402
import limits  # noqa: E402
import start  # noqa: E402

SMALL_PROCESSORS, SMALL_MEMORY = 6, 4 * 1024 ** 3
MAX_AGE_S = 0.25  # the accepted limit for the local map and the lidar (P4, P9)
SAMPLE_PERIOD_S = 5.0


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def reactions(decisions, events):
    """Every decision against the rule for old data: no new movement exactly while the local map or the lidar is older than
    0.25 s, and LAND after 10 s of that."""
    out = {"decisions": len(decisions), "too_old": 0, "not_stopped": 0, "stopped_without_old_data": {}, "moved_while_stopped": 0,
           "longest_stop_s": 0.0, "land_after_stop_s": None}
    since = target = None
    for d in decisions:
        lidar, made = d["lidar_health"] or {}, d["decision"]
        old = d["sim_s"] - d["snapshot"]["acquisition_sim_s"] > MAX_AGE_S or lidar.get("status") != "fresh" \
            or d["sim_s"] - lidar["sim_s"] > MAX_AGE_S
        out["too_old"] += old
        if made["stale"] is None:
            out["not_stopped"] += old
            since = None
            continue
        if not old:
            reason = out["stopped_without_old_data"]
            reason[made["stale"]] = reason.get(made["stale"], 0) + 1
        if since is None:
            since, target = d["sim_s"], d["target"]
        out["moved_while_stopped"] += d["target"] != target or not made["frozen_yaw"]
        out["longest_stop_s"] = max(out["longest_stop_s"], d["sim_s"] - since)
    land = [e["sim_s"] for e in events if e["event"] == "command_sent" and e["fields"]["command"] == 21]
    if since is not None and land:
        out["land_after_stop_s"] = land[0] - since
    return out


def judge_flight(control, player, maps, expect, faults):
    """One flight: which of M1's limits it misses, and the numbers."""
    c = json.loads((control / "result.json").read_text())
    steps, decisions = read(control / "control_steps.jsonl"), read(control / "decisions.jsonl")[1:]
    maps = [m for m in maps if player["start_wall_s"] <= m["publication_wall_s"] <= player["end_wall_s"]]
    times = [m["publication_wall_s"] for m in maps]
    rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    compute, delay = percentiles([m["compute_wall_s"] for m in maps]), percentiles([m["latency_sim_s"] for m in maps])
    states = [d["decision"]["state"] for d in decisions]
    out = {"run": player["run"], "outcome": c["outcome"], "failure": c["failure"], "control_steps": len(steps),
           "control_step_s": percentiles([s["step_s"] for s in steps]), "control_gap_max_s": max(s["gap_s"] for s in steps),
           "decisions": len(decisions), "returns_to_normal": sum(a == "YIELD" and b == "NORMAL" for a, b in zip(states, states[1:])),
           "maps": len(maps), "map_rate_hz": rate, "perception_compute_s": compute, "map_delay_s": delay,
           "records": c["records"], "player": player}
    checks = [(c["outcome"] == expect, "the mission ended as %s: %s" % (c["outcome"], c["failure"])),
              (c["step_max_s"] <= 0.05, "a control step took longer than 50 ms"),
              (compute["p99"] <= 0.05 and compute["max"] <= 0.09, "perception computation"),
              (faults or rate >= 8.0, "local map rate"), (delay["p95"] <= 0.15 and delay["max"] <= 0.25, "local map delay"),
              (c["records"]["complete"] and len(steps) == c["steps"], "a decision or event was lost"),
              (not player["error"] or expect == "failed", "player")]  # a runtime that gave up sends no LAND
    if faults:
        r = out["reactions"] = reactions(decisions, read(control / "control_events.jsonl"))
        checks.append((not r["not_stopped"] and not r["moved_while_stopped"], "a wrong reaction to old data"))
    missed = [text for ok, text in checks if not ok]
    return {"passed": not missed, "missed": missed, **out}


def judge(out, flights, expect="completed", faults=False):
    records = {k: json.loads((out / "records" / k / "result.json").read_text()) for k in ("perception", "monitor")}
    maps, board = read(out / "records/perception/local_map.jsonl"), read(out / "records/monitor/board.jsonl")
    judged = [judge_flight(control, player, maps, expect, faults) for control, player in flights]
    missed = ["flight %d: %s" % (n, m) for n, f in enumerate(judged) for m in f["missed"]]
    if not all(r["records_complete"] for r in records.values()) or len(maps) != records["perception"]["maps"]:
        missed.append("a map, frame or board sample was lost")
    return {"passed": not missed, "missed": missed, "maps": len(maps), "frames": records["perception"].get("frames"),
            "records": {k: r["records"] for k, r in records.items()}, "unusable_maps": records["perception"]["unusable_reasons"],
            "cpu_load_max": max((b["cpu_load"]["cpu"] or 0) for b in board),
            "temperature_max_c": max((max(b["temperature_c"].values()) for b in board if b["temperature_c"]), default=None),
            "flights": judged}


class Session:
    """The started processes, each with its own log and, if asked for, its own control group."""

    def __init__(self, out, groups):
        self.out, self.groups, self.started = out, groups, []

    def start(self, name, command, env, group=None, **kwargs):
        log = open(self.out / (name + ".log"), "w")
        join = self.groups.join(group) if self.groups and group else None
        process = subprocess.Popen(command, env=env, stderr=log, stdout=kwargs.pop("stdout", log),
                                   preexec_fn=join, **kwargs)
        self.started.append((name, process))
        return process

    def stop(self, seconds=70):
        for _, process in self.started:  # only the processes started here
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for _, process in self.started:
            try:
                process.wait(seconds)
            except subprocess.TimeoutExpired:
                process.kill()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--minutes", type=float, default=0.0)
    parser.add_argument("--small", action="store_true")
    parser.add_argument("--slower", type=float)
    parser.add_argument("--stall-after", type=float)
    parser.add_argument("--stall-for", type=float, default=1.0)
    parser.add_argument("--drop", action="append", default=[])
    parser.add_argument("--lose", type=float, default=0.0)
    parser.add_argument("--expect", default="completed", choices=("completed", "supervisor_abort", "failed"))
    parser.add_argument("--domain", type=int, default=None)
    args = parser.parse_args(argv)
    groups = None
    if args.small or args.slower:
        limits.enter([str(Path(__file__).resolve()), *(argv if argv is not None else sys.argv[1:])])
        groups = limits.Groups(("monitor", "perception", "control"), SMALL_PROCESSORS, SMALL_MEMORY, args.slower)
    args.out.mkdir(parents=True)
    config = json.loads((ONBOARD / "configs/replay.json").read_text())
    if args.stall_after is not None:
        config["recording"]["test_stall"] = {"after_s": args.stall_after, "duration_s": args.stall_for}
    path = args.out / "replay.json"
    path.write_text(json.dumps(config))
    domain = random.randint(150, 220) if args.domain is None else args.domain
    sensor_env, control_env = start.environments({**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
    session, flights, over = Session(args.out, groups), [], threading.Event()
    faults = [x for d in args.drop for x in ("--drop", d)] + (["--lose", str(args.lose)] if args.lose else [])

    def node(name, records):
        return start.command(name, "replay", path, records)

    def player(n, run):
        return session.start("player-%03d" % n, [sys.executable, str(ONBOARD / "tools/player.py"), str(run), "--wait", "--out",
                                                 str(args.out / ("player-%03d.json" % n)), *faults], sensor_env,
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def watch():
        with open(args.out / "usage.jsonl", "w") as stream:
            while not over.wait(SAMPLE_PERIOD_S):
                stream.write(json.dumps({"wall_s": time.monotonic(), **groups.sample()}) + "\n")
                stream.flush()
    begin, offset = time.monotonic(), 0.0
    schedule = itertools.cycle(args.runs) if args.minutes else iter(args.runs)
    try:
        session.start("monitor", node("monitor", args.out / "records"), control_env, "monitor")
        session.start("perception", node("perception", args.out / "records"), sensor_env, "perception")
        if groups:
            threading.Thread(target=watch, daemon=True).start()
        playing = player(0, next(schedule))
        for n in itertools.count():
            if playing.stdout.readline().strip() != "loaded":
                raise RuntimeError("the player did not load its flight; see its log")
            control = session.start("control-%03d" % n, node("control", args.out / "flights" / ("%03d" % n)), control_env, "control")
            playing.stdin.write("%r\n" % offset)
            playing.stdin.flush()
            due = time.monotonic() - begin < args.minutes * 60 if args.minutes else True
            run = next(schedule, None) if due else None
            following = player(n + 1, run) if run else None
            playing.wait(600)
            try:
                control.wait(10)
            except subprocess.TimeoutExpired:
                control.send_signal(signal.SIGINT)
                control.wait(70)
            played = json.loads((args.out / ("player-%03d.json" % n)).read_text())
            flights.append((args.out / "flights" / ("%03d" % n) / "control", played))
            print("flight %d, %s: control ended with %d" % (n, played["run"], control.returncode), flush=True)
            offset = round(played["last_sim_s"] + 1.0, 3)
            playing = following
            if playing is None:
                break
    finally:
        over.set()
        used = groups.result() if groups else None
        session.stop()
    result = {"exit_codes": {n: p.returncode for n, p in session.started if not n.startswith("player")}, "limits": used,
              "minutes": (time.monotonic() - begin) / 60, **judge(args.out, flights, args.expect, bool(faults))}
    (args.out / "judged.json").write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "flights"}, indent=1))
    for f in result["flights"]:
        print("%s %s: step %.1f ms, perception p99 %.1f max %.1f ms, maps %.2f Hz, delay max %.3f s, %d returns to NORMAL %s" % (
            "ok    " if f["passed"] else "MISSED", f["run"][17:], 1e3 * f["control_step_s"]["max"], 1e3 * f["perception_compute_s"]["p99"],
            1e3 * f["perception_compute_s"]["max"], f["map_rate_hz"], f["map_delay_s"]["max"], f["returns_to_normal"],
            f.get("reactions") or ""))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
