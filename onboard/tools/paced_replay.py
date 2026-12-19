"""Run the three onboard processes against one recorded flight in real time, and judge the result (M1 §11, §12 step 2).

  paced_replay.py RUN_DIR --out DIR [--stall-after S --stall-for S]

Everything runs on this machine, in a ROS domain of its own that only this machine can see. No PX4, no simulator.
`--stall-*` makes every writer of every process stop for that long, as a blocked disk would.
"""
import argparse
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

ONBOARD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ONBOARD))
import gwm_onboard  # noqa: E402,F401
from gwm_onboard import accepted  # noqa: E402
from gwm_onboard.perception import percentiles  # noqa: E402
from gwm_px4_control.execution_timing import controller_transport_env  # noqa: E402

SENSOR_PROFILE = accepted.REPO / "simulation/px4_gazebo/configs/p3_fastdds.xml"


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def judge(out):
    """The numbers of one paced replay, and which of M1's limits they miss."""
    result = {k: json.loads((out / "records" / k / "result.json").read_text()) for k in ("perception", "control", "monitor")}
    steps, maps = read(out / "records/control/control_steps.jsonl"), read(out / "records/perception/local_map.jsonl")
    decisions, board = read(out / "records/control/decisions.jsonl")[1:], read(out / "records/monitor/board.jsonl")
    ticks = [s for s in steps if s["phase"] == "TRANSIT"]
    times = [m["publication_wall_s"] for m in maps]
    rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    compute, delay = percentiles([m["compute_wall_s"] for m in maps]), percentiles([m["latency_sim_s"] for m in maps])
    c, p = result["control"], result["perception"]
    numbers = {"outcome": c["outcome"], "failure": c["failure"], "control_steps": len(steps),
               "control_step_s": percentiles([s["step_s"] for s in steps]), "control_gap_max_s": max(s["gap_s"] for s in steps),
               "transit_steps": len(ticks), "decisions": len(decisions), "maps": len(maps), "map_rate_hz": rate,
               "perception_compute_s": compute, "map_delay_s": delay, "frames": p.get("frames"),
               "records": {k: r["records"] for k, r in result.items()},
               "cpu_load_max": max((b["cpu_load"]["cpu"] or 0) for b in board),
               "temperature_max_c": max((max(b["temperature_c"].values()) for b in board if b["temperature_c"]), default=None)}
    missed = []
    for ok, text in ((c["outcome"] == "completed", "the mission was not completed: %s" % c["outcome"]),
                     (c["step_max_s"] <= 0.05, "a control step took longer than 50 ms"),
                     (compute["p99"] <= 0.05 and compute["max"] <= 0.09, "perception computation"),
                     (rate >= 8.0, "local map rate"), (delay["p95"] <= 0.15 and delay["max"] <= 0.25, "local map delay"),
                     (all(r["records"]["complete"] for r in result.values()), "a decision, map or event was lost"),
                     (len(maps) == p["maps"] and len(steps) == c["steps"], "the records do not hold everything")):
        if not ok:
            missed.append(text)
    return {"passed": not missed, "missed": missed, **numbers}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--stall-after", type=float)
    parser.add_argument("--stall-for", type=float, default=1.0)
    parser.add_argument("--domain", type=int, default=None)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True)
    config = json.loads((ONBOARD / "configs/replay.json").read_text())
    if args.stall_after is not None:
        config["recording"]["test_stall"] = {"after_s": args.stall_after, "duration_s": args.stall_for}
    path = args.out / "replay.json"
    path.write_text(json.dumps(config))
    domain = random.randint(150, 220) if args.domain is None else args.domain
    base = {**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "PYTHONDONTWRITEBYTECODE": "1", "PYTHONPATH": os.pathsep.join([str(ONBOARD), os.environ.get("PYTHONPATH", "")])}
    timing = json.loads(accepted.config_path("timing").read_text())
    sensor_env = {**base, "FASTRTPS_DEFAULT_PROFILES_FILE": str(SENSOR_PROFILE)}
    control_env = {**base, **controller_transport_env(timing)}
    started = []

    def start(name, command, env):
        log = open(args.out / (name + ".log"), "w")
        started.append((name, subprocess.Popen([sys.executable, *command], env=env, stdout=log, stderr=subprocess.STDOUT)))
        return started[-1][1]

    node = lambda name: ["-m", "gwm_onboard", name, "--mode", "replay", "--config", str(path), "--records", str(args.out / "records")]
    try:
        start("monitor", node("monitor"), control_env)
        start("perception", node("perception"), sensor_env)
        control = start("control", node("control"), control_env)
        player = start("player", [str(ONBOARD / "tools/player.py"), str(args.run), "--out", str(args.out / "player.json")], sensor_env)
        player.wait(600)
        try:
            control.wait(10)
        except subprocess.TimeoutExpired:
            pass
    finally:
        for name, process in started:  # only the processes started above
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for name, process in started:
            try:
                process.wait(70)
            except subprocess.TimeoutExpired:
                process.kill()
    time.sleep(0.1)
    result = {"run": args.run.name, "exit_codes": {n: p.returncode for n, p in started}, **judge(args.out),
              "player": json.loads((args.out / "player.json").read_text())}
    (args.out / "judged.json").write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps(result, indent=1))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
