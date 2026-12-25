"""Gazebo shutdown study (K3, the V2 design §21): why Gazebo was force-killed at cleanup in V2-D4 (V2 records r2 and
r4), and whether the kill belongs to that world. Offline and read-only.

**What it reads**
* Every run directory under `runs/` whose `summary.json` has a `gazebo` process record. The record gives:
  * whether the runner force-killed Gazebo after its grace period (`forced`);
  * the exit code;
  * the time from the stop request to the observed exit.
* Gazebo's own console log, `~/.gz/sim/log/<local start time>/server_console.log`, matched to the run. The match is
  the first log that started within `MATCH_WINDOW_S` after the run's start (the run name's UTC time shifted to the
  host's local time). These logs are outside the run directories, and no earlier phase read them.

**The shutdown order.** After Gazebo's last "Received signal" line, the order of five lines (`EVENTS`). Repeated
worker exits count once.
* The order every graceful stop is expected to show is `NORMAL`: the render thread stops before the server's main
  loop returns ("Shutting down gz-sim-server"), and the PostUpdate workers exit after it.
* A log with no "Received signal" line is reported as such.

**Chance.** For the V2 flights: the chance that all the kills fall in the same world, if each flight were equally
likely to have one. Per world, it is C(flights in the world, kills) / C(flights, kills).

It is not part of any candidate. It changes no run, no log, no frozen file and no accepted record, and it sets or
relaxes no threshold. The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_gz_shutdown_study.py [--root SIM_ROOT] [--gz-log DIR] [--out PATH]
"""
import argparse
import collections
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import time

REPO = Path(__file__).resolve().parents[2]
CONTRACT = "p9-gz-shutdown-study-v1"
OUT = "docs/evidence/v3_sim_p9_gz_shutdown_study.json"
EVENTS = (("signal", "Received signal"), ("sensors_stop", "SensorsPrivate::Stop"),
          ("render_stopped", "SensorsPrivate::RenderThread stopped"), ("main_loop_returned", "Shutting down gz-sim-server"),
          ("postupdate_exit", "Exiting postupdate worker thread"))
NORMAL = ("signal", "sensors_stop", "render_stopped", "main_loop_returned", "postupdate_exit", "sensors_stop")
NO_SIGNAL = "no_signal_logged"
MATCH_WINDOW_S = 240.0
V2_RUN = re.compile(r"-p9v2-(V2-D\d)-")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def shutdown_order(text):
    """The EVENTS after the last "Received signal" line, in order; NO_SIGNAL if the log has none."""
    start = text.rfind(EVENTS[0][1])
    if start < 0:
        return NO_SIGNAL
    names = {needle: name for name, needle in EVENTS}
    order = []
    for match in re.finditer("|".join(re.escape(needle) for _, needle in EVENTS), text[start:]):
        name = names[match.group(0)]
        if not (name == "postupdate_exit" and order and order[-1] == name):
            order.append(name)
    return tuple(order)


def log_dirs(gz_log):
    out = []
    for path in Path(gz_log).iterdir() if Path(gz_log).exists() else ():
        try:
            out.append((datetime.datetime.strptime(path.name[:19], "%Y-%m-%dT%H:%M:%S"), path))
        except ValueError:
            continue
    return sorted(out)


def run_start(name):
    return datetime.datetime.strptime(name[:16], "%Y%m%dT%H%M%SZ")


def match_log(logs, start_local):
    end = start_local + datetime.timedelta(seconds=MATCH_WINDOW_S)
    return next((path for started, path in logs if start_local <= started <= end), None)


def phase(name):
    parts = name.split("-")
    return parts[1] if len(parts) > 1 else name


def runs(root, logs, utc_offset):
    out = []
    for run in sorted(Path(root).iterdir()):
        path = run / "summary.json"
        if not path.is_file():
            continue
        try:
            summary = json.loads(path.read_text())
            start = run_start(run.name)
        except (ValueError, OSError):
            continue
        gazebo = next((p for p in summary.get("processes", []) if p.get("name") == "gazebo"), None)
        if gazebo is None:
            continue
        asked, exited = gazebo.get("stop_requested_monotonic_s"), gazebo.get("exit_observed_monotonic_s")
        log = match_log(logs, start + utc_offset)
        console = log / "server_console.log" if log is not None else None
        order = shutdown_order(console.read_text(errors="replace")) if console is not None and console.is_file() else None
        v2 = V2_RUN.search(run.name)
        out.append({"run": run.name, "phase": phase(run.name), "v2_world": v2.group(1) if v2 else None,
                    "forced": bool(gazebo.get("forced")), "exit_code": gazebo.get("exit_code"),
                    "stop_signal": gazebo.get("stop_signal"),
                    "stop_to_exit_s": None if asked is None or exited is None else round(exited - asked, 3),
                    "gz_log": log.name if log is not None else None,
                    "order": list(order) if isinstance(order, tuple) else order})
    return out


def same_world_chance(per_world, kills):
    """P(all `kills` fall in one world) if each of the flights were equally likely to have one."""
    total = sum(per_world.values())
    if kills < 1 or total < kills:
        return None
    return round(sum(math.comb(n, kills) for n in per_world.values()) / math.comb(total, kills), 4)


def summarize(items):
    key = lambda r: tuple(r["order"]) if isinstance(r["order"], list) else r["order"]  # noqa: E731
    by_order = collections.Counter((r["forced"], key(r)) for r in items)
    kills = [r for r in items if r["forced"]]
    graceful = [r for r in items if not r["forced"]]
    v2 = [r for r in items if r["v2_world"]]
    v2_worlds = collections.Counter(r["v2_world"] for r in v2)
    v2_kills = collections.Counter(r["v2_world"] for r in v2 if r["forced"])
    n_v2_kills = sum(v2_kills.values())
    rate = len(kills) / len(items) if items else None
    return {
        "runs_with_a_gazebo_record": len(items), "runs_by_phase": dict(sorted(collections.Counter(r["phase"] for r in items).items())),
        "forced_kills": len(kills), "forced_kill_rate": round(rate, 4) if rate is not None else None,
        "five_flight_chance_of_a_kill": round(1 - (1 - rate) ** 5, 3) if rate is not None else None,
        "orders": [{"forced": forced, "order": list(order) if isinstance(order, tuple) else order, "runs": n}
                   for (forced, order), n in sorted(by_order.items(), key=lambda kv: (-kv[1], str(kv[0])))],
        "graceful_with_normal_order": sum(1 for r in graceful if key(r) == NORMAL),
        "graceful_with_a_log": sum(1 for r in graceful if r["order"] is not None),
        "kills_with_normal_order": sum(1 for r in kills if key(r) == NORMAL),
        "kills": [{k: r[k] for k in ("run", "phase", "v2_world", "exit_code", "stop_to_exit_s", "gz_log", "order")} for r in kills],
        "v2_flights_by_world": dict(sorted(v2_worlds.items())), "v2_kills_by_world": dict(sorted(v2_kills.items())),
        "v2_chance_all_kills_in_one_world": same_world_chance(v2_worlds, n_v2_kills),
        "v2_chance_all_kills_in_V2-D4": (round(math.comb(v2_worlds.get("V2-D4", 0), n_v2_kills) / math.comb(len(v2), n_v2_kills), 4)
                                          if n_v2_kills and len(v2) >= n_v2_kills else None)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--gz-log", type=Path, default=Path.home() / ".gz/sim/log")
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The Gazebo shutdown study is written once; %s exists" % args.out)
    offset_s = time.localtime().tm_gmtoff
    logs = log_dirs(args.gz_log)
    items = runs(args.root / "runs", logs, datetime.timedelta(seconds=offset_s))
    doc = {"contract": CONTRACT, "tool_sha256": digest(__file__), "events": [list(e) for e in EVENTS],
           "normal_order": list(NORMAL), "match_window_s": MATCH_WINDOW_S, "host_utc_offset_s": offset_s,
           "gz_logs": len(logs), "runs": items, "summary": summarize(items)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(doc["summary"], indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
