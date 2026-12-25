"""Replay of recorded P9 flights through the onboard cores, without ROS (M1 §11, §12 step 1).

  python3 -m gwm_onboard.replay RUN_DIR [RUN_DIR ...] [--tolerance 1e-6] [--out result.json]

For each flight it repeats, and compares with the record:
* **maps:** every local map from the raw depth and lidar, with the PX4 state that the flight itself used;
* **decisions:** the whole mission from the recorded messages: every decision, target, command and phase change;
* **whole chain:** the same mission, with the maps that this package just computed.
On the workstation everything must be identical. On ARM64 numbers may differ by the tolerance, everything else not.
The run directory is only read.
"""
import argparse
import gc
import json
from pathlib import Path
import sys
import time
import zlib

import numpy as np

from gwm_obstacle_avoidance.local_map import Grid
from gwm_px4_control.contracts import encode_wire

from . import accepted, config
from .control import FIELDS, ControlCore
from .fast import FastProcessor
from .perception import NotingAssociator, PerceptionCore, percentiles

import gws_format

REPLAY_CONFIG = Path(__file__).resolve().parents[1] / "configs/replay.json"
MAP_TIMING = ("run_id", "receipt_id", "compute_wall_s", "compute_thread_cpu_s", "involuntary_context_switches",
              "publication_sim_s", "publication_wall_s", "latency_sim_s", "receipt_gap_max_wall_s")


def lines(path):
    with open(path, encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


class Difference:
    """Discrete values must be equal; numbers may differ by `tolerance` (0 on the workstation)."""

    def __init__(self, tolerance=0.0):
        self.tolerance, self.compared, self.different, self.first, self.largest = tolerance, 0, 0, None, 0.0

    def check(self, where, expected, actual):
        self.compared += 1
        found = self._find(expected, actual, "")
        if found:
            self.different += 1
            self.first = self.first or "%s%s" % (where, found)
        return not found

    def _find(self, a, b, path):
        number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)
        if number(a) and number(b) and (isinstance(a, float) or isinstance(b, float)):
            delta = abs(a - b)
            self.largest = max(self.largest, delta)
            return None if delta <= self.tolerance else "%s: %r != %r" % (path, a, b)
        if isinstance(a, dict) and isinstance(b, dict):
            if set(a) != set(b):
                return "%s: keys differ by %s" % (path, sorted(set(a) ^ set(b)))
            return next((f for k in a for f in [self._find(a[k], b[k], path + "." + str(k))] if f), None)
        if isinstance(a, list) and isinstance(b, list):
            if len(a) != len(b):
                return "%s: %d items != %d" % (path, len(a), len(b))
            return next((f for i in range(len(a)) for f in [self._find(a[i], b[i], "%s[%d]" % (path, i))] if f), None)
        return None if type(a) is type(b) and a == b else "%s: %r != %r" % (path, str(a)[:80], str(b)[:80])

    def result(self):
        return {"compared": self.compared, "different": self.different, "first": self.first, "largest_number_difference": self.largest}


def comparable_map(snapshot):
    """A map without its timing; the grid is compared cell by cell, not as compressed text."""
    out = {k: v for k, v in snapshot.items() if k not in MAP_TIMING}
    if out.get("grid"):
        cells = Grid.decode(out["grid"]).cells
        out["grid"] = {**{k: v for k, v in out["grid"].items() if k != "cells"}, "cells": cells.tobytes().hex()}
    return out


class Flight:
    """One recorded P9 run directory."""

    def __init__(self, run):
        self.run = Path(run)
        self.events = lines(self.run / "ros-events.jsonl")
        self.maps = lines(self.run / "p4/local_map.jsonl")
        self.ledger = lines(self.run / "p9/decision-ledger.jsonl")
        self.received = [e for e in self.events if e["event"] == "received"]
        self.calibration = json.loads((self.run / "sensors/adapter-result.json").read_text())["calibration"]
        info = json.loads((self.run / "p9/lidar-info.json").read_text())
        # The ROS message holds these as 32-bit numbers, and so must the replay.
        names = {"angle_min": "angle_min", "angle_increment": "angle_step", "range_min": "range_min", "range_max": "range_max"}
        self.lidar = {k: float(np.float32(info[v])) for k, v in names.items()}

    def states(self, key):
        return [e["fields"] for e in self.received if e["topic_key"] == key]

    def depth_frames(self, stamps):
        """(stamp, raw bytes) of the wanted frames, in order."""
        index = {r["acquisition_stamp_ns"]: r for r in lines(self.run / "sensors/depth-index.jsonl")}
        with open(self.run / "sensors/depth.bin", "rb") as stream:
            for stamp in stamps:
                row = index[stamp]
                stream.seek(row["offset"])
                raw = stream.read(row["stored_bytes"])
                yield stamp, zlib.decompress(raw) if row["compression"] == "zlib-1" else raw

    def scans(self):
        return {row["sensor_stamp_ns"]: raw for row, raw in gws_format.read_stream(self.run / "lidar-stream") if raw is not None}


class RecordedStateAssociator(NotingAssociator):
    """Answers for a depth frame with the PX4 state that the flight used (M1 §11 explains why)."""
    snapshot = None

    def associate(self, acquisition_us):
        super().associate(acquisition_us)
        m = self.snapshot
        if m and m["usable"] and acquisition_us == m["acquisition_stamp_ns"] // 1000:
            self.last = {"status": "matched", "position_ned": m["position_ned"], "q_wxyz": m["q_wxyz"],
                         "reset_epoch": m["reset_epoch"]}
        return self.last


def replay_maps(flight, settings, tolerance=0.0, processor=FastProcessor, limit=None, alter=None):
    """Every recorded map again. Returns the texts that control would receive, and the comparison.
    `alter(kind, distances)` may change each depth image and lidar scan first, for a study of sensor noise."""
    sensors = settings.sensors
    now = {"wall": 0.0}
    texts, difference, steps = {}, Difference(tolerance), []
    core = PerceptionCore(processor, settings, flight.run.name,
                          lambda key, text: sent.append(text) if key == "local_map" else None, clock=lambda: now["wall"])
    p = core.processor
    p.associator = RecordedStateAssociator(sensors["state_capacity"], sensors["state_mismatch_s"])
    p.on_camera_info({**flight.calibration["static"]})
    positions, attitudes = flight.states("vehicle_local_position"), flight.states("vehicle_attitude")
    last_state = min(positions[-1]["timestamp"], attitudes[-1]["timestamp"])
    maps = [m for m in flight.maps if m["acquisition_stamp_ns"] // 1000 <= last_state][:limit]
    scans, last_scan = flight.scans(), None
    ip = ia = 0
    for m, (stamp, raw) in zip(maps, flight.depth_frames([m["acquisition_stamp_ns"] for m in maps])):
        until = int(m["processing_sim_s"] * 1e6) + 60000  # the newest state that could have been there
        while ip < len(positions) and positions[ip]["timestamp"] <= until:
            p.on_position(positions[ip])
            ip += 1
        while ia < len(attitudes) and attitudes[ia]["timestamp"] <= until:
            p.on_attitude(attitudes[ia])
            ia += 1
        used = (m.get("lidar_health") or {}).get("sim_s")
        if used is not None and used != last_scan:
            last_scan = used
            ns = int(round(used * 1e9))
            ranges = np.frombuffer(scans[ns], "<f4").astype(float)
            p.on_scan({"ranges": alter("lidar", ranges) if alter else ranges, **flight.lidar}, ns)
        if alter:
            image = np.frombuffer(raw, "<f4").reshape(sensors["height"], sensors["width"])
            raw = alter("depth", image).astype("<f4").tobytes()
        p.associator.snapshot, sent = m, []
        core.on_clock(m["processing_sim_s"])
        core.on_image({"width": sensors["width"], "height": sensors["height"], "encoding": sensors["encoding"],
                       "is_bigendian": 0, "step": 4 * sensors["width"], "data": raw}, stamp, sensors["raw_frame"])
        p.next_due_sim = m["processing_sim_s"]
        entry = time.perf_counter()
        core.poll()
        steps.append(time.perf_counter() - entry)
        now["wall"] += 0.1
        if len(sent) != 1:
            difference.check("map %d" % m["observation_id"], "one map", "%d maps" % len(sent))
            continue
        texts[m["observation_id"]] = sent[0]
        difference.check("map %d" % m["observation_id"], comparable_map(m), comparable_map(json.loads(sent[0])))
    return texts, {**difference.result(), "after_control_stopped": len(flight.maps) - len(maps),
                   "step_s": percentiles(steps)}


def replay_mission(flight, settings, maps=None, tolerance=0.0):
    """The recorded messages through `ControlCore`, in the recorded order. `maps`: use these texts instead."""
    texts = {m["observation_id"]: json.dumps(m) for m in flight.maps}
    texts.update(maps or {})
    order = [(m["observation_id"], m["publication_wall_s"]) for m in flight.maps]
    health = [(h["wall_s"], json.dumps(h)) for h in lines(flight.run / "sensors/health.jsonl")]
    trace = [t for t in lines(flight.run / "timing-trace.jsonl") if t["operation"] in ("clock_callback", "mission_tick")
             or t["operation"].startswith("subscription_callback:")]
    connected = next(e["monotonic_s"] for e in flight.events if e["event"] == "transition")
    now = {"wall": trace[0]["start_wall_s"]}
    published, records, steps = [], [], []
    core = ControlCore(settings, lambda key, fields: published.append((key, fields)),
                       lambda stream, record: records.append((stream, json.loads(json.dumps(record)))), clock=lambda: now["wall"])
    received, im, ih, il = iter(flight.received), 0, 0, 1
    for t in trace:
        now["wall"], kind = t["start_wall_s"], t["operation"]
        if kind == "clock_callback":
            core.on_clock(t["sim_s"])
            continue
        core.sim = t["sim_s"]
        if kind != "mission_tick":
            e = next(received)
            core.on_px4(e["topic_key"], {k: e["fields"][k] for k in FIELDS[e["topic_key"]]})
            continue
        recorded = flight.ledger[il] if il < len(flight.ledger) and flight.ledger[il]["sim_s"] == t["sim_s"] else None
        until = recorded["snapshot"]["observation_id"] if recorded and t["phase"] == "TRANSIT" else None
        while im < len(order) and (order[im][0] <= until if until is not None else order[im][1] + 0.001 < now["wall"]):
            core.on_map(texts[order[im][0]])
            im += 1
        while ih < len(health) and health[ih][0] < now["wall"]:
            core.on_health(health[ih][1])
            ih += 1
        il += until is not None
        core.graph = {"valid": t["end_wall_s"] >= connected, "competing": [], "checked_wall_s": now["wall"]}
        entry = time.perf_counter()
        core.tick()
        steps.append(time.perf_counter() - entry)
    event = lambda name: [e for e in flight.events if e["event"] == name]
    without_time = lambda r: {k: v for k, v in r.items() if k != "step_wall_s"}
    place = lambda r: {k: r[k] for k in ("from", "to", "sim_s")}
    pairs = {
        "decisions": ([without_time(r) for r in flight.ledger], [without_time(r) for s, r in records if s == "decisions"]),
        "targets": ([e["fields"] for e in event("setpoint")],
                    [json.loads(json.dumps(encode_wire(f, e["mode"])["fields"])) for (k, f), e in zip(
                        [x for x in published if x[0] == "trajectory_setpoint"],
                        [r for s, r in records if s == "control_events" and r["event"] == "setpoint"])]),
        "commands": ([e["fields"] for e in event("command_sent")], [f for k, f in published if k == "vehicle_command"]),
        "phases": ([place(e) for e in event("transition")], [place(r) for r in core.mission.transitions])}
    out = {"outcome": core.result()["outcome"], "step_s": percentiles(steps)}
    for name, (expected, actual) in pairs.items():
        difference = Difference(tolerance)
        for i, a in enumerate(expected):
            difference.check("%s %d" % (name, i), a, actual[i] if i < len(actual) else None)
        for i in range(len(expected), len(actual)):
            difference.check("%s %d" % (name, i), None, actual[i])
        out[name] = difference.result()
    out["decisions"]["compared"] -= 1  # the first line is the ledger's header
    return out


def replay(run, settings, tolerance=0.0, processor=FastProcessor):
    flight = Flight(run)
    gc.collect()
    gc.freeze()  # the loaded record is large; scanning it would look like a slow step
    texts, maps = replay_maps(flight, settings, tolerance, processor)
    out = {"run": flight.run.name, "maps": maps, "mission": replay_mission(flight, settings, None, tolerance),
           "whole_chain": replay_mission(flight, settings, texts, tolerance)}
    gc.unfreeze()
    return out


def identical(result):
    parts = [result["maps"]] + [result[c][k] for c in ("mission", "whole_chain") for k in ("decisions", "targets", "commands", "phases")]
    return all(p["different"] == 0 and p["compared"] > 0 for p in parts)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--tolerance", type=float, default=0.0)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    files = accepted.verify()
    settings = config.load(REPLAY_CONFIG, "replay")
    results = []
    for run in args.runs:
        results.append(replay(run, settings, args.tolerance))
        r = results[-1]
        print(json.dumps({"run": r["run"], "identical": identical(r), "maps": r["maps"], "decisions": r["mission"]["decisions"],
                          "chain": r["whole_chain"]["decisions"]}), flush=True)
    summary = {"accepted_files": files, "python": sys.version.split()[0], "numpy": np.__version__, "tolerance": args.tolerance,
               "passed": all(identical(r) for r in results),
               "maps": sum(r["maps"]["compared"] for r in results),
               "decisions": sum(r["mission"]["decisions"]["compared"] for r in results), "runs": results}
    if args.out:
        args.out.write_text(json.dumps(summary, indent=1) + "\n")
    print("identical: %s, %d maps, %d decisions" % (summary["passed"], summary["maps"], summary["decisions"]))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
