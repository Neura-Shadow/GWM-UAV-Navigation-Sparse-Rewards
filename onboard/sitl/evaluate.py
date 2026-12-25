"""Judge one M4A flight from its files (P10-M4A, scope amendment §4.2).

  evaluate.py RUN_DIR [--out FILE]

It imports nothing of the onboard runtime. These accepted checks are used unchanged: P9's truth geometry (contact, clearance,
imminent contact, obstacle paths), P7's reading of PX4's log, P3's command policy, artifact hashes and process exits, and the
limits in P4's `p4_validation.yaml`. New are only the checks of the onboard side's own records and of the two faults.

A flight has one expected ending:
* `completed`: control flies the mission and lands (flights 1 to 3).
* `killed`: every onboard process dies during the flight; PX4 lands by itself (flight 4).
* `cut`: the cable is cut for a time; PX4 lands by itself and control never takes over again (flight 5).
* `rehearsed`: the start gate passes and nothing is sent (the ground rehearsal).
"""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import re
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SIM = REPO / "simulation"
sys.path[:0] = [str(SIM / p) for p in ("px4_gazebo_p9/validation", "px4_gazebo_p7/validation", "px4_gazebo/validation", "px4_gazebo/scripts")]
import p9_evaluate as P9E  # noqa: E402

CONTRACT = "p10-m4a-evaluation-v1"
OFFBOARD, ARM, LAND = 176, 400, 21
ENDINGS = {"completed": ("completed", 0, [OFFBOARD, ARM, LAND]), "rehearsed": ("rehearsed", 0, []),
           "killed": (None, None, [OFFBOARD, ARM]), "cut": ("failed", 1, [OFFBOARD, ARM])}  # control's outcome, exit code, commands
LIMITS = json.loads((SIM / "px4_gazebo_p4/configs/p4_validation.yaml").read_text(encoding="utf-8"))
CONTROL_STEP_S = 0.05  # P2
MIN_RTF, MAX_HEIGHT_M = 0.95, 3.0
IN_FLIGHT_S = 0.2  # a message with an older stamp may still be on its way; also PX4's logging period
NAV_OFFBOARD, NAV_LAND = 14, 18
VEHICLE = "x500_depth_71"
BOX = "onboard-side"  # the process record of the sealed side in the runner's summary
GAZEBO = re.compile(r"(^|[/_\-.])(gz|gazebo|ign|ignition|sdformat)|/lib(gz|ignition|sdformat)", re.I)
STATE = ("vehicle_attitude", "vehicle_local_position_v1")
READS = {"control": {"/clock", "/gwm/onboard/graph", "/gwm/p4/local_map", "/gwm/sensors/front_depth/health"},
         "perception": {"/clock", "/gwm/p9/scan", "/gwm/sensors/front_depth/camera_info", "/gwm/sensors/front_depth/image_raw"},
         "monitor": set()}
PX4_READS = {"control": {*STATE, "estimator_status_flags", "failsafe_flags", "vehicle_command_ack", "vehicle_land_detected", "vehicle_status_v1"},
             "perception": set(STATE), "monitor": set()}


def read(path):
    """Every whole line. A killed process may leave half a line at the end."""
    path = Path(path)
    lines = path.read_bytes().split(b"\n") if path.exists() else [b""]
    return [json.loads(line) for line in lines[:-1] if line.strip()]


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8")) if Path(path).exists() else {}


def spread(values):
    if not len(values):
        return None
    p = lambda q: float(np.percentile(values, q, method="higher"))
    return {"p50": p(50), "p95": p(95), "p99": p(99), "max": float(max(values)), "count": len(values)}


def when(event):
    return event.get("wall_s", event.get("monotonic_s"))


class Failures(list):
    def check(self, ok, text):
        if not ok:
            self.append(text)


# ---- the onboard side's own records --------------------------------------------------------------------------------------
def separation(runtime, mode, f):
    """What each process had loaded and what it listened to, written by the process itself at its start."""
    prefix = {"sitl": "/px4_71", "replay": "/gwm_replay"}[mode] + "/fmu/out/"
    for name in READS:
        process = load(runtime / name / "process.json")
        f.check(process, "no_start_record:" + name)
        loaded = [p for p in process.get("libraries", []) + load(runtime / name / "result.json").get("libraries", []) if GAZEBO.search(p)]
        f.check(not loaded, "gazebo_loaded:%s:%s" % (name, loaded[:3]))
        wanted = READS[name] | {prefix + t for t in PX4_READS[name]}
        f.check(set(process.get("subscriptions", ["?"])) == wanted, "subscriptions_differ:" + name)


def window(control, maps, fault):
    """From the start gate (a replay has none: from the first map) to the fault or to control's last step."""
    events, steps = read(control / "control_events.jsonl"), read(control / "control_steps.jsonl")
    gate = next((when(e) for e in events if e["event"] == "start_gate_passed"), None)
    begin = gate if gate is not None else maps[0]["publication_wall_s"] if maps else 0.0
    end = fault or (steps[-1]["wall_s"] if steps else maps[-1]["publication_wall_s"] if maps else 0.0)
    return begin, end


def onboard_side(folder, ending, fault=None, restored=None, mode="sitl"):
    """(failures, facts) of one start of the onboard side. `fault` and `restored`: monotonic times."""
    f, facts, folder = Failures(), {}, Path(folder)
    outcome, code, commands = ENDINGS[ending]
    side, runtime = read(folder / "side.jsonl"), folder / "runtime"
    at = {e["event"]: e for e in side}
    f.check(at.get("side_started", {}).get("network") == ["lo", "brd0"], "onboard_side_sees_another_network")
    f.check("agent_started" in at and "runtime_started" in at, "onboard_side_did_not_start")
    if ending == "killed":
        f.check(not {"runtime_ended", "agent_ended", "side_ended"} & set(at), "onboard_side_ended_before_the_kill")
    else:
        end, agent = at.get("runtime_ended", {}), at.get("agent_ended", {})
        f.check(end.get("exit_code") == code and end.get("asked") is False, "runtime_exit:%s" % end.get("exit_code"))
        f.check(agent.get("exit_code") == 0 and agent.get("asked") is True, "agent_exit:%s" % agent.get("exit_code"))
        f.check("side_ended" in at, "onboard_side_did_not_end_in_order")
    separation(runtime, mode, f)

    events, steps = read(runtime / "control/control_events.jsonl"), read(runtime / "control/control_steps.jsonl")
    every_map, decisions = read(runtime / "perception/local_map.jsonl"), read(runtime / "control/decisions.jsonl")[1:]
    begin, end = window(runtime / "control", every_map, fault)
    maps = [m for m in every_map if begin <= m["publication_wall_s"] <= end]
    times = [m["publication_wall_s"] for m in maps]
    rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    compute, delay = spread([m["compute_wall_s"] for m in maps]), spread([m["latency_sim_s"] for m in maps])
    step = spread([s["step_s"] for s in steps if not fault or s["wall_s"] <= fault])
    states = [d["decision"]["state"] for d in decisions]
    facts.update(window_s=end - begin, maps=len(maps), map_rate_hz=rate, map_compute_s=compute, map_delay_s=delay, control_step_s=step,
                 decisions=len(decisions), states={s: states.count(s) for s in sorted(set(states))},
                 no_safe_action=sum(e["event"] == "p9_no_safe_action" for d in decisions for e in d["decision"].get("events", [])))
    p = LIMITS["performance"]
    f.check(rate >= p["snapshot_rate_min_hz"], "map_rate:%.2f" % rate)
    f.check(compute and compute["p99"] <= p["perception_compute_p99_s"] and compute["max"] <= p["perception_compute_max_s"], "map_compute")
    f.check(delay and delay["p95"] <= p["snapshot_latency_p95_sim_s"] and delay["max"] <= p["snapshot_latency_max_sim_s"], "map_delay")
    f.check(all(m["receipt_gap_max_wall_s"] <= p["perception_receipt_gap_max_wall_s"] for m in maps), "a_long_time_without_an_image")
    f.check([m["observation_id"] for m in every_map] == list(range(1, len(every_map) + 1)), "a_map_is_missing")
    if ending == "rehearsed":
        f.check(not steps and not decisions, "control_acted_in_a_rehearsal")
        f.check(sum(e["event"] == "start_gate_passed" for e in events) == 1, "start_gate_not_passed_once")
    else:
        f.check(step and step["max"] <= CONTROL_STEP_S, "control_step:%s" % (step and step["max"]))
        f.check(mode == "replay" or sum(e["event"] == "start_gate_passed" for e in events) == 1, "start_gate_not_passed_once")

    sent = [e for e in events if e["event"] in ("setpoint", "command_sent")]
    mine = [e["fields"]["command"] for e in sent if e["event"] == "command_sent"]
    before = [e["fields"]["command"] for e in sent if e["event"] == "command_sent" and (not fault or when(e) <= fault)]
    f.check(before == commands, "commands_sent:%s" % before)
    facts["commands"] = mine
    if ending == "killed":
        f.check(not [e for e in events + steps if when(e) and when(e) > fault], "a_record_after_the_kill")
        return f, facts
    results = {n: load(runtime / n / "result.json") for n in READS}
    for name, r in results.items():
        f.check(r.get("records_complete") is True and r.get("error", "?") is None, "records_incomplete:" + name)
    control = results["control"]
    facts.update(outcome=control.get("outcome"), failure=control.get("failure") or control.get("refused"))
    f.check(control.get("outcome") == outcome, "control_ended_as:%s:%s" % (control.get("outcome"), facts["failure"]))
    f.check(control.get("steps") == len(steps) and results["perception"].get("maps") == len(every_map), "a_record_is_missing")
    f.check((control.get("mission") or {}).get("goal_reached_sim_s") is not None or ending != "completed", "goal_not_reached")
    if ending == "cut":
        later = [e for e in sent if when(e) > restored]
        f.check(not later, "control_sent_again_after_the_cut:%d" % len(later))
        facts["runtime_noticed_after_s"] = next((when(e) - fault for e in events if e["event"] == "abort" and when(e)), None)
        f.check(mine in (commands, commands + [LAND]), "commands_after_the_cut:%s" % mine)  # at most one LAND, into the cut cable
    return f, facts


def limits_held(result):
    """`limits.Groups.result()`: the small computer's limits, and that nothing died of them."""
    group = result["groups"]["all"]
    ok = result["processors"] == 6 and result["memory_max_bytes"] == 4 * 1024 ** 3 and group["killed_for_memory"] == 0
    return ok, {"processor_time_s": group["cpu_s"], "memory_peak_mb": group["memory_peak_bytes"] / 1024 ** 2}


# ---- the simulator's side --------------------------------------------------------------------------------------------------
def scenario(name):
    for path in (HERE / "scenarios.json", SIM / "px4_gazebo_p9/configs/p9_scenarios.json"):
        for s in load(path).get("scenarios", []):
            if s["id"] == name:
                return s
    raise KeyError(name)


def truth(run, scn, ending, f):
    """P9's truth checks, unchanged, for the whole recording: also during a landing that PX4 does by itself."""
    rows, contacts = read(run / "p9/truth_poses.jsonl"), read(run / "p9/contacts.jsonl")
    closed, series = load(run / "p9/truth-closed.json"), P9E.clearance_series(rows, scn, VEHICLE)
    f.check(closed.get("error", "?") is None and closed.get("incomplete_rows") == 0 and len(rows) == closed.get("pose_rows") and series,
            "truth_record_incomplete")
    if not series:
        return {}
    gap = max((b[0] - a[0] for a, b in zip(series, series[1:])), default=math.inf)
    hits = [c for c in contacts if any(VEHICLE in a or VEHICLE in b for a, b, _ in c["contacts"])]
    clearance = min(min(s[1], s[2]) for s in series)
    height, last = max(s[4][2] for s in series), series[-1][4]
    out = {"contacts": len(hits), "min_clearance_m": clearance if math.isfinite(clearance) else None, "imminent": P9E.imminent(series),
           "obstacle_deviation_m": P9E.envelope_compliance(rows, scn), "max_height_m": height, "longest_gap_s": gap,
           "last_position_m": list(last), "goal_distance_m": math.dist(last[:2], scn["mission"]["goal"])}
    f.check(not hits, "contact")
    f.check(clearance >= LIMITS["safety"]["min_truth_clearance_m"], "clearance:%.3f" % clearance)
    f.check(out["imminent"] == 0, "imminent_contact")
    f.check(out["obstacle_deviation_m"] <= P9E.H9_TOLERANCE_M, "obstacle_left_its_path")
    f.check(gap <= LIMITS["safety"]["truth_pose_interval_max_s"], "truth_gap:%.3f" % gap)
    f.check(height <= MAX_HEIGHT_M, "height:%.2f" % height)
    if ending == "rehearsed":
        f.check(height < 0.05 and math.hypot(*last[:2]) < 0.05, "the_vehicle_moved_in_a_rehearsal")
    return out


def px4_log(summary):
    """The accepted facts, PX4's flight mode over time: [(simulation s, mode, failsafe, armed)], and the runtime's last message.

    Only the runtime sends `offboard_control_mode`, with every setpoint. `trajectory_setpoint` cannot be used: PX4 publishes it
    itself while it holds or lands."""
    import collect_p2_evidence
    import p7_classify
    facts = p7_classify.p2_ulog_facts(summary)
    _, streams = collect_p2_evidence.read_ulog(summary["ulog_files"][0]["path"], flight=True)
    modes = [(s["timestamp"] / 1e6, s["nav_state"], bool(s["failsafe"]), s["arming_state"] == 2) for s in streams["vehicle_status"]]
    return facts, modes, max((s["timestamp"] / 1e6 for s in streams["offboard_control_mode"]), default=None)


def px4(summary, ending, fault_sim, f, log=None):
    """`log`: `px4_log`'s answer, for tests."""
    import p7_classify
    facts, modes, last_wanted = log or px4_log(summary)
    if not facts:
        f.check(False, "px4_log_unreadable")
        return {}
    out = {**facts, "log_files": len(summary.get("ulog_files") or [])}
    f.check(facts["final_landed"] and facts["final_disarmed"], "not_landed_and_disarmed")
    if ending == "completed":
        f.extend(p7_classify.p2_ulog_failures(facts))
        return out
    f.check(facts["own_commands"] == ENDINGS[ending][2], "px4_received_commands:%s" % facts["own_commands"])
    if ending == "rehearsed":
        f.check(not any(m[3] for m in modes) and last_wanted is None and not facts["failsafe_observed"], "px4_reacted_in_a_rehearsal")
        return out
    down = next((m[0] for m in modes if m[0] > fault_sim and not m[3]), math.inf)
    after = [m for m in modes if fault_sim < m[0] < down]  # armed; on the ground PX4 may show any mode
    landing = next((m[0] for m in after if m[1] == NAV_LAND), None)
    out.update(modes_after_the_fault=sorted({m[1] for m in after}), landing_after_s=None if landing is None else landing - fault_sim,
               last_onboard_message_after_s=None if last_wanted is None else last_wanted - fault_sim,
               disarmed_after_s=down - fault_sim if math.isfinite(down) else None)
    f.check(landing is not None and facts["failsafe_observed"], "px4_did_not_land_by_itself")
    f.check({m[1] for m in after} <= {NAV_OFFBOARD, NAV_LAND}, "px4_used_another_mode:%s" % out["modes_after_the_fault"])
    f.check(landing is None or all(m[1] == NAV_LAND for m in after if m[0] > landing), "px4_left_the_landing")
    f.check(not any(m[3] for m in modes if m[0] > down), "px4_was_armed_again")
    f.check(last_wanted is not None and last_wanted <= fault_sim + IN_FLIGHT_S, "px4_heard_the_runtime_after_the_fault")
    return out


def commands_on_the_link(run, summary, gcs, fault_ns, f):
    """P3's policy over every captured MAVLink command. Without a ground station there must be no trace of one."""
    from p3_mavlink import evaluate_policy
    closed, effective = load(run / "mavlink/closed.json"), summary["native_command_policy"]
    startup = summary["startup"]["origin_monotonic_ns"] + int(effective["policy"].get("startup_wall_s", 0) * 1e9)
    at = {t["to"]: int(t["monotonic_s"] * 1e9) for t in (summary.get("controller_result") or {}).get("transitions", [])}
    landing = (at["REQUEST_LAND"], at["COMPLETE"]) if {"REQUEST_LAND", "COMPLETE"} <= set(at) else None
    if fault_ns:  # PX4 lands by itself: from the fault to the end of the capture
        landing = (fault_ns, max([fault_ns] + [r["monotonic_ns"] for r in closed.get("frames_of_interest", [])]))
    result = evaluate_policy(closed, effective, startup, landing)
    items = list(result["failures"])
    if not gcs:
        f.check(result["gcs_heartbeats"] == 0 and not result["allowed_frames"], "a_ground_station_was_there")
        items = [i for i in items if i != "gcs_heartbeat_not_observed"]
    f.extend("native_commands:" + i for i in items)
    return {k: result[k] for k in ("gcs_heartbeats", "allowed_frames", "violation_count")}


def processes(run, summary, ending, f):
    """P3's rules for files and processes. The sealed side is judged apart when it was killed on purpose."""
    import p3_evaluate
    from p3_stream_eval import Failures as Accepted, native_rtf
    records = summary.get("processes", [])
    killed = [p for p in records if p["name"] == BOX] if ending == "killed" else []
    out, collected = {}, Accepted()
    p3_evaluate.common(run, {**summary, "processes": [p for p in records if p not in killed]}, collected, out)
    f.extend(collected.items)
    f.check(not summary.get("shutdown_errors"), "shutdown:%s" % summary.get("shutdown_errors"))
    if ending == "killed":
        f.check(len(killed) == 1 and killed[0]["reaped"] and killed[0]["exit_code"] != 0 and not killed[0]["remaining_group_members"],
                "the_killed_side_left_something")
    renderer, rtf = summary.get("renderer") or {}, native_rtf(run)
    f.check(renderer.get("identified") is True and renderer.get("software") is False, "renderer")
    f.check(rtf and rtf["rtf"] >= MIN_RTF, "real_time_factor:%s" % (rtf and round(rtf["rtf"], 3)))
    return {"real_time_factor": rtf and rtf["rtf"], "processes": len(records)}


# ---- both sides together ---------------------------------------------------------------------------------------------------
def across(run, folder, fault):
    """Images made and received, and the time from the image to the wanted position, in the clock that both sides share."""
    f, runtime = Failures(), Path(folder) / "runtime"
    headers, every_map = read(run / "source/depth-headers.jsonl"), read(runtime / "perception/local_map.jsonl")
    begin, end = window(runtime / "control", every_map, fault)
    maps = [m for m in every_map if begin <= m["publication_wall_s"] <= end]
    if len(maps) < 2 or not headers:
        return ["no_images"], {}
    stamps, seen = sorted(h["stamp_ns"] for h in headers), {h["stamp_ns"]: h["receipt_monotonic_ns"] / 1e9 for h in headers}
    made = bisect_right(stamps, maps[-1]["acquisition_stamp_ns"]) - bisect_right(stamps, maps[0]["acquisition_stamp_ns"])
    received = maps[-1]["receipt_id"] - maps[0]["receipt_id"]
    f.check(made == received, "images_lost:%d_of_%d" % (made - received, made))
    f.check(all(m["acquisition_stamp_ns"] in seen for m in maps), "an_image_that_the_simulator_never_made")
    by_id = {m["observation_id"]: m for m in maps if m["acquisition_stamp_ns"] in seen}
    sent = {e["sim_s"]: e["publication"]["entry_wall_s"] for e in read(runtime / "control/control_events.jsonl") if e["event"] == "setpoint"}
    pairs = [(by_id[d["snapshot"]["observation_id"]], sent[d["sim_s"]]) for d in read(runtime / "control/decisions.jsonl")[1:]
             if d["snapshot"]["observation_id"] in by_id and d["sim_s"] in sent]
    chain = {"image_to_map_s": spread([m["publication_wall_s"] - seen[m["acquisition_stamp_ns"]] for m in by_id.values()]),
             "map_to_setpoint_s": spread([wall - m["publication_wall_s"] for m, wall in pairs]),
             "image_to_setpoint_s": spread([wall - seen[m["acquisition_stamp_ns"]] for m, wall in pairs])}
    return f, {"images_made": made, "images_received": received, **chain}


def recorders(run, f):
    depth, lidar = load(run / "sensors/depth-recorder-closed.json"), load(run / "p9/lidar-closed.json")
    f.check(depth.get("error", "?") is None and (depth.get("recorder_closed") or {}).get("complete") is True, "depth_recorder")
    f.check(lidar.get("error", "?") is None and lidar.get("subscribed") is True and lidar.get("info_changed") == 0 and lidar.get("scans"), "lidar_recorder")
    return {"images": depth.get("images"), "scans": lidar.get("scans")}


def evaluate(run, log=None):
    run = Path(run)
    summary = load(run / "summary.json")
    m4a, f = summary["m4a"], Failures()
    ending, fault = m4a["ending"], m4a.get("fault") or {}
    moment, folder = fault.get("monotonic_s"), run / "onboard"
    out = {"contract": CONTRACT, "run": run.name, "flight": m4a["flight"], "scenario": m4a["scenario"], "ending": ending}
    f.check(summary.get("status") == "passed", "runner:%s" % summary.get("failure"))
    out["simulator"] = processes(run, summary, ending, f)
    out["truth"] = truth(run, scenario(m4a["scenario"]), ending, f)
    out["px4"] = px4(summary, ending, fault.get("sim_s"), f, log)
    out["commands"] = commands_on_the_link(run, summary, m4a["ground_station"], int(moment * 1e9) if moment else None, f)
    out["recorders"] = recorders(run, f)
    found, out["onboard"] = onboard_side(folder, ending, moment, fault.get("restored_monotonic_s"))
    f.extend("onboard:" + x for x in found)
    ok, out["small_computer"] = limits_held(m4a["limits"])
    f.check(ok, "small_computer_limits")
    found, out["across"] = across(run, folder, moment)
    f.extend(found)
    for state in m4a.get("must_use") or []:
        f.check(out["onboard"]["states"].get(state), "never_used:" + state)
    return {**out, "failures": list(f), "passed": not f}


def reason(run):
    """Why the runner itself stopped, for a flight that left too little to judge."""
    try:
        said = load(run / "summary.json").get("failure")
    except ValueError:
        said = "summary_unreadable"
    return ["runner:%s" % said] if said else []


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    try:
        result = evaluate(args.run)
    except Exception as exc:  # missing evidence is a failed flight, never a missing answer
        result = {"contract": CONTRACT, "run": args.run.name, "passed": False,
                  "failures": reason(args.run) + ["evidence:%s:%s" % (type(exc).__name__, exc)]}
    text = json.dumps(result, indent=1)
    if args.out:
        with args.out.open("x") as stream:  # the first evaluation stays
            stream.write(text + "\n")
    print(text)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
