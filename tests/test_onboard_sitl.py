"""P10-M4A step 1: the sealed onboard side, the cable and the independent evaluator (scope amendment §4). No PX4, no Gazebo.

The whole chain with a recorded flight is tried by `onboard/sitl/offline.py`, which takes about two minutes per flight.
"""
import copy
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
SITL = ROOT / "onboard/sitl"
sys.path[:0] = [str(SITL), str(ROOT / "onboard/tools")]
import candidate  # noqa: E402
import depth_recorder  # noqa: E402
import evaluate  # noqa: E402
import gws_format  # noqa: E402  (its folder is on the path through depth_recorder)

LINUX = sys.platform == "linux"
WORK = Path(os.environ.get("GWM_SIM_ROOT", Path.home() / "uav_autonomy"))
FLIGHTS = {name: WORK / "runs" / run for name, run in (("S-2", "20261219T031130Z-p9-S-2-20d43cc2"), ("D1-1", "20261213T071137Z-p9-D1-1-db52b0d1"))}
needs_flights = pytest.mark.skipif(not all(p.exists() for p in FLIGHTS.values()), reason="the recorded flights are not on this machine")
FAULT, RESTORED = 105.0, 108.0  # monotonic seconds of the invented flight below, which runs from 100 to 110


def jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def said(failures, text):
    return any(text in f for f in failures)


# ---- the lists ------------------------------------------------------------------------------------------------------------
def test_the_flights_are_the_five_approved_ones():
    doc = candidate.flights()
    rows = [(f["scenario"], f["ground_station"], f["ending"]) for f in doc["flights"]]
    assert rows == [("S-2", False, "completed"), ("D1-1", True, "completed"), ("M12190007-D2-20", True, "completed"),
                    ("S-2", True, "killed"), ("S-2", True, "cut")]
    assert doc["flights"][2]["must_use"] == ["SIDESTEP"] and [f["onboard_first"] for f in doc["rehearsals"]] == [False, True, False]
    assert [f["name"] for f in doc["rehearsals"] + doc["flights"] if not f["ground_station"]] == ["r3-no-ground-station", "1-no-ground-station"]
    assert all(f["ending"] == "rehearsed" for f in doc["rehearsals"])
    assert all(evaluate.scenario(f["scenario"])["id"] == f["scenario"] for f in doc["flights"])
    assert evaluate.scenario("M12190007-D2-20")["sha256"].startswith("515932646d50")
    assert candidate.OWNER.read_bytes() == candidate.P3_OWNER.read_bytes()


def test_an_authorization_covers_only_what_it_names(tmp_path):
    doc = {"development": False, "flights": candidate.flights()}
    good = {"contract": candidate.AUTHORIZATION, "candidate_sha256": "a" * 64, "authorized": True, "authorized_by": "someone",
            "simulation_only": True, "flights": ["1-no-ground-station"]}

    def check(name="1-no-ground-station", development=False, **change):
        (tmp_path / "a.json").write_text(json.dumps({**good, **change}))
        return candidate.require_authorization(tmp_path / "a.json", "a" * 64, {**doc, "development": development}, name)
    assert check()["flights"] == ["1-no-ground-station"]
    for wrong in ({"candidate_sha256": "b" * 64}, {"authorized": False}, {"authorized_by": ""}, {"simulation_only": False}, {"flights": []},
                  {"flights": ["r1-simulator-first"]}, {"name": "2-crossing"}, {"development": True}, {"contract": "p9-runtime-authorization-v1"}):
        with pytest.raises(PermissionError):
            check(**wrong)
    (tmp_path / "state").mkdir()
    candidate.consume(tmp_path, "a" * 64, tmp_path / "a.json", "1-no-ground-station")
    with pytest.raises(Exception):  # it can start only once
        candidate.consume(tmp_path, "a" * 64, tmp_path / "a.json", "1-no-ground-station")


def test_a_frozen_candidate_is_verified_from_its_file(monkeypatch, tmp_path):
    """Frozen, read back and compared, with a small image. P9's candidate and the worlds are checked on the computer that flies."""
    import image
    folder = tmp_path / "image"
    folder.mkdir()
    (folder / "file").write_text("x")
    plain = lambda path: hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    (folder / "IMAGE.json").write_text(json.dumps({"tree_sha256": image.tree(folder)[0], "packages": {}, "inside_sha256": plain(SITL / "inside.py"),
                                                   "runtime": {"files": {p: plain(ROOT / p) for p in image.package.files()}}}))
    approval = {"candidate_phase": "P10-M4A test", "development_only": True}
    monkeypatch.setattr(candidate.p9_manifest, "verify_current", lambda root, path: ({}, candidate.P9_SHA256))
    monkeypatch.setattr(candidate, "load_policy", lambda path, name, a: {"name": name, "approval": approval, "approval_path": str(a)})
    monkeypatch.setattr(candidate, "worlds", lambda root: {})
    monkeypatch.setattr(image, "installed_differences", lambda built: {})
    out = tmp_path / "candidate.json"
    sha = candidate.freeze(tmp_path, out, folder, tmp_path / "approval.json", True)
    doc, again = candidate.verify_current(tmp_path, out)
    assert again == sha and doc["development"] is True and "onboard/sitl/runner.py" in doc["sources"]
    with pytest.raises(PermissionError):  # a development approval is not for the flights
        candidate.freeze(tmp_path, tmp_path / "other.json", folder, tmp_path / "approval.json", False)
    (folder / "file").write_text("y")
    with pytest.raises(ValueError, match="has changed"):
        candidate.verify_current(tmp_path, out)


# ---- the evaluator: the onboard side ---------------------------------------------------------------------------------------
def onboard_records(folder, ending):
    """The records of a small invented flight. The gate passes at 100.0; commands go out at 101, 102 and 109."""
    end = {"killed": FAULT, "cut": 110.0}.get(ending, 110.0)
    rehearsal, side = ending == "rehearsed", folder / "side.jsonl"
    say = [{"event": "side_started", "network": ["lo", "brd0"]}, {"event": "agent_started"}, {"event": "runtime_started"}]
    if ending != "killed":
        say += [{"event": "runtime_ended", "exit_code": 1 if ending == "cut" else 0, "asked": False},
                {"event": "agent_ended", "exit_code": 0, "asked": True}, {"event": "side_ended"}]
    jsonl(side, say)
    maps = [{"observation_id": i + 1, "receipt_id": 1 + 3 * i, "acquisition_stamp_ns": 100_000_000 * i, "publication_wall_s": 100.0 + i / 10,
             "compute_wall_s": 0.01, "latency_sim_s": 0.04, "receipt_gap_max_wall_s": 0.04} for i in range(int((end - 100) * 10))]
    jsonl(folder / "runtime/perception/local_map.jsonl", maps)
    last = {"cut": FAULT + 1, "killed": FAULT}.get(ending, end)
    walls = [] if rehearsal else [round(100 + i / 20, 3) for i in range(1, int((last - 100) * 20))]
    events = [{"event": "start_gate_passed", "wall_s": 100.0, "sim_s": 0.0}]
    events += [{"event": "setpoint", "wall_s": w, "sim_s": round(w - 100, 3), "publication": {"entry_wall_s": w}} for w in walls]
    commands = [] if rehearsal else [(101.0, 176), (102.0, 400)] + ([(109.0, 21)] if ending == "completed" else [])
    events += [{"event": "command_sent", "wall_s": w, "sim_s": w - 100, "fields": {"command": c}} for w, c in commands]
    if ending == "cut":
        events.append({"event": "abort", "wall_s": FAULT + 1.0, "sim_s": 6.0})
    jsonl(folder / "runtime/control/control_events.jsonl", events)
    steps = [{"wall_s": w, "sim_s": round(w - 100, 3), "step_s": 0.002, "gap_s": 0.05, "phase": "TRANSIT"} for w in walls]
    jsonl(folder / "runtime/control/control_steps.jsonl", steps)
    decisions = [{"kind": "header"}] + [{"sim_s": round(w - 100, 3), "snapshot": {"observation_id": 1 + int((w - 100) * 10)}, "decision": {"state": "NORMAL"}}
                                        for w in walls[1::2]]
    jsonl(folder / "runtime/control/decisions.jsonl", decisions)
    for name in evaluate.READS:
        topics = sorted(evaluate.READS[name] | {"/px4_71/fmu/out/" + t for t in evaluate.PX4_READS[name]})
        (folder / "runtime" / name).mkdir(exist_ok=True)
        (folder / "runtime" / name / "process.json").write_text(json.dumps({"subscriptions": topics, "libraries": ["/opt/ros/jazzy/lib/librcl.so"]}))
        if ending == "killed":
            continue
        result = {"records_complete": True, "error": None}
        if name == "control":
            result.update(outcome=evaluate.ENDINGS[ending][0], failure="clock_stalled" if ending == "cut" else None, steps=len(steps),
                          mission={"goal_reached_sim_s": 8.0 if ending == "completed" else None})
        if name == "perception":
            result.update(maps=len(maps))
        (folder / "runtime" / name / "result.json").write_text(json.dumps(result))
    return folder


def judge(folder, ending):
    fault, restored = {"killed": (FAULT, None), "cut": (FAULT, RESTORED)}.get(ending, (None, None))
    return evaluate.onboard_side(folder, ending, fault, restored)


@pytest.mark.parametrize("ending", ["completed", "rehearsed", "killed", "cut"])
def test_good_onboard_records_are_accepted(tmp_path, ending):
    failures, facts = judge(onboard_records(tmp_path / "o", ending), ending)
    assert failures == [] and 9.9 < facts["map_rate_hz"] < 10.1
    if ending == "cut":
        assert facts["runtime_noticed_after_s"] == 1.0


def change_rows(name, edit):
    def run(folder):
        path = folder / "runtime" / name
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        jsonl(path, edit(rows) or rows)
    return run


def change_json(name, **values):
    def run(folder):
        path = folder / "runtime" / name
        path.write_text(json.dumps({**json.loads(path.read_text()), **values}))
    return run


def late(event, wall):
    return lambda rows: rows + [{"event": event, "wall_s": wall, "sim_s": wall - 100, "fields": {"command": 176}, "publication": {"entry_wall_s": wall}}]


def set_field(index, **values):
    return lambda rows: rows[index].update(values)


SUBSCRIPTIONS = sorted(evaluate.READS["control"] | {"/px4_71/fmu/out/" + t for t in evaluate.PX4_READS["control"]})


@pytest.mark.parametrize("ending,damage,expected", [
    ("completed", change_rows("perception/local_map.jsonl", lambda r: r[:40] + r[41:]), "a_map_is_missing"),
    ("completed", change_rows("perception/local_map.jsonl", set_field(50, compute_wall_s=0.095)), "map_compute"),
    ("completed", change_rows("perception/local_map.jsonl", set_field(50, latency_sim_s=0.26)), "map_delay"),
    ("completed", change_rows("perception/local_map.jsonl", set_field(50, receipt_gap_max_wall_s=1.2)), "a_long_time_without_an_image"),
    ("completed", change_rows("perception/local_map.jsonl", lambda r: [{**m, "publication_wall_s": 100 + i / 7} for i, m in enumerate(r)]), "map_rate"),
    ("completed", change_rows("control/control_steps.jsonl", set_field(7, step_s=0.051)), "control_step"),
    ("completed", change_rows("control/control_events.jsonl", lambda r: [e for e in r if e.get("fields") != {"command": 21}]), "commands_sent"),
    ("completed", change_rows("control/control_events.jsonl", late("command_sent", 109.5)), "commands_sent"),
    ("completed", change_rows("control/control_events.jsonl", lambda r: r[1:]), "start_gate_not_passed_once"),
    ("completed", change_json("control/result.json", outcome="failed"), "control_ended_as"),
    ("completed", change_json("control/result.json", mission={}), "goal_not_reached"),
    ("completed", change_json("perception/result.json", records_complete=False), "records_incomplete:perception"),
    ("completed", change_json("perception/result.json", maps=5), "a_record_is_missing"),
    ("completed", change_json("perception/process.json", libraries=["/usr/lib/x86_64-linux-gnu/libgz-transport13.so.13"]), "gazebo_loaded:perception"),
    ("completed", change_json("control/process.json", subscriptions=SUBSCRIPTIONS + ["/gwm/p9/truth"]), "subscriptions_differ:control"),
    ("completed", change_json("control/process.json", subscriptions=SUBSCRIPTIONS[1:]), "subscriptions_differ:control"),
    ("rehearsed", change_rows("control/control_events.jsonl", late("command_sent", 104.0)), "commands_sent"),
    ("rehearsed", change_rows("control/control_steps.jsonl", lambda r: [{"wall_s": 101, "step_s": 0.001}]), "control_acted_in_a_rehearsal"),
    ("killed", change_rows("control/control_events.jsonl", late("setpoint", FAULT + 0.1)), "a_record_after_the_kill"),
    ("cut", change_rows("control/control_events.jsonl", late("setpoint", RESTORED + 0.1)), "control_sent_again_after_the_cut"),
    ("cut", change_rows("control/control_events.jsonl", late("command_sent", RESTORED + 0.1)), "commands_after_the_cut"),
    ("cut", change_json("control/result.json", outcome="completed"), "control_ended_as"),
])
def test_damaged_onboard_records_are_rejected(tmp_path, ending, damage, expected):
    folder = onboard_records(tmp_path / "o", ending)
    damage(folder)
    failures, _ = judge(folder, ending)
    assert said(failures, expected), failures


def test_an_onboard_side_that_ends_wrongly_is_rejected(tmp_path):
    folder = onboard_records(tmp_path / "o", "completed")
    rows = [json.loads(line) for line in (folder / "side.jsonl").read_text().splitlines()]
    for index, values, expected in ((3, {"exit_code": 1}, "runtime_exit"), (3, {"asked": True}, "runtime_exit"), (4, {"asked": False}, "agent_exit"),
                                    (0, {"network": ["lo", "brd0", "eth0"]}, "another_network"), (5, {"event": "x"}, "did_not_end_in_order")):
        damaged = copy.deepcopy(rows)
        damaged[index].update(values)
        jsonl(folder / "side.jsonl", damaged)
        assert said(judge(folder, "completed")[0], expected)
    jsonl(folder / "side.jsonl", rows)
    assert said(judge(folder, "killed")[0], "ended_before_the_kill")
    group = {"cpu_s": 60.0, "memory_peak_bytes": 3 << 20, "killed_for_memory": 0}
    held = {"processors": 6, "memory_max_bytes": 4 << 30, "groups": {"all": group}}
    assert evaluate.limits_held(held)[0]
    for wrong in ({"processors": 8}, {"memory_max_bytes": 8 << 30}, {"groups": {"all": {**group, "killed_for_memory": 1}}}):
        assert not evaluate.limits_held({**held, **wrong})[0]


def test_lost_images_and_the_time_to_px4(tmp_path):
    onboard_records(tmp_path / "onboard", "completed")
    made = [{"stamp_ns": round(1e8 * i / 3), "receipt_monotonic_ns": round((99.96 + i / 30) * 1e9)} for i in range(320)]
    for row, i in zip(made[::3], range(200)):
        row["stamp_ns"] = 100_000_000 * i
    jsonl(tmp_path / "source/depth-headers.jsonl", made)
    failures, facts = evaluate.across(tmp_path, tmp_path / "onboard", None)
    assert failures == [] and facts["images_made"] == facts["images_received"] == 297
    assert facts["image_to_map_s"]["max"] == pytest.approx(0.04, abs=1e-6) and 0.03 < facts["image_to_setpoint_s"]["p50"] < 0.15
    jsonl(tmp_path / "source/depth-headers.jsonl", made + [{"stamp_ns": 450_000_000, "receipt_monotonic_ns": 1}])
    assert said(evaluate.across(tmp_path, tmp_path / "onboard", None)[0], "images_lost:1_of_298")
    jsonl(tmp_path / "source/depth-headers.jsonl", made[:30] + made[31:])
    assert said(evaluate.across(tmp_path, tmp_path / "onboard", None)[0], "never_made")


# ---- the evaluator: the simulator's side -----------------------------------------------------------------------------------
def truth(tmp_path, ending="completed", edit=None, contacts=(), scenario="S-2", rows=None):
    if rows is None:
        way = [0.0] * 300 if ending == "rehearsed" else [i * 8 / 299 for i in range(300)]
        rows = [{"stamp_ns": 36_000_000 * i, "poses": {evaluate.VEHICLE: {"position": [x, -0.9 * math.sin(x * math.pi / 8), 0.0 if ending == "rehearsed" else 2.0], "q_wxyz": [1, 0, 0, 0]}}}
                for i, x in enumerate(way)]
    closed = {"error": None, "incomplete_rows": 0, "pose_rows": len(rows)}
    if edit:
        rows = edit(rows) or rows
    jsonl(tmp_path / "p9/truth_poses.jsonl", rows)
    jsonl(tmp_path / "p9/contacts.jsonl", contacts)
    (tmp_path / "p9/truth-closed.json").write_text(json.dumps(closed))
    failures = evaluate.Failures()
    return failures, evaluate.truth(tmp_path, evaluate.scenario(scenario), ending, failures)


def place(index, position):
    def edit(rows):
        rows[index]["poses"][evaluate.VEHICLE]["position"] = position
    return edit


def test_the_truth_checks(tmp_path):
    good, facts = truth(tmp_path)
    assert good == [] and facts["goal_distance_m"] < 1e-9 and 0.2 < facts["min_clearance_m"] < 1
    assert truth(tmp_path, "rehearsed")[0] == []
    assert said(truth(tmp_path, edit=place(180, [4.8, -0.9, 3.01]))[0], "height")
    assert said(truth(tmp_path, edit=place(180, [4.8, -0.1, 2.0]))[0], "clearance:")
    assert said(truth(tmp_path, edit=lambda r: r[:100] + r[101:])[0], "truth_record_incomplete")
    assert said(truth(tmp_path, edit=lambda r: r[:100] + r[101:])[0], "truth_gap")
    hit = {"contacts": [["x500_depth_71::base_link::c", "p7_box_0::obstacle_link::collision", 1]]}
    assert said(truth(tmp_path, contacts=[hit])[0], "contact")
    assert said(truth(tmp_path, "rehearsed", edit=place(200, [0.0, 0.0, 0.2]))[0], "moved_in_a_rehearsal")


def facts(**change):
    return {"own_commands": [176, 400, 21], "final_disarmed": True, "final_landed": True, "failsafe_observed": False, **change}


LANDING = [(80 + i / 10, 14, False, True) for i in range(11)] + [(81.1 + i / 10, 18, True, True) for i in range(40)] + [(85.2, 4, False, False)]
ALONE = facts(own_commands=[176, 400], failsafe_observed=True)


@pytest.mark.parametrize("ending,log,expected", [
    ("completed", (facts(), [], None), None),
    ("completed", (facts(failsafe_observed=True), [], None), "failsafe"),
    ("completed", (facts(final_landed=False), [], None), "not_landed"),
    ("completed", (facts(own_commands=[176, 400]), [], None), "command"),
    ("rehearsed", (facts(own_commands=[]), [(1, 4, False, False)], None), None),
    ("rehearsed", (facts(own_commands=[]), [(1, 4, False, True)], None), "px4_reacted"),
    ("rehearsed", (facts(own_commands=[]), [], 12.0), "px4_reacted"),
    ("killed", (ALONE, LANDING, 80.05), None),
    ("cut", (ALONE, LANDING, 80.05), None),
    ("cut", (ALONE, LANDING, 83.1), "heard_the_runtime_after"),
    ("cut", (ALONE, LANDING[:30] + [(82.9, 14, False, True)] + LANDING[30:], 80.05), "left_the_landing"),
    ("killed", (ALONE, [(t, 5 if m == 18 else m, f, a) for t, m, f, a in LANDING], 80.05), "did_not_land_by_itself"),
    ("killed", (ALONE, LANDING + [(88.0, 14, False, True)], 80.05), "armed_again"),
    ("killed", ({**ALONE, "own_commands": [176, 400, 21]}, LANDING, 80.05), "px4_received_commands"),
])
def test_the_px4_log_checks(ending, log, expected):
    failures = evaluate.Failures()
    found = evaluate.px4({}, ending, 80.0, failures, log)
    assert failures == [] if expected is None else said(failures, expected), failures
    if ending == "killed" and expected is None:
        assert found["landing_after_s"] == pytest.approx(1.1) and found["disarmed_after_s"] == pytest.approx(5.2)


@needs_flights
@pytest.mark.parametrize("name", FLIGHTS)
def test_recorded_flights_are_accepted_and_damaged_ones_rejected(name, tmp_path):
    """P9's accepted flights through the simulator's side: unchanged, and then with one thing wrong at a time."""
    run = FLIGHTS[name]
    summary, f = evaluate.load(run / "summary.json"), evaluate.Failures()
    assert evaluate.processes(run, summary, "completed", f)["real_time_factor"] > 0.99
    assert evaluate.truth(run, evaluate.scenario(name), "completed", f)["goal_distance_m"] < 0.1
    assert evaluate.commands_on_the_link(run, summary, True, None, f)["gcs_heartbeats"] > 100
    assert f == []
    python = WORK / "venv-px4/bin/python"
    if python.exists():  # only this one can read PX4's log
        code = "import sys, json; sys.path.insert(0, %r); import evaluate; print(json.dumps(evaluate.px4_log(evaluate.load(%r))))" % (str(SITL), str(run / "summary.json"))
        log = json.loads(subprocess.run([str(python), "-B", "-c", code], capture_output=True, text=True, check=True).stdout.splitlines()[-1])
        evaluate.px4(summary, "completed", None, f, log)
        assert f == [] and len(log[1]) > 50
        assert log[2] < next(m[0] for m in log[1] if m[1] == evaluate.NAV_LAND) + 1  # not PX4's own setpoints while it lands
        evaluate.px4(summary, "killed", 80.0, f, log)
        assert said(f, "did_not_land_by_itself") and said(f, "heard_the_runtime_after")
    f = evaluate.Failures()  # the ground station was there, so the flight without one would not pass
    evaluate.commands_on_the_link(run, summary, False, None, f)
    assert said(f, "a_ground_station_was_there")
    f = evaluate.Failures()
    bad = {**summary, "processes": [{**p, "exit_code": 1} if p["name"] == "clock-bridge" else p for p in summary["processes"]],
           "residual_namespace_processes": [{"pid": 9}], "shutdown_errors": ["x"], "renderer": {"identified": True, "software": True},
           "artifacts": [{**summary["artifacts"][0], "sha256": "0" * 64}] + summary["artifacts"][1:]}
    evaluate.processes(run, bad, "completed", f)
    for expected in ("cleanup:clock-bridge", "residual", "shutdown", "renderer", "artifact_hash_changed"):
        assert said(f, expected), f
    rows = evaluate.read(run / "p9/truth_poses.jsonl")
    if name == "D1-1":  # the obstacle leaves its path, then the vehicle meets it
        o = next(k for k in rows[0]["poses"] if k != evaluate.VEHICLE)
        moved = copy.deepcopy(rows)
        moved[3000]["poses"][o]["position"][0] += 0.06
        assert said(truth(tmp_path, scenario=name, rows=moved)[0], "left_its_path")
        moved[3000]["poses"][evaluate.VEHICLE]["position"][:2] = moved[3000]["poses"][o]["position"][:2]
        assert {"clearance", "contact"} & {x.split(":")[0] for x in truth(tmp_path, scenario=name, rows=moved)[0]}


@needs_flights
def test_the_whole_evaluation_of_one_flight(tmp_path):
    """P9's S-2 for the simulator's side, and the invented records for the other: every part is asked, and only what cannot fit fails."""
    run = tmp_path / "run"
    run.mkdir()
    for p in FLIGHTS["S-2"].iterdir():
        if p.name != "summary.json":
            (run / p.name).symlink_to(p)
    onboard_records(run / "onboard", "completed")
    held = {"processors": 6, "memory_max_bytes": 4 << 30, "groups": {"all": {"cpu_s": 1.0, "memory_peak_bytes": 1, "killed_for_memory": 0}}}
    summary = {**evaluate.load(FLIGHTS["S-2"] / "summary.json"), "m4a": {"flight": "x", "scenario": "S-2", "ending": "completed", "ground_station": True,
                                                                         "fault": None, "limits": held, "must_use": ["SIDESTEP"]}}
    (run / "summary.json").write_text(json.dumps(summary))
    result = evaluate.evaluate(run, (facts(), [], None))
    assert not result["passed"] and [f.split(":")[0] for f in result["failures"]] == ["depth_recorder", "images_lost", "an_image_that_the_simulator_never_made", "never_used"]
    assert evaluate.main([str(run), "--out", str(tmp_path / "e.json")]) == 1  # without PX4's log
    assert json.loads((tmp_path / "e.json").read_text())["failures"][0].startswith("evidence:")


@pytest.mark.parametrize("summary,expected", [('{"failure": "Abort:px4_settings_not_applied"}', "runner:Abort:px4_settings_not_applied"),
                                              ("{", "runner:summary_unreadable"), ('{"failure": null}', "evidence:KeyError")])
def test_a_flight_that_stopped_early_is_reported_with_the_runners_reason(tmp_path, summary, expected):
    (tmp_path / "summary.json").write_text(summary)
    assert evaluate.main([str(tmp_path), "--out", str(tmp_path / "e.json")]) == 1
    result = json.loads((tmp_path / "e.json").read_text())
    assert result["failures"][0].startswith(expected) and result["failures"][-1].startswith("evidence:") and not result["passed"]


def test_the_evaluator_knows_nothing_of_the_runtime():
    code = "import sys; sys.path.insert(0, %r); import evaluate, p7_classify, p3_evaluate, p3_mavlink; print(*sys.modules)" % str(SITL)
    loaded = subprocess.run([sys.executable, "-B", "-c", code], capture_output=True, text=True, check=True).stdout.split()
    assert "p9_evaluate" in loaded and not [m for m in loaded if m.startswith(("gwm_", "box", "runner", "p9_control", "rclpy"))]


# ---- the depth recorder -----------------------------------------------------------------------------------------------------
def wire(number, value):
    """One field in the format of Gazebo's messages."""
    def varint(n):
        out = b""
        while True:
            n, low = n >> 7, n & 127
            out += bytes([low | (128 if n else 0)])
            if not n:
                return out
    if isinstance(value, int):
        return varint(number << 3) + varint(value)
    return varint(number << 3 | 2) + varint(len(value)) + value


def picture(seq, height=480, frame=b"camera_link"):
    data = struct.pack("<f", 1.0 + seq) * (640 * height)
    header = wire(1, wire(1, seq) + wire(2, 5)) + b"".join(wire(2, wire(1, k) + wire(2, v)) for k, v in ((b"frame_id", frame), (b"seq", str(seq).encode())))
    return wire(1, header) + wire(2, 640) + wire(3, height) + wire(4, 2560) + wire(5, data) + wire(6, 13), data


def test_the_depth_recorder_keeps_every_image(tmp_path):
    r = depth_recorder.DepthRecorder(tmp_path)
    sent = {seq: picture(seq) for seq in range(1, 6)}
    for raw, _ in sent.values():
        r.image(raw)
    result = r.close()
    assert result["error"] is None and result["images"] == 5 and result["recorder_closed"]["complete"]
    assert evaluate.recorders(tmp_path, evaluate.Failures())["images"] == 5
    kept = {record["seq"]: bytes(raw) for record, raw in gws_format.read_stream(tmp_path / "depth-stream")}
    assert kept == {seq: data for seq, (_, data) in sent.items()}
    assert '"status": "fresh"' in (tmp_path / "sensors/health.jsonl").read_text()


@pytest.mark.parametrize("wrong", [{"height": 240}, {"frame": b"other"}])
def test_the_depth_recorder_stops_at_another_camera(tmp_path, wrong):
    r = depth_recorder.DepthRecorder(tmp_path)
    r.image(picture(1, **wrong)[0])
    assert r.stop.is_set() and "another_camera" in r.close()["error"]


# ---- the cable and the runner (Linux) ------------------------------------------------------------------------------------------
CABLE = """
import subprocess, sys, time
sys.path.insert(0, %r)
import cable
events = []
line = cable.Cable(events.append)
listen = "import socket; s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('10.71.0.2', 9)); print('ready', flush=True)\\nwhile 1: print(s.recv(9).decode(), flush=True)"
board = subprocess.Popen([*line.enter, sys.executable, "-c", listen], stdout=subprocess.PIPE, text=True)
board.stdout.readline()
import socket
sim = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
def send(text):
    try: sim.sendto(text, ("10.71.0.2", 9))
    except OSError: pass
send(b"before"); assert board.stdout.readline() == "before\\n"
line.cut(); send(b"during"); time.sleep(0.1); line.restore(); send(b"after"); assert board.stdout.readline() == "after\\n"
names = subprocess.run([*line.enter, "ip", "-br", "link"], capture_output=True, text=True).stdout
assert {row.split()[0].split("@")[0] for row in names.splitlines()} == {"lo", "brd0"}, names
board.kill(); board.wait()
# The other direction: nothing that the onboard side sends into a cut cable may reach PX4 later, however soon PX4 speaks again.
say = "import socket, sys; s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)\\nfor x in sys.stdin: s.sendto(x.strip().encode(), ('10.71.0.1', 10)); print(flush=True)"
board = subprocess.Popen([*line.enter, sys.executable, "-c", say], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
px4 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); px4.bind(("10.71.0.1", 10)); px4.settimeout(1)
def sent(text): board.stdin.write(text + "\\n"); board.stdin.flush(); board.stdout.readline()
sent("first"); assert px4.recv(9) == b"first"
line.cut(); time.sleep(0.04); sent("old"); time.sleep(1.2); line.restore()
for _ in range(50): send(b"x"); time.sleep(0.01)
sent("new"); assert px4.recv(9) == b"new", "an old message arrived"
board.kill(); board.wait(); line.close()
assert [name for _, name in socket.if_nameindex()] == ["lo"]  # what the ground station demands before it ends in order
assert [e["event"] for e in events] == ["cable_connected"] + 2 * ["cable_cut", "cable_restored"] + ["cable_removed"]
print("ok")
"""


@pytest.mark.skipif(not LINUX or not shutil.which("nsenter"), reason="needs Linux")
def test_the_cable_can_be_cut_and_restored():
    done = subprocess.run(["unshare", "--user", "--map-current-user", "--keep-caps", "--net", sys.executable, "-B", "-c", CABLE % str(SITL)],
                          capture_output=True, text=True, timeout=30)
    assert done.stdout.strip() == "ok", done.stderr


class Px4:
    """PX4's rules for its settings: what it is given at the start comes before the vehicle's own file, which changes defaults only,
    and a value that equals the current one is not stored (`rcS`, `param set`; amendment §4.7)."""

    def __init__(self, r):
        self.defaults, self.stored, self.r = {"NAV_DLL_ACT": 0, "COM_OBL_RC_ACT": 0, "COM_OF_LOSS_T": 1.0, "UXRCE_DDS_AG_IP": 2130706433}, {}, r

    def set(self, name, value):
        if self.stored.get(name, self.defaults[name]) != value:
            self.stored[name] = value

    def console(self, command, name=None):
        if self.r:  # its start
            for key, value in self.r.environment({"PX4_SIM_MODEL": "x"}).items():
                if key.startswith("PX4_PARAM_"):
                    self.set(key[10:], float(value))
            self.defaults["NAV_DLL_ACT"], self.r = 2, None  # 4001_gz_x500
        _, action, name, *value = command.split()
        if action == "set":
            self.set(name, float(value[0]))
        return "x + %s [1,2] : %s" % (name, self.stored.get(name, self.defaults[name]))


@pytest.fixture
def runner(monkeypatch, tmp_path):
    if not LINUX or importlib.util.find_spec("fcntl") is None:
        pytest.skip("needs Linux")
    import runner as module
    launched, stopped = {}, []
    monkeypatch.setattr(module.accepted.P9Runner, "launch", lambda self, name, command, env, *a: launched.update({name: (command, env)}) or name)
    monkeypatch.setattr(module.accepted.P9Runner, "stop", lambda self, name, sig=None: stopped.append(name))
    monkeypatch.setattr(module.accepted.P9Runner, "stop_qgc", lambda self, ground: stopped.append("ground station"))
    monkeypatch.setattr(module.accepted.P9Runner, "environment", lambda self, extra=None: dict(extra or {}))
    monkeypatch.setattr(module.cable, "Cable", lambda record: type("Cable", (), {"close": lambda self: stopped.append("cable")})())

    def make(flight):
        r = module.M4ARunner.__new__(module.M4ARunner)
        r.args, r.summary, r.run = module.parse(["--run", "--flight", flight, "--manifest", "m", "--authorization", "a"]), {"m4a": {}}, tmp_path
        r.p7_init()
        r.start_onboard = lambda: setattr(r, "board", type("Board", (), {"event": lambda self, name: {"exit_code": 0}})())
        r.point_px4_at_world = lambda: launched.update(world=True)
        r.launch_p4_sensing = lambda: [r.launch(n, ["c"], {}) for n in ("p9-truth-observer", "p9-lidar-recorder", "p9-lidar-bridge", "p9-perception")]
        r.console_record = Px4(r).console
        r.module, r.launched, r.stopped = module, launched, stopped
        return r
    return make


def start_all(r):
    for name in ("qgc-monitor", "dds-agent", "clock-bridge", "source-probe", "sensor-bridge", "sensor-adapter"):
        r.launch(name, ["c"], {})
        if name == "dds-agent":
            early = r.board is not None
    return early, r.launch("ros-controller", ["c"], {})


def test_the_runner_starts_only_what_belongs_on_the_simulators_side(runner):
    r = runner("1-no-ground-station")
    early, controller = start_all(r)
    assert not early and controller.poll() == 0 and r.launched.pop("world") is True
    assert set(r.launched) == {"clock-bridge", "source-probe", "sensor-bridge", "depth-recorder", "p9-truth-observer", "p9-lidar-recorder", "p9-lidar-bridge"}
    for name in ("clock-bridge", "sensor-bridge", "p9-lidar-bridge"):
        assert r.launched[name][1]["FASTRTPS_DEFAULT_PROFILES_FILE"].endswith("network_fastdds.xml")
    assert "FASTRTPS_DEFAULT_PROFILES_FILE" not in r.launched["source-probe"][1]
    px4 = r.environment({"PX4_SIM_MODEL": "x"})
    assert r.summary["m4a"]["px4_settings"]["NAV_DLL_ACT"] == 0  # and PX4 would skip it at its start:
    assert "PX4_PARAM_NAV_DLL_ACT" not in px4 and px4["PX4_PARAM_COM_OBL_RC_ACT"] == "4" and px4["PX4_PARAM_UXRCE_DDS_AG_IP"] == str(10 << 24 | 71 << 16 | 2)
    assert r.environment({"other": 1}) == {"other": 1}
    r.controller = controller
    r.stop_qgc(None)
    r.stop("sensor-adapter")
    assert r.stopped == ["cable", "depth-recorder"]


def test_a_flight_with_a_ground_station_keeps_px4s_own_setting(runner):
    r = runner("2-crossing")
    r.controller = start_all(r)[1]
    r.stop_qgc(None)
    r.remove_cable()
    assert r.stopped == ["cable", "ground station"]  # the ground station refuses to end while the cable is there
    assert "qgc-monitor" in r.launched and r.summary["m4a"]["px4_settings"]["NAV_DLL_ACT"] == 2
    r.console_record = lambda command, name=None: "x + %s [1,2] : 0" % command.split()[-1]
    with pytest.raises(r.module.base.Abort, match="px4_settings_not_applied"):
        r.launch("clock-bridge", ["c"], {})
    assert start_all(runner("r2-onboard-first"))[0] is True


def test_the_sequence_ends_at_the_first_flight_that_does_not_pass(monkeypatch, tmp_path, capsys):
    if not LINUX:
        pytest.skip("needs Linux")
    import sequencer as s
    (tmp_path / "state").mkdir()
    names = ["1-no-ground-station", "2-crossing", "3-sidestep"]
    a = tmp_path / "a.json"
    a.write_text(json.dumps({"contract": candidate.AUTHORIZATION, "candidate_sha256": "c" * 64, "authorized": True, "authorized_by": "x",
                             "simulation_only": True, "flights": names}))
    doc, flown, host = {"development": False, "flights": candidate.flights()}, [], {"passed": True}
    monkeypatch.setattr(candidate, "workspace", lambda: tmp_path)
    monkeypatch.setattr(candidate, "verify_current", lambda root, path: (doc, "c" * 64))
    monkeypatch.setattr(s, "host_check", lambda *_: {**host, "missed": ["p9_host_gpu"]})
    monkeypatch.setattr(s, "RECORDERS", ())
    monkeypatch.setattr(s, "evaluate", lambda run, root: {"passed": len(flown) < 2, "failures": [] if len(flown) < 2 else ["contact"]})
    monkeypatch.setattr(s.p9, "u2_copy_check", lambda text, run: {"verified": True, "problems": []})
    monkeypatch.setattr(s.p9.p7e_host, "residual", lambda: [])

    def run(command, env=None, **_):
        flown.append(command[command.index("--flight") + 1])
        assert env["GWM_ALLOW_SITL_COMMANDS"] == "1" and command[1].endswith("run.sh")
        return subprocess.CompletedProcess(command, 0, "P9 evidence: /runs/x\n", "")
    monkeypatch.setattr(s.subprocess, "run", run)
    arguments = ["--candidate", "c", "--authorization", str(a)]
    for gate in s.GATES:
        monkeypatch.delenv(gate, raising=False)
    with pytest.raises(SystemExit, match="Missing explicit gates"):
        s.main(arguments)
    for gate in s.GATES:
        monkeypatch.setenv(gate, "1")
    host["passed"] = False
    assert s.main(arguments) == 1 and flown == []  # an unprepared host uses nothing up
    host["passed"] = True
    assert s.main(arguments) == 1 and flown == names[:2]
    results = [json.loads(p.read_text()) for p in sorted((tmp_path / "state").glob("p10-m4a-*.json")) if "consumed" not in p.name]
    assert results[-1]["not_flown"] == names[2:] and [f["passed"] for f in results[-1]["flights"]] == [True, False]
    with pytest.raises(SystemExit, match="already flown"):
        s.main(arguments)
    assert flown == names[:2] and not (tmp_path / "state/p9-live-run.lock").exists()


def test_a_flight_needs_its_permissions(runner, monkeypatch):
    for gate in ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_RUN_GAZEBO_PX4_TESTS", "GWM_ALLOW_PX4_LAUNCH", "GWM_ALLOW_SITL_COMMANDS"):
        monkeypatch.delenv(gate, raising=False)
    r = runner("2-crossing")
    with pytest.raises(PermissionError, match="GWM_ALLOW_SITL_COMMANDS"):
        r.preconditions()
    done = subprocess.run(["bash", str(SITL / "run.sh")], capture_output=True, text=True)
    assert "No runtime started" in done.stdout
    done = subprocess.run(["bash", str(SITL / "run.sh"), "--run", "--flight", "2-crossing"], capture_output=True, text=True)
    assert done.returncode == 2 and "Missing GWM_ALLOW_OPTIONAL_RUNTIME=1" in done.stderr
