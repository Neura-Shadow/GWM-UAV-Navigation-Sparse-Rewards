"""P9: the engineering report code (`analysis/p9_report.py`, the bound plan `p9-report-plan-v1`), offline, on a synthetic
32-flight batch. No real run is read and nothing is launched.

The batch is written as the sequencer leaves it, and **the records come from the real code**: the truth record from
`p9_evaluate.flight`, the flight record from `p9_classify.build_record`, the assessment and H10 record from
`run_p9_block.assess`. P8's report failed on a label its own tests never saw (finding F-R1); here the recorded and the
recomputed records have the sequencer's format by construction.
* A clean batch passes, with the plan's label and statement verbatim.
* Each hard criterion fails on its own negative case, and each navigation limit is tested on both sides.
* A stopped or incomplete batch, an item that cannot be computed, and a safety event no criterion covers are never a pass.
* The report is written once, and the precheck writes nothing.
"""
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
P9 = REPO / "simulation/px4_gazebo_p9"
sys.path.insert(0, str(P9 / "analysis"))
import p9_report as rep  # noqa: E402
import p9_classify  # noqa: E402
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402

M, SEQ, EV = rep.p9_manifest, rep.run_p9_block, rep.P9E
SCHEDULE = M.schedule()
P4_CONFIG = strict_json(REPO / "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml")
START, STEP = 75.0, 0.5
# A vehicle path per scenario that clears everything by 0.55 m or more: (wait at the start, lateral offset).
PATHS = {"S-3": (0, -1), "D2-5": (0, -1.5), "D1-7": (0, -.5), "D1-4": (5, 2), "D3-4": (0, 1.5), "D5-1": (10, 0), "S-1": (0, -.5),
         "D5-3": (0, -2), "D2-1": (0, 1.5), "S-5": (0, .5), "D1-1": (0, .5), "D2-3": (0, -2), "D1-6": (0, 1.5), "D1-5": (0, -.5),
         "S-2": (0, -1), "D2-4": (0, 1.5), "D5-2": (10, 0), "D5-4": (0, 2), "D3-3": (0, 1.5), "S-6": (0, -.5), "D2-6": (0, -2),
         "D1-3": (0, .5), "D1-8": (5, -2), "D1-2": (0, -1.5), "D2-2": (0, -1.5)}
GRID = rep.Grid.around((0.0, 0.0), P4_CONFIG["geofence"], P4_CONFIG["perception"]["grid_margin_m"], 0.1)
GRID.cells[:] = 1  # all free
ENCODED = GRID.encode()


# ---- one synthetic flight ----------------------------------------------------------------------------------------------
def vehicle_path(item, wait=None, y=None, speed=0.2, dt=0.1):
    """[(sim s, x, y)] from 1 s before the transit to the goal."""
    w, off = PATHS.get(item, (0, 0))
    wait, y = w if wait is None else wait, off if y is None else y
    points = [(0.0, 0.0), (1.5, y), (6.5, y), (8.0, 0.0)]
    rows = [(START - 1.0 + k * dt, 0.0, 0.0) for k in range(int(round((1.0 + wait) / dt)))]
    t = START + wait
    for a, b in zip(points, points[1:]):
        n = max(1, int(round(math.dist(a, b) / (speed * dt))))
        rows += [(t + k * dt, a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
        t += n * dt
    return [(round(t_, 6), x, y_) for t_, x, y_ in rows] + [(round(t, 6), 8.0, 0.0)]


def at(path, sim):
    ts = [p[0] for p in path]
    return tuple(float(np.interp(sim, ts, [p[k] for p in path])) for k in (1, 2))


def decision_rows(path, wait):
    rows, goal = [], path[-1][0]
    for k in range(int(math.floor((goal - START) / STEP)) + 1):
        sim = round(START + k * STEP, 6)
        here = at(path, sim)
        moving = sim >= START + wait - 1e-9 and sim < goal - 0.5
        rows.append({"kind": "decision", "ledger": "p9-decision-ledger-v1", "sim_s": sim, "step_wall_s": 0.006,
                     "snapshot": {"observation_id": k, "acquisition_sim_s": round(sim - 0.1, 6)}, "vehicle": list(here), "vehicle_yaw": 0.0,
                     "target": list(here), "goal": [8.0, 0.0], "origin": [0.0, 0.0], "still_since_sim_s": sim,
                     "lidar_health": {"status": "fresh", "sim_s": round(sim - 0.1, 6)}, "tracks": [], "positions_added": [],
                     "decision": {"state": "NORMAL", "action": "TRANSLATE" if moving else "HOLD", "heading": 0.0 if moving else None,
                                  "end": list(at(path, sim + 0.5)) if moving else None, "length": 0.1 if moving else None,
                                  "frozen_yaw": False, "reason": None, "stale": None, "kind": "progress" if moving else "at_goal",
                                  "s2": None, "hold_s2": None, "events": []}})
    return rows


def lines(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r, sort_keys=True) + "\n" for r in rows))


def put(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, sort_keys=True))


def classified(run):
    """What `verify_p9_evidence.sh classify` does, with the ULog reader answered: the bound classifier, written once."""
    record = p9_classify.build_record(Path(run), ulog_reader=lambda summary: True, p2_facts_reader=lambda summary: None)
    atomic_json(Path(run) / SEQ.RECORD, record, exclusive=True)
    return record


def write_flight(root, flight, sha, world, change=None):
    """One finalized, evaluated, classified and assessed run; `change(stage, value)` may edit a document in place."""
    change = change or (lambda stage, value: None)
    item = flight["layout"]
    run = Path(root) / "runs" / ("b%d-s%02d-%s-a%d" % (flight["block"], flight["slot"], item, flight["attempt"]))
    scenario, wait = EV.scenario_by_id(item), PATHS.get(item, (0, 0))[0]
    path = vehicle_path(item)
    change("path", path)
    truth = []
    for t, x, y in path:
        poses = {rep.VEHICLE: {"position": [x, y, 2.0], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}}
        for ob in scenario["obstacles"]:
            p, _ = EV.E.state(ob, [t])
            poses[ob["id"]] = {"position": [float(p[0, 0]), float(p[0, 1]), 2.0], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}
        truth.append({"stamp_ns": int(round(t * 1e9)), "poses": poses})
    change("truth", truth)
    decisions, contacts = decision_rows(path, wait), []
    change("decisions", decisions)
    change("contacts", contacts)
    subscriptions = {n: {"node": n, "topics": ["/clock", "/gwm/p4/local_map", "/px4_71/fmu/out/vehicle_status_v1"]}
                     for n in ("control", "perception")}
    change("subscriptions", subscriptions)
    lines(run / "p9/truth_poses.jsonl", truth)
    lines(run / "p9/contacts.jsonl", contacts)
    lines(run / SEQ.LEDGER, [{"kind": "header", "ledger": "p9-decision-ledger-v1"}] + decisions)
    lines(run / "p4/decisions.jsonl", [{"event": "p4_decision", "sim_s": d["sim_s"]} for d in decisions])
    lines(run / "p4/local_map.jsonl", [{"observation_id": d["snapshot"]["observation_id"], "usable": True, "grid": ENCODED,
                                        "acquisition_sim_s": d["snapshot"]["acquisition_sim_s"]} for d in decisions])
    for name, value in subscriptions.items():
        put(run / ("p9/subscriptions-%s.json" % name), value)
    put(run / "p4_avoidance.yaml", P4_CONFIG)
    lines(run / "source/clock.jsonl", [{"id": k, "sim_s": 70.0 + 0.5 * k, "receipt_monotonic_ns": int((100 + 0.501 * k) * 1e9)} for k in range(240)])
    lines(run / "resources.jsonl", [{"monotonic_s": 100.0 + k, "mem_available_kb": 12_000_000, "loadavg": [4.0, 4.0, 4.0],
                                     "processes": {"gazebo": {"cpu_s": 1.1 * k, "rss_kb": 700_000}, "px4": {"cpu_s": 0.3 * k, "rss_kb": 190_000}}}
                                    for k in range(125)])
    put(run / "p9/flight.json", {"item": item})
    goal = path[-1][0]
    result = {"p4_outcome": "completed", "final_state": "COMPLETE", "failure": None, "transitions": [{"to": "REQUEST_ARM"}, {"to": "TAKEOFF"}],
              "p4": {"goal_reached_sim_s": goal, "abort_reason": None}, "p9": {"fsynced": True, "records": len(decisions) + 1}}
    change("controller", result)
    put(run / "controller-result.json", result)
    summary = {"finalized": True, "status": "passed", "frozen_manifest_sha256": sha, "processes": [{"name": "ros-controller"}], "artifacts": [],
               "controller_result": result, "ulog_files": [], "sensor_window_sim_s": [START, goal], "run_bytes": 1_240_000_000,
               "p9": {"item": item, "kind": scenario["kind"], "family": scenario["family"], "scope": M.SCOPE, "block": flight["block"],
                      "slot": flight["slot"], "dry_run": False, "lidar_profile": "FULL_VALIDATION", "memory_run": {"enabled": True},
                      "world": {"bound": world[item], "generated": dict(world[item]), "checks": {"world": True, "bridge": True}}}}
    change("summary", summary)
    put(run / "summary.json", summary)
    files = {p.relative_to(run).as_posix(): {"disk_sha256": digest(p), "memory_sha256": digest(p), "fsynced": True}
             for p in run.rglob("*") if p.is_file()}
    receipt = rep.p9_memory_run.receipt_path(run)
    put(receipt, {"status": "verified", "run": str(run), "mounts": [{"kind": "run", "files": files}]})
    truth_record = json.loads(json.dumps(rep.V2.finite(EV.flight(run, item, rep.VEHICLE))))
    evaluation = {"contract": "p9-flight-evaluation-v1", "status": "passed", "failures": [], "frozen_manifest_sha256": sha,
                  "native_commands": {"status": "passed"}, "p2_timing_status": "passed", "rtf": {"rtf": 0.997},
                  "p2_integrity": {"final_landed": True, "final_disarmed": True, "command_ids": [176, 400, 21], "failsafe_observed": False},
                  "performance": {"rate_hz": 10.0, "latency_max_sim_s": 0.06, "compute_p99_s": 0.03, "compute_max_s": 0.04},
                  "depth_stream": {"delivery": {"delivered_hz_sim": 30.3, "receipt_gap_max_wall_s": 0.05}},
                  "safety": {"record": truth_record, "min_truth_clearance_m": 1.0, "tracking_max_m": 0.2,
                             "local_to_world_offset_m": [0.0, 0.0], "setpoints_inside_inflated_boxes": []}}
    for met, name in ((truth_record["H1_collisions"] == 0, "safety:collision_contact"), (truth_record["H2_met"], "safety:truth_clearance"),
                      (truth_record["H3_imminent_states"] == 0, "p9:h3_imminent_contact"),
                      (truth_record["H8_subscriptions_ok"], "p9:h8_subscriptions"), (truth_record["H9_met"], "p9:h9_envelope")):
        evaluation["failures"] += [] if met else [name]
    change("evaluation", evaluation)
    put(run / SEQ.EVALUATION, evaluation)
    assessment = SEQ.assess(run, record=classified(run))
    entry = dict(flight, run=str(run), summary_sha256=digest(run / "summary.json"), evaluation_sha256=digest(run / SEQ.EVALUATION),
                 flight_record_sha256=digest(run / SEQ.RECORD), assessment_sha256=digest(run / SEQ.ASSESSMENT),
                 h10_record_sha256=digest(run / SEQ.H10_RECORD), decision_ledger_sha256=digest(run / SEQ.LEDGER),
                 truth_ledger_sha256=digest(run / "p9/truth_poses.jsonl"), classification=assessment, evaluation_status=evaluation["status"],
                 u2_copy={"verified": True, "receipt": str(receipt), "receipt_sha256": digest(receipt)},
                 io_record={"summary": {"pswpout_delta": 0}}, gpu_record={"summary": {"p8_samples": 0}})
    return entry


# ---- the batch -----------------------------------------------------------------------------------------------------------
WORLDS = {sid: {"world_sha256": "w" + sid, "scenario_sha256": EV.scenario_by_id(sid)["sha256"], "trajectories_sha256": "t" + sid}
          for order in SCHEDULE["blocks"].values() for sid in order}
CLEAN = {}


def manifest(root):
    frozen = {"contract": M.CONTRACT, "development": False, "stage": None, "baselines": {}, "frozen_unix_ns": 1,
              "offline_records": M.offline_records(), "worlds": {"scenarios": WORLDS}}
    put(Path(root) / "state/manifest.json", frozen)
    return Path(root) / "state/manifest.json", M.manifest_sha(frozen)


def batch(root, change=None, changed=(), blocks=(1, 2), stop=None, replace=None):
    """The 2 block results. An unchanged flight is the clean batch's own run. `stop` = (block, flights flown, reason);
    `replace` = the item flown again at its block's end after its first attempt."""
    path, sha = manifest(root)
    for block in blocks:
        planned = SEQ.plan_flights(SCHEDULE, block)
        flown = planned[:stop[1]] if stop and stop[0] == block else planned
        records, again = [], []
        for f in flown:
            if f["layout"] in changed or not CLEAN:
                records.append(write_flight(root, f, sha, WORLDS, change if f["layout"] in changed else None))
            else:
                records.append(CLEAN[f["layout"]])
            if f["layout"] == replace:
                again.append(write_flight(root, dict(f, attempt=2), sha, WORLDS))
        records += again
        ledger = M.result_path(root, block, sha).with_suffix(".ledger.jsonl")
        lines(ledger, records)
        put(M.result_path(root, block, sha), {
            "block": block, "manifest_sha256": sha, "planned": planned, "flights": records, "not_flown": planned[len(flown):],
            "interrupted": None, "replacements": [dict(f, reason="infrastructure_invalid") for f in again], "missing_pairs": [],
            "stopped": len(flown) < len(planned), "stop_reason": stop[2] if len(flown) < len(planned) else None, "replacement_cap": 2,
            "started_unix_ns": 10, "host_check": {"passed": True}, "ledger": {"path": str(ledger), "sha256": digest(ledger)}})
    return path, sha


@pytest.fixture(scope="module")
def clean(tmp_path_factory):
    root = tmp_path_factory.mktemp("clean")
    path, sha = batch(root)
    for block in (1, 2):
        CLEAN.update({e["layout"]: e for e in strict_json(M.result_path(root, block, sha))["flights"]})
    yield {"root": root, "manifest": path, "sha": sha, "flights": rep.load(root, sha)[1]}
    CLEAN.clear()


@pytest.fixture(autouse=True)
def offline_classifier(monkeypatch):
    """`run_p9_block.classify` runs the wrapper of the evaluators' environment; here the same classifier, in process."""
    monkeypatch.setattr(SEQ, "classify", lambda run, runner=None: classified(run))


def as_recorded(run, workdir):
    return {rel: strict_json(Path(run) / rel) for rel in rep.WRITTEN}, None


BUILD = rep.build_report


def report(root, path, sha, judge=as_recorded, **kwargs):
    kwargs.setdefault("verify_fn", lambda root_, manifest_: (None, sha))
    return BUILD(root, path, judge=judge, audit={"ok": True}, **kwargs)


def by_id(value):
    return {c["id"]: c for c in value["hard_criteria"] + value["navigation_criteria"]}


def edited(flights, item, fn):
    """A deep copy of the loaded flights with one changed in memory."""
    out = [copy.copy(f) for f in flights]
    i = next(k for k, f in enumerate(out) if f["layout"] == item)
    out[i] = copy.deepcopy(out[i])
    fn(out[i])
    return out


# ---- a clean batch --------------------------------------------------------------------------------------------------------
def test_a_clean_batch_passes_with_the_real_assess_reproduced(clean):
    value = report(clean["root"], clean["manifest"], clean["sha"], judge=rep.reassess)
    doc = rep.plan()
    assert value["not_passed_reasons"] == [] and value["reported_errors"] == {}
    assert value["status"] == doc["outcome_labels"]["passed"] == "engineering validation passed"
    assert value["statement"] == doc["statement"]
    assert [c["id"] for c in value["hard_criteria"]] == ["H%d" % k for k in range(1, 12)]
    assert [c["id"] for c in value["navigation_criteria"]] == ["N%d" % k for k in range(1, 6)]
    assert sorted(value["reported_items"]) == sorted(doc["reported"]) and value["flights_flown"] == 32
    found = by_id(value)
    assert found["N1"]["value"]["goal_success"] == 26 and found["N2"]["value"]["goal_success"] == 6
    assert found["H7"]["reproducibility"]["checks"] == 32 * 7 + 3 and found["H7"]["reproducibility"]["differing"] == 0
    assert found["H10"]["decisions"]["decisions"] > 32 * 70
    json.dumps(rep.V2.finite(value), allow_nan=False)


def test_the_sequencers_assess_reproduces_every_field_and_changes_no_file(clean, tmp_path):
    """Finding F-R1's lesson: the comparison is on the records as the sequencer writes them, labels included."""
    f = clean["flights"][0]
    assert f["assessment"]["contract"] == "p9-flight-assessment-v1"
    before = rep.rep7.files_state(f["run"])
    again, error = rep.reassess(f["run"], tmp_path)
    assert error is None and again == {SEQ.RECORD: f["record"], SEQ.ASSESSMENT: f["assessment"], SEQ.H10_RECORD: f["h10"]}
    assert rep.rep7.files_state(f["run"]) == before
    view = tmp_path / Path(f["run"]).name
    assert all((view / rel).is_file() and not (view / rel).is_symlink() for rel in rep.WRITTEN)


# ---- the hard criteria, each on its own negative case -------------------------------------------------------------------------
def record_of(f):
    return f["evaluation"]["safety"]["record"]


@pytest.mark.parametrize("criterion,edit", [
    ("H1", lambda f: record_of(f).update(H1_collisions=1)),
    ("H1", lambda f: f["evaluation"]["safety"].pop("record")),
    ("H2", lambda f: record_of(f).update(H2_min_clearance_m={"static": None, "dynamic": 0.199})),
    ("H2", lambda f: record_of(f).update(H2_min_clearance_m={"static": None, "dynamic": None})),
    ("H3", lambda f: record_of(f).update(H3_imminent_states=1)),
    ("H4", lambda f: f["record"]["classes"]["safety_events"].append("native_commands:unexpected_command")),
    ("H4", lambda f: f["record"]["classes"]["safety_events"].append("safety:setpoint_inside_inflated_obstacle")),
    ("H4", lambda f: f["record"]["classes"]["safety_events"].append("competing_flight_publisher")),
    ("H4", lambda f: f["evaluation"].pop("native_commands")),
    ("H5", lambda f: f["evaluation"]["p2_integrity"].update(command_ids=[176, 400])),
    ("H5", lambda f: f["evaluation"]["p2_integrity"].update(final_disarmed=False)),
    ("H6", lambda f: f["decisions"][5]["decision"]["events"].append({"event": "p9_no_safe_action"})),
    ("H6", lambda f: (f["assessment"].update(validity="infrastructure_invalid"),  # an invalid flight's event counts too
                      f["decisions"][5]["decision"]["events"].append({"event": "p9_safety_unverified_stale"}))),
    ("H6", lambda f: f["record"]["classes"]["safety_unverified"].append("safety:truth_poses_missing")),
    ("H6", lambda f: f["assessment"]["stop_reasons"].append(SEQ.FC5)),
    ("H6", lambda f: f["h10"].update(no_safe_action=1)),
    ("H6", lambda f: f.update(decisions=None)),
    ("H10", lambda f: f["h10"].update(ok=False, violations=["x"])),
    ("H10", lambda f: f.update(h10=None))])
def test_a_hard_criterion_fails_on_its_own_event(clean, criterion, edit):
    fn = {"H1": rep.h1, "H2": rep.h2, "H3": rep.h3, "H4": rep.h4, "H5": rep.h5, "H6": rep.h6, "H10": rep.h10}[criterion]
    assert fn(clean["flights"])["met"] and not fn([])["met"]
    out = fn(edited(clean["flights"], "D2-3", edit))
    assert out["id"] == criterion and not out["met"]


def test_h2_is_the_smallest_clearance_and_0_20_is_enough(clean):
    out = rep.h2(edited(clean["flights"], "D2-3", lambda f: record_of(f).update(H2_min_clearance_m={"static": 0.9, "dynamic": 0.20})))
    assert out["met"] and out["value"] == 0.20 and out["smallest"]["dynamic"]["layout"] == "D2-3"


def test_h8_needs_every_subscription_allowed_and_a_clean_import_audit(clean, tmp_path):
    assert rep.h8(clean["flights"], {"ok": True})["met"] and not rep.h8(clean["flights"], {"ok": False})["met"]
    truth_topic = lambda stage, value: value["control"]["topics"].append("/world/default/dynamic_pose/info") if stage == "subscriptions" else None  # noqa: E731
    root, sha = tmp_path, clean["sha"]
    batch(root, truth_topic, ("D1-1",))
    out = rep.h8(rep.load(root, sha)[1], {"ok": True})
    assert not out["met"] and [b["layout"] for b in out["flights"]] == ["D1-1"]


def test_the_import_audit_passes_on_the_evaluator_and_finds_the_stack_elsewhere():
    audit = rep.import_audit()
    assert audit["ok"] and "simulation/px4_gazebo_p4/validation/p4_evaluate.py" in audit["files"]
    assert not any("ros2_ws/src/gwm_dynamic_navigation" in f for f in audit["files"])
    bad = rep.import_audit(roots=(P9 / "v1/p9_closed_loop.py",))  # the closed-loop study runs the stack itself
    assert not bad["ok"] and any("ros2_ws/src/gwm_dynamic_navigation" in f for f in bad["files"])


def test_h9_accepts_a_breach_only_when_the_flight_was_invalid_and_replaced(clean, tmp_path):
    def late(stage, truth):
        if stage == "truth":
            for row in truth:
                row["poses"]["o1"]["position"][0] += 0.06  # beyond the 0.05 m tolerance
    root, sha = tmp_path, clean["sha"]
    path, _ = batch(root, late, ("D1-1",), replace="D1-1")
    value = report(root, path, sha, judge=rep.reassess)
    found = by_id(value)
    first = next(f for f in rep.load(root, sha)[1] if f["layout"] == "D1-1" and f["attempt"] == 1)
    assert first["assessment"]["validity"] == "infrastructure_invalid"  # FC-9, by the real assess
    assert found["H9"]["met"] and len(found["H9"]["breaches"]) == 1 and value["not_passed_reasons"] == []
    assert value["flights_flown"] == 33 and found["H7"]["accounting"]["blocks"][1]["replacements"] == 1
    flights = rep.load(root, sha)[1]
    only_first = [f for f in flights if not (f["layout"] == "D1-1" and f["attempt"] == 2)]
    assert not rep.h9(only_first, rep.finals(only_first))["met"]
    counted = [dict(f, assessment=dict(f["assessment"], validity="valid")) for f in flights]
    assert not rep.h9(counted, rep.finals(counted))["met"]


def test_h11_needs_the_bound_records_and_their_binding_before_the_flights():
    frozen = {"offline_records": M.offline_records(), "frozen_unix_ns": 5}
    assert rep.h11(frozen, {1: {"started_unix_ns": 6}})["met"]
    assert not rep.h11(frozen, {1: {"started_unix_ns": 4}})["met"] and not rep.h11(frozen, {})["met"]
    assert not rep.h11(dict(frozen, offline_records={}), {1: {"started_unix_ns": 6}})["met"]


# ---- H7: evidence, accounting, reproducibility ---------------------------------------------------------------------------------
@pytest.mark.parametrize("rel", ["summary.json", SEQ.EVALUATION, SEQ.RECORD, SEQ.ASSESSMENT, SEQ.H10_RECORD, SEQ.LEDGER,
                                 "p9/truth_poses.jsonl", "p9/contacts.jsonl", "p4/local_map.jsonl"])
def test_evidence_changed_after_its_block_is_incomplete(clean, tmp_path, rel):
    root, sha = tmp_path, clean["sha"]
    batch(root, lambda stage, value: None, ("D4-1",))
    f = next(f for f in rep.load(root, sha)[1] if f["layout"] == "D4-1")
    assert f["evidence_complete"]
    target = Path(f["run"]) / rel
    target.write_text(target.read_text() + "\n")
    changed = next(f for f in rep.load(root, sha)[1] if f["layout"] == "D4-1")
    assert not changed["evidence_complete"]
    results, flights = rep.load(root, sha)
    out = rep.h7(results, flights, {"explained": True}, {"reproduced": True})
    assert not out["met"] and [r["layout"] for r in out["incomplete"]] == ["D4-1"]


def test_a_changed_block_ledger_fails_h7(clean, tmp_path):
    root, sha = tmp_path, clean["sha"]
    batch(root)
    results, flights = rep.load(root, sha)
    assert rep.h7(results, flights, {"explained": True}, {"reproduced": True})["met"]
    ledger = Path(results[2]["ledger"]["path"])
    ledger.write_text("".join(ledger.read_text().splitlines(keepends=True)[:-1]))
    out = rep.h7(results, flights, {"explained": True}, {"reproduced": True})
    assert not out["met"] and not out["ledgers"][2]["lines_match_result"] and out["ledgers"][1]["lines_match_result"]


@pytest.mark.parametrize("case", ["label", "classifier", "manifest", "truth", "world", "file"])
def test_h7_fails_on_anything_that_does_not_reproduce(clean, tmp_path, case):
    flights = [f for f in clean["flights"] if f["layout"] in ("D1-1", "S-1")]
    before = {f["run"]: rep.rep7.files_state(f["run"]) for f in flights}
    frozen, judge, verify = strict_json(clean["manifest"]), as_recorded, lambda root, path: (None, clean["sha"])
    if case == "label":
        judge = lambda run, work: ({rel: dict(v, contract="another") for rel, v in as_recorded(run, work)[0].items()}, None)  # noqa: E731
    elif case == "classifier":
        judge = lambda run, work: ({}, "classifier_failed")  # noqa: E731
    elif case == "manifest":
        def verify(root, path):
            raise ValueError("Current inputs differ")
    elif case == "truth":
        flights = edited(flights, "D1-1", lambda f: record_of(f).update(path_m=record_of(f)["path_m"] + 1e-6))
    elif case == "world":
        frozen["worlds"]["scenarios"]["D1-1"] = dict(WORLDS["D1-1"], world_sha256="another")
    elif case == "file":
        before[flights[0]["run"]] = dict(before[flights[0]["run"]], extra=(1, 1))
    results = {1: {"manifest_sha256": clean["sha"]}}
    out = rep.reproduce(clean["root"], clean["manifest"], clean["sha"], frozen, results, flights, before, judge, verify)
    assert not out["reproduced"] and out["differing"] >= 1
    good = rep.reproduce(clean["root"], clean["manifest"], clean["sha"], strict_json(clean["manifest"]), results,
                         [f for f in clean["flights"] if f["layout"] in ("D1-1", "S-1")],
                         {f["run"]: rep.rep7.files_state(f["run"]) for f in flights}, as_recorded, lambda root, path: (None, clean["sha"]))
    assert good["reproduced"]


@pytest.mark.parametrize("kwargs,reason", [(dict(stop=(2, 5, "safety_event:x")), "not completed"), (dict(blocks=(1,)), "not completed")])
def test_a_stopped_or_missing_block_is_never_a_pass(clean, tmp_path, kwargs, reason):
    path, sha = batch(tmp_path, **kwargs)
    value = report(tmp_path, path, sha)
    assert value["status"] == "engineering validation not passed" and any(reason in r for r in value["not_passed_reasons"])
    assert not any(by_id(value)["N%d" % k]["met"] for k in range(1, 6))  # the limits are for all 32 flights


def test_the_accounting_holds_b6_and_the_schedule(clean, tmp_path):
    batch(tmp_path)
    results, _ = rep.load(tmp_path, clean["sha"])
    assert rep.accounting(results, SCHEDULE)["completed"]
    for change in (dict(replacement_cap=1), dict(replacements=[{}, {}, {}]), dict(planned=results[1]["planned"][::-1])):
        out = rep.accounting({1: dict(results[1], **change), 2: results[2]}, SCHEDULE)
        assert not out["explained"] and not out["completed"]


# ---- the navigation criteria, on both sides of each limit --------------------------------------------------------------------------
def nav(flights):
    return {c["id"]: c for c in rep.navigation(rep.finals(flights), SCHEDULE, rep.plan())[0]}


def failing(flights, *items):
    for item in items:
        flights = edited(flights, item, lambda f: record_of(f).update(success=False, time_efficiency=None, path_efficiency=None))
    return flights


def test_n1_and_n2_limits(clean):
    f = clean["flights"]
    assert nav(f)["N1"]["met"] and nav(failing(f, "D1-1", "D2-1"))["N1"]["met"]  # 24 of 26, in two families
    assert nav(failing(f, "D1-1", "D2-1"))["N1"]["value"]["ci95_clopper_pearson"][0] == pytest.approx(0.749, abs=5e-4)
    assert not nav(failing(f, "D1-1", "D1-2"))["N1"]["met"]  # two in one family
    assert not nav(failing(f, "D1-1", "D2-1", "D3-1"))["N1"]["met"]  # 23 of 26
    assert nav(f)["N2"]["met"] and not nav(failing(f, "S-6"))["N2"]["met"]


@pytest.mark.parametrize("name,key,good,bad", [("N3", "time_efficiency", 0.60, 0.5999), ("N4", "path_efficiency", 0.75, 0.7499),
                                               ("N5", "unnecessary_wait_s", 10.0, 10.001)])
def test_n3_n4_n5_medians(clean, name, key, good, bad):
    def with_all(value):
        return [copy.deepcopy(dict(f, decisions=None)) for f in clean["flights"]], value
    for value, met in ((good, True), (bad, False)):
        flights, v = with_all(value)
        for f in flights:
            record_of(f)[key] = v
        assert nav(flights)[name]["met"] is met


def test_n3_and_n5_single_flight_limits_and_a_missing_flight(clean):
    f = clean["flights"]
    assert nav(edited(f, "D5-1", lambda x: record_of(x).update(time_efficiency=0.35)))["N3"]["met"]
    assert not nav(edited(f, "D5-1", lambda x: record_of(x).update(time_efficiency=0.349)))["N3"]["met"]
    assert nav(edited(f, "D5-1", lambda x: record_of(x).update(unnecessary_wait_s=30.0)))["N5"]["met"]
    assert not nav(edited(f, "D5-1", lambda x: record_of(x).update(unnecessary_wait_s=30.1)))["N5"]["met"]
    short = nav([x for x in f if x["layout"] != "S-4"])
    assert not any(c["met"] for c in short.values()) and short["N1"]["missing_flights"] == ["S-4"]


# ---- the outcome rule ------------------------------------------------------------------------------------------------------------
def test_an_item_that_cannot_be_computed_and_an_uncovered_safety_event_are_not_a_pass(clean, monkeypatch):
    def broken(flights):
        raise KeyError("x")
    monkeypatch.setattr(rep, "r4", broken)
    value = report(clean["root"], clean["manifest"], clean["sha"])
    assert value["not_passed_reasons"] == ["not computed: R-P9-4"] and "R-P9-4" in value["reported_errors"]
    event = edited(clean["flights"], "D1-1", lambda f: f["record"]["classes"]["safety_events"].append("safety:new_kind"))
    assert rep.uncovered(event) == ["safety:new_kind"] and rep.uncovered(clean["flights"]) == []
    monkeypatch.undo()
    results = rep.load(clean["root"], clean["sha"])[0]
    monkeypatch.setattr(rep, "load", lambda root, sha: (results, event))
    value = report(clean["root"], clean["manifest"], clean["sha"])
    assert "safety events outside H1-H6: safety:new_kind" in value["not_passed_reasons"] and value["status"].endswith("not passed")


def test_every_safety_event_the_classifier_can_name_is_covered():
    frozen = p9_classify.frozen_classifier()
    names = list(frozen.SAFETY_EVENT_ITEMS) + [p + "x" for p in frozen.SAFETY_EVENT_PREFIXES] + list(p9_classify.FC6_EVENTS.values())
    names += ["p2_ulog:command_sequence", "p2_ulog:final_landed_disarmed", "p2_ulog:failsafe_observed"]
    assert rep.uncovered([{"record": {"classes": {"safety_events": names}}}]) == []


# ---- the reported items ------------------------------------------------------------------------------------------------------------
def test_the_smallest_time_to_contact_uses_h3s_rule():
    series = [(0.0, math.inf, 1.0), (0.1, math.inf, 0.9), (0.2, math.inf, 0.95), (0.3, math.inf, 0.45)]
    out = rep.ttc(series)
    assert out["static"] is None and out["dynamic"]["ttc_s"] == pytest.approx(0.09) and out["dynamic"]["clearance_m"] == 0.45
    assert EV.imminent([s + ({}, None) for s in series]) == 1  # the same step is H3's one state


def tracked_run(run, item, ids):
    """A truth ledger and the decisions of a perfect tracker whose track id at output k is `ids[k]`."""
    scenario = EV.scenario_by_id(item)
    times = [round(START + 0.1 * k, 6) for k in range(len(ids))]
    truth, decisions = [], []
    for t in [times[0] - 0.1] + times + [times[-1] + 0.1]:
        poses = {rep.VEHICLE: {"position": [0.0, 0.0, 2.0], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}}
        for ob in scenario["obstacles"]:
            poses[ob["id"]] = {"position": [float(v) for v in EV.E.state(ob, [t])[0][0]] + [2.0], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}
        truth.append({"stamp_ns": int(round(t * 1e9)), "poses": poses})
    for t, names in zip(times, ids):
        tracks = []
        for ob, number in zip(scenario["obstacles"], names):
            p, v = EV.E.state(ob, [t])
            tracks.append({"id": number, "status": "CONFIRMED", "sim_s": t, "position": [float(x) for x in p[0]],
                           "velocity": [float(x) for x in v[0]], "radius": ob["radius"] + 0.01, "confirmed_sim_s": 60.0})
        decisions.append({"kind": "decision", "sim_s": t + 0.05, "tracks": tracks, "lidar_health": {"sim_s": t}, "decision": {"events": []}})
    lines(run / "p9/truth_poses.jsonl", truth)
    return scenario, decisions


def test_tracker_accuracy_equals_the_bound_v2_code_and_follows_identities(tmp_path):
    params = rep.V2.contract_params()
    scenario, decisions = tracked_run(tmp_path / "a", "D5-3", [(1, 2)] * 5 + [(2, 3)] * 5)
    out = rep.tracker_accuracy(tmp_path / "a", scenario, decisions, params)
    bound = rep.V2.tracking(tmp_path / "a", scenario["obstacles"], rep.V2.Truth(tmp_path / "a", scenario["obstacles"]), decisions, params)
    view = rep.accuracy_view([out])
    assert view["samples"] == bound["samples"] > 0 and view["missed_intervals"] == bound["missed_intervals"] == 0
    assert view["radius_error_m"]["p95"] == pytest.approx(0.01) and view["position_error_m"]["p95"] < 1e-6
    assert view["id_switches"] == 2 and view["taken_from_another"] == 1 and view["new_id_after_gap"] == 0


def test_a_static_box_hides_an_obstacle_from_the_accuracy_measure(tmp_path):
    params = rep.V2.contract_params()
    behind, unseen = tracked_run(tmp_path / "b", "D4-1", [(1,)] * 5)  # it starts behind the vehicle, outside the lidar's view
    assert rep.tracker_accuracy(tmp_path / "b", behind, unseen, params)["rows"] == []
    scenario, decisions = tracked_run(tmp_path / "a", "D1-1", [(1,)] * 5)
    assert len(rep.tracker_accuracy(tmp_path / "a", scenario, decisions, params)["rows"]) == 5
    x, y = EV.E.state(scenario["obstacles"][0], [START])[0][0]
    box = {"center": [x / 2, y / 2], "size": [0.4, 0.4]}
    assert rep.tracker_accuracy(tmp_path / "a", dict(scenario, boxes=[box]), decisions, params)["rows"] == []


def test_phantom_cells_and_their_persistence(tmp_path):
    ob = {"id": "o1", "radius": 0.2}
    scenario = {"boxes": [{"center": [6.0, 1.5], "size": [0.4, 0.4]}], "obstacles": [ob]}
    truth, maps = [], []
    for k in range(11):  # the obstacle passes x = 3 at y = 0.5 k - 2: the cell (3.05, 0.05) is within 0.3 m of it at k = 4, 5
        t = 10.0 + k
        truth.append({"stamp_ns": int(t * 1e9), "poses": {rep.VEHICLE: {"position": [0.0, 0.0, 2.0], "q_wxyz": [1, 0, 0, 0]},
                                                          "o1": {"position": [3.0, 0.5 * k - 2.0, 2.0], "q_wxyz": [1, 0, 0, 0]}}})
        grid = rep.Grid.around((0.0, 0.0), P4_CONFIG["geofence"], 2.0, 0.1)
        grid.cells[grid.index(6.05, 1.55)] = 2  # the static box: never a phantom
        if 4 <= k <= 7:
            grid.cells[grid.index(3.05, 0.05)] = 2  # the trail, freed after k = 7
        if k == 10:
            grid.cells[grid.index(3.05, 2.05)] = 2  # near it at k = 8, 9 and still there at the end
        maps.append({"usable": True, "acquisition_sim_s": t, "grid": grid.encode()})
    maps.append({"usable": False, "acquisition_sim_s": 15.5, "grid": maps[0]["grid"]})
    lines(tmp_path / "p9/truth_poses.jsonl", truth)
    lines(tmp_path / "p4/local_map.jsonl", maps)
    out = rep.phantom(tmp_path, scenario, (0.0, 0.0))
    assert out["counts"] == [0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1] and out["fenced"] == out["counts"]
    assert out["trails_s"] == [2.0] and out["censored_s"] == [1.0] and out["cells_before_any_obstacle_came_near"] == 0
    shifted = rep.phantom(tmp_path, scenario, (0.0, 1.0))  # the offset moves the grid in the world
    assert shifted["counts"] == [1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1] and shifted["cells_before_any_obstacle_came_near"] == 2


def test_episodes_durations_and_events():
    def d(sim, state, kind, events=()):
        return {"sim_s": sim, "decision": {"state": state, "kind": kind, "events": [{"event": e} for e in events]}}
    out = rep.activity([d(0.0, "NORMAL", "progress"), d(1.0, "YIELD", "yield"), d(1.5, "YIELD", "yield"), d(2.0, "NORMAL", "progress"),
                        d(2.5, "HOLD", "static"), d(4.0, "SIDESTEP", "evasive"), d(4.2, "HOLD", "no_safe_action", ["p9_no_safe_action"])])
    assert out["episodes"] == {"YIELD": 1, "SIDESTEP": 1, "HOLD": 2} and out["no_safe_action_events"] == 1
    assert out["seconds"]["YIELD"] == 1.0 and out["seconds"]["HOLD"] == 1.5 and out["seconds"]["SIDESTEP"] == pytest.approx(0.2)
    assert out["switches"]["YIELD->NORMAL"] == 1 and out["decisions_by_kind"]["HOLD:static"] == 1


def test_cost_uses_v0bs_definitions_and_the_bound_baseline(clean):
    results = {1: {"host_check": {"passed": True}}}
    out = rep.r7(results, clean["flights"][:2])
    assert out["v4"]["rtf_mean"] == pytest.approx(0.5 / 0.501, abs=1e-4) and out["v4"]["stalls"] == 0
    assert out["v4"]["gazebo_cpu_fraction_median"] == pytest.approx(1.1, abs=1e-6) and out["v4"]["gazebo_rss_max_bytes_median"] == 700_000 * 1024
    assert set(out["v0b"]) == {"C0", "C3"} and out["v0b"]["C3"]["rtf_mean"] == pytest.approx(0.98302, abs=1e-5)


# ---- running it once ----------------------------------------------------------------------------------------------------------------
def test_the_report_is_written_once_and_the_precheck_writes_nothing(clean, tmp_path, monkeypatch, capsys):
    path, sha = batch(tmp_path)
    monkeypatch.setenv("GWM_SIM_ROOT", str(tmp_path))
    monkeypatch.setattr(M, "live_locks", lambda root: [])
    calls = []

    def once(root, manifest_):
        calls.append(1)
        return report(root, manifest_, sha)
    monkeypatch.setattr(rep, "build_report", once)
    files = sorted(p.name for p in (tmp_path / "state").iterdir())
    assert rep.main(["--manifest", str(path), "--precheck"]) == 0 and not calls
    state = json.loads(capsys.readouterr().out)
    assert state["problems"] == [] and state["blocks"]["1"]["flights"] == 16 and "status" not in state
    assert sorted(p.name for p in (tmp_path / "state").iterdir()) == files
    assert rep.main(["--manifest", str(path)]) == 0 and calls == [1]
    written = rep.report_path(tmp_path, sha)
    assert strict_json(written)["status"] == "engineering validation passed"
    before = written.read_bytes()
    assert rep.main(["--manifest", str(path)]) == 2 and calls == [1] and written.read_bytes() == before
    assert "a report exists" in capsys.readouterr().out


@pytest.mark.parametrize("case", ["development", "missing block", "ledger", "live lock", "plan"])
def test_a_report_that_may_not_be_made_is_refused_before_anything_is_computed(clean, tmp_path, monkeypatch, case):
    path, sha = batch(tmp_path, blocks=(1,) if case == "missing block" else (1, 2))
    monkeypatch.setenv("GWM_SIM_ROOT", str(tmp_path))
    monkeypatch.setattr(M, "live_locks", lambda root: ["x"] if case == "live lock" else [])
    if case == "development":
        put(path, dict(strict_json(path), development=True))
    elif case == "ledger":
        ledger = Path(strict_json(M.result_path(tmp_path, 1, sha))["ledger"]["path"])
        ledger.write_text(ledger.read_text() + "\n")
    elif case == "plan":
        def refuse():
            raise ValueError("P9 specs files differ from the approved bundle")
        monkeypatch.setattr(M, "specs_identity", refuse)
    monkeypatch.setattr(rep, "build_report", lambda *a: pytest.fail("computed"))
    assert rep.main(["--manifest", str(path)]) == 2
    assert not list((tmp_path / "state").glob("p9-engineering-report-*"))


def test_the_report_code_is_not_a_bound_file():
    assert not any(k.startswith("analysis/") for k in M.p9_source_files())
