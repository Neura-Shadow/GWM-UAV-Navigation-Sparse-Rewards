"""Offline tests of the P8 retention lineage and the shared triggers, on synthetic roots. Nothing real is touched; one
test reads the real records (read-only) to tie the committed set file to the code.

Run: cd /tmp && PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m pytest -q -p no:cacheprovider THIS_FILE
"""
import hashlib
import json
import os
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p8_lineage as L8  # noqa: E402
import retention as R  # noqa: E402
import triggers as T  # noqa: E402

SHA = L8.P8_SHA


def sha(data):
    return hashlib.sha256(data).hexdigest()


def fsha(p):
    return sha(Path(p).read_bytes())


def record(outcome="goal_success", integrity=(), mission=(), safety=(), stops=(), abort=None):
    return {"validity": "valid", "outcome": outcome, "stop_reasons": list(stops),
            "classes": {"safety_events": list(safety), "safety_unverified": [], "mission_failures": list(mission),
                        "integrity_events": list(integrity)},
            "metrics": {"abort_reason": abort}}


def make_flight(root, name, rec=None, kinds=(), actions=0, block=1, slot=1, stage="V3"):
    run = root / "runs" / name
    for d in ("sensors", "tmp", "p7", "p8"):
        (run / d).mkdir(parents=True)
    frames = (b"frame-one", b"frame-two-longer")
    offset, rows = 0, []
    for i, f in enumerate(frames):
        rows.append({"accepted": True, "offset": offset, "stored_bytes": len(f), "stored_sha256": sha(f), "seq": i})
        offset += len(f)
    (run / "sensors/depth.bin").write_bytes(b"".join(frames))
    (run / "sensors/depth-index.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    (run / "tmp/a.txt").write_text("temporary")
    (run / "summary.json").write_text('{"finalized": true}\n')
    (run / "p7/flight-record.json").write_text(json.dumps(rec or record()))
    (run / "p8/flight-assessment.json").write_text('{"stop_reasons": []}')
    (run / "p8/h10-record.json").write_text('{"ok": true}')
    led = [{"kind": "header"}] + [{"kind": k} for k in kinds] + [{"kind": "action"}] * actions
    (run / "p8/recovery-ledger.jsonl").write_text("".join(json.dumps(x) + "\n" for x in led))
    entry = {"run": str(run), "block": block, "slot": slot, "stage": stage, "variant": "p8_p4r"}
    for key, rel in L8.RECORD_KEYS:
        entry[key] = fsha(run / rel)
    return entry


@pytest.fixture
def env(tmp_path, monkeypatch):
    root, repo = tmp_path / "root", tmp_path / "repo"
    (root / "state").mkdir(parents=True)
    (root / "runs").mkdir()
    for d in ("docs/evidence", "tests", "tools"):
        (repo / d).mkdir(parents=True)
    names = {
        "clean": "20260101T000001Z-p8-p8_p4r-a-0001",
        "failure": "20260101T000002Z-p8-p8_p5r-a-0002",
        "kill": "20260101T000003Z-p8-p8_p5r-b-0003",
        "explained": "20260101T000004Z-p8-p8_p5r-c-0004",
        "refused": "20260101T000005Z-p8-p8_p4r-d-0005",
        "r4": "20260101T000006Z-p8-p8_p5r-e-0006",
        "assisted": "20260101T000007Z-p8-p8_p4r-f-0007",
        "named": "20260101T000008Z-p8-p8_p4r-g-0008",
        "own_only": "20260101T000009Z-p8-p8_p5r-g-0009",
        "reference": "20260101T000010Z-p8-p8_p4r-h-0010",
        "dry": "20260101T000011Z-p8dry-p8_p4r-i-0011",
    }
    specs = {
        "clean": {}, "failure": {"rec": record("failure", abort="hover_timeout")},
        "kill": {"rec": record(integrity=["cleanup:gazebo:forced_kill_after_grace"])},
        "explained": {"rec": record(integrity=["policy:ledger:decision_mismatch"])},
        "refused": {"kinds": ("refused",)}, "r4": {"kinds": ("r4_guard_start",)}, "assisted": {"actions": 3},
        "named": {}, "own_only": {}, "reference": {}, "dry": {"stage": "DRY"},
    }
    entries = {k: make_flight(root, names[k], **specs[k]) for k in names}
    blocks = {1: [], 2: [], 3: []}
    for k, e in entries.items():
        if k != "dry":
            blocks[1].append(e)
    for b, fl in blocks.items():
        (root / "state" / ("p8-p8-validation-60-block-%02d-%s.result.json" % (b, SHA))).write_text(json.dumps({"flights": fl}))
    (root / "state/p8-dryrun-0a31ecd02f44-20260101T000000Z.result.json").write_text(json.dumps({"flights": [entries["dry"]]}))
    (repo / "docs/note.md").write_text("The flight %s. was analysed." % names["named"])  # trailing period
    (repo / "docs/evidence/v3_sim_retention_x.json").write_text(json.dumps([names["own_only"]]))
    (repo / "docs/evidence/v3_sim_p8_engineering_report.json").write_text(json.dumps(list(names.values())))
    (root / "state" / ("p8-p8-validation-60-block-01-%s.ledger.jsonl" % SHA)).write_text(json.dumps(list(names.values())))
    (root / "state/p8-cleanup-authorization-p8-depth-x.json").write_text(json.dumps(list(names.values())))
    monkeypatch.setattr(L8, "ROOT", root)
    monkeypatch.setattr(L8, "REPO", repo)
    monkeypatch.setattr(L8, "SET_FILE", repo / "docs/evidence/v3_sim_retention_p8_cleanup_set.json")
    monkeypatch.setattr(L8, "REFERENCE", {names["reference"]: "test reference"})
    L8._cache.clear()
    yield dict(root=root, repo=repo, names=names, entries=entries)
    L8._cache.clear()


def classes(env):
    d = L8.derive(env["root"] / "runs", sorted(env["names"].values()))
    return {k: d[v]["classification"] for k, v in env["names"].items()}, d


# ---- triggers -------------------------------------------------------------------------------------------------------
def test_flight_reasons():
    assert T.flight_reasons(record()) == []
    assert T.flight_reasons(record("failure", abort="hover_timeout")) == ["failure: hover_timeout"]
    assert T.flight_reasons(record(safety=["contact"]))[0].startswith("safety incident")
    assert T.flight_reasons(record(mission=["safety:tracking"])) == ["mission failure: safety:tracking"]
    assert T.flight_reasons(record(integrity=["x:y", "policy:ledger:decision_mismatch"]),
                            explained=("policy:ledger:decision_mismatch",)) == ["integrity event: x:y"]
    assert T.flight_reasons(record(), {"stop_reasons": ["safety_event:fc6"]}) == ["stop rule: safety_event:fc6"]
    assert T.flight_reasons(dict(record(), validity="infrastructure_invalid"))[0].startswith("not a valid flight")


def test_named_runs_by_containment(tmp_path):
    a, b = tmp_path / "a.md", tmp_path / "b.json"
    a.write_text("see 20260101T000001Z-p8-x-1. and more")
    b.write_text('["20260101T000002Z-p8-y-2"]')
    found = T.named_runs([a, b], ["20260101T000001Z-p8-x-1", "20260101T000002Z-p8-y-2", "20260101T000003Z-p8-z-3"])
    assert sorted(found) == ["20260101T000001Z-p8-x-1", "20260101T000002Z-p8-y-2"]


@pytest.mark.skipif(os.geteuid() == 0, reason="root can read every file")
def test_unreadable_source_protects_every_run(tmp_path):
    p = tmp_path / "secret.md"
    p.write_text("nothing")
    p.chmod(0)
    try:
        found = T.named_runs([p], ["20260101T000001Z-p8-x-1"])
    finally:
        p.chmod(0o644)
    assert list(found) == ["20260101T000001Z-p8-x-1"]


# ---- derive -----------------------------------------------------------------------------------------------------------
def test_each_trigger_and_the_eligible_flight(env):
    got, d = classes(env)
    assert got == {"clean": "ELIGIBLE", "failure": "PROTECTED", "kill": "PROTECTED", "explained": "ELIGIBLE",
                   "refused": "PROTECTED", "r4": "PROTECTED", "assisted": "PROTECTED", "named": "PROTECTED",
                   "own_only": "ELIGIBLE", "reference": "PROTECTED", "dry": "PROTECTED"}
    n = env["names"]
    assert d[n["clean"]]["category"] == "p8_raw_depth" and d[n["failure"]]["category"] is None
    assert d[n["named"]]["dependencies"] == ["docs/note.md"]
    assert any(r.startswith("integrity event: cleanup:gazebo:forced_kill") for r in d[n["kill"]]["reasons"])
    assert "R4 guard fired" in d[n["r4"]]["reasons"] and "FC-4 refused recovery action" in d[n["refused"]]["reasons"]
    assert "recovery-assisted success (D1 reference)" in d[n["assisted"]]["reasons"]


def test_derive_is_deterministic(env):
    a = L8.derive(env["root"] / "runs", sorted(env["names"].values()))
    L8._cache.clear()
    assert L8.derive(env["root"] / "runs", sorted(env["names"].values())) == a


def test_unknown_p8_directory_makes_eligible_review(env):
    (env["root"] / "runs/20260101T000099Z-p8-p8_p4r-stray-0099").mkdir()
    got, _ = classes(env)
    assert got["clean"] == "REVIEW" and got["failure"] == "PROTECTED"


def test_build_log_directory_is_allowed(env):
    (env["root"] / "runs/20260101T000000Z-p8-build-abcDEF").mkdir()
    assert classes(env)[0]["clean"] == "ELIGIBLE"


def test_changed_record_makes_review(env):
    run = env["root"] / "runs" / env["names"]["clean"]
    (run / "p7/flight-record.json").write_text(json.dumps(record()) + " ")
    _, d = classes(env)
    assert d[env["names"]["clean"]]["classification"] == "REVIEW"
    assert "records differ from the block result" in d[env["names"]["clean"]]["reasons"][-1]


def test_unlisted_run_is_review(env):
    run = env["root"] / "runs/20260101T000050Z-other-run"
    run.mkdir()
    assert L8.derive(env["root"] / "runs", [run.name])[run.name]["classification"] == "REVIEW"


# ---- set file, prepare, execute -------------------------------------------------------------------------------------
def prepared(env, monkeypatch):
    L8.build_set(env["root"] / "runs", L8.SET_FILE)
    L8._cache.clear()
    monkeypatch.setattr(L8, "preconditions", lambda checks, after=False: checks.update(manifests={"verified": True}))
    fake = lambda run, entry: {"run": run.name, "classifier_exit": 0, "flight_record_reproduced": True,  # noqa: E731
                               "fc3_rule_c_holds": True, "rule_c_problems": [], "h10_reproduced": True}
    real_after = L8.after_check
    monkeypatch.setattr(L8, "after_check", lambda runs_root, removed: real_after(runs_root, removed, reproduce_fn=fake))
    auth = env["root"] / "state/p8-cleanup-authorization-p8-depth-test.json"
    return auth, R.prepare(L8, "p8-depth", env["root"] / "runs", auth, "tester")


def test_build_set_lists_only_eligible_files(env):
    value = L8.build_set(env["root"] / "runs", L8.SET_FILE)
    runs = {i["run"] for i in value["eligible_items"]}
    n = env["names"]
    assert runs == {n["clean"], n["explained"], n["own_only"]}
    assert {i["path"] for i in value["eligible_items"]} == {"sensors/depth.bin", "tmp/a.txt"}
    assert all(i["frames_sha_verified"] for i in value["eligible_items"] if i["path"] == "sensors/depth.bin")
    with pytest.raises(FileExistsError):
        L8.build_set(env["root"] / "runs", L8.SET_FILE)


def test_prepare_and_execute_with_the_p8_prefix(env, monkeypatch):
    auth, (auth_sha, words) = prepared(env, monkeypatch)
    path, _sha, receipt = R.execute(L8, auth, words, "tester", env["root"] / "runs", env["root"] / "state")
    assert path.name.startswith("p8-cleanup-receipt-p8-depth-") and receipt["lineage"] == L8.NAME
    assert receipt["status"] == "completed" and receipt["checks"]["passed"] is True
    assert receipt["checks"]["reclassification"]["of"] == 3
    runs = env["root"] / "runs"
    for k in ("clean", "explained", "own_only"):
        assert not (runs / env["names"][k] / "sensors/depth.bin").exists()
        assert (runs / env["names"][k] / "p7/flight-record.json").exists()
    for k in ("failure", "kill", "refused", "r4", "assisted", "named", "reference", "dry"):
        assert (runs / env["names"][k] / "sensors/depth.bin").exists()
    assert not (env["root"] / "state/p7e-cleanup.lock").exists()


def test_prepare_refuses_a_flight_that_is_no_longer_eligible(env, monkeypatch):
    L8.build_set(env["root"] / "runs", L8.SET_FILE)
    L8._cache.clear()
    (env["repo"] / "tests/new_test.py").write_text("RUN = '%s'" % env["names"]["clean"])
    with pytest.raises(R.Refused):
        R.prepare(L8, "p8-depth", env["root"] / "runs", env["root"] / "state/p8-cleanup-authorization-x2.json", "tester")


def test_execute_refuses_when_a_protection_appears_after_prepare(env, monkeypatch):
    auth, (_sha, words) = prepared(env, monkeypatch)
    (env["repo"] / "docs/late.md").write_text(env["names"]["clean"])
    L8._cache.clear()
    with pytest.raises(R.Refused):
        R.execute(L8, auth, words, "tester", env["root"] / "runs", env["root"] / "state")
    assert (env["root"] / "runs" / env["names"]["clean"] / "sensors/depth.bin").exists()


def test_after_check_fails_when_a_record_does_not_reproduce(env):
    bad = lambda run, entry: {"run": run.name, "classifier_exit": 0, "flight_record_reproduced": False,  # noqa: E731
                              "fc3_rule_c_holds": True, "rule_c_problems": [], "h10_reproduced": True}
    out = L8.after_check(env["root"] / "runs", [env["names"]["clean"]], reproduce_fn=bad)
    assert out["passed"] is False and out["of"] == 1
    assert L8.after_check(env["root"] / "runs", ["20260101T000050Z-other-run"])["passed"] is True


def test_plan_subset_and_unknown(env):
    L8.build_set(env["root"] / "runs", L8.SET_FILE)
    L8._cache.clear()
    assert {i["run"] for i in L8.plan("p8-depth", [env["names"]["clean"]])} == {env["names"]["clean"]}
    with pytest.raises(RuntimeError):
        L8.plan("p8-depth", [env["names"]["failure"]])
    with pytest.raises(RuntimeError):
        L8.plan("other-set")


def test_default_record_prefix_is_unchanged():
    class Old:
        pass
    assert R.record_prefix(Old()) == "p7e-cleanup" and R.record_prefix(L8) == "p8-cleanup"
    receipt, ledger, lock = R.record_paths("/x", "s", "a" * 64)
    assert receipt.name == "p7e-cleanup-receipt-s-aaaaaaaaaaaa.json" and lock.name == "p7e-cleanup.lock"
    assert R.record_paths("/x", "s", "a" * 64, "p8-cleanup")[2].name == "p7e-cleanup.lock"  # one shared lock


# ---- the real records (read-only) -----------------------------------------------------------------------------------
def test_committed_set_file_equals_the_derivation_from_the_real_records():
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    set_file = Path(__file__).resolve().parents[2] / "docs/evidence/v3_sim_retention_p8_cleanup_set.json"
    if not (root / "state").exists() or not set_file.exists():
        pytest.skip("no real P8 records or set file on this host")
    value = json.loads(set_file.read_text())
    if value.get("lineage") != L8.NAME:
        pytest.skip("set file not written by this lineage")
    L8._cache.clear()
    derived = L8.derive(root / "runs", sorted(value["flights"]))
    # Classification and category are the invariant. Reasons may gain "named by" sources as the repository grows
    # (for example a later tool that reads a protected run), which never makes a protected flight eligible.
    assert {r: (d["classification"], d["category"]) for r, d in derived.items()} == \
        {r: (d["classification"], d["category"]) for r, d in value["flights"].items()}
    assert {i["run"] for i in value["eligible_items"]} == {r for r, d in derived.items() if d["classification"] == "ELIGIBLE"}
