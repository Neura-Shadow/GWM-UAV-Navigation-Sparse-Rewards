"""The V1 record's gates (`v1/p9_v1_record.py`), on synthetic inputs; the record itself is compiled once, on the final code."""
import json
import math
from pathlib import Path
import sys

import pytest

P9 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(P9 / "v1"))
import p9_v1_record as V  # noqa: E402

LIMITS = {"confirm_within_s": 1.0, "range_m": 15.0, "position_p95_m": 0.15, "velocity_p95_m_s": 0.1, "radius_p95_m": 0.1}


def family(confirm=0.4, pos=0.07, vel=0.03, rad=0.0004, samples=100, confirmations=5):
    return {"samples": samples, "confirmations": confirmations, "confirmation_max_s": confirm if confirmations else None,
            "all": {"position_p95_m": pos, "velocity_p95_m_s": vel, "radius_p95_m": rad}}


def test_e10_gate_passes_within_the_limits_and_names_each_failure():
    good = {"limits": LIMITS, "by_family": {"D1": family(), "ALL": family()}}
    assert V.e10_gate(good) == {"gate": True, "failures": []}
    for change, item in ((dict(confirm=1.01), "confirmation"), (dict(pos=0.151), "position_p95_m"),
                         (dict(vel=0.11), "velocity_p95_m_s"), (dict(rad=0.2), "radius_p95_m")):
        bad = {"limits": LIMITS, "by_family": {"D1": family(**change), "ALL": family()}}
        assert V.e10_gate(bad) == {"gate": False, "failures": ["D1:" + item]}
    assert V.e10_gate({"limits": LIMITS, "by_family": {"D1": family()}})["failures"] == ["ALL:missing"]
    empty = {"limits": LIMITS, "by_family": {"D4": family(samples=0, confirmations=0), "ALL": family()}}
    assert V.e10_gate(empty)["failures"] == ["D4:no_samples"]


def test_the_static_replay_counts_only_on_the_current_sources(tmp_path):
    a, b = tmp_path / "a.py", tmp_path / "b.json"
    a.write_text("x = 1\n")
    b.write_text("{}\n")
    sources = {"a.py": a, "b.json": b}
    doc = {"passed": True, "erased": 0, "source_sha256": {"a.py": V.M.digest(a), "b.json": V.M.digest(b)}}
    assert V.replay_check(doc, sources)["gate"] is True
    assert V.replay_check({**doc, "erased": 1}, sources)["gate"] is False
    assert V.replay_check({**doc, "passed": False}, sources)["gate"] is False
    a.write_text("x = 2\n")
    assert V.replay_check(doc, sources) == {"gate": False, "differing_sources": ["a.py"], "unknown_sources": []}
    other = {**doc, "source_sha256": {**doc["source_sha256"], "c.py": "0" * 64}}
    assert V.replay_check(other, {"b.json": b})["unknown_sources"] == ["a.py", "c.py"]


def test_the_replay_names_the_sources_the_record_checks():
    doc = json.loads((V.REPO / V.STATIC_REPLAY).read_text())
    assert set(doc["source_sha256"]) == set(V.REPLAY_SOURCES)
    assert all(path.exists() for path in V.REPLAY_SOURCES.values())


def test_the_tests_gate():
    ok = {"returncode": 0, "counts": {"passed": 140}}
    assert V.tests_gate(ok)
    assert not V.tests_gate({**ok, "returncode": 1})
    assert not V.tests_gate({"returncode": 0, "counts": {"passed": 139, "failed": 1}})
    assert not V.tests_gate({"returncode": 0, "counts": {}})


def test_a_study_seed_is_refused_and_the_record_runs_once(monkeypatch, tmp_path):
    for seed in V.USED_SEEDS:
        with pytest.raises(SystemExit, match="fresh seed"):
            V.check_seed(seed)
    V.check_seed(7781)
    monkeypatch.setattr(V, "REPO", tmp_path)
    (tmp_path / "docs/evidence").mkdir(parents=True)
    (tmp_path / V.TRACKING_OUT).write_text("{}\n")
    with pytest.raises(SystemExit, match="runs once"):
        V.main(["--seed", "7781"])


def test_the_m3_revision_writes_new_paths_and_keeps_the_m2_record():
    """FC-8: the M3 package gets revision r2; every output is new, and the M2 record is the one it names as previous."""
    assert V.RECORD == V.M.OFFLINE_RECORDS["V1"] == "docs/evidence/v3_sim_p9_v1_record_r2.json"
    outputs = (V.RECORD, V.TRACKING_OUT, V.CLOSED_LOOP_OUT)
    assert all(o.endswith("_r2.json") for o in outputs) and V.PREVIOUS not in outputs
    assert 7771 in V.USED_SEEDS  # the M2 record's held-out seed


def test_finite():
    assert V.finite({"a": [math.inf, 1.0], "b": -math.inf, "c": "x"}) == {"a": [None, 1.0], "b": None, "c": "x"}
