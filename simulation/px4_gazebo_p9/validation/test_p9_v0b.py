"""Offline tests for the P9 V0b plan on the generalized V0 harness: plan, models, geometry, validity, decision order
and the sequence. Nothing is launched."""
import json
from collections import Counter
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_p9_v0 import A, E, G, P9, PLAN, PX4_MODELS, fake, make_run, nine, passing_host  # noqa: E402

V0B_FILE = P9 / "configs/p9_v0b_plan.json"
V0B = json.loads(V0B_FILE.read_text())
NUMBERS = ("run_mean_min", "config_mean_max_drop_vs_C0", "stall_interval_rtf_below", "longest_stall_wall_s_max",
           "config_rate_per_100_wall_s_max_increase_vs_C0", "delivered_hz_min", "source_gap_sim_s_max", "ros_hz_min",
           "ros_receipt_stall_wall_s_max", "delivered_fraction_of_nominal_min", "source_gap_periods_max",
           "ros_fraction_of_nominal_min", "self_hit_range_m", "self_hit_beams_max", "box_range_error_m_max",
           "check_every_sim_s", "drops_max", "encode_p99_ms_max", "stream_eval", "gazebo_rss_max_increase_vs_C0_bytes")


def numbers(limits):
    return {(k, n): v[n] for k, v in limits.items() if isinstance(v, dict) for n in NUMBERS if n in v}


def test_v0b_keeps_every_v0_number_and_condition():
    assert numbers(V0B["limits"]) == numbers(PLAN["limits"]) and len(numbers(V0B["limits"])) == 21
    for key in ("timing", "host", "recorder", "world", "lidar", "depth", "pinned_assets_sha256", "stop_conditions",
                "definitions", "scope", "interpretation"):
        assert V0B[key] == PLAN[key], key
    assert V0B["validity"]["mem_abort_floor_bytes"] == PLAN["validity"]["mem_abort_floor_bytes"]
    assert {k for k in V0B["validity"] if k.startswith("V-")} == {k for k in PLAN["validity"] if k.startswith("V-")}


def test_v0b_order_is_balanced_and_bounded():
    order = V0B["order"]
    assert len(order) == 12 and Counter(order) == {"C0": 3, "C3": 3, "C4": 3, "C5": 3}
    blocks = [order[i:i + 4] for i in (0, 4, 8)]
    assert all(sorted(b) == ["C0", "C3", "C4", "C5"] for b in blocks)
    positions = {c: [b.index(c) for b in blocks] for c in V0B["configurations"]}
    assert all(len(set(p)) == 3 for p in positions.values())  # a different position in every block
    assert V0B["decision_preference"] == ["C3", "C4", "C5"] and V0B["runtime_gate"] == "GWM_ALLOW_P9_V0B"


def test_v0b_models_state_their_parameters():
    expect = {"C3": (30, 1080, 2.347468), "C4": (30, 540, 2.356195), "C5": (15, 1080, 2.356195)}
    for config, (hz, samples, half) in expect.items():
        model, files = A.lidar_model(V0B, config)
        mount = E.lidar_mount(files[model + "/model.sdf"], V0B["lidar"]["link"], V0B["lidar"]["sensor"])
        assert (mount["update_rate"], mount["samples"], mount["max_angle"], mount["min_angle"]) == (hz, samples, half, -half)
        assert A.bridge(V0B, config).count("ros_topic_name") == 2
    assert A.lidar_model(V0B, "C0") == ("x500_depth", {})
    assert len({A.lidar_model(V0B, c)[0] for c in ("C3", "C4", "C5")}) == 3
    # V0's models are unchanged by the generalization
    assert A.lidar_model(PLAN, "C1")[0] == "p9_x500_depth_lidar_30hz"


@pytest.mark.skipif(not (PX4_MODELS / "x500_base/model.sdf").exists(), reason="needs the pinned PX4 checkout (WSL)")
def test_v0b_mount_check_against_the_pinned_px4_meshes(tmp_path):
    for config in ("C3", "C4", "C5"):
        model, files = A.lidar_model(V0B, config)
        for rel, body in files.items():
            (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / rel).write_text(body)
        out = G.check(tmp_path / model / "model.sdf", V0B, PX4_MODELS)
        assert out["passed"] and out["all_boxes_in_field"] and not out["box_bearing_overlaps"], (config, out)


def test_v0b_runs_are_valid_with_their_own_parameters(tmp_path):
    for i, config in enumerate(("C0", "C3", "C4", "C5")):
        record = E.run_record(make_run(tmp_path, config, i, plan=V0B))
        assert record["valid"], (config, record["validity"])
        assert all(record["limits"].values()), (config, record["limits"])
        if config != "C0":
            assert set(record["metrics"]["lidar_data"]["in_field"]) == {b["name"] for b in V0B["world"]["boxes"]}
    c5 = E.run_record(make_run(tmp_path, "C5", 9, plan=V0B))
    assert c5["metrics"]["lidar"]["delivered_hz"] == pytest.approx(15.0, rel=1e-3)
    # L-4 scales to 15 Hz: a 0.3 s gap (4.5 periods) misses it; at 30 Hz the same plan allows only 0.12 s
    gap = E.run_record(make_run(tmp_path, "C5", 10, plan=V0B, drop_frames={200, 201, 202, 203}))
    assert gap["valid"] and not gap["limits"]["L-4"]


def test_v0b_scan_with_the_wrong_beam_count_is_invalid(tmp_path):
    run = make_run(tmp_path, "C4", 1, plan=V0B)
    info = json.loads((run / "source/lidar-info.json").read_text())
    info["count"] = 1080
    (run / "source/lidar-info.json").write_text(json.dumps(info))
    assert not E.run_record(run)["validity"]["V-7"]


def twelve(**over):
    return nine(plan=V0B, **over)


def test_v0b_decision_follows_the_preference_order():
    assert E.report(twelve(), V0B)["decision"] == V0B["configurations"]["C3"]["decision_label"]
    r = E.report(twelve(C3={"rtf": 0.97}), V0B)  # C3 misses configuration L-1
    assert r["adopted"] == "C4" and r["decision"] == V0B["configurations"]["C4"]["decision_label"]
    r = E.report(twelve(C3={"rtf": 0.97}, C4={"rss": 900_000 + 600_000}), V0B)  # C4 misses L-7
    assert r["adopted"] == "C5"
    r = E.report(twelve(C3={"rtf": 0.97}, C4={"rtf": 0.97}, C5={"stalls": 3}), V0B)
    assert r["adopted"] is None and r["decision"] == V0B["decision_none"]
    rows = twelve()
    rows[6] = fake("C0", 6, limits={"L-1": False, "L-2": True, "L-3": True}, plan=V0B)
    assert E.report(rows, V0B)["decision"].startswith("undecided: the C0 baseline is unsuitable")
    assert E.report(twelve()[:11], V0B)["decision"].startswith("undecided: the sequence is incomplete")


def test_v0_decision_is_unchanged_by_the_generalization():
    r = E.report(nine(), PLAN)
    assert r["decision"] == "lidar at 30 Hz" and r["preference"] == ["C1", "C2"]


@pytest.fixture
def seq(monkeypatch, tmp_path):
    import p9_v0_sequence as S
    (tmp_path / "state").mkdir()
    (tmp_path / "runs").mkdir()
    monkeypatch.setenv("GWM_ALLOW_OPTIONAL_RUNTIME", "1")
    monkeypatch.setenv("GWM_ALLOW_P9_V0", "1")
    return S, tmp_path


def test_v0b_authorization_names_its_plan_phrase_and_gate(seq, monkeypatch):
    S, base = seq
    path, data = S.prepare(base, V0B_FILE)
    assert data["plan"] == "simulation/px4_gazebo_p9/configs/p9_v0b_plan.json" and data["run_count"] == 12
    assert data["phrase"] == "authorize p9 v0b %s running 12 ground runs" % data["plan_sha256"]
    assert data["gates"] == ["GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_ALLOW_P9_V0", "GWM_ALLOW_P9_V0B"]
    assert set(data["harness_sha256"]) == set(S.harness(V0B_FILE)) and len(data["harness_sha256"]) == 20
    assert data["max_wall_s"] == 12 * 480
    calls = []

    def run(base_, plan, index, config, marker, env):
        calls.append((index, config, json.loads(Path(marker).read_text())["plan"]))
        d = base_ / "runs" / ("r%d" % index)
        d.mkdir()
        (d / "record.json").write_text(json.dumps({"valid": True}))
        return d, 0, d / "record.json", ""

    monkeypatch.delenv("GWM_ALLOW_P9_V0B", raising=False)
    with pytest.raises(PermissionError):
        S.execute(base, path, data["phrase"], "tester", run=run, host=passing_host)
    assert not calls and not S.paths(base, data["plan_sha256"])["consumed"].exists()
    monkeypatch.setenv("GWM_ALLOW_P9_V0B", "1")
    monkeypatch.setattr(S.subprocess, "run", lambda *a, **k: type("D", (), {"returncode": 1, "stdout": "", "stderr": ""})())
    result = S.execute(base, path, data["phrase"], "tester", run=run, host=passing_host)
    assert result["status"] == "completed" and [c[1] for c in calls] == V0B["order"]
    assert {c[2] for c in calls} == {data["plan"]}


def test_v0_and_v0b_bind_the_same_common_harness(seq):
    S, _ = seq
    v0, v0b = S.harness(), S.harness(V0B_FILE)
    assert v0[0].endswith("p9_v0_plan.json") and v0b[0].endswith("p9_v0b_plan.json") and v0[1:] == v0b[1:]
    assert len(v0) == 20
    with pytest.raises(PermissionError):
        S.plan_path("/tmp/elsewhere.json")
