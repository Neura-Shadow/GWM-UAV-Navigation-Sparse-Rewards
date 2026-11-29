"""Offline tests for the P9 V0 harness: assets, geometry, evaluator, decision rule and sequence. Nothing is launched."""
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation"), str(REPO / "tools/evidence_recorder"),
                str(REPO / "simulation/px4_gazebo/validation")]
import p9_v0_assets as A  # noqa: E402
import p9_v0_evaluate as E  # noqa: E402
import p9_v0_geometry as G  # noqa: E402
import recorder as R  # noqa: E402

PLAN = json.loads((P9 / "configs/p9_v0_plan.json").read_text())
BASE_WORLD = """<?xml version="1.0"?><sdf version="1.9"><world name="default"><physics name="4ms" type="ignored">
<max_step_size>0.004</max_step_size></physics><model name="ground_plane"><static>true</static><link name="link">
<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry></collision>
<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry></visual></link>
<pose>0 0 0 0 -0 0</pose></model></world></sdf>"""
PX4_MODELS = Path.home() / "uav_autonomy/upstream/PX4-Autopilot/Tools/simulation/gz/models"
REST_Z = -0.013  # the model frame of a vehicle resting on its skids (its origin is 0.013 m above the skid bottoms)


# ---- assets --------------------------------------------------------------------------------------------------------
def test_lidar_models_differ_only_in_name_and_rate():
    m30, f30 = A.lidar_model(PLAN, "C1")
    m10, f10 = A.lidar_model(PLAN, "C2")
    assert (m30, m10) == ("p9_x500_depth_lidar_30hz", "p9_x500_depth_lidar_10hz")
    t30, t10 = f30[m30 + "/model.sdf"], f10[m10 + "/model.sdf"]
    assert "<update_rate>30</update_rate>" in t30 and "<update_rate>10</update_rate>" in t10
    assert t30.replace("30hz", "X").replace("<update_rate>30<", "<update_rate>N<") == \
        t10.replace("10hz", "X").replace("<update_rate>10<", "<update_rate>N<")
    assert "<topic>/gwm/p9/lidar/scan</topic>" in t30 and "<samples>1080</samples>" in t30
    assert A.lidar_model(PLAN, "C1") == (m30, f30)  # deterministic


def test_c0_uses_px4_x500_depth_without_files():
    assert A.lidar_model(PLAN, "C0") == ("x500_depth", {})
    assert "LaserScan" not in A.bridge(PLAN, "C0") and A.bridge(PLAN, "C1").count("ros_topic_name") == 2


def test_world_renames_adds_boxes_and_vehicle():
    text, decl = A.world(PLAN, BASE_WORLD, "C1")
    assert 'name="gwm_p9_v0"' in text and "model://p9_x500_depth_lidar_30hz" in text and "x500_depth_71" in text
    assert [b["name"] for b in decl["boxes"]] == [b["name"] for b in PLAN["world"]["boxes"]]
    assert A.world(PLAN, BASE_WORLD, "C1") == (text, decl)
    with pytest.raises(ValueError):
        A.world(PLAN, BASE_WORLD.replace("<physics", "<plugin name='x' filename='y'/><physics"), "C1")
    with pytest.raises(ValueError):
        A.configuration(PLAN, "C9")


def test_every_box_lies_in_the_lidar_field_and_front_range_is_analytic():
    _, decl = A.world(PLAN, BASE_WORLD, "C1")
    lidar = PLAN["lidar"]
    step = (lidar["max_angle_rad"] - lidar["min_angle_rad"]) / (lidar["samples"] - 1)
    info = {"angle_min": lidar["min_angle_rad"], "angle_step": step, "count": lidar["samples"]}
    hits = A.expected_box_hits((0.0, 0.0), 0.0, A.beam_angles(info), decl["boxes"])
    assert set(hits) == {b["name"] for b in decl["boxes"]}
    assert min(r for _, r in hits["v0_front"]) == pytest.approx(3.8, abs=1e-3)


def test_evaluator_geometry_is_independent_but_agrees():
    rng = np.random.default_rng(7)
    box = {"center_m": [3.0, -1.0, 2.0], "size_m": [0.4, 1.2, 4.0]}
    lo, hi = np.array([2.8, -1.6, 0.0]), np.array([3.2, -0.4, 4.0])
    for _ in range(500):
        ox, oy, a = rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi)
        x = A.ray_box((ox, oy), a, box)
        y = float(E.ray_aabb(np.array([ox, oy, 0.3]), np.array([[math.cos(a), math.sin(a), 0.0]]), lo, hi)[0])
        assert (x is None and y == math.inf) or x == pytest.approx(y)


def test_tilted_beams_reach_the_ground_first():
    info = {"angle_min": 0.0, "angle_step": 0.0, "count": 1}
    box = [{"name": "far", "center_m": [20.0, 0.0, 2.0], "size_m": [0.4, 0.4, 4.0]}]
    level = E.first_hits(np.array([0.0, 0.0, 0.3]), np.eye(3), info, box, 0.0, 0.1, 30.0)
    pitch = E.rpy_matrix(0.0, 0.05, 0.0)  # nose down 0.05 rad: the beam meets the ground near 6 m
    tilted = E.first_hits(np.array([0.0, 0.0, 0.3]), pitch, info, box, 0.0, 0.1, 30.0)
    assert level["far"][0][1] == pytest.approx(19.8) and tilted == {}


def test_world_and_mount_are_read_from_the_sdf_and_match_the_plan():
    for config in ("C1", "C2"):
        text, _ = A.world(PLAN, BASE_WORLD, config)
        world = E.world_geometry(text, PLAN["world"]["vehicle_name"])
        assert world["ground_z_m"] == 0.0 and not world["unsupported"]
        assert {b["name"] for b in world["boxes"]} == {b["name"] for b in PLAN["world"]["boxes"]}
        model, files = A.lidar_model(PLAN, config)
        mount = E.lidar_mount(files[model + "/model.sdf"], PLAN["lidar"]["link"], PLAN["lidar"]["sensor"])
        assert np.allclose(np.array(mount["model_T_sensor"])[:3, 3], [0.0, 0.0, 0.315])
        assert mount["update_rate"] == PLAN["configurations"][config]["lidar_hz"] and mount["samples"] == 1080


def test_every_box_is_wholly_inside_the_field():
    lidar = PLAN["lidar"]
    for b in PLAN["world"]["boxes"]:
        (cx, cy), (w, h) = b["center"], b["size"]
        corners = [math.atan2(cy + j * h / 2, cx + i * w / 2) for i in (-1, 1) for j in (-1, 1)]
        assert lidar["min_angle_rad"] < min(corners) and max(corners) < lidar["max_angle_rad"], b["name"]


@pytest.mark.skipif(not (PX4_MODELS / "x500_base/model.sdf").exists(), reason="needs the pinned PX4 checkout (WSL)")
def test_offline_mount_check_against_the_pinned_px4_meshes(tmp_path):
    for config in ("C1", "C2"):
        model, files = A.lidar_model(PLAN, config)
        for rel, body in files.items():
            (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / rel).write_text(body)
        out = G.check(tmp_path / model / "model.sdf", PLAN, PX4_MODELS)
        assert out["passed"] and out["all_boxes_in_field"] and not out["box_bearing_overlaps"], out
        assert out["sensor_origin_model_m"] == pytest.approx([0.0, 0.0, 0.315])
        assert out["tightest"]["visual"].startswith("rotor_") and out["tightest"]["vertical_clearance_m"] > 0.005
        assert [r["visual"] for r in out["visuals"] if r["in_beam_plane"]] == ["lidar_link/lidar_visual"]


# ---- synthetic runs ------------------------------------------------------------------------------------------------
def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def ranges_for(decl, info, origin=(0.0, 0.0)):
    hits = A.expected_box_hits(origin, 0.0, A.beam_angles(info), decl["boxes"])
    ranges = np.full(int(info["count"]), np.inf, dtype="<f4")
    for beams in hits.values():
        for i, r in beams:
            ranges[i] = r
    return ranges


def make_run(tmp, config="C1", index=1, rtf=1.0, stall_at=None, slow=None, renderer=None, forced=False, self_hit=False,
             drop_frames=(), end_sim=34.0, truth_xy=(0.0, 0.0), ranges_xy=None, scan_pose=None, poses=True, tamper=None,
             plan=None):
    plan = plan or PLAN
    run = tmp / ("run-%s-%d" % (config, index))
    run.mkdir()
    hz = plan["configurations"][config]["lidar_hz"]
    (run / "p9_v0_plan.json").write_text(json.dumps(plan))
    text, decl = A.world(plan, BASE_WORLD, config)
    if tamper == "box":
        assert text.count("4.0 0.0 2.0 0.0 0.0 0.0") == 1
        text = text.replace("4.0 0.0 2.0 0.0 0.0 0.0", "4.2 0.0 2.0 0.0 0.0 0.0")
    (run / "world").mkdir()
    (run / "world" / (plan["world"]["name"] + ".sdf")).write_text(text)
    (run / "world/declaration.json").write_text(json.dumps(decl))
    model, files = A.lidar_model(plan, config)
    for rel, body in files.items():
        if tamper == "mount" and rel.endswith("model.sdf"):
            assert body.count("<pose>0.0 0.0 0.26 0.0 0.0 0.0</pose>") == 1
            body = body.replace("<pose>0.0 0.0 0.26 0.0 0.0 0.0</pose>", "<pose>0.0 0.0 0.3 0.0 0.0 0.0</pose>")
        (run / "world/models" / rel).parent.mkdir(parents=True, exist_ok=True)
        (run / "world/models" / rel).write_text(body)
    wall, sim, clock = 1e9, 0.0, []
    while sim <= end_sim:
        clock.append({"sim_s": round(sim, 6), "receipt_monotonic_ns": int(wall)})
        dt = 0.1
        step = (dt / rtf) * 1e9 * (5.0 if stall_at is not None and abs(sim - stall_at) < 1e-6 else 1.0)
        if slow is not None and slow[0] - 1e-6 <= sim < slow[0] + slow[1] * dt - 1e-6:
            step = dt / slow[2] * 1e9
        wall += step
        sim += dt
    write_jsonl(run / "source/clock.jsonl", clock)
    if poses:
        write_jsonl(run / "source/poses.jsonl", [
            {"stamp_ns": int(round(k * 2e8)), "receipt_monotonic_ns": int(1e9 + k * 2e8),
             "pose": {"position": [truth_xy[0], truth_xy[1], REST_Z], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}}
            for k in range(int(end_sim / 0.2) + 1)])

    def stamps(rate):
        return [int(round(k * 1e9 / rate)) for k in range(1, int(end_sim * rate))]

    def wall_of(stamp_ns):
        return int(1e9 + stamp_ns / rtf) + 2_000_000

    write_jsonl(run / "source/depth-headers.jsonl", [{"stamp_ns": s, "seq": k, "receipt_monotonic_ns": wall_of(s)}
                                                       for k, s in enumerate(stamps(30))])
    write_jsonl(run / "ros/depth-receipts.jsonl", [{"stamp_ns": s, "receipt_monotonic_ns": wall_of(s) + 1_000_000}
                                                    for s in stamps(30)])
    closed = {"error": None, "lidar_info_changed": 0, "lidar_topic_advertised": bool(hz), "recorder_closed": None,
              "recorder_health": None}
    if hz:
        lidar = A.lidar_spec(plan, config)
        step = (lidar["max_angle_rad"] - lidar["min_angle_rad"]) / (lidar["samples"] - 1)
        info = {"angle_min": lidar["min_angle_rad"], "angle_max": lidar["max_angle_rad"], "angle_step": step,
                "range_min": 0.1, "range_max": 30.0, "count": lidar["samples"], "vertical_count": 1}
        (run / "source/lidar-info.json").write_text(json.dumps(info))
        base = ranges_for(decl, info, ranges_xy if ranges_xy is not None else truth_xy)
        if self_hit:
            base = base.copy()
            base[len(base) // 2] = 0.2
        rec = R.Recorder(run / "lidar-stream", "test", "lidar_ranges_f32", (1, lidar["samples"]), hz, queue_seconds=60)
        rows = []
        for n, s in enumerate(stamps(hz), start=1):
            if n in drop_frames:
                continue
            rows.append({"n": n, "stamp_ns": s, "seq": n, "receipt_monotonic_ns": wall_of(s), "cast_inexact": 0,
                         "pose": scan_pose or {"position": [0.0, 0.0, 0.055], "q_wxyz": [1.0, 0.0, 0.0, 0.0]}})
            rec.submit(n, base.tobytes(), s, sim_ns=s, receipt_wall_ns=wall_of(s))
        closed["recorder_closed"] = rec.close()
        closed["recorder_health"] = rec.health()
        write_jsonl(run / "source/lidar-scans.jsonl", rows)
        write_jsonl(run / "ros/lidar-receipts.jsonl", [{"stamp_ns": r["stamp_ns"], "receipt_monotonic_ns": r["receipt_monotonic_ns"] + 1_000_000}
                                                        for r in rows])
    (run / "source/probe-closed.json").write_text(json.dumps(closed))
    (run / "ros/counter-closed.json").write_text(json.dumps({"error": None}))
    res = [{"monotonic_s": 1.0 + k, "loadavg": [1.0, 1.0, 1.0], "mem_available_kb": 8_000_000,
            "processes": {"gazebo": {"cpu_s": 0.8 * k * (1.2 if hz == 30 else 1.0), "rss_kb": 900_000 + (50_000 if hz else 0)}}}
           for k in range(int(end_sim / rtf) + 3)]
    write_jsonl(run / "resources.jsonl", res)

    def proc(name):
        return {"name": name, "pid": 2, "command": [name], "stop_method": "SIGINT", "grace_s": 15, "graceful_codes": [0],
                "stop_requested_monotonic_s": 100.0, "exit_observed_monotonic_s": 101.0, "exit_code": 0, "reaped": True,
                "forced": forced and name == "gazebo", "remaining_group_members": [], "required": True}

    summary = {"contract": "p9-v0-run-v1", "configuration": config, "index": index, "plan_sha256": "x" * 64,
               "status": "completed", "abort_reason": None, "window_sim_s": [10.0, 30.0],
               "milestones": [{"name": "startup_complete", "wall_since_start_s": 20.0},
                              {"name": "window_end", "wall_since_start_s": 60.0}],
               "renderer": {"identified": True, "strings": renderer or [E.RENDERER]},
               "identity": {"d3d12_pins": {"lib": True}},
               "processes": [proc(n) for n in ("gazebo", "source-probe", "sensor-bridge", "ros-counter")]}
    (run / "summary.json").write_text(json.dumps(summary))
    return run


def test_valid_lidar_run_meets_every_run_limit(tmp_path):
    record = E.run_record(make_run(tmp_path, "C1"))
    assert record["valid"], record["validity"]
    assert all(record["limits"].values()), record["limits"]
    m = record["metrics"]
    assert m["clock"]["rtf_mean"] == pytest.approx(1.0, abs=1e-6) and m["clock"]["stall_intervals"] == 0
    assert m["geometry"]["passed"] and m["geometry"]["truth_pose_covers_window"]
    assert m["vehicle"]["translation_drift_m"] == 0.0 and m["vehicle"]["tilt_max_rad"] == pytest.approx(0.0, abs=1e-6)
    assert m["lidar"]["delivered_hz"] == pytest.approx(30.0, rel=1e-3)
    assert m["lidar_data"]["self_hit_beams"] == 0 and m["lidar_data"]["box_error_m_max"] == pytest.approx(0.0, abs=1e-4)
    assert m["lidar_data"]["codecs"]["hds-zlib1"]["round_trip_exact"]
    assert set(m["lidar_data"]["in_field"]) == {b["name"] for b in PLAN["world"]["boxes"]}


def test_c0_run_is_valid_without_lidar(tmp_path):
    record = E.run_record(make_run(tmp_path, "C0", index=0))
    assert record["valid"], record["validity"]
    assert set(record["limits"]) == {"L-1", "L-2", "L-3"} and all(record["limits"].values())


def test_validity_failures(tmp_path):
    assert not E.run_record(make_run(tmp_path, "C1", 1, renderer=["llvmpipe"]))["validity"]["V-1"]
    assert not E.run_record(make_run(tmp_path, "C1", 2, forced=True))["validity"]["V-2"]


def test_limit_failures_are_results_not_validity(tmp_path):
    slow = E.run_record(make_run(tmp_path, "C1", 1, rtf=0.9))
    assert slow["valid"] and not slow["limits"]["L-1"]
    hit = E.run_record(make_run(tmp_path, "C1", 2, self_hit=True))
    assert hit["valid"] and not hit["limits"]["L-5"]
    gap = E.run_record(make_run(tmp_path, "C1", 3, drop_frames=set(range(400, 410))))
    assert gap["valid"] and not gap["limits"]["L-4"]


def test_stall_counted_and_bounded(tmp_path):
    record = E.run_record(make_run(tmp_path, "C1", 1, stall_at=20.0))
    clock = record["metrics"]["clock"]
    assert clock["stall_intervals"] == 1 and clock["stalls"] == 1
    assert clock["longest_stall_wall_s"] == pytest.approx(0.5, rel=1e-3)
    assert record["limits"]["L-2"]


def test_consecutive_stalled_intervals_merge_into_one_stall(tmp_path):
    # Five consecutive 0.1 s sim intervals at RTF 0.4: each lasts 0.25 s wall, together 1.25 s > 1.0 s.
    record = E.run_record(make_run(tmp_path, "C1", 1, slow=(20.0, 5, 0.4)))
    clock = record["metrics"]["clock"]
    assert clock["stall_intervals"] == 5 and clock["stalls"] == 1
    assert clock["longest_stall_wall_s"] == pytest.approx(1.25, rel=1e-3)
    assert record["valid"] and record["limits"]["L-1"] and not record["limits"]["L-2"]
    assert clock["stall_intervals_per_100_wall_s"] == pytest.approx(100 * 5 / clock["window_wall_s"])


def test_lidar_check_uses_the_truth_pose_not_the_scan_pose(tmp_path):
    # The scan's own world_pose is ignored: a bogus one changes nothing.
    bogus = E.run_record(make_run(tmp_path, "C1", 1, scan_pose={"position": [5.0, 5.0, 0.0], "q_wxyz": [0.0, 0.0, 0.0, 1.0]}))
    assert bogus["valid"] and bogus["limits"]["L-5"]
    assert bogus["metrics"]["lidar_data"]["scan_world_pose_vs_truth"]["position_m_max"] > 5.0
    # The vehicle rests 0.3 m off the origin: the analytic ranges follow the truth pose.
    moved = E.run_record(make_run(tmp_path, "C1", 2, truth_xy=(0.3, -0.2)))
    assert moved["valid"] and moved["limits"]["L-5"], moved["metrics"]["lidar_data"]
    # Ranges measured from elsewhere than the truth pose miss L-5 (a result, not invalidity).
    wrong = E.run_record(make_run(tmp_path, "C1", 3, ranges_xy=(0.3, -0.2)))
    assert wrong["valid"] and not wrong["limits"]["L-5"] and wrong["metrics"]["lidar_data"]["box_error_m_max"] > 0.10


def test_world_mount_or_truth_mismatch_makes_the_run_invalid(tmp_path):
    for i, kw in enumerate(({"tamper": "box"}, {"tamper": "mount"}, {"poses": False})):
        record = E.run_record(make_run(tmp_path, "C1", i, **kw))
        assert not record["validity"]["V-7"] and not record["valid"], kw
    assert not E.run_record(make_run(tmp_path, "C0", 5, tamper="box"))["validity"]["V-7"]
    assert E.run_record(make_run(tmp_path, "C0", 6, poses=False))["valid"]  # C0 places no lidar


def test_record_written_once(tmp_path):
    out = tmp_path / "r.json"
    E.write_once(out, {"a": 1})
    with pytest.raises(FileExistsError):
        E.write_once(out, {"a": 2})


# ---- the decision rule ---------------------------------------------------------------------------------------------
def fake(config, idx, rtf=0.999, stalls=0, rss=900_000, valid=True, limits=None, plan=None):
    hz = (plan or PLAN)["configurations"][config]["lidar_hz"]
    lim = limits or ({"L-1": True, "L-2": True, "L-3": True} if not hz else
                     {k: True for k in ("L-1", "L-2", "L-3", "L-4", "L-5", "L-6")})
    return {"run": "%s-%d" % (config, idx), "configuration": config, "valid": valid, "limits": lim if valid else None,
            "metrics": {"clock": {"rtf_mean": rtf, "stall_intervals": stalls, "stalls": stalls, "window_wall_s": 180.0},
                        "resources": {"rss_kb_max": {"gazebo": rss}, "cpu_fraction": {"gazebo": 0.8}}}}


def nine(plan=None, **over):
    """One fake record per run of the plan's order (nine for V0, twelve for V0b)."""
    plan = plan or PLAN
    return [fake(c, i, plan=plan, **over.get(c, {})) for i, c in enumerate(plan["order"])]


def test_decision_prefers_30_hz():
    assert E.report(nine(), PLAN)["decision"] == "lidar at 30 Hz"


def test_decision_falls_back_to_10_hz_on_a_configuration_limit():
    result = E.report(nine(C1={"rtf": 0.97}), PLAN)
    assert result["verdicts"]["C1"]["configuration_limits"]["L-1"] is False
    assert result["decision"] == "lidar at 10 Hz"


def test_decision_neither_and_undecided():
    assert E.report(nine(C1={"stalls": 5}, C2={"rss": 900_000 + 600_000}), PLAN)["decision"].startswith("neither")
    assert E.report(nine()[:5], PLAN)["decision"].startswith("undecided: the sequence is incomplete")
    bad = nine(C0={"limits": {"L-1": True, "L-2": True, "L-3": False}})
    assert E.report(bad, PLAN)["decision"].startswith("undecided: the C0 baseline")


def test_c0_baseline_needs_the_absolute_l1_and_l2_in_every_run():
    for missed in ("L-1", "L-2", "L-3"):
        rows = nine()
        rows[5] = fake("C0", 5, limits={"L-1": True, "L-2": True, "L-3": True, missed: False})  # one of three C0 runs
        result = E.report(rows, PLAN)
        assert not result["c0_baseline_ok"] and result["decision"].startswith("undecided: the C0 baseline is unsuitable")
    rows = nine()
    rows[7] = fake("C0", 7, valid=False)
    assert E.report(rows, PLAN)["decision"].startswith("undecided: the C0 baseline")


def test_configuration_level_pools_stalled_intervals_and_averages_rtf():
    ok = E.report(nine(C1={"stalls": 1}), PLAN)  # 3 intervals over 540 s: 0.556 per 100 s
    assert ok["configurations"]["C1"]["stall_intervals_per_100_wall_s"] == pytest.approx(100 * 3 / 540)
    assert ok["verdicts"]["C1"]["configuration_limits"]["L-2"] and ok["decision"] == "lidar at 30 Hz"
    high = E.report(nine(C1={"stalls": 3}), PLAN)  # 9 over 540 s: 1.667 per 100 s > C0 (0) + 1.0
    assert high["verdicts"]["C1"]["configuration_limits"]["L-2"] is False and high["decision"] == "lidar at 10 Hz"
    mean = E.report(nine(C1={"rtf": 0.978}), PLAN)  # below C0 0.999 - 0.02 = 0.979
    assert mean["configurations"]["C1"]["rtf_mean"] == pytest.approx(0.978) and mean["decision"] == "lidar at 10 Hz"


# ---- the sequence --------------------------------------------------------------------------------------------------
@pytest.fixture
def seq(monkeypatch, tmp_path):
    import p9_v0_sequence as S
    (tmp_path / "state").mkdir()
    (tmp_path / "runs").mkdir()
    monkeypatch.setenv("GWM_ALLOW_OPTIONAL_RUNTIME", "1")
    monkeypatch.setenv("GWM_ALLOW_P9_V0", "1")
    return S, tmp_path


def passing_host(plan, base, runs, windows=None, **_):
    return {"passed": True, "no_stop_file": {"passed": True}, "disk_floor": {"passed": True}}


def fake_runner(valid_until):
    calls = []

    def run(base, plan, index, config, marker, env):
        calls.append((index, config))
        d = base / "runs" / ("r%d" % index)
        d.mkdir()
        rec = d / "record.json"
        rec.write_text(json.dumps({"valid": index < valid_until}))
        return d, 0, rec, ""
    return run, calls


def test_sequence_refuses_wrong_phrase_and_changed_harness(seq, monkeypatch):
    S, base = seq
    path, data = S.prepare(base)
    with pytest.raises(PermissionError):
        S.verify(path, data["phrase"] + "x")
    monkeypatch.setattr(S, "harness_digests", lambda *a, **k: {**data["harness_sha256"], S.HARNESS[0]: "0" * 64})
    with pytest.raises(PermissionError):
        S.verify(path, data["phrase"])


def test_sequence_stops_on_first_invalid_run_and_consumes_once(seq, monkeypatch):
    S, base = seq
    path, data = S.prepare(base)
    run, calls = fake_runner(valid_until=3)
    monkeypatch.setattr(S.subprocess, "run", lambda *a, **k: type("D", (), {"returncode": 1, "stdout": "", "stderr": ""})())
    result = S.execute(base, path, data["phrase"], "tester", run=run, host=passing_host)
    assert result["status"] == "stopped" and result["stop"] == "S-3"
    assert [c[0] for c in calls] == [0, 1, 2, 3]  # the invalid fourth run stops the sequence; no retry
    with pytest.raises(FileExistsError):
        S.execute(base, path, data["phrase"], "tester", run=run, host=passing_host)


def test_sequence_host_check_failure_runs_nothing(seq):
    S, base = seq
    path, data = S.prepare(base)
    run, calls = fake_runner(valid_until=9)
    result = S.execute(base, path, data["phrase"], "tester", run=run,
                       host=lambda *a, **k: {"passed": False, "no_stop_file": {"passed": True}})
    assert result == {"status": "not_run", "stop": "S-1", "host_check": result["host_check"]} and not calls
    assert not S.paths(base, data["plan_sha256"])["consumed"].exists()


def test_host_check_wsl_part(seq):
    S, base = seq
    plan = PLAN
    ok = S.host_check(plan, base, 9, windows=False, processes=[], free_bytes=10**12, mem_bytes=8 * 2**30)
    assert ok["passed"] and "windows" not in ok and "ac_power" not in ok
    low = S.host_check(plan, base, 9, windows=False, processes=[], free_bytes=10**12, mem_bytes=2 * 2**30)
    assert not low["passed"] and not low["mem_available"]["passed"]
    (base / "state/p9-v0.stop").write_text("")
    assert not S.host_check(plan, base, 9, windows=False, processes=[], free_bytes=10**12, mem_bytes=8 * 2**30)["passed"]
