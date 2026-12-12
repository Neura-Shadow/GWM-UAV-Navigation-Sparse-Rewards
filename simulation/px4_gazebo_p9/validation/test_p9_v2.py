"""V2 offline (the V2 design `docs/v3_sim_p9_v2_plan.md` §5): the scripted V2 mission and its check, the V2
evaluation (each criterion on synthetic flights) and record, the V2 candidate stage, its authorization, and the V2
items of the runner and the sequencer. Nothing runs in the simulator."""
import json
import math
from pathlib import Path
import sys
import types

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "validation"), str(P9 / "scripts"), str(P9 / "v1"), str(P9 / "specs")]
import test_p9_flight as TF  # noqa: E402  (the offline flight rig: ideal vehicle, the real P9 perception)
from gwm_dynamic_navigation import hover9 as H9, mission9 as M9  # noqa: E402
import p9_envelope as E  # noqa: E402
import p9_evaluate as P9E  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_nodes  # noqa: E402
import p9_runner as R  # noqa: E402
import p9_v2_evaluate as V2E  # noqa: E402
import p9_v2_record as V2R  # noqa: E402
import run_p9_block as B  # noqa: E402

# design §2: (last inflated footprint in Z_c, nearest obstacle surface to the hover point)
DESIGN = {"V2-D1": (113.5, 4.60), "V2-D2": (127.6, 3.63), "V2-D3": (133.6, 4.60), "V2-D4": (129.7, 3.40),
          "V2-D5": (127.3, 4.30)}
FX = 432.496042035043
OK_CLASSES = {"safety_events": [], "safety_unverified": [], "integrity_events": []}


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value) + "\n")


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


# ---- the script and the worlds --------------------------------------------------------------------------------------
def test_the_check_restates_the_scripts_constants():
    assert (H9.OBSERVE_END_SIM_S, H9.PROBE_LEG_M, H9.PROBE_STOPS, H9.PROBE_HOLD_S, H9.HEADING_ENU) == (
        V2E.OBSERVE_END_SIM_S, V2E.PROBE_LEG_M, V2E.PROBE_STOPS, V2E.PROBE_HOLD_S, V2E.HEADING_ENU)


def test_the_probe_starts_after_every_footprint_has_left_zc():
    """I-V2-1 on the 5 approved worlds: the vehicle hovers ≥ 2.4 m from every obstacle surface, and moves only after
    every inflated footprint has left Z_c (the fence grown by 1.0 m), at least 6 s before the probe."""
    worlds = [s for s in json.loads(V2E.SCENARIOS.read_text())["scenarios"] if s["kind"] == "v2"]
    assert [s["id"] for s in worlds] == M.v2_items() == sorted(DESIGN)
    f, zc, ts = E.C["fence"], E.C["zc_margin"], np.round(np.arange(0.0, 260.0, 0.01), 3)
    for s in worlds:
        assert not s["boxes"]
        last, near = 0.0, math.inf
        for ob in s["obstacles"]:
            p, _ = E.state(ob, ts)
            dx = np.maximum(np.maximum(f["x_min"] - zc - p[:, 0], p[:, 0] - f["x_max"] - zc), 0.0)
            dy = np.maximum(np.abs(p[:, 1]) - f["y_abs"] - zc, 0.0)
            inside = np.hypot(dx, dy) < ob["radius"] + E.C["r_infl"]
            last = max(last, float(ts[inside][-1]) if inside.any() else 0.0)
            hover = ts <= V2E.OBSERVE_END_SIM_S
            near = min(near, float((np.hypot(*p[hover].T) - ob["radius"]).min()))
        assert abs(last - DESIGN[s["id"]][0]) <= 0.05 and last <= V2E.OBSERVE_END_SIM_S - 6.0, s["id"]
        assert abs(near - DESIGN[s["id"]][1]) <= 0.005 and near >= E.C["v2_hover_clearance"], s["id"]


@pytest.fixture(scope="module")
def v2_flown(tmp_path_factory):
    """V2-D3 (the latest footprint to leave Z_c) flown by `P9V2Mission` in the rig, map scan to goal hover."""
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(M9, "P9Mission", H9.P9V2Mission)
        rig = TF.Rig(V2E.scenario_by_id("V2-D3"), 38.0)
    assert isinstance(rig.m, H9.P9V2Mission)
    rig.run(lambda m: m.state == "TRANSIT", 45.0)
    started = rig.sim
    rig.run(lambda m: m.state == "GOAL_HOVER", 160.0)
    ledger = json.loads(json.dumps(rig.m.ledger))
    return rig, started, rig.write(tmp_path_factory.mktemp("v2") / "r"), ledger


def test_the_v2_mission_hovers_until_140_s_then_probes_three_times(v2_flown):
    rig, started, _, ledger = v2_flown
    assert 70.0 < started < 80.0 and ledger[0]["sim_s"] >= started
    observe = [r for r in ledger if r["sim_s"] < V2E.OBSERVE_END_SIM_S]
    assert observe and all(r["decision"]["kind"] == "v2_observe" and r["decision"]["action"] == "HOLD"
                           and math.dist(r["target"], (0.0, 0.0)) < 1e-9 for r in observe)
    first = next(r for r in ledger if r["decision"]["action"] == "TRANSLATE")
    assert V2E.OBSERVE_END_SIM_S <= first["sim_s"] < V2E.OBSERVE_END_SIM_S + 0.05 + 1e-9
    assert {r["decision"]["kind"] for r in ledger} <= {"v2_observe", "v2_leg", "v2_stop", "at_goal"}
    assert all(r["decision"]["heading"] == 0.0 and r["decision"]["reason"].startswith("v2_leg_")
               for r in ledger if r["decision"]["action"] == "TRANSLATE")
    stops, run = [], None
    for r in ledger:
        if r["decision"]["kind"] == "v2_stop":
            run = run or [r["sim_s"], r["sim_s"], r["target"]]
            run[1] = r["sim_s"]
        elif run:
            stops.append(run)
            run = None
    assert [round(s[2][0], 6) for s in stops] == [2.0, 4.0, 6.0] and all(abs(s[2][1]) < 1e-9 for s in stops)
    assert all(V2E.PROBE_HOLD_S - 0.1 <= s[1] - s[0] <= V2E.PROBE_HOLD_S for s in stops)
    goal = rig.m.summary()["goal_reached_sim_s"]
    assert goal - started <= 150.0 and math.dist(ledger[-1]["target"], (8.0, 0.0)) < 0.05
    assert not any(r["decision"]["events"] or r["decision"]["stale"] for r in ledger)
    assert all(r["decision"]["hold_s2"]["clear"] for r in ledger)  # descriptive in V2: no false alarm in the hover
    assert rig.m.summary()["p9_mode"] == "v2"


def test_the_script_check_reproduces_the_flight_and_finds_tampering(v2_flown):
    _, _, run, ledger = v2_flown
    good = V2E.script_check(run)
    assert good["ok"] and good["decisions"] == good["reproduced"] == len(ledger)
    assert good["probe_stops"] == 3 and good["abort"] is None
    path = run / "p9/decision-ledger.jsonl"
    lines = path.read_text().splitlines()
    rows = [json.loads(x) for x in lines]
    early = max(i for i, r in enumerate(rows) if r.get("kind") == "decision" and r["sim_s"] < V2E.OBSERVE_END_SIM_S)
    leg = next(i for i, r in enumerate(rows) if r.get("kind") == "decision" and r["decision"]["action"] == "TRANSLATE")

    def tampered(k, change, rest=True):
        row = json.loads(lines[k])
        change(row)
        path.write_text("\n".join(lines[:k] + [json.dumps(row)] + (lines[k + 1:] if rest else [])) + "\n")
        return [v["why"] for v in V2E.script_check(run)["violations"]]
    try:
        assert any(w.startswith("differs:") for w in tampered(early, lambda r: r["decision"].update(
            state="NORMAL", action="TRANSLATE", kind="v2_leg", reason="v2_leg_1", heading=0.0, end=[2.0, 0.0], length=2.0)))
        assert "abort:x" in tampered(leg, lambda r: r["decision"].update(state="ABORT", reason="x"))
        assert "decision_after_abort" in tampered(leg, lambda r: r["decision"].update(state="ABORT",
                                                                                         reason="clearance_below_body_margin"))
        assert any("differs" in w for w in tampered(leg, lambda r: r["decision"].update(stale="lidar_not_fresh")))
        assert "abort:transit_deadline" in tampered(leg, lambda r: r["decision"].update(state="ABORT",
                                                                                           reason="transit_deadline"), False)
    finally:
        path.write_text("\n".join(lines) + "\n")
    assert V2E.script_check(run)["ok"]


def test_e10_on_the_rig_flights_tracks(v2_flown, tmp_path):
    """V2-5's measurement on the real tracker's output (simulated lidar), against the truth of the flown world."""
    rig, _, _, ledger = v2_flown
    run = tmp_path / "r"
    write_jsonl(run / "p9/decision-ledger.jsonl", ledger)
    rows = []
    for r in ledger:
        yaw = r["vehicle_yaw"]
        poses = {V2E.VEHICLE: {"position": [*r["vehicle"], 2.0], "q_wxyz": [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]}}
        for ob in rig.s["obstacles"]:
            p, _ = E.state(ob, [r["sim_s"]])
            poses[ob["id"]] = {"position": [float(p[0, 0]), float(p[0, 1]), 2.0], "q_wxyz": [1, 0, 0, 0]}
        rows.append({"stamp_ns": int(round(r["sim_s"] * 1e9)), "poses": poses})
    write_jsonl(run / "p9/truth_poses.jsonl", rows)
    out = V2E.tracking(run, rig.s["obstacles"], V2E.Truth(run, rig.s["obstacles"]), V2E.decisions_of(run),
                       V2E.contract_params())
    assert out["met"] and out["samples"] > 500 and out["confirmations"] >= 1 and out["missed_intervals"] == 0


def test_the_v2_mode_is_a_declared_node_edit():
    text = p9_nodes.generate("p9_control_node.py")
    assert 'choices=("transit", "v2"), required=True' in text and "P9V2Mission if args.p9_mode == \"v2\"" in text


# ---- E-11 on the probe ---------------------------------------------------------------------------------------------
def probe_flight(lag_s=0.5, leg_speed=0.2):
    """(truth, ledger decisions): the script's target profile, followed by a first-order vehicle."""
    dt, t, x, target, phase, leg, since = 0.005, 130.0, 0.0, 0.0, "observe", 0, None
    times, xs, decisions = [], [], []
    for k in range(int(90.0 / dt)):
        t = round(130.0 + k * dt, 6)
        if k % 10 == 0:  # a 20 Hz decision
            if phase == "observe" and t >= V2E.OBSERVE_END_SIM_S:
                phase, leg = "leg", 1
            if phase == "leg" and abs(target - 2.0 * leg) < 1e-9:
                phase, since = "stop", t
            if phase == "stop" and t - since >= V2E.PROBE_HOLD_S - 1e-9:
                phase, leg = ("leg", leg + 1) if leg < 3 else ("done", leg)
            moving = phase == "leg"
            decisions.append({"kind": "decision", "sim_s": t, "decision": {
                "state": "NORMAL" if moving else "HOLD", "kind": "v2_leg" if moving else "v2_" + phase}})
        if phase == "leg":
            target = min(target + leg_speed * dt, 2.0 * leg)
        x += (target - x) * dt / lag_s
        times.append(t)
        xs.append(x)
    pos = np.zeros((len(xs), 3))
    pos[:, 0], pos[:, 2] = xs, 2.0
    truth = types.SimpleNamespace(t=np.array(times)[::4], pos=pos[::4])  # 0.02 s truth
    return truth, decisions


def test_the_probe_stops_are_braking_events_within_e11():
    truth, decisions = probe_flight()
    out = V2E.braking(truth, decisions)
    assert out["met"] and len(out["probe_stops"]) == 3 and all(p["event"] for p in out["probe_stops"])
    assert all(e["probe"] and e["entry_speed_m_s"] >= 0.15 and e["t_stop_s"] <= 2.5 and e["d_stop_m"] <= 0.30
               for e in out["events"])
    slow = V2E.braking(*probe_flight(lag_s=3.0))
    assert not slow["met"] and all(e["t_stop_s"] > 2.5 for e in slow["events"])
    creeping = V2E.braking(*probe_flight(leg_speed=0.1))  # an entry below 0.15 m/s is not a braking event
    assert not creeping["met"] and not creeping["events"] and len(creeping["probe_stops"]) == 3


# ---- the criteria on a synthetic flight ----------------------------------------------------------------------------
def ray_hits(origin, angles, centre, radius):
    u = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    f = np.asarray(origin) - centre
    b = u @ f
    disc = b * b - (f @ f - radius * radius)
    t = -b - np.sqrt(np.maximum(disc, 0.0))
    return np.where((disc > 0) & (t > 0), t, np.inf)


LINK_RELATIVE_POSE = {"position": [0.0, 0.0, 0.055], "q_wxyz": [1, 0, 0, 0]}  # what Gazebo records per scan (F-V2-2)


def synthetic_flight(root, truth_offset=0.0, drop_row=False, lidar_bias=0.0, depth_bias=0.0, track_offset=0.0,
                     rtf=0.97, validity="valid", track_from=98.0, confirmed=90.0, blind_until=None,
                     vehicle_xy=(0.0, 0.0), vehicle_yaw=0.0, heading_error=0.0, record_dir="p9"):
    """V2-D1 from 98 to 101 s: the vehicle hovers at (0, 0, 2) heading +x (or at `vehicle_xy`, turned by
    `vehicle_yaw`) while o1 crosses 5 m ahead. The sensors and the tracks are made from the trajectory formula, the
    lidar from its mount on the vehicle; each scan row carries Gazebo's link-relative pose, as recorded. Each other
    argument spoils one criterion; `heading_error` is PX4's yaw minus truth in the ledger."""
    run = root / "run"
    ob = V2E.scenario_by_id("V2-D1")["obstacles"][0]
    stamps = [98_000_000_000 + k * 50_000_000 for k in range(61)]
    q = [math.cos(vehicle_yaw / 2), 0.0, 0.0, math.sin(vehicle_yaw / 2)]
    c, s = math.cos(vehicle_yaw), math.sin(vehicle_yaw)
    origin = np.array(vehicle_xy, dtype=float)
    rows = []
    for k, ns in enumerate(stamps):
        if drop_row and k == 30:
            continue
        p, _ = E.state(ob, [ns / 1e9])
        rows.append({"stamp_ns": ns, "poses": {V2E.VEHICLE: {"position": [*vehicle_xy, 2.0], "q_wxyz": q},
                                               "o1": {"position": [p[0, 0] + truth_offset, p[0, 1], 2.0], "q_wxyz": [1, 0, 0, 0]}}})
    write_jsonl(run / "p9/truth_poses.jsonl", rows)
    write_json(run / "summary.json", {"p9": {"item": "V2-D1"}, "frozen_manifest_sha256": "f" * 64})
    write_json(run / "p9-evaluation.json", {"rtf": {"rtf": rtf}, "safety": {"truth_interval_max_s": 0.05}})
    write_json(run / "p9/flight-assessment.json", {"validity": validity, "stop_reasons": [], "v2_script": {"ok": True}})
    write_json(run / record_dir / "flight-record.json", {"outcome": "goal_success", "classes": OK_CLASSES})
    write_json(run / "source/camera-info.json", {"k": [FX, 0, 320, 0, FX, 240, 0, 0, 1]})
    info = {"count": 1080, "angle_min": -2.347468, "angle_step": 2 * 2.347468 / 1079, "range_min": 0.1, "range_max": 30.0}
    write_json(run / "p9/lidar-info.json", info)
    angles = info["angle_min"] + np.arange(1080) * info["angle_step"]
    scans, frames, images, ledger = [], {}, [], [{"kind": "header"}]
    for n, ns in enumerate(stamps[::2], 1):
        t = ns / 1e9
        centre = E.state(ob, [t])[0][0]
        scans.append({"n": n, "stamp_ns": ns, "pose": LINK_RELATIVE_POSE})
        frames[n] = (ray_hits(origin, angles + vehicle_yaw, centre, ob["radius"]) + lidar_bias).astype("<f4").tobytes()
        if n % 2:
            cam = origin + np.array([0.13233 * c, 0.13233 * s])
            theta = np.arctan2(-(np.arange(640) - 320.0) / FX, 1.0)
            z = ray_hits(cam, theta + vehicle_yaw, centre, ob["radius"]) * np.cos(theta) + depth_bias
            images.append((t, np.tile(z.astype(np.float32), (480, 1))))
        _, vel = E.state(ob, [t])
        tracks = []
        if t >= track_from - 1e-9:
            status = "BLIND" if blind_until is not None and t < blind_until - 1e-9 else "CONFIRMED"
            tracks = [{"id": 7, "status": status, "sim_s": t, "position": [centre[0] + track_offset + 0.03, centre[1]],
                       "velocity": vel[0].tolist(), "radius": ob["radius"], "confirmed_sim_s": confirmed}]
        ledger.append({"kind": "decision", "sim_s": t, "tracks": tracks, "lidar_health": {"status": "fresh", "sim_s": t},
                       "vehicle_yaw": (vehicle_yaw + heading_error + math.pi) % (2 * math.pi) - math.pi,
                       "decision": {"state": "HOLD", "kind": "v2_observe"}})
    write_jsonl(run / "p9/lidar-scans.jsonl", scans)
    write_jsonl(run / "p9/decision-ledger.jsonl", ledger)
    return run, frames, images


def met(root, **change):
    run, frames, images = synthetic_flight(root, **change)
    return V2E.evaluate(run, frames=frames, images=images)


def test_each_criterion_on_a_synthetic_flight(tmp_path):
    good = met(tmp_path / "good")
    assert good["met"] == {**{k: True for k in good["met"]}, "V2-6": False}  # a hover has no probe stop
    assert not good["passed"]
    assert good["V2-3"]["per_obstacle"]["o1"]["beams"] > 300 and good["V2-3"]["per_obstacle"]["o1"]["fraction"] == 1.0
    assert good["V2-4"]["per_obstacle"]["o1"]["frames"] == 16 and good["V2-4"]["per_obstacle"]["o1"]["fraction"] == 1.0
    assert good["V2-5"]["confirmation_max_s"] == 0.0 and good["V2-5"]["all"]["position_p95_m"] == pytest.approx(0.03)
    assert good["V2-1"]["per_obstacle"]["o1"]["max_error_m"] < 1e-9
    for criterion, change in (("V2-0", dict(validity="infrastructure_invalid")), ("V2-1", dict(truth_offset=0.002)),
                              ("V2-2", dict(drop_row=True)), ("V2-3", dict(lidar_bias=0.03)),
                              ("V2-4", dict(depth_bias=0.08)), ("V2-5", dict(track_offset=0.2)),
                              ("V2-7", dict(rtf=0.94))):
        out = met(tmp_path / criterion, **change)
        assert [k for k, v in out["met"].items() if not v] == sorted([criterion, "V2-6"]), criterion


def test_e10_confirmation_counts_from_when_the_obstacle_counts(tmp_path):
    def e10(name, **change):
        run, _, _ = synthetic_flight(tmp_path / name, **change)
        ob = V2E.scenario_by_id("V2-D1")["obstacles"]
        return V2E.tracking(run, ob, V2E.Truth(run, ob), V2E.decisions_of(run), V2E.contract_params())
    late = e10("late", track_from=99.5, confirmed=99.4)  # counted from 98.0, confirmed at 99.4
    assert late["intervals"][0]["latency_s"] == pytest.approx(1.4) and late["missed_intervals"] == 1 and not late["met"]
    early = e10("early", track_from=99.5, confirmed=98.3)  # confirmed inside the tracker before it entered the ledger
    assert early["intervals"][0]["latency_s"] == pytest.approx(0.3) and early["met"]
    blind = e10("blind", blind_until=99.6)  # the track was BLIND while the obstacle counted: its first confirmed sight
    assert blind["intervals"][0]["latency_s"] == pytest.approx(1.6) and not blind["met"]
    never = e10("never", track_from=200.0)
    assert never["intervals"][0]["confirmed_sim_s"] is None and never["missed_intervals"] == 1 and not never["met"]


def test_e10_counts_an_obstacle_only_inside_the_lidar_range(tmp_path):
    """E-8's 0.1 m minimum range: until 99.5 s the sensor sits `gap` from o1's surface on the line to its centre; the
    track is BLIND until 99.6 s. Nearer than 0.1 m (or inside), o1 counts from 99.5 s; at 0.15 m it counts from 98 s."""
    def e10(name, gap):
        run, _, _ = synthetic_flight(tmp_path / name, blind_until=99.6)
        ob = V2E.scenario_by_id("V2-D1")["obstacles"]
        rows = [json.loads(line) for line in (run / "p9/truth_poses.jsonl").read_text().splitlines()]
        for r in rows:  # the vehicle (and so its lidar, 0.315 m above it) is moved; the scan rows stay link-relative
            t = r["stamp_ns"] / 1e9
            if t < 99.5 - 1e-9:
                c = E.state(ob[0], [t])[0][0]
                r["poses"][V2E.VEHICLE]["position"] = [c[0] - ob[0]["radius"] - gap, c[1], 2.0]
        write_jsonl(run / "p9/truth_poses.jsonl", rows)
        return V2E.tracking(run, ob, V2E.Truth(run, ob), V2E.decisions_of(run), V2E.contract_params())
    for gap in (0.05, 0.0, -0.1):  # within the blind zone, at the surface, inside
        out = e10("gap%s" % gap, gap)
        assert [round(iv["start_sim_s"], 6) for iv in out["intervals"]] == [99.5], gap
        assert out["intervals"][0]["latency_s"] == pytest.approx(0.1) and out["met"], gap
    counted = e10("counted", 0.15)
    assert counted["intervals"][0]["start_sim_s"] == pytest.approx(98.0)
    assert counted["intervals"][0]["latency_s"] == pytest.approx(1.6) and not counted["met"]


def test_the_lidar_pose_comes_from_truth_and_the_mount_not_the_link_relative_scan_row(tmp_path):
    """F-V2-2: the vehicle hovers 1.0 m along x and 0.5 m along y from the origin, turned 0.3 rad. Every scan row still
    records the link-relative (0, 0, 0.055), yaw 0, as Gazebo does; V2-3, V2-4 and V2-5 are met from the truth pose."""
    out = met(tmp_path / "moved", vehicle_xy=(1.0, 0.5), vehicle_yaw=0.3)
    assert out["met"] == {**{k: True for k in out["met"]}, "V2-6": False}
    assert out["V2-3"]["per_obstacle"]["o1"]["beams"] > 300 and out["V2-3"]["per_obstacle"]["o1"]["fraction"] == 1.0
    np.testing.assert_allclose(V2E.lidar_mount(), [0.0, 0.0, 0.315])
    ob = V2E.scenario_by_id("V2-D1")["obstacles"]
    run = tmp_path / "moved/run"
    p, rot = V2E.Truth(run, ob).lidar(99.0, V2E.lidar_mount())
    np.testing.assert_allclose(p, [1.0, 0.5, 2.315], atol=1e-12)
    assert math.atan2(rot[1, 0], rot[0, 0]) == pytest.approx(0.3)
    # the pose the scan row implies (the vehicle at the origin, yaw 0) does not explain these ranges: V2-3 depends on truth
    rows = [json.loads(line) for line in (run / "p9/truth_poses.jsonl").read_text().splitlines()]
    for r in rows:
        r["poses"][V2E.VEHICLE].update(position=[0.0, 0.0, 2.0], q_wxyz=[1, 0, 0, 0])
    write_jsonl(run / "p9/truth_poses.jsonl", rows)
    _, frames, _ = synthetic_flight(tmp_path / "frames", vehicle_xy=(1.0, 0.5), vehicle_yaw=0.3)
    assert not V2E.lidar(run, ob, V2E.Truth(run, ob), V2E.read_json(V2E.C6_PLAN)["criteria"], frames)["met"]


def test_the_attitude_is_interpolated_between_truth_samples(tmp_path):
    run, _, _ = synthetic_flight(tmp_path)
    rows = [json.loads(line) for line in (run / "p9/truth_poses.jsonl").read_text().splitlines()]
    for k, r in enumerate(rows):  # turning at 1 rad/s
        yaw = k * 0.05
        r["poses"][V2E.VEHICLE]["q_wxyz"] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    write_jsonl(run / "p9/truth_poses.jsonl", rows)
    truth = V2E.Truth(run, V2E.scenario_by_id("V2-D1")["obstacles"])
    for t, yaw in ((98.0, 0.0), (98.025, 0.025), (98.04, 0.04), (99.51, 1.51)):
        assert truth.yaw(t) == pytest.approx(yaw, abs=1e-9)


def test_v2_0_reads_the_p9_flight_record(tmp_path):
    assert V2E.FLIGHT_RECORD == B.RECORD == "p9/flight-record.json"
    run, _, _ = synthetic_flight(tmp_path / "p9")
    assert V2E.flight_state(run)["met"] and V2E.flight_state(run)["outcome"] == "goal_success"
    run, _, _ = synthetic_flight(tmp_path / "p7", record_dir="p7")  # revision 1's path (F-V2-1)
    assert not V2E.flight_state(run)["met"]


def test_the_heading_against_truth_is_descriptive(tmp_path):
    out = met(tmp_path / "offset", heading_error=-0.104)
    assert out["descriptive"]["heading_vs_truth"]["mean_rad"] == pytest.approx(-0.104, abs=1e-5)
    assert out["descriptive"]["heading_vs_truth"]["decisions"] == 31
    assert out["met"] == met(tmp_path / "none")["met"]  # it credits nothing
    wrapped = met(tmp_path / "wrap", vehicle_yaw=3.1, heading_error=0.1)["descriptive"]["heading_vs_truth"]
    assert wrapped["mean_rad"] == pytest.approx(0.1, abs=1e-5)


def test_the_evaluation_is_written_once_and_a_failure_is_recorded(tmp_path):
    run, _, _ = synthetic_flight(tmp_path)  # no lidar stream and no depth file: incomplete evidence
    assert V2E.main([str(run)]) == 1
    doc = json.loads((run / V2E.OUTPUT).read_text())
    assert doc["passed"] is False and doc["error"]
    with pytest.raises(SystemExit, match="first evaluation"):
        V2E.main([str(run)])


def test_a_v2_world_has_no_oracle_and_its_flight_record_still_forms(tmp_path):
    assert P9E.oracle_by_id("V2-D1") is None
    rec = P9E.flight(tmp_path, "V2-D1")
    assert rec["oracle_transit_s"] is None and rec["time_efficiency"] is None and rec["path_efficiency"] is None


# ---- the V2 candidate, its authorization, the runner and the sequencer -----------------------------------------------
def test_the_v2_candidate_stage_and_its_authorization(tmp_path):
    with pytest.raises(PermissionError, match="development"):
        M.candidate(tmp_path, "approval", development=False, stage=M.V2_STAGE)
    with pytest.raises(ValueError, match="stage"):
        M.candidate(tmp_path, "approval", development=True, stage="V9")
    assert M.stage_kinds(M.V2_STAGE) == ("v2",) and M.stage_kinds() == ("v3", "v4")
    assert [s["id"] for s in M.flown_scenarios(kinds=M.stage_kinds(M.V2_STAGE))] == M.v2_items()
    assert M.v2_slot(5)["scenario"] == M.v2_items()[4] and M.v2_slot(1)["block_name"] == M.V2_STAGE
    for slot in (0, 6):
        with pytest.raises(PermissionError):
            M.v2_slot(slot)
    sha, path = "s" * 64, tmp_path / "v2-authorization.json"
    template = M.v2_authorization_template(sha, "operator")
    write_json(path, template)
    assert M.require_v2_authorization(path, sha, {"stage": M.V2_STAGE})["authorized_by"] == "operator"
    with pytest.raises(PermissionError, match="V2 candidate"):
        M.require_v2_authorization(path, sha, {"stage": None})
    with pytest.raises(PermissionError, match="manifest_sha256"):
        M.require_v2_authorization(path, "t" * 64, {"stage": M.V2_STAGE})
    for key, value in (("items", M.v2_items()[:4]), ("max_attempts", 2), ("acceptance_credit", True), ("authorized", False)):
        write_json(path, dict(template, **{key: value}))
        with pytest.raises(PermissionError):
            M.require_v2_authorization(path, sha, {"stage": M.V2_STAGE})
    dry = tmp_path / "dry.json"
    write_json(dry, M.dry_run_template(sha, "operator", "statement", M.schedule()["v3"][:1], 1))
    assert M.require_dry_run_approval(dry, sha, {"development": True, "stage": None})
    with pytest.raises(PermissionError, match="not a V2 candidate"):
        M.require_dry_run_approval(dry, sha, {"development": True, "stage": M.V2_STAGE})
    write_json(path, template)
    (tmp_path / "state").mkdir()
    marker = M.consume_v2(tmp_path, sha, path)
    assert marker == M.v2_marker_path(tmp_path, sha) and M.V2_SCOPE in marker.name and sha in marker.name
    with pytest.raises(Exception):
        M.consume_v2(tmp_path, sha, path)  # consumed once
    assert M.v2_result_path(tmp_path, sha).name.endswith(".result.json")


def test_the_runner_flies_v2_worlds_only_in_the_v2_scope():
    a = R.parse(["--run", "--item", "V2-D1", "--scope", M.V2_SCOPE, "--slot", "1", "--manifest", "m",
                 "--authorization", "a", "--allow-simulated-flight"])
    assert (a.p7_scope, a.block, a.slot) == (M.V2_SCOPE, 0, 1)
    for extra in (["--slot", "0"], ["--block", "1", "--slot", "1"]):
        with pytest.raises(SystemExit):
            R.parse(["--run", "--item", "V2-D1", "--scope", M.V2_SCOPE, "--manifest", "m", "--authorization", "a"] + extra)

    def init(item, scope):
        obj = types.SimpleNamespace(args=types.SimpleNamespace(p7_scope=scope, block=0, slot=1, item=item))
        R.P9Flight.p7_init(obj)
        return obj
    flight = init("V2-D4", M.V2_SCOPE)
    assert flight.v2 and not flight.dry
    for item in ("D1-1", "V3-1"):
        with pytest.raises(ValueError):
            init(item, M.V2_SCOPE)
    assert all(R.profile_for(item, False) == "FULL_VALIDATION" for item in M.v2_items())


def v2_assessed(tmp_path, ok=True):
    run = tmp_path / "run"
    write_json(run / "summary.json", {"finalized": True, "processes": [{"name": "ros-controller"}]})
    (run / "p9").mkdir(parents=True, exist_ok=True)
    (run / "p9/decision-ledger.jsonl").write_text('{"kind": "header"}\n{"kind": "decision"}\n')
    write_json(run / "controller-result.json", {"p9": {"records": 2, "fsynced": True}})
    record = {"validity": "valid", "stop_reasons": [], "outcome": "goal_success", "item": "V2-D2",
              "armed_evidence": {"ulog_armed": True}, "fc9": {"envelope_breach": False, "max_deviation_m": 0.0},
              "classes": {}, "p9": {"dry_run": False, "scope": M.V2_SCOPE}}
    check = {"contract": V2E.SCRIPT_CONTRACT, "ok": ok, "decisions": 1, "reproduced": int(ok),
             "violations": [] if ok else [{"why": "differs:state"}]}
    return run, B.assess(run, record=record, h10=check)


def test_the_sequencer_flies_the_five_v2_worlds_and_checks_the_script(tmp_path):
    flights = B.v2_flights(M.schedule())
    assert [f["layout"] for f in flights] == M.v2_items() and [f["slot"] for f in flights] == [1, 2, 3, 4, 5]
    assert {(f["block"], f["block_name"], f["attempt"]) for f in flights} == {(0, M.V2_STAGE, 1)}
    run, out = v2_assessed(tmp_path / "a")
    assert out["v2_script"]["ok"] and "h10" not in out and out["stop_reasons"] == []
    assert (run / B.V2_SCRIPT_RECORD).exists() and not (run / B.H10_RECORD).exists()
    assert out["retention_profile"] == "FULL_VALIDATION"
    _, out = v2_assessed(tmp_path / "b", ok=False)
    assert out["stop_reasons"] == [B.FC5]
    command = B.runtime_command(flights[2], M.V2_SCOPE, Path("m"), Path("a"))
    assert command[command.index("--slot") + 1] == "3" and command[command.index("--item") + 1] == M.v2_items()[2]


# ---- the V2 record --------------------------------------------------------------------------------------------------
def test_the_v2_record_binds_the_flights_and_passes_only_on_all_five(tmp_path, monkeypatch):
    items = M.v2_items()
    frozen = {"stage": M.V2_STAGE, "scope": M.V2_SCOPE, "development": True, "build": {"package_hash": "p" * 64},
              "specs": {"canonical_sha256": "c" * 64}, "offline_records": {"V1": {}},
              "worlds": {"base_world_sha256": "b" * 64, "scenarios": {i: {"world_sha256": i} for i in items}}}

    def flight(item, validity="valid", attempt=1):
        return {"layout": item, "run": "/runs/%s-%d" % (item, attempt), "attempt": attempt,
                "classification": {"validity": validity}, "u2_copy": {"expected": True, "verified": True}}
    result = {"contract": V2R.RESULT_CONTRACT, "manifest_sha256": "s" * 64, "stopped": False,
              "candidate_unchanged_at_end": True, "replacements": 1,
              "flights": [flight(items[0], "infrastructure_invalid")] + [flight(i) for i in items[1:]] + [flight(items[0], attempt=2)]}
    unmet = set()

    def evaluate(run):
        doc = {"met": {c: (c, Path(run).name) not in unmet for c in V2R.CRITERIA}, "V2-6": {"events": [{"run": run}]}}
        doc["passed"] = all(doc["met"].values())
        return doc, "e" * 64

    def compile_(res=result, fr=frozen):
        return V2R.compile_record(fr, "s" * 64, res, "r" * 64, evaluate=evaluate, items=items, package="p" * 64)
    rec = compile_()
    assert rec["summary"]["passed"] and not rec["summary"]["p9_c9_stop"] and rec["package"]["hash"] == "p" * 64
    assert rec["flights"][items[0]]["attempt"] == 2 and rec["flights"][items[3]]["world"] == {"world_sha256": items[3]}
    assert all(f["evaluation"]["sha256"] == "e" * 64 for f in rec["flights"].values())
    unmet.add(("V2-7", "%s-1" % items[2]))
    rec = compile_()
    assert not rec["summary"]["passed"] and not rec["summary"]["p9_c9_stop"] and not rec["summary"]["criteria_met"]["V2-7"]
    unmet.add(("V2-6", "%s-1" % items[1]))
    assert compile_()["summary"]["p9_c9_stop"]
    unmet.clear()
    assert not compile_(dict(result, stopped=True))["summary"]["passed"]
    assert not compile_(dict(result, flights=result["flights"][1:-1]))["summary"]["passed"]  # a world without a flight
    changed = compile_(fr=dict(frozen, build={"package_hash": "q" * 64}))["summary"]
    assert not changed["passed"] and changed["problems"] == ["package_changed_since_the_freeze"]
    assert compile_(dict(result, manifest_sha256="t" * 64))["summary"]["problems"] == ["result_not_of_this_candidate"]
    assert rec["revision"] == "r12" and rec["previous"]["path"] == "docs/evidence/v3_sim_p9_v2_record_r11.json"
    assert rec["previous"]["sha256"] == M.digest(V2R.REPO / V2R.PREVIOUS)  # r11 exists and is bound
    assert rec["previous"]["sha256"] == "575548e13b90a46299cee87918c94507fa815ff5a87b2d3bae55190c766d2b11"
    assert "§40: R3, §44: T1, §48: U1, §54: U2, §60: X1" in rec["governed_by"] and "§10: F1" not in rec["governed_by"]
    assert "FC-10 (A-U2)" in rec["governed_by"] and "U2 (the U2 design" in rec["host_baseline"]
    assert "X1 (the V2 design §60)" in rec["host_baseline"]
    assert rec["evaluator_contract"] == V2E.CONTRACT == "p9-v2-evaluation-v2"
    assert V2R.RECORD == M.OFFLINE_RECORDS["V2"] == "docs/evidence/v3_sim_p9_v2_record_r12.json" != V2R.PREVIOUS
    # FC-10 (A-U2): a flight without a verified copy back is failed and never evaluated; one without any copy record too.
    for copy in ({"expected": True, "verified": False, "problems": ["no_receipt"]}, None):
        lost = [dict(f) for f in result["flights"]]
        lost[2]["u2_copy"] = copy
        out = compile_(dict(result, flights=lost))
        assert not out["summary"]["passed"] and out["flights"][items[2]]["evidence_lost"] is True
        assert out["flights"][items[2]]["met"] is None and "evaluation" not in out["flights"][items[2]]
        assert out["flights"][items[2]]["windows_record"] is None
    assert rec["flights"][items[1]]["u2_copy"]["verified"] is True and rec["flights"][items[1]]["io_record"] is None
    # R3 (§40): each flight carries its pre-flight check and GPU record, as diagnostics only.
    assert rec["flights"][items[1]]["host_gpu_check_passed"] is None and rec["flights"][items[1]]["gpu_record"] is None
    assert rec["result"]["host_gpu_check_passed"] is None and rec["host_baseline"].startswith("R3 (the V2 design §40, §44)")
    for f in result["flights"]:  # T1 (§44): the sequencer's GPU record is in the flight's record
        f["host_gpu_check"] = {"passed": True}
    result["flights"][2]["gpu_record"] = {"sha256": "g" * 64, "summary": {"p8_samples": 0}}
    with_gpu = compile_(dict(result, host_check={"p9_host_gpu": {"passed": True}}))
    assert with_gpu["flights"][items[2]]["gpu_record"] == {"sha256": "g" * 64, "summary": {"p8_samples": 0}}
    assert with_gpu["flights"][items[1]]["gpu_record"] is None and with_gpu["flights"][items[1]]["host_gpu_check_passed"]
    assert with_gpu["result"]["host_gpu_check_passed"] is True and with_gpu["summary"]["passed"]  # unchanged by R3
    # X1 (§60): the Windows record is in the flight's record, a diagnostic only.
    result["flights"][3]["windows_record"] = {"sha256": "w" * 64, "errors": [], "stop": "STOPPED",
                                              "summary": {"samples": 300, "D_read_ms": {"max": 61.0}}, "file": "x"}
    with_win = compile_(dict(result, host_check={"p9_host_gpu": {"passed": True}}))
    assert with_win["flights"][items[3]]["windows_record"] == {"sha256": "w" * 64, "errors": [], "stop": "STOPPED",
                                                               "summary": {"samples": 300, "D_read_ms": {"max": 61.0}}}
    assert with_win["flights"][items[1]]["windows_record"] is None and with_win["summary"]["passed"]
    # The record is compiled once, after its revision's flights (its absence held only before them, §20, §22).
    monkeypatch.setattr(V2R, "REPO", tmp_path)
    write_json(tmp_path / V2R.RECORD, {})
    with pytest.raises(SystemExit, match="compiled once"):
        V2R.main(["--manifest", "m", "--result", "r"])
