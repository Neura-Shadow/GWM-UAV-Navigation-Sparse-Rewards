"""Tests of the P9 flight evaluator on synthetic run directories. Nothing runs."""
import ast
import json
from pathlib import Path
import sys

import pytest

P9 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(P9 / "validation"))
import p9_evaluate as EV  # noqa: E402


def write(run, sid, vehicle_path, obstacle_offset=0.0, success=True, subs=("/clock", "/gwm/p4/local_map", "/px4_71/fmu/out/vehicle_status"), contact=False,
          decisions=None):
    sc = EV.scenario_by_id(sid)
    (run / "p9").mkdir(parents=True)
    rows = []
    for k, (t, x, y) in enumerate(vehicle_path):
        poses = {"x500_depth_71": {"position": [x, y, 2.0], "q_wxyz": [1, 0, 0, 0]}}
        for ob in sc["obstacles"]:
            p, _ = EV.E.state(ob, [t])
            poses[ob["id"]] = {"position": [p[0, 0] + obstacle_offset, p[0, 1], 2.0], "q_wxyz": [1, 0, 0, 0]}
        rows.append({"stamp_ns": int(t * 1e9), "poses": poses})
    (run / "p9/truth_poses.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    (run / "p9/contacts.jsonl").write_text(json.dumps({"stamp_ns": 1, "contacts": [["x500_depth_71::base", "o1", 1]]}) + "\n"
                                           if contact else "")
    dec = [{"kind": "header"}] + (decisions or [{"kind": "decision", "sim_s": vehicle_path[0][0], "decision": {
        "state": "NORMAL", "action": "TRANSLATE", "kind": "progress", "events": []}}])
    (run / "p9/decision-ledger.jsonl").write_text("".join(json.dumps(d) + "\n" for d in dec))
    for name in ("control", "perception"):
        (run / ("p9/subscriptions-%s.json" % name)).write_text(json.dumps({"topics": list(subs)}))
    goal = vehicle_path[-1][0]
    (run / "controller-result.json").write_text(json.dumps({"p4_outcome": "completed" if success else "failed",
                                                            "p4": {"goal_reached_sim_s": goal if success else None}}))
    return run


def straight(t0=75.0, t1=115.0, y=0.0):
    n = int((t1 - t0) / 0.05)
    return [(t0 + k * 0.05, 8.0 * k / n, y) for k in range(n + 1)]


def test_clean_static_flight(tmp_path):
    rec = EV.flight(write(tmp_path / "r", "S-4", straight()), "S-4")
    assert rec["H1_collisions"] == 0 and rec["H2_met"] and rec["H3_imminent_states"] == 0
    assert rec["success"] and rec["transit_s"] == pytest.approx(40.0) and rec["path_m"] == pytest.approx(8.0)
    assert rec["time_efficiency"] == pytest.approx(1.0) and rec["H8_subscriptions_ok"] and rec["H9_met"]


def test_truth_catches_a_close_pass_and_a_contact(tmp_path):
    # D1-3: a 0.4 m/s crossing at x = 4 that is on y = 0 at 89 s; the vehicle is there at 89 s
    path = [(75.0 + k * 0.05, min(4.0, 0.2 * k * 0.05 * 1.43), 0.0) for k in range(800)]
    rec = EV.flight(write(tmp_path / "r", "D1-3", path, contact=True), "D1-3")
    assert rec["H1_collisions"] >= 1 and not rec["H2_met"] and rec["H3_imminent_states"] > 0


def test_envelope_compliance_and_truth_independence(tmp_path):
    rec = EV.flight(write(tmp_path / "r", "D1-1", straight(), obstacle_offset=0.2), "D1-1")
    assert not rec["H9_met"] and rec["H9_max_deviation_m"] == pytest.approx(0.2, abs=1e-6)
    rec2 = EV.flight(write(tmp_path / "s", "D1-1", straight(), subs=("/clock", "/world/gwm/dynamic_pose/info")), "D1-1")
    assert not rec2["H8_subscriptions_ok"]
    (tmp_path / "s/p9/subscriptions-perception.json").unlink()  # a node that recorded nothing is not independent
    assert not EV.flight(tmp_path / "s", "D1-1")["H8_subscriptions_ok"]
    event = [{"kind": "decision", "sim_s": 80.0, "decision": {"state": "HOLD", "action": "HOLD", "kind": "no_safe_action",
                                                             "events": [{"event": "p9_no_safe_action"}]}}]
    assert EV.flight(write(tmp_path / "e", "D1-1", straight(), decisions=event), "D1-1")["safety_events"] == 1
    tree = ast.parse((P9 / "validation/p9_evaluate.py").read_text())
    mods = {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    mods |= {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
    assert not any(m and m.startswith("gwm_dynamic_navigation") for m in mods)


def test_batch_rules():
    def r(fam, ok, te=0.8, pe=0.9, w=0.0):
        return {"family": fam, "success": ok, "time_efficiency": te if ok else None, "path_efficiency": pe if ok else None,
                "unnecessary_wait_s": w, "H1_collisions": 0, "H2_met": True, "H3_imminent_states": 0,
                "H8_subscriptions_ok": True, "H9_met": True, "safety_events": 0}
    fams = ["D1"] * 8 + ["D2"] * 6 + ["D3"] * 4 + ["D4"] * 4 + ["D5"] * 4
    good = [r(f, True) for f in fams] + [r("S", True)] * 6
    assert all(EV.batch(good)["navigation"].values())
    two_in_one_family = [r("D1", False), r("D1", False)] + good[2:]
    assert not EV.batch(two_in_one_family)["navigation"]["N1"]
    slow = [dict(x, time_efficiency=0.3) if x["family"] == "D2" else x for x in good]
    assert not EV.batch(slow)["navigation"]["N3"]
