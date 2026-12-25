"""P9-C6 prototype, offline: the obstacle system, the generated world, the plan and the evaluator. Nothing is launched."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "specs"), str(P9 / "validation"), str(P9 / "v1")]
import p9_c6_evaluate as C6  # noqa: E402
import p9_envelope as E  # noqa: E402
import p9_lidar_sim as L  # noqa: E402
import p9_v0_assets as A  # noqa: E402
import p9_v0_evaluate as V0E  # noqa: E402
import p9_v0_runner as RUN  # noqa: E402

PLAN_FILE = P9 / "configs/p9_c6_plan.json"
PLAN = json.loads(PLAN_FILE.read_text())
BASE = '<sdf version="1.9"><world name="default"><model name="ground_plane"><static>true</static><link name="l"><visual name="v">' \
       '<geometry><plane><normal>0 0 1</normal></plane></geometry></visual></link></model></world></sdf>'


def system():
    spec = importlib.util.spec_from_file_location("p9_obstacle_system", P9 / "gz/p9_obstacle_system.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)  # no Gazebo import until it runs in one
    return module


def test_the_obstacle_system_follows_the_specs_trajectories():
    S = system()
    v4 = json.loads((P9 / "configs/p9_scenarios.json").read_text())["scenarios"]
    obstacles = [o for s in v4 for o in s["obstacles"]] + [o for c in PLAN["configurations"].values() for o in c["obstacles"]]
    assert len(obstacles) > 30 and S.get_system().model is None
    for ob in obstacles:
        t = np.arange(0.0, 225.0, 0.37)
        mine = np.array([S.position(ob["legs"], x) for x in t])
        assert np.abs(mine - E.state(ob, t)[0]).max() < 1e-9, ob["id"]


def test_the_plan_stays_inside_the_envelope_and_the_c3_lidar():
    v0b = json.loads((P9 / "configs/p9_v0b_plan.json").read_text())
    assert PLAN["order"] == ["M1", "M1", "M2"] and "no PX4" in PLAN["scope"] and PLAN["runtime_gate"] == "GWM_ALLOW_P9_C6"
    for name, config in PLAN["configurations"].items():
        assert {k: v for k, v in config.items() if k != "obstacles"} == v0b["configurations"]["C3"], name
        for ob in config["obstacles"]:
            t = np.arange(0.0, 95.0, 0.05)
            assert np.hypot(*E.state(ob, t)[1].T).max() <= E.C["v_max"] + 1e-9 and np.hypot(*E.accel(ob, t).T).max() <= E.C["a_max"] + 1e-9
            assert all(np.allclose(E.leg_end(a)[0], b["p0"]) for a, b in zip(ob["legs"], ob["legs"][1:]))
    assert PLAN["limits"] == v0b["limits"] and PLAN["validity"] == v0b["validity"]
    names = RUN.harness(PLAN_FILE)
    assert all((REPO / n).exists() for n in names) and "simulation/px4_gazebo_p9/gz/p9_obstacle_system.py" in names


def test_the_world_moves_obstacles_without_a_world_plugin(tmp_path):
    text, declaration = A.world(PLAN, BASE, "M1")
    w = ET.fromstring(text).find("world")
    assert w.find("plugin") is None and declaration["obstacles"] == ["o1", "o2"]
    for ob in PLAN["configurations"]["M1"]["obstacles"]:
        m = next(x for x in w.findall("model") if x.get("name") == ob["id"])
        assert m.find("static") is None and m.findtext("link/gravity") == "false"
        assert float(m.findtext("link/collision/geometry/cylinder/radius")) == ob["radius"]
        assert m.find("plugin").get("filename") == "gz-sim-python-system-loader-system"
        assert m.findtext("link/sensor/contact/topic") == declaration["contact_topics"][ob["id"]]
    geometry = V0E.world_geometry(text, PLAN["world"]["vehicle_name"])  # the V0 validity check still reads this world
    assert {b["name"] for b in geometry["boxes"]} == {b["name"] for b in PLAN["world"]["boxes"]} and not geometry["unsupported"]
    v0b = json.loads((P9 / "configs/p9_v0b_plan.json").read_text())
    assert "obstacles" not in A.world(v0b, BASE, "C3")[1]  # plans without obstacles are unchanged


def test_c6b_adds_a_box_with_the_accepted_p4_contact_sensor():
    plan = json.loads((P9 / "configs/p9_c6b_plan.json").read_text())
    text, declaration = A.world(plan, BASE, "N2")
    w = ET.fromstring(text).find("world")
    sys.path.insert(0, str(REPO / "simulation/px4_gazebo_p4/scripts"))
    import p4_worlds  # the accepted P4 generator, read-only
    reference = ET.SubElement(ET.Element("world"), "x")
    p4_worlds._box(reference, "v0_rear_left", (0, 0), (1, 1), 4, 2)
    mine = next(m for m in w.findall("model") if m.get("name") == "v0_rear_left").find("link/sensor")
    assert ET.tostring(mine) == ET.tostring(reference.find("model/link/sensor"))
    assert declaration["p4_contact_topics"] == ["/gwm/p4/contacts/v0_rear_left",
                                                "/world/gwm_p9_v0/model/v0_rear_left/link/obstacle_link/sensor/contact/contact"]
    box = next(b for b in plan["world"]["boxes"] if b["name"] == "v0_rear_left")
    t = np.arange(0, 95, 0.05)
    through = E.state(plan["configurations"]["N2"]["obstacles"][1], t)[0]
    assert np.hypot(*(through - box["center"]).T).min() < 0.02  # it does drive into the box
    assert plan["criteria"]["K-6_runs"] == 2 and all(plan["criteria"][k] == PLAN["criteria"][k] for k in PLAN["criteria"])


# ---- the evaluator on synthetic runs ------------------------------------------------------------------------------------
def fake_run(folder, obstacles, offset=0.0, delay=0.004, see=True, hits=0, rtf=0.98):
    for d in ("p9", "source", "p9v0"):
        (folder / d).mkdir(parents=True)
    dump = lambda rows: "".join(json.dumps(r) + "\n" for r in rows)  # noqa: E731
    stamps = np.round(np.arange(20.0, 90.0, 0.02), 6)
    where = {o["id"]: E.state(o, stamps - delay)[0] + (offset, 0.0) for o in obstacles}
    (folder / "p9/truth_poses.jsonl").write_text(dump({"stamp_ns": int(round(t * 1e9)), "poses": {
        k: {"position": [*p[n], 2.0]} for k, p in where.items()}} for n, t in enumerate(stamps)))
    (folder / "p9/contacts.jsonl").write_text(dump({"contacts": [["x500_depth_71::base::c", "o1::obstacle_link::collision", 1]]} for _ in range(hits)))
    (folder / "source/poses.jsonl").write_text(dump([{"pose": {"position": [0, 0, 0.1], "q_wxyz": [1, 0, 0, 0]}}]))
    (folder / "source/lidar-info.json").write_text(json.dumps({"angle_min": -L.LIDAR["half"], "angle_step": 2 * L.LIDAR["half"] / 1079, "count": 1080, "range_max": 30.0}))
    scene = {"boxes": [], "obstacles": obstacles if see else []}
    frames, scans, bins, rng = {}, [], [], np.random.default_rng(2)
    for n, t in enumerate(np.round(np.arange(21.0, 89.0, 0.5), 6), 1):
        frames[n] = L.lidar_scan(scene, t, np.zeros(2), 0.0, rng)[0].astype("<f4").tobytes()
        scans.append({"n": n, "stamp_ns": int(t * 1e9)})
        columns = np.arange(640)
        a = np.arctan2(320 - columns, C6.FX)
        r = L.cast(np.array([0.13233, 0.0]), a, scene, t, 19.1) * np.cos(a)
        near = r.reshape(16, 40).min(axis=1)
        bins.append({"stamp_ns": int(t * 1e9), "near_m": [None if not math.isfinite(v) else float(v) for v in near]})
    (folder / "source/lidar-scans.jsonl").write_text(dump(scans))
    (folder / "p9/depth-bins.jsonl").write_text(dump(bins))
    (folder / "summary.json").write_text(json.dumps({"window_sim_s": [20.0, 90.0]}))
    (folder / "p9v0/run-record.json").write_text(json.dumps({"metrics": {"clock": {"rtf_mean": rtf}}}))
    return folder, frames


def three(tmp_path, first=None, second=None, third=None):
    m1, m2 = PLAN["configurations"]["M1"]["obstacles"], PLAN["configurations"]["M2"]["obstacles"]
    a, frames = fake_run(tmp_path / "a", m1, **(first or {}))
    b, _ = fake_run(tmp_path / "b", m1, **(second or {}))
    c, _ = fake_run(tmp_path / "c", m2, **{"hits": 3, **(third or {})})
    return C6.evaluate([a, b, c], PLAN, frames)


def test_a_good_prototype_is_adopted_with_contacts(tmp_path):
    out = three(tmp_path)
    assert all(out["met"].values()), out
    assert out["decision"] == "model system with contacts" and out["K-3"]["beams"] > 1000 and out["K-4"]["frames"] > 20


@pytest.mark.parametrize("change, missed, decision", [
    ({"third": {"hits": 0}}, ["K-5"], "model system; H1 by truth clearance"),
    ({"second": {"offset": 0.002}}, ["K-1", "K-2"], "returns to the operator"),
    ({"first": {"see": False}}, ["K-3", "K-4"], "returns to the operator"),
    ({"first": {"rtf": 0.9}}, ["K-6"], "returns to the operator"),
    ({"first": {"delay": 0.1}}, ["K-1", "K-2"], "returns to the operator")])
def test_each_failure_is_caught(tmp_path, change, missed, decision):
    out = three(tmp_path, **change)
    assert [k for k, v in out["met"].items() if not v] == missed and out["decision"] == decision
