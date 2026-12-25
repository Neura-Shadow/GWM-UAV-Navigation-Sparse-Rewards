"""P9 H10's S2 rule (amendment A-H10; the H10 fix design §4), offline.

* **D5-3's decision record 396** (block A on `ce8c9124`, 2026-12-13, validation blocks §6): the stack logged its
  48-direction bound, 0.156 m below the exact margin, on a BLIND track's line. Under A-H10 it reproduces; the earlier rule
  (exact − logged within 0.05 m) failed it and stopped the block (F-V4-4).
* **The geometry:** beside a line of length L, the 48-direction polygon can reach L·tan(π/48)/2 from the line.
* **Random records of every set type** (disc, reachable set, line): the checker's bound, written from the contract,
  equals the stack's own S2 computation and never exceeds the exact margin.
* **Changed records** do not reproduce: a logged margin off by 1e-4 m, or a track whose set differs from the logged one.
"""
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np

P9 = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(P9 / "ros2_ws/src/gwm_dynamic_navigation"), str(P9 / "validation")]
from gwm_dynamic_navigation import params as PR, safety  # noqa: E402
import p9_h10_check as H10  # noqa: E402

STACK = json.loads((P9 / "configs/p9_stack_params.json").read_text(encoding="utf-8"))
PARAMS = PR.load()
# D5-3 (run 20261213T041626Z-p9-D5-3-f28d82ae), p9/decision-ledger.jsonl line 397 (record 396), the fields S2 uses
RECORD_396 = json.loads('''{"sim_s": 93.948, "still_since_sim_s": 93.448, "target": [0.028040699403187853, 0.011068085207959688], "tracks": [{"at_rest": false, "blind_since_sim_s": 92.864, "confirmed_sim_s": 7.492, "id": 1, "last_update_sim_s": 92.864, "motion_direction": [-0.47401278810800673, 0.8805179593342056], "position": [5.37535234470457, -2.3403322825558046], "radius": 0.20344589002705485, "reachable": true, "sim_s": 93.888, "status": "BLIND", "velocity": [-0.13926200580336592, 0.25869069408909645], "velocity_changed": false}, {"at_rest": false, "blind_since_sim_s": null, "confirmed_sim_s": 7.492, "id": 2, "last_update_sim_s": 93.888, "motion_direction": [-0.009903934306593445, -0.9999509548399115], "position": [1.5892085636636775, -0.8506817972371791], "radius": 0.19938003372489496, "reachable": false, "sim_s": 93.888, "status": "CONFIRMED", "velocity": [0.001384612467294253, -0.30038300622154945], "velocity_changed": false}], "decision": {"action": "TRANSLATE", "end": [1.1791941369192351, 0.9727571011039446], "s2": {"margin": 0.10663833025321234}, "hold_s2": {"margin": 0.4366871499910918}}}''')


def test_d5_3_record_396_reproduces_its_bound():
    r = RECORD_396
    d = r["decision"]
    logged = d["s2"]["margin"]
    exact, bound = H10.s2_margin(r, d["end"], STACK), H10.s2_margin(r, d["end"], STACK, H10.BOUND)
    assert abs(bound - logged) <= 1e-9
    assert 0.155 < exact - logged < 0.157  # beyond the former 0.05 m tolerance
    assert H10.s2_rule(r, d["end"], logged, STACK, False) == ([], [])
    assert H10.s2_rule(r, None, d["hold_s2"]["margin"], STACK, False) == ([], [])


def test_the_polygon_of_a_line_reaches_l_tan_pi_over_48_halved_beside_it():
    length = 6.67
    u = np.array([math.cos(math.pi / 48), math.sin(math.pi / 48)])  # halfway between two of the 48 directions
    vertex = 0.5 * length * u + 0.5 * length * math.tan(math.pi / 48) * np.array([-u[1], u[0]])
    q = vertex[None, :]
    inside_polygon = H10.segment_polygon_distance(q, np.zeros(2), u, np.array([length]), H10.BOUND)[0]
    to_line = H10.segment_distance(q, np.zeros((1, 2)), length * u[None, :])[0]
    assert abs(inside_polygon) < 1e-9
    assert abs(to_line - length * math.tan(math.pi / 48) / 2) < 1e-9 and to_line > 0.2


def _random_record(rng):
    now = float(rng.uniform(20.0, 100.0))
    target = rng.uniform(-1.0, 1.0, 2)
    tracks = []
    for k in range(int(rng.integers(1, 4))):
        last = now - float(rng.uniform(0.0, 2.5))
        status = "BLIND" if rng.random() < 0.4 else "CONFIRMED"
        heading = float(rng.uniform(0.0, 2 * math.pi))
        speed = float(rng.uniform(0.0, 0.45))
        v = [speed * math.cos(heading), speed * math.sin(heading)]
        at_rest, changed = bool(rng.random() < 0.15), bool(rng.random() < 0.25)
        line = status == "BLIND" and rng.random() < 0.7
        bearing, distance = float(rng.uniform(0.0, 2 * math.pi)), float(rng.uniform(1.0, 6.0))
        tracks.append({"id": k + 1, "status": status, "at_rest": at_rest, "velocity_changed": changed,
                       "reachable": at_rest or changed or status == "BLIND",
                       "motion_direction": [math.cos(heading), math.sin(heading)] if line else None,
                       "position": list(target + distance * np.array([math.cos(bearing), math.sin(bearing)])),
                       "velocity": v, "radius": float(rng.uniform(0.15, 0.45)), "last_update_sim_s": last,
                       "sim_s": float(rng.uniform(last, now))})
    end = list(target + rng.uniform(-1.5, 1.5, 2))
    return {"sim_s": now, "still_since_sim_s": now - float(rng.uniform(0.0, 4.0)), "target": list(target),
            "tracks": tracks}, end


def test_the_bound_is_the_stacks_s2_and_never_exceeds_the_exact_margin():
    rng = np.random.default_rng(20261213)
    tau = safety.taus(PARAMS)
    kinds = set()
    for _ in range(60):
        r, end = _random_record(rng)
        pred = safety.Predictions(r["tracks"], tau, PARAMS, r["sim_s"], still_s=r["sim_s"] - r["still_since_sim_s"])
        for plan, stack in ((end, pred.segment(r["target"], end)), (None, pred.hold(r["target"]))):
            bound, exact = H10.s2_margin(r, plan, STACK, H10.BOUND), H10.s2_margin(r, plan, STACK)
            assert abs(bound - stack["margin"]) <= 1e-9, (bound, stack["margin"])
            assert bound <= exact + 1e-9
            assert H10.s2_rule(r, plan, stack["margin"], STACK, True) == ([], [])
        kinds |= {"line" if t["motion_direction"] is not None and t["status"] == "BLIND" else
                  "reachable" if t["reachable"] else "disc" for t in r["tracks"]}
    assert kinds == {"line", "reachable", "disc"}


def test_a_changed_record_does_not_reproduce():
    r = RECORD_396
    d = r["decision"]
    logged = d["s2"]["margin"]
    _, found = H10.s2_rule(r, d["end"], logged + 1e-4, STACK, False)
    assert len(found) == 1 and "does not reproduce" in found[0]
    disc = copy.deepcopy(r)
    disc["tracks"][0].update(status="CONFIRMED", motion_direction=None, reachable=False)  # not the logged line
    _, found = H10.s2_rule(disc, d["end"], logged, STACK, False)
    assert len(found) == 1 and "does not reproduce" in found[0]
    onto = copy.deepcopy(r)
    onto["tracks"][1].update(position=r["target"], last_update_sim_s=r["sim_s"], sim_s=r["sim_s"])
    s2, found = H10.s2_rule(onto, d["end"], logged, STACK, False)
    assert len(s2) == 1 and "fails S2" in s2[0] and found
    s2, _ = H10.s2_rule(onto, d["end"], logged, STACK, True)  # no_safe_action: S4 records it, S2 does not
    assert s2 == []
