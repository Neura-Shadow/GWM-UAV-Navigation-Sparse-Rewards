"""Offline tests for the P9-M1 specs: scenarios, the envelope checker, the oracle, the schedule and the bound records.
Nothing is launched."""
import ast
from collections import Counter
import json
from pathlib import Path
import sys

import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path.insert(0, str(P9 / "specs"))
import p9_envelope as E  # noqa: E402
import p9_oracle as O  # noqa: E402
import p9_scenarios as S  # noqa: E402

SCEN = json.loads((P9 / "configs/p9_scenarios.json").read_text())["scenarios"]
SCHED = json.loads((P9 / "configs/p9_schedule.json").read_text())
ADM = json.loads((REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json").read_text())
SPECS = json.loads((P9 / "configs/p9_specs.json").read_text())
PARAMS = json.loads((P9 / "configs/p9_stack_params.json").read_text())


def failed(sc, oracle=None):
    return {k for k, v in E.check(sc, oracle).items() if not v["passed"]}


# ---- the matrix -------------------------------------------------------------------------------------------------------
def test_matrix_counts_match_the_contract():
    kinds = Counter(s["kind"] for s in SCEN)
    assert kinds == {"v4": 32, "v3": 2, "v2": 5}
    fams = Counter(s["family"] for s in SCEN if s["kind"] == "v4")
    assert fams == {"D1": 8, "D2": 6, "D3": 4, "D4": 4, "D5": 4, "S": 6}
    assert len({s["id"] for s in SCEN}) == len(SCEN)
    assert all(s["transit_start_s"] == 75.0 and s["mission"]["goal"] == [8.0, 0.0] for s in SCEN)
    radii = {ob["radius"] for s in SCEN for ob in s["obstacles"]}
    assert radii <= {0.2, 0.4}


def test_scenarios_are_a_pure_function_of_the_generator():
    again = S.v4() + S.v3() + S.v2()
    assert [{k: v for k, v in s.items() if k != "sha256"} for s in SCEN] == json.loads(json.dumps(again))


def test_every_scenario_is_admissible_and_recorded():
    assert ADM["all_admissible"] and SPECS["all_admissible"]
    assert {r["id"] for r in ADM["records"]} == {s["id"] for s in SCEN}
    assert all(r["sha256"] == s["sha256"] for r, s in zip(ADM["records"], SCEN))
    for sid in ("D2-1", "D3-3", "D5-3"):  # re-checked live
        sc = next(s for s in SCEN if s["id"] == sid)
        assert not failed(sc, O.plan(sc)), sid


def test_every_flown_scenario_keeps_the_a3_margin():
    flown = [r for r in ADM["records"] if r["oracle"] is not None]
    assert len(flown) == 34 and all(r["checks"]["E-9-margin"]["passed"] for r in flown)
    tight = S.scenario("x", "D5", [S.oncoming("o1", 0.2, 4.0, False, 0.3, S.nominal_time_at(4.0) + 8.0, angle_deg=60.0),
                                   S.crossing("o2", 0.4, 1.6, True, 0.3, S.nominal_time_at(1.6) + 8.0)])
    assert not failed(tight, O.plan(tight)) and not O.margin_check(tight)["passed"]  # D5-3 before A3


def test_oracle_bounds_and_static_reference():
    for r in ADM["records"]:
        if r["oracle"] is not None:
            assert r["oracle"]["reached"] and r["oracle"]["transit_s"] <= 100.0
            assert r["oracle"]["length_m"] >= 8.0 - 1e-9
    empty = S.scenario("empty", "S", [])
    o = O.plan(empty)
    assert o["transit_s"] == pytest.approx(40.0) and o["length_m"] == pytest.approx(8.0)
    late = next(r for r in ADM["records"] if r["id"] == "D1-4")["oracle"]
    assert late["transit_s"] > 45.0  # a slow late crossing makes the oracle wait or detour


# ---- the checker catches each violation --------------------------------------------------------------------------------
def test_speed_and_acceleration_limits():
    fast = S.scenario("x", "D1", [S.crossing("o1", 0.2, 4.0, True, 0.5, 95.0)])
    assert "E-2" in failed(fast)
    hard = S.scenario("x", "D1", [{"id": "o1", "radius": 0.2, "height": 4.0, "rear_approach": False,
                                   "legs": E.chain(((4.0, 12.0), (0.0, 0.0)), [((0.0, 0.0), 40.0), ((0.0, -0.3), 1.0), ((0.0, 0.0), 1.0)])}])
    assert "E-3" in failed(hard)


def test_acceleration_inside_zc_only_in_d3():
    sg = S.stop_and_go("o1", 0.4, 3.5, True, 0.3, 88.5)
    assert "E-4" in failed(S.scenario("x", "D1", [sg]))
    assert "E-4" not in failed(S.scenario("x", "D3", [sg]))


def test_reversal_and_second_passage_are_refused():
    back = {"id": "o1", "radius": 0.2, "height": 4.0, "rear_approach": False,
            "legs": E.chain(((4.0, 10.0), (0.0, 0.0)), [((0.0, 0.0), 30.0), ((0.0, -0.25), 1.6), ((0.0, 0.0), 30.0),
                                                       ((0.0, 0.25), 3.2), ((0.0, 0.0), 1.0)])}
    assert "E-5" in failed(S.scenario("x", "D3", [back]))
    # A2-5: after a stop inside Z_c, leaving toward the start is refused; leaving sideways is not
    toward = {"id": "o1", "radius": 0.2, "height": 4.0, "rear_approach": False,
              "legs": E.chain(((4.0, 6.0), (0.0, 0.0)), [((0.0, 0.0), 40.0), ((0.0, -0.25), 1.2), ((0.0, 0.0), 18.8),
                                                        ((0.0, 0.25), 1.2), ((0.0, 0.0), 8.0), ((-0.25, 0.0), 1.2), ((0.0, 0.0), 1.0)])}
    assert "o1:toward_start" in E.check(S.scenario("x", "D3", [toward]), None)["E-5"]["failures"]
    assert E.check(S.scenario("x", "D3", [S.stop_and_go("o1", 0.2, 4.0, True, 0.3, 91.0)]), None)["E-5"]["passed"]


def test_protected_zones():
    near_goal = S.scenario("x", "D1", [S.crossing("o1", 0.4, 6.0, True, 0.4, 100.0)])
    assert "E-6" in failed(near_goal)
    early_start = S.scenario("x", "D1", [S.crossing("o1", 0.4, 1.0, True, 0.4, 70.0)])
    assert "E-6" in failed(early_start)


def test_rear_approaches_only_in_d4_with_offset():
    ot = S.overtaking("o1", 0.2, True, 0.4, 3.0, 91.0)
    assert "E-8" in failed(S.scenario("x", "D1", [ot]))
    assert "E-8" not in failed(S.scenario("x", "D4", [ot]))
    hidden = dict(ot, rear_approach=False)  # an undeclared approach from the blind sector
    assert "E-8" in failed(S.scenario("x", "D4", [hidden]))
    close = S.straight("o1", 0.2, (-6.0, 1.5), (1.0, 0.0), 0.4, (3.0, 1.5), 91.0, rear=True)
    assert "E-8" in failed(S.scenario("x", "D4", [close]))


def test_escape_space_and_passability():
    gate = [S.box("g0", (2.5, 2.4), (0.4, 2.0)), S.box("g1", (2.5, -2.4), (0.4, 2.0))]
    pocket = S.scenario("x", "D5", [S.crossing("o1", 0.4, 4.5, True, 0.4, 95.0)], boxes=gate)
    assert "E-9" in failed(pocket, O.plan(pocket))
    parked = S.scenario("x", "D3", [S.stop_and_go("o1", 0.4, 4.0, True, 0.3, 91.0, hold=40.0)])
    assert "E-7" in failed(parked, O.plan(parked))


# ---- schedule, parameters, records ----------------------------------------------------------------------------------
def test_schedule_blocks_are_balanced_and_seeded():
    fam = {s["id"]: s["family"] for s in SCEN}
    for name, order in SCHED["blocks"].items():
        assert len(order) == 16 and sum(fam[i] != "S" for i in order) == 13
        c = Counter(fam[i] for i in order)
        assert c == {"D1": 4, "D2": 3, "D3": 2, "D4": 2, "D5": 2, "S": 3}, name
    assert set(SCHED["reference_flights_full_validation"]) == {"D1-1", "D2-1", "D3-1", "D4-1", "D5-1"}
    assert not set(SCHED["v3"]) & set(SCHED["blocks"]["A"] + SCHED["blocks"]["B"])
    a = next(s for s in SCEN if s["id"] == "D1-1")["note"]
    assert "left" in a


def test_d1_blocks_balance_side_speed_and_phase():
    notes = {s["id"]: s["note"] for s in SCEN}
    for order in SCHED["blocks"].values():
        d1 = [notes[i] for i in order if i.startswith("D1")]
        assert sum("left" in n for n in d1) == 2 and sum("0.4 m/s" in n for n in d1) == 2 and sum("early" in n for n in d1) == 2


def test_stack_params_carry_the_contract_values():
    c = PARAMS["contract_derived"]
    assert c["prediction"]["horizon_s"] == E.C["t_h"] == 18.0
    assert c["envelope_assumed"] == {"obstacle_speed_max_m_s": E.C["v_max"], "obstacle_accel_max_m_s2": E.C["a_max"]}
    assert (c["prediction"]["e_p_m"], c["prediction"]["e_v_m_s"]) == (0.15, 0.10)
    assert c["blind_zones"]["lidar_half_angle_rad"] == E.C["lidar_half_rad"]
    assert c["r_infl_m"] == E.C["r_infl"] and c["transit_speed_m_s"] == E.C["v_v"]
    assert E.C["reach"] == pytest.approx(0.2 * (E.C["t_warn"] - E.C["t_react"] - E.C["t_brake"]))


def test_braking_records_before_and_after_a1():
    orig = json.loads((REPO / "docs/evidence/v3_sim_p9_m1_braking.json").read_text())
    a1 = json.loads((REPO / "docs/evidence/v3_sim_p9_m1_braking_a1.json").read_text())
    assert not orig["e11_met"] and a1["e11_met"] and SPECS["braking_e11_met"]
    assert orig["summary"] == a1["summary"] and a1["summary"]["t_stop_s"]["n"] == 22
    assert a1["limits"]["t_stop_s_max"] == 2.5 and a1["limits"]["d_stop_m_max"] == 0.30


def test_specs_modules_import_no_stack_code():
    allowed = {"argparse", "hashlib", "heapq", "json", "math", "numpy", "pathlib", "random", "sys",
               "p9_envelope", "p9_oracle", "p9_scenarios"}
    for name in ("p9_envelope", "p9_oracle", "p9_scenarios", "p9_specs", "p9_braking"):
        tree = ast.parse((P9 / "specs" / (name + ".py")).read_text())
        mods = {a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        mods |= {n.module.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
        assert mods <= allowed, (name, mods - allowed)


def test_bundle_hashes_match_the_files():
    import hashlib
    for key, rel in (("scenarios", "configs/p9_scenarios.json"), ("schedule", "configs/p9_schedule.json")):
        assert SPECS["files_sha256"][key] == hashlib.sha256((P9 / rel).read_bytes()).hexdigest()
    for code, digest in SPECS["code_sha256"].items():
        assert hashlib.sha256((REPO / code).read_bytes()).hexdigest() == digest, code
