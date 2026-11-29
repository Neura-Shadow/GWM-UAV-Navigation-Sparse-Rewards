"""V1 item 1: unit and property tests of the P9-F offline core (fusion, tracker, safety, supervisor). Nothing runs."""
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "ros2_ws/src/gwm_dynamic_navigation"),
                str(REPO / "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance"), str(P9 / "specs"), str(P9 / "v1")]
from gwm_dynamic_navigation import fusion as F, params as PR, safety as SA, supervisor9 as S9, tracker as T  # noqa: E402
from gwm_obstacle_avoidance import planner as P4  # noqa: E402
from gwm_obstacle_avoidance.local_map import FREE, OCCUPIED, UNKNOWN  # noqa: E402
import p9_lidar_sim as L  # noqa: E402
import p9_scenarios as SC  # noqa: E402

PARAMS = PR.load()
P4C = json.loads((REPO / "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml").read_text())


def grid():
    return F.FusionGrid.around((0.0, 0.0), P4C["geofence"], P4C["perception"]["grid_margin_m"], PARAMS["impl"])


# ---- parameters ------------------------------------------------------------------------------------------------------
def test_params_come_from_the_bound_file_and_the_m2_file():
    assert PARAMS["contract"]["prediction"]["horizon_s"] == 18.0 and PARAMS["contract"]["r_infl_m"] == 1.0
    assert PARAMS["impl"]["tracker"]["confirm_hits"] == 5 and PARAMS["impl"]["planner"]["translation_authority_half_angle_deg"] == 120.0
    stack = json.loads((P9 / "configs/p9_stack_params.json").read_text())
    assert PARAMS["contract"] == stack["contract_derived"]  # never overridden by the M2 file


# ---- fusion -----------------------------------------------------------------------------------------------------------
def test_rays_clear_and_mark_and_unseen_stays_unknown():
    g = grid()
    g.integrate((0.0, 0.0), [(3.0, 0.0), (0.0, 2.0)], [True, False], 1.0)
    t = g.tri_state()
    assert t.state(1.5, 0.05) == FREE and t.state(0.05, 1.0) == FREE
    for _ in range(2):
        g.integrate((0.0, 0.0), [(3.0, 0.0)], [True], 1.1)
    assert g.tri_state().state(3.0, 0.0) == OCCUPIED
    assert g.tri_state().state(5.0, -2.0) == UNKNOWN  # never observed


def test_integration_is_order_independent():
    a, b = grid(), grid()
    rays = [((0.0, 0.0), (2.0, 1.0), True), ((0.0, 0.0), (2.0, -1.0), False), ((0.0, 0.0), (2.1, 1.0), True)]
    a.integrate((0.0, 0.0), [r[1] for r in rays], [r[2] for r in rays], 1.0)
    b.integrate((0.0, 0.0), [r[1] for r in rays[::-1]], [r[2] for r in rays[::-1]], 1.0)
    assert np.array_equal(a.L, b.L)


def test_free_space_clears_a_passed_obstacle_and_keeps_a_hit_one():
    g = grid()
    for k in range(5):
        g.integrate((0.0, 0.0), [(2.0, 0.0), (0.0, 2.0)], [True, True], 1.0 + 0.1 * k)
    assert g.tri_state().state(2.0, 0.0) == OCCUPIED
    for k in range(10):  # the obstacle at (2, 0) has gone: rays pass through to 4 m; (0, 2) is still hit
        g.integrate((0.0, 0.0), [(4.0, 0.0), (0.0, 2.0)], [False, True], 2.0 + 0.1 * k)
    t = g.tri_state()
    assert t.state(2.0, 0.0) == FREE and t.state(0.0, 2.0) == OCCUPIED


def test_persistent_occupied_needs_time():
    g = grid()
    for k in range(40):
        g.integrate((0.0, 0.0), [(2.0, 0.0)], [True], 1.0 + 0.1 * k)
    i, j, _ = g.index([(2.0, 0.0)])
    assert g.persistent_occupied(4.9)[i[0], j[0]] and not g.persistent_occupied(1.5)[i[0], j[0]]


def test_lidar_rays_classify_returns():
    r = np.array([2.0, np.inf, 0.05, np.nan, 40.0])
    ends, hits, _, _ = F.lidar_rays(r, -0.1, 0.05, (0.0, 0.0), 0.0, 0.1, 30.0, 6.0)
    assert hits.tolist() == [True, False, False] and len(ends) == 3  # below min and NaN skipped; >max clears
    assert np.hypot(*ends[1]) == pytest.approx(6.0)


# ---- tracker ----------------------------------------------------------------------------------------------------------
def run_tracker(scenario, t0, t1, sensor=(0.0, 0.0), yaw=0.0, dt=0.1, seed=3):
    g, tr = grid(), T.Tracker(PARAMS)
    rng = np.random.default_rng(seed)
    out = []

    def static_cells(points):
        return g.static_points(points, state["t"])
    state = {}
    t = t0
    while t <= t1 + 1e-9:
        state["t"] = t
        ranges, amin, astep = L.lidar_scan(scenario, t, np.array(sensor), yaw, rng)
        ends, hits, _, _ = F.lidar_rays(ranges, amin, astep, sensor, yaw, 0.1, 30.0, 6.0)
        g.integrate(sensor, ends, hits, t)
        out.append((t, tr.update(t, ends[hits], sensor, yaw, static_cells)))
        t = round(t + dt, 6)
    return out


def test_tracker_confirms_and_estimates_a_crossing_cylinder():
    sc = SC.scenario("x", "D1", [SC.crossing("o1", 0.4, 4.0, True, 0.4, 95.0)])
    rows = run_tracker(sc, 70.0, 95.0)
    first = next(t for t, snap in rows if snap)
    assert first <= 70.0 + 3.0  # confirmed and seen to move within a few seconds of visibility
    errs = []
    for t, snap in rows:
        if t < first + 1.0 or not snap:
            continue
        p, v = SC.E.state(sc["obstacles"][0], [t])
        tr = min(snap, key=lambda s: np.hypot(*(np.array(s["position"]) - p[0])))
        errs.append((np.hypot(*(np.array(tr["position"]) - p[0])), np.hypot(*(np.array(tr["velocity"]) - v[0])),
                     abs(tr["radius"] - 0.4)))
    e = np.array(errs)
    assert np.percentile(e[:, 0], 95) <= 0.15 and np.percentile(e[:, 1], 95) <= 0.10 and np.percentile(e[:, 2], 95) <= 0.10


def test_static_boxes_are_never_given_to_s2():
    sc = SC.scenario("x", "S", [], boxes=[SC.box("b0", (3.0, 0.5), (0.4, 0.4)), SC.box("b1", (2.0, -1.5), (1.0, 0.3))])
    rows = run_tracker(sc, 0.0, 8.0)
    assert all(not snap for _, snap in rows)


def test_a_stopped_track_stays_a_track_and_is_reachable():
    sc = SC.scenario("x", "D3", [SC.stop_and_go("o1", 0.4, 3.5, True, 0.3, 80.0)])
    rows = run_tracker(sc, 55.0, 90.0)
    t, snap = rows[-1]
    assert snap and snap[0]["at_rest"] and snap[0]["reachable"] and snap[0]["motion_direction"] is not None


# ---- safety -----------------------------------------------------------------------------------------------------------
def track(p, v, r=0.4, reachable=False, direction=None, status="CONFIRMED"):
    return {"id": 1, "status": status, "position": list(p), "velocity": list(v), "radius": r, "last_update_sim_s": 0.0,
            "reachable": reachable, "motion_direction": direction}


def test_footprint_terms():
    tau = SA.taus(PARAMS)
    d = SA.distances(np.zeros((len(tau), 2)), tau, [track((5.0, 0.0), (-0.1, 0.0))], PARAMS)
    # centre approaches at 0.1 m/s; body 0.4 + 0.15 + 0.1 tau
    assert d[0, 0] == pytest.approx(5.0 - 0.55) and d[0, -1] == pytest.approx(5.0 - 1.8 - (0.55 + 1.8))


def test_reachable_growth_modes():
    tau = SA.taus(PARAMS)
    q = np.zeros((len(tau), 2))
    tr = track((6.0, 0.0), (0.0, 0.0), reachable=True, direction=(1.0, 0.0))
    full = SA.distances(q, tau, [tr], PARAMS, "contract")[0]
    capped = SA.distances(q, tau, [tr], PARAMS, "capped", 4.0)[0]
    directional = SA.distances(q, tau, [tr], PARAMS, "directional", 4.0)[0]
    assert full[-1] < capped[-1] < directional[-1]
    # moving away (+x) cannot come back toward the origin under E-5: only the body grows
    assert directional[-1] == pytest.approx(6.0 - (0.55 + 1.8))


def test_a2_study_mode_caps_the_velocity_uncertainty_growth():
    tau = SA.taus(PARAMS)
    q = np.zeros((len(tau), 2))
    tr = track((6.0, 0.0), (0.0, 0.0))
    contract = SA.distances(q, tau, [tr], PARAMS, "contract")[0]
    a2 = SA.distances(q, tau, [tr], PARAMS, "a2", 4.0, 11.0)[0]
    assert contract[-1] == pytest.approx(6.0 - (0.55 + 1.8)) and a2[-1] == pytest.approx(6.0 - (0.55 + 1.1))
    assert np.allclose(contract[tau <= 11.0], a2[tau <= 11.0])


def test_the_flight_default_is_the_contract_s2():
    import inspect
    assert inspect.signature(SA.check).parameters["mode"].default == "contract"
    assert S9.Supervisor9(P4C, PARAMS, 75.0).s2[0] == "contract"


def test_hold_is_checked_like_any_plan():
    tau = SA.taus(PARAMS)
    head_on = [track((4.0, 0.0), (-0.3, 0.0))]
    assert not SA.hold_check((0.0, 0.0), tau, head_on, PARAMS)["clear"]
    side = SA.segment_check((0.0, 0.0), (0.0, 1.5), tau, [track((4.0, -0.0), (-0.1, 0.0), r=0.2)], PARAMS)
    assert side["margin"] is not None


# ---- supervisor -------------------------------------------------------------------------------------------------------
def free_world():
    g = grid()
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    ends = np.stack([6.0 * np.cos(angles), 6.0 * np.sin(angles)], axis=1)
    for k in range(3):
        g.integrate((0.0, 0.0), ends, np.zeros(len(ends), bool), 1.0 + 0.1 * k)
        g.integrate((4.0, 0.0), ends + (4.0, 0.0), np.zeros(len(ends), bool), 1.0 + 0.1 * k)
    return g.tri_state()


def inputs(g, tracks, sim=80.0, target=(0.0, 0.0)):
    traversed = P4.traversed_mask(g, [target], 0.39)
    return {"sim": sim, "snapshot": {"acquisition_sim_s": sim, "calibration_identity": "c"},
            "adapter_health": {"status": "fresh", "sim_s": sim, "calibration_identity": "c"},
            "lidar_health": {"status": "fresh", "sim_s": sim}, "consecutive_unusable": 0, "reset_sim": None,
            "grid": g, "traversed": traversed, "vehicle": target, "vehicle_yaw": 0.0, "target": target,
            "goal": (8.0, 0.0), "origin": (0.0, 0.0), "geofence": P4C["geofence"], "tracks": tracks}


def test_supervisor_progress_yield_sidestep_and_no_safe_action():
    g = free_world()
    sup = S9.Supervisor9(P4C, PARAMS, 75.0)
    assert sup.step(inputs(g, []))["state"] == S9.NORMAL
    # a crossing ahead placed (by search) where holding is clear but every progress candidate is S2-blocked
    tau = SA.taus(PARAMS)
    ctx = P4.Context((0.0, 0.0), (0.0, 0.0), 0.0, (8.0, 0.0), (0.0, 0.0), 0.0, P4C["geofence"])
    rows = [r for r in P4.evaluate_candidates(g, P4.traversed_mask(g, [(0.0, 0.0)], 0.39), ctx, P4C["planner"], 0.25)
            if r["valid"] and r["progress"] > P4C["planner"]["min_progress_m"]]
    crossing = None
    for x in np.arange(2.5, 6.0, 0.05):
        trk = [track((x, 3.6), (0.0, -0.2), r=0.4)]
        if SA.hold_check((0.0, 0.0), tau, trk, PARAMS)["clear"] and \
                not any(SA.segment_check((0.0, 0.0), r["end"], tau, trk, PARAMS)["clear"] for r in rows):
            crossing = trk
            break
    assert crossing is not None
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, crossing))
    assert d["state"] == S9.YIELD and d["action"] == P4.HOLD and d["hold_s2"]["clear"]
    head_on = [track((9.0, 0.0), (-0.2, 0.0), r=0.2)]  # holding at x = 3 m is unsafe within 18 s; a sidestep is not
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, head_on, target=(3.0, 0.0)))
    assert d["state"] == S9.SIDESTEP and d["action"] == P4.TRANSLATE and d["s2"]["clear"]
    assert not d["hold_s2"]["clear"]
    surrounded = [track((1.2, 0.0), (-0.4, 0.0), r=0.4), track((-1.2, 0.0), (0.4, 0.0), r=0.4),
                  track((0.0, 1.2), (0.0, -0.4), r=0.4), track((0.0, -1.2), (0.0, 0.4), r=0.4)]
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, surrounded))
    assert d["kind"] == "no_safe_action" and any(e["event"] == "p9_no_safe_action" for e in d["events"])


def test_supervisor_staleness_and_deadlines():
    g = free_world()
    sup = S9.Supervisor9(P4C, PARAMS, 75.0)
    stale = inputs(g, [track((1.5, 0.0), (0.0, 0.0), r=0.2)], sim=80.0)
    stale["lidar_health"] = {"status": "stale", "sim_s": 79.0}
    d = sup.step(stale)
    assert d["state"] == S9.HOLD and d["frozen_yaw"] and d["stale"] == "lidar_not_fresh"
    assert any(e["event"] == "p9_safety_unverified_stale" for e in d["events"])
    later = dict(stale, sim=90.5)
    assert sup.step(later)["state"] == S9.ABORT
    sup2 = S9.Supervisor9(P4C, PARAMS, 75.0)
    assert sup2.step(inputs(g, [], sim=75.0 + 151.0))["reason"] == "transit_deadline"
