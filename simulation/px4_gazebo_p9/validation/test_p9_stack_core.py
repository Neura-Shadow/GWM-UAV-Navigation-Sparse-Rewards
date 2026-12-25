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


def test_rays_passing_an_edge_do_not_erase_it():
    g = grid()
    for k in range(20):  # one ray hits the edge cell, five pass through the same cell
        g.integrate((0.0, 0.0), [(2.05, 0.05)] + [(5.0, 0.12 + 0.001 * n) for n in range(5)], [True] + [False] * 5, 1.0 + 0.1 * k)
        assert g.tri_state().state(2.05, 0.05) == OCCUPIED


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


def test_the_fixed_radius_fit_never_ends_on_the_sensor_side():
    ang = np.linspace(math.pi - 1.0, math.pi + 1.0, 12)  # the arc a sensor at the origin sees of a cylinder at (6, 0)
    arc = np.stack([6.0 + 0.2 * np.cos(ang), 0.2 * np.sin(ang)], axis=1)
    for guess in ((6.0, 0.0), (5.6, 0.0), (5.7, 0.1), (9.0, 2.0)):
        assert np.allclose(T.fit_centre_fixed_radius(arc, (0.0, 0.0), 0.2, guess), (6.0, 0.0), atol=1e-3), guess


def test_a_standing_obstacle_is_confirmed_again_after_the_start_scan():
    """E-10: it leaves the lidar's coverage for 9 s of the scan, long enough for its cells to become static."""
    s = SC.scenario("t", "D3", [SC.turn_off("o1", 0.4, 3.5, True)])
    g, tr, rng, err = grid(), T.Tracker(PARAMS), np.random.default_rng(7), L.PoseError(11)
    for sim in np.round(np.arange(39.0, 74.0, 0.1), 6):
        yaw = (math.radians(10.0) * (sim - 39.0) + math.pi) % (2 * math.pi) - math.pi
        r, amin, astep = L.lidar_scan(s, sim, -err(sim), yaw, rng)
        ends, hits, _, _ = F.lidar_rays(r, amin, astep, (0.0, 0.0), yaw, 0.1, 30.0, 6.0)
        g.integrate((0.0, 0.0), ends, hits, sim)
        tr.update(sim, ends[hits], (0.0, 0.0), yaw, lambda p: g.static_points(p, sim))
        if abs(yaw) < 2.2 and (sim < 60.0 or sim > 63.0):  # in view, more than 1.0 s after it came back
            assert sim < 40.0 or any(t.status == T.CONFIRMED and math.dist(t.position(), (3.5, 0.0)) < 0.5 for t in tr.tracks), sim


def test_a_blind_track_is_never_taken_over_by_a_wall():
    """A BLIND track's gate is wide (E-2). A wall inside it must not become the track; its own cylinder must."""
    def arc(c, r=0.2):
        a = math.atan2(c[1], c[0]) + math.pi + np.linspace(-1.2, 1.2, 14)
        return np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], axis=1)
    tr = T.Tracker(PARAMS)
    at = lambda t: (-2.0 - 0.3 * t, 2.6)  # noqa: E731  it leaves the lidar's coverage (134.5 deg) toward the rear
    for k in range(13):
        tr.update(0.1 * k, arc(at(0.1 * k)), (0.0, 0.0), 0.0)
    for k in range(13, 60):
        out = tr.update(0.1 * k, np.zeros((0, 2)), (0.0, 0.0), 0.0)
    assert [t["status"] for t in out] == ["BLIND"]
    wall = np.stack([np.linspace(-3.0, -2.2, 20), np.full(20, 3.2)], axis=1)
    out = tr.update(6.0, wall, (0.0, 0.0), 0.0)
    assert [t["status"] for t in out] == ["BLIND"]
    out = tr.update(6.1, arc((-1.9, 2.9)), (0.0, 0.0), 0.0)
    assert [t["status"] for t in out] == ["CONFIRMED"]


def test_a_parked_cylinder_is_recognised_as_soon_as_it_moves():
    """E-10: an obstacle that has stood still for long is given to S2 within 1.0 s of starting; a still one never is."""
    s = SC.scenario("t", "D1", [SC.crossing("o1", 0.4, 4.0, True, 0.3, 100.0, y0=6.0)])
    start = next(lg["t0"] for lg in s["obstacles"][0]["legs"] if np.hypot(*lg["a"]) > 0)
    g, tr, rng, err = grid(), T.Tracker(PARAMS), np.random.default_rng(1), L.PoseError(3)
    first = None
    for sim in np.round(np.arange(start - 25.0, start + 3.0, 0.1), 6):
        r, amin, astep = L.lidar_scan(s, sim, -err(sim), 0.0, rng)
        ends, hits, _, _ = F.lidar_rays(r, amin, astep, (0.0, 0.0), 0.0, 0.1, 30.0, 6.0)
        g.integrate((0.0, 0.0), ends, hits, sim)
        if tr.update(sim, ends[hits], (0.0, 0.0), 0.0, lambda p: g.static_points(p, sim)) and first is None:
            first = sim
    assert first is not None and start < first <= start + 1.2  # 0.2 s to reach 0.05 m/s, then at most 1.0 s


def test_an_occluded_track_is_kept_as_blind():
    """S3: unseen is not gone. A crossing cylinder that passes behind a box is kept, then followed again."""
    s = SC.scenario("t", "D1", [SC.crossing("o1", 0.2, 5.0, True, 0.4, 100.0)], boxes=[SC.box("b", (2.5, 0.0), (0.4, 1.6))])
    g, tr, rng = grid(), T.Tracker(PARAMS), np.random.default_rng(1)
    seen = []
    for sim in np.arange(86.0, 112.0, 0.1):
        r, amin, astep = L.lidar_scan(s, sim, np.zeros(2), 0.0, rng)
        ends, hits, _, _ = F.lidar_rays(r, amin, astep, (0.0, 0.0), 0.0, 0.1, 30.0, 6.0)
        g.integrate((0.0, 0.0), ends, hits, sim)
        tracks = tr.update(sim, ends[hits], (0.0, 0.0), 0.0, lambda p: g.static_points(p, sim))
        seen.append((sim, [(t["id"], t["status"]) for t in tracks]))
    hidden = [x for sim, x in seen if 97.5 <= sim <= 102.0]
    assert hidden and all(x and x[0][1] == "BLIND" for x in hidden)
    after = [x for sim, x in seen if sim >= 108.0]
    assert all(len(x) == 1 and x[0][1] == "CONFIRMED" for x in after)


def test_a_stopped_track_stays_a_track_and_is_reachable():
    sc = SC.scenario("x", "D3", [SC.stop_and_go("o1", 0.4, 3.5, True, 0.3, 80.0)])
    rows = run_tracker(sc, 55.0, 90.0)
    t, snap = rows[-1]
    assert snap and snap[0]["at_rest"] and snap[0]["reachable"] and snap[0]["motion_direction"] is not None


# ---- safety -----------------------------------------------------------------------------------------------------------
NOW = 80.0


def track(p, v, r=0.4, reachable=False, direction=None, status="CONFIRMED", lag=0.0, at_rest=False, changed=False):
    """A track record as the tracker gives it at NOW: `position` is already predicted to NOW."""
    return {"id": 1, "status": status, "position": list(p), "velocity": list(v), "radius": r, "last_update_sim_s": NOW - lag,
            "reachable": reachable, "at_rest": at_rest, "velocity_changed": changed, "motion_direction": direction}


def footprint_distance(tr, terms=None, moving=True, still_s=0.0):
    tau = SA.taus(PARAMS)
    return SA.Predictions([tr], tau, PARAMS, NOW, {**SA.PRE_A2, **(terms or {})}, still_s).distances(np.zeros((len(tau), 2)), moving)[0]


def test_footprint_terms():
    d = footprint_distance(track((5.0, 0.0), (-0.1, 0.0)))
    # centre approaches at 0.1 m/s; body 0.4 + 0.15 + 0.1 tau
    assert d[0] == pytest.approx(5.0 - 0.55) and d[-1] == pytest.approx(5.0 - 1.8 - (0.55 + 1.8))


def test_an_unobserved_track_is_extrapolated_once():
    seen = footprint_distance(track((5.0, 0.0), (-0.1, 0.0)))
    blind = footprint_distance(track((5.0, 0.0), (-0.1, 0.0), status="BLIND", lag=4.0))
    assert np.allclose(seen - blind, 0.1 * 4.0)  # same centre; only e_v has grown for 4 s more


def test_a_snapshot_older_than_the_decision_is_carried_forward():
    """In flight, the decision comes up to 0.25 s after the snapshot; the track keeps moving in between."""
    moving = dict(track((5.0, 0.0), (-0.4, 0.0)), last_update_sim_s=NOW - 0.2, sim_s=NOW - 0.2)
    d = footprint_distance(moving)
    assert d[0] == pytest.approx(5.0 - 0.4 * 0.2 - (0.55 + 0.1 * 0.2))


def random_motion(rng, a, vmax, dt=0.05, horizon=18.0):
    """Positions of one random trajectory inside E-2 and E-3, from the origin, with its initial velocity."""
    ang = rng.uniform(0, 2 * math.pi)
    v = rng.choice([0.0, rng.uniform(0.02, vmax)]) * np.array([math.cos(ang), math.sin(ang)])
    t = np.arange(0, horizon + 1e-9, dt)
    p, v0, acc = np.zeros((len(t), 2)), v.copy(), np.zeros(2)
    for k in range(1, len(t)):
        if k % 20 == 1:
            th = rng.uniform(0, 2 * math.pi)
            acc = a * rng.uniform(0.5, 1.0) * np.array([math.cos(th), math.sin(th)])
        nv = v + acc * dt
        nv = v if np.hypot(*nv) > vmax else nv  # the envelope forbids it: coast
        p[k], v = p[k - 1] + 0.5 * (v + nv) * dt, nv
    return t, p, v0


def test_the_reachable_set_contains_every_envelope_motion():
    """Property: no E-2/E-3 trajectory ever leaves the set, at any horizon."""
    c = PARAMS["contract"]["envelope_assumed"]
    a, vmax = c["obstacle_accel_max_m_s2"], c["obstacle_speed_max_m_s"]
    rng = np.random.default_rng(4)
    for _ in range(80):
        t, p, v0 = random_motion(rng, a, vmax)
        assert np.all(SA.N @ p.T <= SA.reach_support(v0, t, a, vmax) + 1e-9)


def test_the_terms_of_amendment_a2():
    moving = track((6.0, 0.0), (0.0, 0.0))
    assert footprint_distance(moving)[-1] == pytest.approx(6.0 - (0.55 + 1.8))
    terms = {"growth_hold_s": 1.5, "growth_move_s": 4.0}
    assert footprint_distance(moving, terms)[-1] == pytest.approx(6.0 - (0.55 + 0.4))
    assert footprint_distance(moving, terms, moving=False)[-1] == pytest.approx(6.0 - (0.55 + 0.15))
    # e_p is left out only for a holding plan whose target has been still for settle_s
    settle = {**terms, "settle_s": 2.5}
    d = footprint_distance(moving, settle, moving=False)
    assert d[0] == pytest.approx(6.0 - 0.55) and d[-1] == pytest.approx(6.0 - (0.40 + 0.15))
    assert footprint_distance(moving, settle, moving=False, still_s=2.5)[0] == pytest.approx(6.0 - 0.40)
    assert np.allclose(footprint_distance(moving, settle, still_s=9.0), footprint_distance(moving, terms))
    rest = track((6.0, 0.0), (0.0, 0.0), reachable=True, at_rest=True)
    # from rest, 4 s reach 0.4 * 4 - 0.32 = 1.28 m
    assert footprint_distance(rest, terms)[-1] == pytest.approx(6.0 - 1.28 - (0.55 + 0.4))
    # a BLIND obstacle that was passing at 3 m stays on its line, at any speed, instead of turning toward the vehicle
    blind = track((-2.0, 3.0), (0.2, 0.0), reachable=True, status="BLIND", lag=3.0, direction=(1.0, 0.0))
    d = footprint_distance(blind, {"blind_path": True, **terms}, moving=False)
    assert d.min() == pytest.approx(3.0 - (0.55 + 0.1 * 4.5)) and footprint_distance(blind).min() < 0


def test_a_flight_uses_amendment_a2_from_the_bound_parameters():
    a2 = {"growth_hold_s": 1.5, "growth_move_s": 4.0, "settle_s": 2.5, "blind_path": True, "last_resort_best": True}
    assert SA.flight_terms(PARAMS) == a2 and S9.Supervisor9(P4C, PARAMS, 75.0).s2_terms == a2
    assert SA.Predictions([], SA.taus(PARAMS), PARAMS, NOW).terms == a2
    e, pr = PARAMS["contract"]["envelope_assumed"], PARAMS["contract"]["prediction"]
    assert pr["growth_move_s"] == SC.E.C["t_react"] + SC.E.C["t_brake"] and pr["growth_hold_s"] == SC.E.C["t_react"]
    assert pr["settle_s"] == SC.E.C["t_brake"] and e["obstacle_speed_max_m_s"] == 0.40


def test_the_last_resort_moves_away_instead_of_holding():
    """A2-4: an obstacle driving at a held vehicle raises `no_safe_action`, and the vehicle moves off its line."""
    g = free_world()
    attacker = [track((2.2, 0.0), (-0.4, 0.0), r=0.4, reachable=True, changed=True, direction=(-1.0, 0.0))]
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, attacker))
    assert any(e["event"] == "p9_no_safe_action" for e in d["events"])
    assert d["kind"] == "no_safe_action" and d["action"] == P4.TRANSLATE and abs(math.sin(d["heading"])) > 0.5
    old = S9.Supervisor9(P4C, PARAMS, 75.0, SA.PRE_A2).step(inputs(g, attacker))
    assert old["kind"] == "no_safe_action" and old["action"] == P4.HOLD


def test_hold_is_checked_like_any_plan():
    tau = SA.taus(PARAMS)
    assert not SA.Predictions([track((4.0, 0.0), (-0.3, 0.0))], tau, PARAMS, NOW).hold((0.0, 0.0))["clear"]
    pred = SA.Predictions([track((4.0, -0.0), (-0.1, 0.0), r=0.2)], tau, PARAMS, NOW)
    assert pred.segment((0.0, 0.0), (0.0, 1.5))["margin"] is not None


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
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, [], target=(8.0, 0.0)))
    assert d["state"] == S9.NORMAL and d["kind"] == "at_goal" and d["action"] == P4.HOLD
    # a crossing ahead placed (by search) where holding is clear but every progress candidate is S2-blocked
    tau = SA.taus(PARAMS)
    ctx = P4.Context((0.0, 0.0), (0.0, 0.0), 0.0, (8.0, 0.0), (0.0, 0.0), 0.0, P4C["geofence"])
    rows = [r for r in P4.evaluate_candidates(g, P4.traversed_mask(g, [(0.0, 0.0)], 0.39), ctx, P4C["planner"], 0.25)
            if r["valid"] and r["progress"] > P4C["planner"]["min_progress_m"]]
    crossing = None
    for x, y in ((x, y) for y in (3.6, 2.8, 2.0, 1.2) for x in np.arange(1.5, 6.0, 0.05)):
        trk = [track((x, y), (0.0, -0.2), r=0.4)]
        pred = SA.Predictions(trk, tau, PARAMS, NOW)
        free = [r for r in rows if pred.segment((0.0, 0.0), r["end"])["clear"] and pred.stop_clear((0.0, 0.0), r["end"], 4.0)]
        if pred.hold((0.0, 0.0))["clear"] and not free:
            crossing = trk
            break
    assert crossing is not None
    d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, crossing))
    assert d["state"] == S9.YIELD and d["action"] == P4.HOLD and d["hold_s2"]["clear"]
    # head-on at the vehicle, found by search: holding is unsafe, every progress action is blocked, a sidestep is clear
    for x, y, v in ((x, y, v) for v in (0.2, 0.3, 0.4) for x in np.arange(5.0, 9.0, 0.25) for y in (0.0, 0.3, 0.6)):
        d = S9.Supervisor9(P4C, PARAMS, 75.0).step(inputs(g, [track((x, y), (-v, 0.0), r=0.4)], target=(3.0, 0.0)))
        if d["state"] == S9.SIDESTEP and d["s2"]["clear"]:
            break
    assert d["state"] == S9.SIDESTEP and d["action"] == P4.TRANSLATE and d["s2"]["clear"]
    assert not d["hold_s2"]["clear"] and not d["events"]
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
