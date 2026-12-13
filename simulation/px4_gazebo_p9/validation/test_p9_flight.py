"""P9 mission, perception core, nodes and H10, offline: the whole stack on synthetic PX4 state and sensors.

PX4 state, depth rendering and the ideal vehicle come from the P4 test harness (`tests/p4_synthetic.py`), the lidar from
the V1 simulator. Nothing is launched.
"""
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(REPO / "tests"), str(P9 / "ros2_ws/src/gwm_dynamic_navigation"), str(P9 / "specs"), str(P9 / "v1"),
                str(P9 / "validation"), str(P9 / "scripts")]
import p4_synthetic as syn  # noqa: E402
from gwm_dynamic_navigation import ledger as LG, mission9 as M9, params as PR, perception9 as P9P  # noqa: E402
from gwm_obstacle_avoidance.mission import yaw_enu_from_ned  # noqa: E402
from gwm_px4_control import contracts as p2_contracts, timing  # noqa: E402
import p9_envelope as E  # noqa: E402
import p9_h10_check as H10  # noqa: E402
import p9_lidar_sim as L  # noqa: E402
import p9_nodes  # noqa: E402
import p9_scenarios as SC  # noqa: E402

P2 = p2_contracts.load_config(syn.SIM / "configs/p2_control.yaml")
P4C, SENSORS, PARAMS = syn.p4_config(), syn.sensors(), PR.load()
COLUMNS = np.arange(2, 640, 4)


def info_fields():
    fx = syn.FX
    return {"width": 640, "height": 480, "distortion_model": "plumb_bob", "d": [0.0] * 5, "k": [fx, 0, 320, 0, fx, 240, 0, 0, 1],
            "p": [fx, 0, 320, 0, 0, fx, 240, 0, 0, 0, 1, 0], "r": [1, 0, 0, 0, 1, 0, 0, 0, 1], "binning_x": 0, "binning_y": 0,
            "roi": {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False}}


class Rig:
    """Ideal vehicle; depth and lidar at 10 Hz through `P9Processor`; mission ticks at 20 Hz from the map scan on."""

    def __init__(self, scenario, start_sim):
        self.s, self.sim, self.wall, self.n = scenario, start_sim, start_sim, 0
        self.scene, self.rng = syn.boxes_3d(scenario["boxes"]), np.random.default_rng(1)
        self.p = P9P.P9Processor(SENSORS, P4C, PARAMS, "rig")
        assert self.p.on_camera_info(info_fields())
        self.cache = timing.StateCache(P2)
        m = self.m = M9.P9Mission(P2, P4C, PARAMS, self.cache, 0.0, True)
        m.origin, m.initial_yaw, m.yaw_target, m.target = (0.0, 0.0, 0.0), math.pi / 2, math.pi / 2, (0.0, 0.0, -2.0)
        m.handover, m.start_sim, m.state, m.enter_sim, m.enter_wall = {"completed_sim_s": 1.0}, 1.0, "MAP_SCAN", self.sim, self.wall
        m.positions = [(0.0, 0.0)]
        m.on_adapter_health({"status": "fresh", "calibration_identity": None, "sim_s": 1e9})
        self.maps, self.events, self.lidar_on = [], [], True
        self.publish_state()
        self.perceive()

    def pose(self):
        n, e, d = self.m.target
        return (e, n, -d), yaw_enu_from_ned(self.m.yaw_target)

    def publish_state(self):
        (x, y, z), yaw_ned, stamp = self.pose()[0], self.m.yaw_target, int(self.sim * 1e6)
        self.cache.clock(self.sim, self.wall)
        position = {"timestamp": stamp, "timestamp_sample": stamp, "x": y, "y": x, "z": -z, "vx": 0.0, "vy": 0.0, "vz": 0.0,
                    "xy_valid": True, "z_valid": True, "v_xy_valid": True, "v_z_valid": True, "heading": yaw_ned,
                    "heading_good_for_control": True, "xy_reset_counter": 0, "z_reset_counter": 0, "heading_reset_counter": 0,
                    "vxy_reset_counter": 0, "vz_reset_counter": 0, "ref_timestamp": 1000000}
        q = {"timestamp": stamp, "timestamp_sample": stamp, "quat_reset_counter": 0,
             "q": [math.cos(yaw_ned / 2), 0.0, 0.0, math.sin(yaw_ned / 2)]}
        self.p.on_position(position)
        self.p.on_attitude(q)
        drop = ("timestamp_sample", "heading")
        messages = {"vehicle_local_position": {k: v for k, v in position.items() if k not in drop},
                    "vehicle_attitude": {k: v for k, v in q.items() if k not in drop},
                    "vehicle_status": {"timestamp": stamp, "arming_state": 2, "nav_state": 14, "system_id": 72, "component_id": 1,
                                       "failsafe": False, "pre_flight_checks_pass": True},
                    "vehicle_land_detected": {"timestamp": stamp, "landed": False},
                    "estimator_status_flags": {"timestamp": stamp, "cs_tilt_align": True, "cs_yaw_align": True},
                    "failsafe_flags": {"timestamp": stamp, "local_position_invalid": False, "local_altitude_invalid": False,
                                       "attitude_invalid": False, "angular_velocity_invalid": False}}
        for name, data in messages.items():
            self.cache.update(name, data, self.wall)

    def perceive(self):
        vehicle, yaw = self.pose()
        stamp = int(round(self.sim * 1e9))
        if self.lidar_on:
            r, amin, step = L.lidar_scan(self.s, self.sim, np.array(vehicle[:2]), yaw, self.rng)
            self.p.on_scan({"ranges": r, "angle_min": amin, "angle_increment": step, "range_min": 0.1, "range_max": 30.0}, stamp)
        image = syn.render(vehicle, yaw, self.scene, columns=COLUMNS).astype(np.float32)
        fields = {"width": 640, "height": 480, "encoding": "32FC1", "is_bigendian": 0, "step": 2560, "data": image.tobytes()}
        self.p.on_image(fields, stamp, SENSORS["raw_frame"], self.wall, self.sim)
        _, snapshot = self.p.poll(self.sim, self.wall)
        if snapshot is not None:
            self.maps.append(snapshot)
            self.m.adapter_health = dict(self.m.adapter_health, calibration_identity=snapshot["calibration_identity"])
            self.m.on_snapshot(json.loads(json.dumps(snapshot)))

    def run(self, until, limit_s):
        end = self.sim + limit_s
        while self.sim < end:
            self.n += 1
            self.sim, self.wall = round(self.sim + 0.05, 6), self.wall + 0.05
            self.publish_state()
            if self.n % 2 == 0:
                self.perceive()
            self.m.tick(self.sim, self.wall, True)
            self.events += self.m.events
            self.m.events = []
            if until(self.m):
                return
        raise AssertionError("not reached in %.0f s (state %s)" % (limit_s, self.m.state))

    def write(self, run):
        """The evidence the nodes would write."""
        (run / "p4").mkdir(parents=True)
        (run / "p9").mkdir()
        led = LG.DecisionLedger(run / "p9/decision-ledger.jsonl", PARAMS["sha256"])
        led.write(self.m.ledger)
        assert led.close()["fsynced"]
        dump = lambda rows: "".join(json.dumps(r) + "\n" for r in rows)  # noqa: E731
        (run / "p4/local_map.jsonl").write_text(dump(self.maps))
        (run / "p4/decisions.jsonl").write_text(dump(e for e in self.events if e["event"] == "p4_decision"))
        return run


@pytest.fixture(scope="module")
def flown(tmp_path_factory):
    """A crossing obstacle: map scan, transit and goal hover, on the V1 scenario timing."""
    s = SC.scenario("t", "D1", [SC.crossing("o1", 0.2, 4.0, True, 0.4, 98.0)], boxes=[SC.box("b", (2.0, 2.2), (0.4, 0.4))])
    rig = Rig(s, 38.0)
    rig.run(lambda m: m.state == "TRANSIT", 45.0)
    started = rig.sim
    rig.run(lambda m: m.state == "GOAL_HOVER", 90.0)
    return rig, started, rig.write(tmp_path_factory.mktemp("run") / "r")


def test_the_mission_flies_around_a_moving_obstacle(flown):
    rig, started, _ = flown
    rows = rig.m.ledger or [json.loads(x) for x in (flown[2] / "p9/decision-ledger.jsonl").read_text().splitlines()[1:]]
    assert {r["decision"]["state"] for r in rows} >= {"NORMAL", "YIELD"}  # it waited for the obstacle
    assert not any(r["decision"]["events"] for r in rows)
    clear = [math.dist(E.state(rig.s["obstacles"][0], [r["sim_s"]])[0][0], r["vehicle"]) - 0.2 - 0.39 for r in rows]
    assert min(clear) >= 0.20 and 60.0 < started < 80.0
    assert rig.m.summary()["goal_reached_sim_s"] is not None and rig.p.lidar["used"] > 300 and not rig.p.lidar["rejected"]


def test_h10_reproduces_the_flight_and_finds_tampering(flown):
    _, _, run = flown
    stack = json.loads((P9 / "configs/p9_stack_params.json").read_text())
    good = H10.check_run(run, P4C, stack)
    assert good["ok"], good["violations"][:5]
    assert good["translations"] > 300 and good["holds"] > 0 and good["reproduced"] == good["decisions"]
    path = run / "p9/decision-ledger.jsonl"
    lines = path.read_text().splitlines()
    rows = [json.loads(x) for x in lines]
    k = next(i for i, r in enumerate(rows) if r.get("tracks") and r["decision"]["action"] == "TRANSLATE")
    for change, expected in (
            (lambda r: r["tracks"][0].update(position=r["target"], velocity=[0.0, 0.0], status="CONFIRMED"), "fails S2"),
            (lambda r: r["decision"].update(end=[2.0, 2.2]), "fails S1"),
            (lambda r: r["decision"].update(stale="lidar_not_fresh"), "stale tick"),
            (lambda r: r["decision"]["s2"].update(margin=r["decision"]["s2"]["margin"] + 1e-4), "does not reproduce")):
        row = json.loads(lines[k])
        change(row)
        path.write_text("\n".join(lines[:k] + [json.dumps(row)] + lines[k + 1:]) + "\n")
        assert any(expected in v for v in H10.check_run(run, P4C, stack)["violations"]), expected
    path.write_text("\n".join(lines[:k] + lines[k + 1:]) + "\n")
    assert any("S9" in v for v in H10.check_run(run, P4C, stack)["violations"])
    path.write_text("\n".join(lines) + "\n")


def test_a_silent_lidar_stops_translation_and_then_lands():
    rig = Rig(SC.scenario("t", "S", []), 38.0)
    rig.run(lambda m: m.state == "TRANSIT", 45.0)
    rig.run(lambda m: math.dist(m.target[:2], (0.0, 0.0)) > 0.5, 10.0)
    rig.lidar_on, cut = False, rig.sim
    rig.run(lambda m: m.state == "REQUEST_LAND", 14.0)
    assert "lidar_not_fresh" in rig.m.p4_abort and 10.0 <= rig.sim - cut <= 10.6
    late = [r for r in rig.m.ledger if r["sim_s"] > cut + 0.4]
    assert late and all(r["decision"]["action"] == "HOLD" and r["decision"]["frozen_yaw"] for r in late)


def test_lidar_projection_uses_the_attitude_and_drops_the_ground():
    position, q = syn.px4_pose((1.0, 2.0, 2.0), math.pi / 2)  # facing north (+y)
    scan = {"ranges": np.array([3.0, np.inf, np.nan, 0.05]), "angle_min": 0.0, "angle_increment": 0.1, "range_min": 0.1, "range_max": 30.0}
    xy, yaw, ends, hits = P9P.lidar_world(scan, position, q, (0.0, 0.0, 0.075), 6.0, 0.0, 0.15)
    assert np.allclose(xy, (1.0, 2.0)) and yaw == pytest.approx(math.pi / 2)
    assert np.allclose(ends[0], (1.0, 5.0)) and hits.tolist() == [True, False]  # NaN and too-close beams say nothing
    pitch = math.radians(6)  # nose down: a return 25 m ahead is the ground
    tilted = [math.cos(pitch / 2), 0.0, -math.sin(pitch / 2), 0.0]
    far = dict(scan, ranges=np.array([25.0]))
    assert len(P9P.lidar_world(far, (0.0, 0.0, -2.0), tilted, (0.0, 0.0, 0.075), 6.0, 0.0, 0.15)[2]) == 0


def test_scans_are_validated():
    p = P9P.P9Processor(SENSORS, P4C, PARAMS, "x")
    lidar = PARAMS["contract"]["lidar"]
    good = {"ranges": np.full(lidar["samples"], 5.0), "angle_min": lidar["min_angle_rad"], "angle_increment": 0.0043512,
            "range_min": 0.1, "range_max": 30.0}
    assert p.on_scan(good, 1000) and not p.on_scan(good, 1000) and not p.on_scan(dict(good, ranges=good["ranges"][:-1]), 2000)
    assert p.lidar["rejected"] == {"stamp_not_newer": 1, "unexpected_geometry": 1} and p.lidar_health(1.0)["status"] == "unavailable"


def test_the_nodes_are_exactly_their_generation():
    assert p9_nodes.main(["check"]) == 0
    for name in p9_nodes.SOURCES:
        spec = importlib.util.spec_from_file_location("gwm_dynamic_navigation." + name[:-3], p9_nodes.PACKAGE / name)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)  # safe to import without ROS
        assert callable(module.main)


def test_bound_parameters_are_checked_by_hash():
    sha = PARAMS["sha256"]
    assert PR.load_bound(PR.STACK, PR.IMPL, sha["stack"], sha["impl"])["contract"] == PARAMS["contract"]
    with pytest.raises(ValueError, match="bound_hashes"):
        PR.load_bound(PR.STACK, PR.IMPL, "0" * 64, sha["impl"])
