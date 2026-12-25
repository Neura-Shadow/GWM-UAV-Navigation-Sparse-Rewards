"""P10-M2: the onboard runtime without ROS: start gate, whole mission, losses, records, perception (M1 §1, §8, §10, §11).

PX4 is a synthetic vehicle that does what it is told at once. Nothing here starts PX4, Gazebo or ROS.
"""
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "onboard"), str(ROOT / "tests")]
import gwm_onboard  # noqa: E402,F401
from gwm_onboard import accepted, config, control, fast, gate, perception, records, replay  # noqa: E402
from gwm_dynamic_navigation.perception9 import P9Processor  # noqa: E402
from gwm_obstacle_avoidance.local_map import FREE, Grid  # noqa: E402
from gwm_px4_control.contracts import TOPICS  # noqa: E402
import gws_format  # noqa: E402
import p4_synthetic as syn  # noqa: E402

SITL = ROOT / "onboard/configs/sitl.json"
OWN = "/gwm/onboard_control"


# ---- accepted code and configuration ---------------------------------------------------------------------------------
def test_the_hash_list_is_the_accepted_release_and_covers_everything_imported():
    listed = json.loads(accepted.LIST.read_text())["files"]
    code = ("from gwm_onboard import accepted, control, fast, ros_nodes, replay\n"  # a fresh process, as at a real start
            "print(accepted.verify(), len(accepted.loaded_files()))")
    done = subprocess.run([sys.executable, "-B", "-c", code], cwd=ROOT / "onboard", capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    total, loaded = map(int, done.stdout.split())
    assert total == len(listed) and loaded == len([p for p in listed if p.endswith(".py")])
    shown = subprocess.run(["git", "-C", str(ROOT), "ls-tree", "-r", "--name-only", "v3.9.0-p9-dynamic-fusion"],
                           capture_output=True, text=True)
    if shown.returncode:
        pytest.skip("no git history here")
    for path, sha in listed.items():
        blob = subprocess.run(["git", "-C", str(ROOT), "show", "v3.9.0-p9-dynamic-fusion:" + path], capture_output=True, check=True)
        assert __import__("hashlib").sha256(blob.stdout).hexdigest() == sha, path


def test_a_changed_file_or_a_module_from_elsewhere_is_refused(tmp_path, monkeypatch):
    value = json.loads(accepted.LIST.read_text())
    path = next(iter(value["files"]))
    value["files"][path] = "0" * 64
    (tmp_path / "list.json").write_text(json.dumps(value))
    monkeypatch.setattr(accepted, "LIST", tmp_path / "list.json")
    with pytest.raises(accepted.AcceptedCodeChanged, match="accepted_files_changed"):
        accepted.verify()
    from gwm_onboard import __main__ as command
    for process in ("perception", "control", "monitor"):  # the processes check it before anything else
        with pytest.raises(accepted.AcceptedCodeChanged):
            command.main([process, "--mode", "sitl", "--config", str(SITL), "--records", str(tmp_path / "r")])
    assert not (tmp_path / "r").exists()
    monkeypatch.undo()
    monkeypatch.setattr(sys.modules["gwm_px4_control.timing"], "__file__", str(tmp_path / "timing.py"))
    with pytest.raises(accepted.AcceptedCodeChanged, match="module_from_another_place"):
        accepted.verify()


def written(tmp_path, base=SITL, **changes):
    value = json.loads(Path(base).read_text())
    for key, change in changes.items():
        value[key] = {**value[key], **change} if isinstance(change, dict) and key in value else change
    path = tmp_path / "config.json"
    path.write_text(json.dumps(value))
    return path


def test_the_mode_is_explicit_and_a_real_vehicle_is_refused(tmp_path):
    assert config.load(SITL, "sitl").mode == "sitl"
    for mode in (None, "", "replay", "SITL"):
        with pytest.raises(config.ModeRefused):
            config.load(SITL, mode)
    with pytest.raises(config.ModeRefused, match="never_controls_a_real_vehicle"):
        config.load(written(tmp_path, mode="vehicle"), "vehicle")
    command = [sys.executable, "-B", "-m", "gwm_onboard", "control", "--config", str(SITL), "--records", str(tmp_path / "r")]
    run = lambda *more: subprocess.run(command + list(more), cwd=ROOT / "onboard", capture_output=True, text=True)
    assert "--mode" in run().stderr and run().returncode != 0
    assert run("--mode", "vehicle").returncode != 0 and not (tmp_path / "r").exists()


def test_only_deployment_settings_may_change(tmp_path):
    s = config.load(written(tmp_path, vehicle={"vehicle_system": 1, "ros_prefix": ""}, sensors={"far_m": 10.0}), "sitl")
    assert s.p2["vehicle_system"] == 1 and s.p2["ros_prefix"] == "" and s.sensors["far_m"] == 10.0
    assert s.p2["max_sample_gap_sim_s"] == 0.2 and s.timing["dispatch_budget_wall_s"] == 0.05  # limits stay
    for bad in ({"vehicle": {"max_height_m": 9.0}}, {"limits": {}}, {"sensors": {"state_mismatch_s": 1.0}}):
        with pytest.raises(ValueError, match="not_a_deployment_setting"):
            config.load(written(tmp_path, **bad), "sitl")
    with pytest.raises(config.ModeRefused, match="must_not_mix"):
        config.load(written(tmp_path, vehicle={"ros_prefix": "/gwm_replay"}), "sitl")
    with pytest.raises(config.ModeRefused, match="must_not_mix"):
        config.load(written(tmp_path, replay.REPLAY_CONFIG, vehicle={"ros_prefix": "/px4_71"}), "replay")
    with pytest.raises(config.ModeRefused, match="only_in_replay"):
        config.load(written(tmp_path, recording={"test_stall": {"after_s": 1, "duration_s": 1}}), "sitl")


# ---- a vehicle for the control core ----------------------------------------------------------------------------------
class Rig:
    """`ControlCore` in `sitl` mode with a synthetic PX4, perception and monitor. One `step` is one control period."""

    def __init__(self, record=None):
        self.s = config.load(SITL, "sitl")
        self.sim, self.wall, self.t0 = 100.0, 5000.0, None
        self.sent, self.lines, self.publishers = [], [], {k: [] for k, v in TOPICS.items() if v[0] == "in"}
        self.position, self.yaw = [0.0, 0.0, 0.0], math.pi / 2
        self.nav, self.armed, self.landed = 4, 1, True
        self.off = set()  # what has been lost: px4, clock, map, lidar, monitor
        self.slow = self.px4_offset = 0.0
        record = record or (lambda stream, r: self.lines.append((stream, json.loads(json.dumps(r, allow_nan=False)))))
        self.core = control.ControlCore(self.s, self.publish, record, clock=lambda: self.wall, own_node=OWN, on_start=self.start)
        p = self.s.p4["perception"]
        grid = Grid.around((0.0, 0.0), self.s.p4["geofence"], p["grid_margin_m"], p["grid_resolution_m"])
        grid.cells[:] = FREE
        self.grid, self.scan_sim = grid.encode(), self.sim

    def start(self):
        self.t0 = self.sim
        for names in self.publishers.values():
            names.append(OWN)

    def publish(self, key, fields):
        assert self.publishers[key].count(OWN) == 1, "sent before the start gate passed"
        self.sent.append((key, fields, self.sim))
        self.wall += self.slow
        if key == "trajectory_setpoint" and self.armed == 2 and self.nav == 14:
            self.position = list(fields["position"])
            self.yaw = self.yaw if math.isnan(fields["yaw"]) else fields["yaw"]
            self.landed = self.landed and self.position[2] > -0.1
        if key == "vehicle_command":
            self.command = fields["command"]
            if self.command == 176:
                self.nav = 14
            elif self.command == 400:
                self.armed = 2
            else:
                self.nav = 18
            self.ack = {"timestamp": math.ceil(self.sim * 1e6) + 1000, "command": self.command, "result": 0,
                        "target_system": 201, "target_component": 191, "from_external": False}

    def messages(self):
        stamp = int((self.sim + self.px4_offset) * 1e6)
        if self.nav == 18 and not self.landed:
            self.position[2] = min(0.0, self.position[2] + 0.05)
            if self.position[2] == 0.0:
                self.landed, self.armed = True, 1
        q = [math.cos(self.yaw / 2), 0.0, 0.0, math.sin(self.yaw / 2)]
        data = {k: {n: 0.0 if n[0] in "vxyzd" and "valid" not in n else 0 for n in names} for k, names in control.FIELDS.items()}
        data["vehicle_local_position"].update(
            zip("xyz", self.position), heading=self.yaw, heading_good_for_control=True, delta_heading=0.0, ref_timestamp=1000,
            xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, xy_global=True, z_global=True)
        data["vehicle_attitude"].update(q=q, delta_q_reset=[1.0, 0.0, 0.0, 0.0])
        data["vehicle_status"].update(arming_state=self.armed, nav_state=self.nav, system_id=72, component_id=1, failsafe=False,
                                      pre_flight_checks_pass=True)
        data["vehicle_land_detected"].update(landed=self.landed)
        e = data["estimator_status_flags"]
        e.update({k: False for k in e})
        e.update(cs_tilt_align=True, cs_yaw_align=True, cs_gnss_pos=True, cs_mag=True, cs_mag_3d=True,
                 cs_mag_aligned_in_flight=True, cs_in_air=not self.landed, cs_gnss_vel=True, cs_baro_hgt=True)
        data["failsafe_flags"].update({k: False for k in data["failsafe_flags"]})
        del data["vehicle_command_ack"]
        return {k: {**v, "timestamp": stamp} for k, v in data.items()}

    def facts(self):
        topics = {}
        for key, (direction, cls) in TOPICS.items():
            topics[key] = {"topic": "/px4_71/" + key, "types": ["px4_msgs/msg/" + cls], "subscribers": 1,
                           "publishers": ["/agent"] if direction == "out" else list(self.publishers[key])}
        return json.dumps({"checked_wall_s": self.wall, "topics": topics})

    ack = None

    def step(self):
        self.sim, self.wall = round(self.sim + 0.05, 6), self.wall + 0.05
        c = self.core
        if "clock" not in self.off:
            c.on_clock(self.sim)
        if "px4" not in self.off:
            for key, data in self.messages().items():
                c.on_px4(key, data)
            if self.ack and self.ack["timestamp"] <= self.sim * 1e6:
                c.on_px4("vehicle_command_ack", self.ack)
                self.ack = None
        if "lidar" not in self.off:
            self.scan_sim = self.sim
        if "map" not in self.off:
            fresh = self.sim - self.scan_sim <= 0.25
            c.on_health(json.dumps({"status": "fresh", "calibration_identity": "cal", "sim_s": self.sim}))
            c.on_map(json.dumps({"usable": True, "grid": self.grid, "acquisition_sim_s": self.sim, "observation_id": 1,
                                 "calibration_identity": "cal", "tracks": [],
                                 "lidar_health": {"status": "fresh" if fresh else "stale", "sim_s": self.scan_sim}}))
        if "monitor" not in self.off:
            c.on_graph(self.facts())
        c.tick()

    def until(self, test, limit_s):
        for _ in range(int(limit_s * 20)):
            self.step()
            if test():
                return self
        raise AssertionError("not reached in %.0f s: %s %s" % (limit_s, self.core.mission.state, self.core.refused))

    def moving(self):
        """In TRANSIT, 1 m on its way."""
        return self.until(lambda: self.core.mission.state == "TRANSIT" and self.position[1] > 1.0, 90)

    def run(self, seconds):
        before = len(self.sent)
        for _ in range(int(seconds * 20)):
            self.step()
        return self.sent[before:]

    @property
    def commands(self):
        return [f["command"] for k, f, _ in self.sent if k == "vehicle_command"]

    def events(self, name):
        return [r for s, r in self.lines if s == "control_events" and r.get("event") == name]


def test_a_whole_mission_from_the_start_gate_to_the_landing():
    rig = Rig()
    rig.until(lambda: rig.core.done, 150)
    result = rig.core.result()
    assert result["outcome"] == "completed" and result["final_state"] == "COMPLETE" and result["failure"] is None
    assert rig.commands == [176, 400, 21]  # each exactly once
    assert rig.position[1] == pytest.approx(8.0, abs=0.3) and rig.landed and rig.armed == 1
    assert rig.events("start_gate_passed") and rig.sent[0][2] > rig.t0
    targets = [f for k, f, _ in rig.sent if k == "trajectory_setpoint"]
    for f in targets:  # position and yaw only
        assert all(math.isnan(v) for k in ("velocity", "acceleration", "jerk") for v in f[k])
    assert all(f["position"] and not f["velocity"] and not f["attitude"] for k, f, _ in rig.sent if k == "offboard_control_mode")
    decisions = [r for s, r in rig.lines if s == "decisions"]
    assert decisions[0]["kind"] == "header" and len(decisions) > 700
    assert {"vehicle", "target", "tracks", "lidar_health", "snapshot", "decision"} <= set(decisions[1])
    assert len(rig.events("setpoint")) == len(targets) and [e["fields"]["command"] for e in rig.events("command_sent")] == rig.commands
    assert len([1 for s, _ in rig.lines if s == "control_steps"]) == result["steps"]


# ---- the start gate (M1 §1) -------------------------------------------------------------------------------------------
def refused(rig, seconds=80):
    """The process ends without one message to PX4, and without ever becoming a publisher."""
    for _ in range(int(seconds * 20)):
        rig.step()
        if rig.core.done:
            break
    assert rig.core.refused and rig.core.result()["outcome"] == "refused"
    assert rig.sent == [] and rig.t0 is None
    rig.run(1)  # later ticks do nothing either
    assert rig.sent == []
    return rig.core.refused


def test_the_start_gate_refuses():
    rig = Rig()
    rig.armed = 2
    assert refused(rig, 1) == "vehicle_is_armed"
    rig = Rig()
    rig.armed, rig.nav, rig.landed = 2, 14, False  # somebody else is flying it in Offboard: no LAND, nothing
    assert refused(rig, 1) == "vehicle_is_armed"
    rig = Rig()
    rig.landed = False
    assert refused(rig, 1) == "vehicle_is_in_the_air"
    for key in ("offboard_control_mode", "trajectory_setpoint", "vehicle_command"):
        rig = Rig()
        rig.publishers[key].append("/someone/else")
        assert refused(rig, 1) == "another_node_publishes_to_px4:/px4_71/" + key


@pytest.mark.parametrize("change, reason", [
    (lambda r: r.off.add("clock"), "no_clock"), (lambda r: r.off.add("monitor"), "px4_connection_not_confirmed"),
    (lambda r: r.off.add("px4"), "missing_state"),
    (lambda r: setattr(r, "px4_offset", -0.15), "px4_time_differs_from_the_clock"),
    (lambda r: setattr(r, "px4_offset", 0.15), "clock_epoch_mismatch")])
def test_the_start_gate_gives_up_when_something_stays_missing(change, reason):
    rig = Rig()
    change(rig)
    assert refused(rig).startswith("startup_timeout:" + reason)


def test_a_rehearsal_passes_the_gate_and_sends_nothing():
    rig = Rig()
    rig.core.rehearse = 2.0
    rig.until(lambda: rig.core.done, 10)
    result = rig.core.result()
    assert (result["outcome"], result["refused"], result["failure"], result["steps"]) == ("rehearsed", None, None, 0)
    passed = rig.events("start_gate_passed")
    assert len(passed) == 1 and rig.sim == pytest.approx(passed[0]["sim_s"] + 2.0, abs=0.06)
    rig.run(1)
    assert rig.sent == [] and rig.t0 is None  # it never even became a publisher
    rig = Rig()
    rig.core.rehearse, rig.armed = 2.0, 2
    assert refused(rig, 1) == "vehicle_is_armed"
    rig = Rig()
    rig.core.rehearse = 2.0
    rig.until(lambda: rig.events("start_gate_passed"), 10)
    rig.core.fail("control_process_error")  # a failure during the rehearsal sends nothing either
    assert rig.core.result()["outcome"] == "refused" and rig.sent == []


@pytest.mark.parametrize("words", [["control", "--mode", "replay"], ["monitor", "--mode", "sitl"], ["perception", "--mode", "sitl"]])
def test_only_control_in_sitl_mode_can_rehearse(tmp_path, words):
    path = SITL.with_name(words[2] + ".json")
    done = subprocess.run([sys.executable, "-B", "-m", "gwm_onboard", *words, "--config", str(path), "--records", str(tmp_path / "r"),
                           "--rehearse", "5"], cwd=ROOT / "onboard", capture_output=True, text=True)
    assert done.returncode == 2 and "--rehearse is for control" in done.stderr and not (tmp_path / "r").exists()


def test_the_start_gate_needs_an_advancing_clock():
    rig = Rig()
    cache = rig.core.cache
    g = gate.StartGate(rig.s.p2, 1.5, rig.wall)
    for key, data in rig.messages().items():
        cache.update(key, data, rig.wall)
    cache.clock(rig.sim, rig.wall)
    state = {"valid": True, "competing": [], "checked_wall_s": rig.wall}
    assert not g.check(cache, rig.sim, rig.wall, state) and g.waiting == "clock_not_advancing"
    cache.clock(rig.sim + 0.004, rig.wall)
    assert g.check(cache, rig.sim + 0.004, rig.wall, state) and g.passed
    with pytest.raises(gate.StartRefused, match="startup_timeout"):
        gate.StartGate(rig.s.p2, 1.5, rig.wall).check(cache, rig.sim, rig.wall + 76, state)


class LateName(Rig):
    """After the start, ROS shows this node's publishers `delay` seconds before it knows the node's name."""
    delay = 0.9

    def facts(self):
        facts = json.loads(super().facts())
        for key, names in self.publishers.items():
            if names == [OWN] and self.sim - self.t0 < self.delay:
                facts["topics"][key]["publishers"] = [control.UNNAMED]
        return json.dumps(facts)


def test_the_start_waits_for_its_own_name_but_not_for_ever():
    rig = LateName()
    rig.until(lambda: rig.core.done, 150)
    assert rig.core.result()["outcome"] == "completed" and rig.sent[0][2] >= rig.t0 + 0.9
    rig = LateName()
    rig.delay = math.inf
    rig.until(lambda: rig.core.done, 150)
    assert rig.core.result()["outcome"] == "failed" and rig.sent == []


def test_an_error_before_the_gate_never_lands_a_foreign_vehicle():
    rig = Rig()
    rig.run(0.05)
    rig.core.on_clock(rig.sim - 5.0)  # time runs backwards
    assert rig.core.refused == "clock_backwards" and rig.sent == []


# ---- losses (M1 §10) ---------------------------------------------------------------------------------------------------
def lands_once(rig, within_s, reason):
    """One LAND, no target after it, and nothing more even when everything is back."""
    rig.until(lambda: 21 in rig.commands, within_s)
    at = len(rig.sent)
    rig.off.clear()
    rig.slow = 0.0
    rig.until(lambda: rig.core.done, 60)
    assert rig.sent[at:] == [] and rig.commands == [176, 400, 21] and rig.landed
    m = rig.core.mission
    assert reason in (m.failure or m.p4_abort)


@pytest.mark.parametrize("lost", ["map", "lidar"])
def test_lost_perception_hovers_and_lands_after_ten_seconds(lost):
    rig = Rig().moving()
    rig.off.add(lost)
    rig.run(0.4)
    place = list(rig.position)
    rig.run(9)
    assert rig.position == place and 21 not in rig.commands  # it hovers
    assert rig.core.mission.ledger == [] and rig.lines[-1][1]["phase"] == "TRANSIT"
    lands_once(rig, 2, "p4_supervisor_abort")


def test_lost_perception_that_comes_back_goes_on():
    rig = Rig().moving()
    rig.off.add("map")
    rig.run(3)
    rig.off.clear()
    rig.until(lambda: rig.core.done, 120)
    assert rig.core.result()["outcome"] == "completed" and rig.commands == [176, 400, 21]


def test_a_gap_in_px4s_state_lands_when_a_fresh_state_is_back():
    rig = Rig().moving()
    rig.off.add("px4")
    rig.run(0.2)  # no control step between the last old and the first new state sees it as too old
    rig.off.clear()
    lands_once(rig, 1, "observation_gap")


def test_without_px4s_state_nothing_more_is_sent():
    rig = Rig().moving()
    rig.off.add("px4")
    rig.run(0.5)
    assert rig.run(10) == [] and rig.commands == [176, 400]  # PX4 sees the targets stop and reacts by itself (D7)
    rig.off.clear()
    assert rig.run(5) == []  # no second try


def test_a_control_step_over_50_ms_lands():
    rig = Rig().moving()
    rig.slow = 0.03  # two messages per step
    rig.step()
    rig.slow = 0.0
    lands_once(rig, 1, "stale_action")


def test_a_dead_monitor_lands_after_one_and_a_half_seconds():
    rig = Rig().moving()
    rig.off.add("monitor")
    rig.run(1.4)
    assert rig.core.mission.failure is None
    lands_once(rig, 0.5, "stale_or_invalid_graph")


def test_a_dead_monitor_does_not_disturb_a_landing():
    rig = Rig()
    rig.until(lambda: 21 in rig.commands, 150)
    rig.off.add("monitor")
    rig.until(lambda: rig.core.done, 60)
    assert rig.core.result()["outcome"] == "completed"


def test_a_competing_publisher_silences_this_one():
    rig = Rig().moving()
    rig.publishers["trajectory_setpoint"].append("/someone/else")
    assert [k for k, _, _ in rig.run(5)] == [] and rig.commands == [176, 400]
    assert rig.core.mission.failure.startswith("competing_control_publisher")


def test_a_stopped_clock_ends_the_mission():
    rig = Rig().moving()
    rig.off.add("clock")
    rig.run(2)
    assert "stale" in rig.core.mission.failure or "clock" in rig.core.mission.failure
    assert rig.run(5) == []


def test_a_stopped_process_sends_nothing_more():
    rig = Rig().moving()
    rig.core.fail("control_process_interrupted")  # what the node does on a stop signal, after its last step
    assert rig.commands == [176, 400] and rig.core.result()["outcome"] == "failed"


# ---- the player of recorded flights -------------------------------------------------------------------------------------
@pytest.mark.parametrize("late_s", [0.0, 0.05, 0.5, 1.9])
def test_the_player_never_leaves_a_gap_the_runtime_must_abort_on(late_s):
    """PX4's answers wait for the command, whenever it comes, and the stamps go on without a hole over 0.2 s."""
    sys.path.insert(0, str(ROOT / "onboard/tools"))
    import player

    class Quiet(player.Player):
        def __init__(self):
            self.commands, self.stamps, self.repeats, self.late, self.images = [], [], 0, 0.0, {}
            self.due, self.stopped = None, False

        def publish(self, kind, payload, shift_ns):
            sim = payload if kind == "clock" else payload["timestamp"] / 1e6
            self.stamps.append((kind, sim + shift_ns / 1e9, dict(payload) if kind == "vehicle_command_ack" else None))
            if self.repeats > len(self.commands) and self.due is None:  # the player has gone back: the command comes now
                self.due = sim + shift_ns / 1e9 + late_s
            if self.due is not None and sim + shift_ns / 1e9 >= self.due:
                self.commands.append((176, 400)[len(self.commands)])
                self.due = None
    items = [(50 + t / 1000, t / 1000, "clock", t / 1000) for t in range(0, 4000, 4)]
    items += [(50 + t / 1000, t / 1000, "vehicle_local_position", {"timestamp": t * 1000 - 8000}) for t in range(8, 4000, 20)]
    for t, command in ((2502, 176), (2706, 400)):
        items.append((50 + t / 1000, t / 1000, "vehicle_command_ack",
                      {"timestamp": t * 1000, "command": command, "target_system": 201}))
    quiet = Quiet()
    quiet.speed = 4.0
    assert quiet.play(sorted(items, key=lambda i: i[0])) is None
    assert quiet.repeats >= 2 and [a["command"] for k, _, a in quiet.stamps if k == "vehicle_command_ack"] == [176, 400]
    for kind in ("clock", "vehicle_local_position"):
        steps = np.diff([s for k, s, _ in quiet.stamps if k == kind])
        assert steps.min() > 0 and steps.max() < 0.15, (kind, steps.min(), steps.max())
    clock = -1.0
    for kind, stamp, ack in quiet.stamps:
        clock = stamp if kind == "clock" else clock
        assert ack is None or abs(stamp - clock) < 0.05


# ---- records (M1 §8) ---------------------------------------------------------------------------------------------------
def test_a_blocked_disk_delays_nobody_and_loses_nothing(tmp_path):
    block = records.stall_once(0.1, 1.0)
    r = records.LineRecorder(tmp_path / "r", ("a", "b"), 5000, before_write=block)
    frames = records.FrameRecorder(tmp_path / "f", "t", {"processing_hz": 10, "height": 48, "width": 64}, 8, before_write=block)
    start = time.perf_counter()
    for i in range(150):  # 1.5 s at ten times the real rate
        r.put("a" if i % 2 else "b", {"i": i})
        if i % 10 == 0:
            frames.submit("depth", np.full((48, 64), i, "<f4"), 1000 + i)
        time.sleep(max(0.0, start + 0.01 * (i + 1) - time.perf_counter()))
    closed, stored = r.close(), frames.close()
    assert block.state["done"] and closed["complete"] and closed["dropped"] == 0 and closed["buffer_high_water"] > 50
    assert closed["put_max_s"] < 0.05
    numbers = [json.loads(line)["i"] for s in ("a", "b") for line in (tmp_path / "r" / (s + ".jsonl")).read_text().splitlines()]
    assert sorted(numbers) == list(range(150))
    assert stored["depth"]["complete"] and stored["depth"]["counts"] == {"stored": 15, "dropped": 0, "not_stored_by_profile": 0}


def test_a_full_disk_marks_the_record_incomplete_and_never_raises(tmp_path):
    r = records.LineRecorder(tmp_path / "r", ("a",), 100)

    class Full:
        def write(self, text):
            raise OSError(28, "No space left on device")

        def close(self):
            pass
    real, r.files["a"] = r.files["a"], Full()
    real.close()
    for i in range(20):
        r.put("a", {"i": i})
        time.sleep(0.002)
    closed = r.close()
    assert not closed["complete"] and "No space left" in closed["error"] and closed["dropped"] == 20


def test_frames_that_do_not_fit_are_counted(tmp_path):
    sensors = {"processing_hz": 10, "height": 48, "width": 64}
    frames = records.FrameRecorder(tmp_path / "f", "t", sensors, 8, buffer_s=0.2, before_write=records.stall_once(0.0, 0.5))
    for i in range(20):
        frames.submit("depth", np.full((48, 64), i, "<f4"), 1000 + i)
        time.sleep(0.005)
    counts = frames.close()["depth"]["counts"]
    assert counts["dropped"] > 0 and counts["stored"] + counts["dropped"] == 20


def test_a_failing_recorder_does_not_end_the_flight():
    rig = Rig(record=lambda stream, r: False)
    rig.until(lambda: rig.core.done, 150)
    assert rig.core.result()["outcome"] == "completed"


# ---- perception --------------------------------------------------------------------------------------------------------
def same_arithmetic():
    """Whether this NumPy multiplies matrices by plain additions, as the flight interpreter does. Others use fused
    multiply-add, and the last digit of a ray may then differ between the two versions."""
    a, m = np.random.default_rng(1).normal(size=(480, 160, 3)), np.random.default_rng(2).normal(size=(3, 3))
    return np.array_equal(a @ m.T, sum(a[..., k, None] * m[:, k] for k in range(3)))


def scene(processors, frames=40, seed=3):
    """The same random flight past boxes for every processor; yields the snapshots of each frame."""
    rng = np.random.default_rng(seed)
    boxes = [{"center": [3.0, 0.8], "size": [0.5, 0.5]}, {"center": [4.5, -1.2], "size": [0.4, 1.0]}]
    scene_boxes, c = syn.boxes_3d(boxes), config.load(SITL, "sitl").sensors
    columns = np.arange(2, 640, 4)
    angles = np.linspace(-2.347, 2.347, 1080)
    k = syn.CAL
    static = {"width": 640, "height": 480, "distortion_model": "plumb_bob", "d": [0.0] * 5,
              "k": [k["fx"], 0.0, k["cx"], 0.0, k["fy"], k["cy"], 0.0, 0.0, 1.0],
              "p": [k["fx"], 0.0, k["cx"], 0.0, 0.0, k["fy"], k["cy"], 0.0, 0.0, 0.0, 1.0, 0.0],
              "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]}
    for p in processors:
        assert p.on_camera_info(static)
    for n in range(frames):
        sim = 10.0 + 0.1 * n
        x, yaw = 0.06 * n, 0.3 * math.sin(0.3 * n)
        z = 0.24 if n < 3 else 2.0
        position, q = syn.px4_pose((x, 0.02 * n, z), yaw)
        roll, pitch = rng.normal(0, 0.02, 2)
        q = np.array(q) + [0.0, roll / 2, pitch / 2, 0.0]
        q = [float(v) for v in q / np.linalg.norm(q)]
        image = syn.render((x, 0.02 * n, z), yaw, scene_boxes, columns=columns)
        image[rng.random(image.shape) < 0.002] = np.nan  # gaps, close returns and no returns, anywhere
        image[rng.random(image.shape) < 0.0005] = 0.1
        image[rng.random(image.shape) < 0.002] = np.inf
        if n % 7 == 5:
            image[200:280, 100:140] = 0.05
        bearing = yaw + angles
        wall = np.where(np.cos(bearing) > 0.3, (6.0 - x) / np.maximum(np.cos(bearing), 0.3), np.inf)
        away = np.array([2.5 - x, 1.5 - 0.04 * n])  # a cylinder of 0.2 m radius, a declared size, crossing
        along = away[0] * np.cos(bearing) + away[1] * np.sin(bearing)
        inside = 0.04 - (away @ away - along ** 2)
        post = np.where((inside > 0) & (along > 0), along - np.sqrt(np.maximum(inside, 0.0)), np.inf)
        ranges = np.minimum(post, wall).astype("<f4")
        ranges[rng.random(1080) < 0.01] = np.nan
        ranges[rng.random(1080) < 0.01] = 0.05
        stamp = int(round(sim * 1e9))
        out = []
        for p in processors:
            state = {"timestamp": stamp // 1000, "timestamp_sample": stamp // 1000}
            p.on_position({**state, **dict(zip("xyz", position)), "heading": 0.0, "xy_valid": True, "z_valid": True,
                           "xy_reset_counter": 0, "z_reset_counter": 0, "heading_reset_counter": 0, "ref_timestamp": 1})
            p.on_attitude({**state, "q": q, "quat_reset_counter": 0})
            p.on_scan({"ranges": ranges.astype(float), "angle_min": float(angles[0]), "angle_increment": float(angles[1] - angles[0]),
                       "range_min": 0.1, "range_max": 30.0}, stamp)
            ok, _ = p.on_image({"width": 640, "height": 480, "encoding": "32FC1", "is_bigendian": 0, "step": 2560,
                                "data": image.tobytes()}, stamp, c["raw_frame"], sim, sim)
            assert ok
            p.next_due_sim = sim
            out.append(json.loads(json.dumps(p.poll(sim, sim)[1])))
        yield out


def test_lean_and_fast_perception_give_the_accepted_maps():
    s = config.load(SITL, "sitl")
    processors = [cls(s.sensors, s.p4, s.p9, "t") for cls in (P9Processor, perception.OnboardProcessor, fast.FastProcessor)]
    lean, quick = replay.Difference(), replay.Difference(0.0 if same_arithmetic() else 1e-6)
    seen = set()
    for n, (a, b, c) in enumerate(scene(processors)):
        lean.check("frame %d" % n, a, b)
        quick.check("frame %d" % n, a, c)
        seen |= {"tracks"} if a["tracks"] else set()
    assert a["usable"] and a["counts"]["occupied"] > 20 and a["counts"]["free"] > 500 and a["lidar_health"]["status"] == "fresh"
    assert lean.result()["first"] is None and quick.result()["first"] is None and lean.compared == 40
    assert isinstance(processors[2].fused, fast.FastFusionGrid)
    assert np.array_equal(processors[0].fused.L, processors[2].fused.L) and "tracks" in seen


def test_perception_reports_health_itself_and_records_what_it_used(tmp_path):
    s = config.load(SITL, "sitl")
    sent, now = [], {"wall": 0.0}
    rows = records.LineRecorder(tmp_path / "p", ("local_map", "map_inputs"), 1000)
    frames = records.FrameRecorder(tmp_path / "p", "t", s.sensors, 1080)
    core = perception.PerceptionCore(fast.FastProcessor, s, "t", lambda k, text: sent.append((k, json.loads(text))), rows, frames,
                                     clock=lambda: now["wall"])
    core.poll()
    assert sent[0][0] == "health" and sent[0][1]["status"] == "unavailable"

    class ThroughCore:  # `scene` drives a processor; send it through the core instead
        def __getattr__(self, name):
            return getattr(core.processor, name)

        def poll(self, sim, wall):
            now["wall"] = wall
            core.on_clock(sim)
            core.processor.next_due_sim = sim
            return None, core.poll()
    maps = [m for m, in scene([ThroughCore()], frames=25)]
    health = [h for k, h in sent if k == "health"]
    assert [h["status"] for h in health][:2] == ["unavailable", "fresh"] and len(health) >= 4  # on change, then each second
    assert [m["observation_id"] for k, m in sent if k == "local_map"] == [m["observation_id"] for m in maps] == list(range(1, 26))
    assert {"compute_wall_s", "latency_sim_s", "publication_wall_s", "receipt_gap_max_wall_s"} <= set(maps[0])
    now["wall"] += 2.0  # frames stop arriving
    core.poll()
    assert sent[-1][1]["status"] == "stale"
    assert rows.close()["complete"] and all(c["complete"] for c in frames.close().values())
    stored = [json.loads(line) for line in (tmp_path / "p/local_map.jsonl").read_text().splitlines()]
    inputs = [json.loads(line) for line in (tmp_path / "p/map_inputs.jsonl").read_text().splitlines()]
    assert stored == [m for k, m in sent if k == "local_map"]
    for m, i in zip(stored, inputs):  # the PX4 state of both sensors is in the record
        assert i["depth_state"]["position_ned"] == m["position_ned"] and i["lidar_state"]["status"] == "matched"
        assert i["depth_stamp_ns"] == i["lidar_stamp_ns"] == m["acquisition_stamp_ns"]
    for name, shape in (("depth-stream", 480 * 640 * 4), ("lidar-stream", 1080 * 4)):
        kept = list(gws_format.read_stream(tmp_path / "p" / name))
        assert len(kept) == 25 and all(len(raw) == shape for _, raw in kept)


def test_the_monitors_facts_are_judged_by_p2s_rules():
    rig = Rig()
    judge = lambda started=False: control.graph_state(json.loads(rig.facts()), OWN, started)
    assert judge()["valid"] and not judge(True)["valid"]  # after the start this node must be seen too
    rig.start()
    assert judge(True)["valid"] and len(judge()["competing"]) == 3
    facts = json.loads(rig.facts())
    facts["topics"]["vehicle_attitude"]["publishers"] = []
    assert not control.graph_state(facts, OWN, True)["valid"]
    facts = json.loads(rig.facts())
    facts["topics"]["vehicle_status"]["types"] = ["px4_msgs/msg/VehicleStatusV0"]
    assert not control.graph_state(facts, OWN, True)["valid"]


def test_a_publisher_without_a_name_is_waited_for_but_never_a_second_one():
    rig = Rig()
    rig.start()

    def judge(publishers, started=True, keys=("offboard_control_mode", "trajectory_setpoint", "vehicle_command")):
        facts = json.loads(rig.facts())
        for key in keys:
            facts["topics"][key]["publishers"] = publishers
        state = control.graph_state(facts, OWN, started)
        return state["valid"], len(state["competing"])
    unnamed = control.UNNAMED
    assert judge([OWN]) == (True, 0)
    assert judge([unnamed]) == judge([unnamed], keys=("vehicle_command",)) == (False, 0)  # not ready, and nobody else
    assert judge([OWN, unnamed]) == judge([unnamed, OWN]) == judge([unnamed, unnamed]) == (False, 3)
    assert judge(["/other/node"]) == judge([OWN, "/other/node"]) == (False, 3)
    assert judge([unnamed], started=False) == (False, 3)  # before the start nobody may publish


@pytest.mark.skipif(not Path("/proc/stat").exists(), reason="Linux only")
def test_the_board_sample_is_plain_json():
    from gwm_onboard.monitor import Board
    board = Board()
    time.sleep(0.05)
    sample = json.loads(json.dumps(board.sample(), allow_nan=False))
    assert 0 <= sample["cpu_load"]["cpu"] <= 1 and sample["memory_available_mb"] > 0
