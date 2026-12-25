"""P10-M3A: the tools that test the onboard runtime (scope amendment §3). Nothing here starts PX4, Gazebo or ROS."""
from collections import Counter
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "onboard"), str(ROOT / "onboard/tools")]
import gwm_onboard  # noqa: E402,F401
import noise_study  # noqa: E402
import paced_replay  # noqa: E402
import package  # noqa: E402
import player  # noqa: E402
import scenario_search  # noqa: E402
import start  # noqa: E402


# ---- faults and the player ---------------------------------------------------------------------------------------------
def test_dropped_and_lost_data_are_exactly_what_was_asked_for():
    items = [(50 + t / 100, t / 100, kind, None) for t in range(0, 1000) for kind in ("clock", "depth", "scan", "vehicle_attitude")]
    kept, missing = player.without(items, [player.drop("depth@2+0.5"), player.drop("px4@3+0.3")], 0.0)
    assert missing == {"depth": 50, "vehicle_attitude": 30} and len(kept) == len(items) - 80
    assert not [1 for _, sim, kind, _ in kept if (kind == "depth" and 2 <= sim < 2.5) or (kind == "vehicle_attitude" and 3 <= sim < 3.3)]
    kept, missing = player.without(items, [], 0.1)
    assert kept == player.without(items, [], 0.1)[0]  # the same choice in every run
    assert set(missing) == {"depth", "scan"} and 150 < sum(missing.values()) < 250
    for wrong in ("depth", "camera@2+1", "depth@2", "depth@-1+2"):
        with pytest.raises(Exception, match="expected STREAM"):
            player.drop(wrong)


class Quiet(player.Player):
    """The player without ROS. The runtime sends each command at the given stamp, or as soon as the player waits for it."""

    def __init__(self, at):
        self.commands, self.stamps, self.repeats, self.late, self.images, self.at, self.speed = [], [], 0, 0.0, {}, dict(at), 40.0
        self.stopped = False

    def publish(self, kind, payload, shift_ns):
        stamp = (payload if kind == "clock" else payload["timestamp"] / 1e6) + shift_ns / 1e9
        self.stamps.append((kind, stamp, payload["command"] if kind == "vehicle_command_ack" else None))
        for command, due in self.at.items():
            if stamp >= due and command not in self.commands:
                self.commands.append(command)


def flight(landing):
    items = [(50 + t / 1000, t / 1000, "clock", t / 1000) for t in range(0, 40000, 4)]
    items += [(50 + t / 1000, t / 1000, "vehicle_status", {"timestamp": t * 1000}) for t in range(100, 40000, 1400)]
    for t, command in ((2502, 176), (2706, 400), (landing, 21)):
        items.append((50 + t / 1000, t / 1000, "vehicle_command_ack", {"timestamp": t * 1000, "command": command, "target_system": 201}))
    return sorted(items, key=lambda i: i[0])


@pytest.mark.parametrize("offset", [0.0, 151.0])
def test_the_player_follows_a_landing_that_comes_much_earlier(offset):
    quiet = Quiet({176: offset + 2.0, 400: offset + 2.2, 21: offset + 10.0})
    assert quiet.play(flight(30000), offset) is None
    clock = [s for k, s, _ in quiet.stamps if k == "clock"]
    answer = next(s for k, s, c in quiet.stamps if c == 21)
    assert offset + 10.0 < answer < offset + 10.6  # at once, not 20 s later
    assert clock[0] == pytest.approx(offset) and min(np.diff(clock)) > 0 and max(np.diff(clock)) < 0.2
    status = np.diff([s for k, s, _ in quiet.stamps if k == "vehicle_status"])
    assert min(status) > 0 and max(status) <= 1.5  # the runtime's limit for PX4's rare states
    assert quiet.last_sim == pytest.approx(clock[-1]) and clock[-1] == pytest.approx(offset + 20.0, abs=1.0)


def test_a_state_sent_again_never_passes_one_that_arrived_late():
    late = [(50 + t / 1000, t / 1000, "vehicle_land_detected", {"timestamp": stamp * 1000}) for t, stamp in ((900, 899), (2460, 2397))]
    quiet = Quiet({176: 2.9, 400: 3.1, 21: 30.0})  # later than in the flight: the player repeats, then goes on
    assert quiet.play(sorted(flight(30000) + late, key=lambda i: i[0])) is None and quiet.repeats
    for kind in ("vehicle_land_detected", "vehicle_status"):
        assert min(np.diff([s for k, s, _ in quiet.stamps if k == kind])) > 0


def test_after_a_jump_no_state_is_too_far_ahead_of_the_clock():
    # a position that always arrives 1 ms before /clock shows its time, also right after the player went back
    early = [(50 + (t - 1) / 1000, (t - 1) / 1000, "vehicle_local_position", {"timestamp": t * 1000}) for t in range(104, 40000, 20)]
    quiet = Quiet({176: 2.9, 400: 3.1, 21: 30.0})
    assert quiet.play(sorted(flight(30000) + early, key=lambda i: i[0])) is None and quiet.repeats
    clock, ahead = 0.0, 0.0
    for kind, stamp, _ in quiet.stamps:
        clock = stamp if kind == "clock" else clock
        ahead = max(ahead, stamp - clock) if kind == "vehicle_local_position" else ahead
    assert 0.05 < ahead < 0.07  # P2 stops at 0.1 s
    assert min(np.diff([s for k, s, _ in quiet.stamps if k == "vehicle_local_position"])) > 0


def decision(sim, age=0.05, stale=None, target=(1.0, 2.0), lidar_age=0.05):
    return {"sim_s": sim, "snapshot": {"acquisition_sim_s": sim - age}, "lidar_health": {"status": "fresh", "sim_s": sim - lidar_age},
            "target": list(target), "decision": {"stale": stale, "frozen_yaw": stale is not None}}


def test_every_wrong_reaction_to_old_data_is_found():
    good = [decision(1.0), decision(1.1, 0.24), decision(1.2, 0.34, "snapshot_stale"), decision(1.3, 0.05, None, (1.1, 2.0)),
            decision(1.4, 0.05, "lidar_stale", (1.1, 2.0), 0.3)]
    land = [{"event": "command_sent", "sim_s": 11.4, "fields": {"command": 21}}]
    out = paced_replay.reactions(good, land)
    assert (out["too_old"], out["not_stopped"], out["stopped_without_old_data"], out["moved_while_stopped"]) == (2, 0, {}, 0)
    assert out["land_after_stop_s"] == pytest.approx(10.0)
    assert paced_replay.reactions([decision(1.0, 0.26)], [])["not_stopped"] == 1
    assert paced_replay.reactions([decision(1.0, 0.1, "snapshot_stale")], [])["stopped_without_old_data"] == {"snapshot_stale": 1}
    moved = [decision(1.0, 0.3, "x"), decision(1.1, 0.4, "x", (9.0, 9.0))]
    assert paced_replay.reactions(moved, [])["moved_while_stopped"] == 1


# ---- sensor noise ------------------------------------------------------------------------------------------------------
def test_the_noise_has_the_sizes_of_the_data_sheets():
    near, far = np.full(40000, 5.0), np.full(40000, 20.0)
    noise = noise_study.Noise("random")
    assert np.std(noise("lidar", near)) == pytest.approx(0.010, rel=0.05) and np.std(noise("lidar", far)) == pytest.approx(0.030, rel=0.05)
    for distance, share in ((2.0, 0.02), (5.0, 0.04), (7.0, 0.06)):
        image = noise("depth", np.full((480, 640), distance, dtype="<f4"))
        assert np.std(image) == pytest.approx(distance * share, rel=0.05) and np.mean(image) == pytest.approx(distance, rel=0.01)
        assert np.ptp(image[:8, :8]) < 1e-6 and np.ptp(image[:8, :16]) > 0  # one value for each block
    assert np.mean(noise_study.Noise("random, far")("lidar", near)) == pytest.approx(5.030, abs=0.001)
    assert np.mean(noise_study.Noise("random, near")("depth", np.full((480, 640), 2.0))) == pytest.approx(1.96, abs=0.003)
    half, camera = noise_study.Noise("lidar 5 mm"), noise_study.Noise("camera only")
    assert np.std(half("lidar", near)) == pytest.approx(0.005, rel=0.05) and np.array_equal(camera("lidar", near), near)
    assert np.array_equal(half("depth", np.full((480, 640), 2.0)), np.full((480, 640), 2.0))


def test_noise_never_invents_a_return_and_is_the_same_every_time():
    ranges = np.array([np.inf, 0.0, 3.0, np.inf])
    for case in noise_study.CASES:
        if case != "none":
            a, b = (noise_study.Noise(case, seed=4)("lidar", ranges) for _ in range(2))
            assert np.array_equal(a, b) and list(np.isinf(a)) == [True, False, False, True] and (a >= 0).all()
            image = noise_study.Noise(case)("depth", np.array([[np.nan, np.inf, 1.0]]))
            assert math.isnan(image[0, 0]) and math.isinf(image[0, 1]) and np.isfinite(image[0, 2])


# ---- the scenario search -----------------------------------------------------------------------------------------------
def test_the_noise_study_takes_scenarios_from_the_whole_list():
    families = ["D1"] * 60 + ["D2"] * 60 + ["D3"] * 40 + ["D4"] * 40 + ["D5-gate"] * 30 + ["D5-double"] * 6
    assert Counter(noise_study.spread(families, 60)) == {"D1": 16, "D2": 15, "D3": 10, "D4": 10, "D5-gate": 8, "D5-double": 1}
    assert noise_study.spread([1, 2, 3], 60) == [1, 2, 3]


def test_the_search_stops_at_a_close_call_inside_the_envelope_only(tmp_path, monkeypatch):
    made = []

    def fake(command, check, stdout):
        tool, args = Path(command[2]).name, dict(zip(command[3::2], command[4::2]))
        if tool == "p9_dev_scenarios.py":
            made.append(int(args["--seed"]))
            return
        seed, rows = made[-1], []
        for name in ("D1", "D3-turn"):
            close = (name == "D3-turn" and seed == 1) or (name == "D1" and seed == 3)
            rows.append({"id": "M%d-%s-1" % (seed, name), "success": True, "abort": None, "transit_s": 1, "oracle_transit_s": 1,
                         "min_static_clearance_m": 1.0, "min_dynamic_clearance_m": 0.1 if close else 0.5, "sidesteps": 0,
                         "no_safe_action": 0, "time_by_state": {}, "n5_wait_s": 0, "h3_steps": 0, "clearance_below_0_20": close,
                         "transitions": [{"from": "YIELD", "to": "NORMAL", "reason": "progress_clear"}]})
        Path(args["--out"]).write_text(json.dumps({"rows": rows}))
    monkeypatch.setattr(scenario_search.subprocess, "run", fake)
    scenario_search.main(["--out", str(tmp_path), "--permitted", "50", "--seed", "1"])
    report = json.loads((tmp_path / "summary.json").read_text())
    assert made == [1, 2, 3]  # seed 1 was close only outside the envelope
    assert report["permitted"]["closer_than_0_20_m"] == ["M3-D1-1"] and report["permitted"]["scenarios"] == 3
    assert report["outside_the_envelope"]["scenarios"] == 3 and report["permitted"]["returns_to_normal_max"] == 1
    scenario_search.main(["--out", str(tmp_path), "--permitted", "50", "--seed", "1"])
    assert made == [1, 2, 3]  # finished seeds are not run again


# ---- the portable folder and the start file ------------------------------------------------------------------------------
def test_the_folder_works_without_the_repository(tmp_path):
    folder = tmp_path / "runtime"
    for path in package.files():
        (folder / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / path, folder / path)
    code = ("import gwm_onboard; from gwm_onboard import accepted, config, control, fast, monitor, records, replay\n"
            "config.load('configs/replay.json', 'replay'); print(accepted.verify(), accepted.REPO)")
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    done = subprocess.run([sys.executable, "-B", "-c", code], cwd=folder / "onboard", env=env, capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert Path(done.stdout.split(None, 1)[1].strip()) == folder.resolve()
    assert (folder / start.SENSOR_PROFILE.relative_to(ROOT)).is_file()
    done = subprocess.run([sys.executable, "-B", "start.py", "--mode", "vehicle", "--config", "configs/sitl.json", "--records", "r"],
                          cwd=folder / "onboard", env=env, capture_output=True, text=True)
    assert done.returncode == 2 and not (folder / "onboard/r").exists()  # a real vehicle is refused here too


def test_the_start_file_gives_each_process_its_own_transport_settings():
    sensor, other = start.environments({"PYTHONPATH": "/x"})
    assert sensor["FASTRTPS_DEFAULT_PROFILES_FILE"].endswith("network_fastdds.xml")
    assert other.get("FASTRTPS_DEFAULT_PROFILES_FILE") != sensor["FASTRTPS_DEFAULT_PROFILES_FILE"]
    assert all(e["PYTHONPATH"].split(os.pathsep) == [str(ROOT / "onboard"), "/x"] for e in (sensor, other))
    assert not [k for k in other if k.startswith("GWM_ALLOW")]  # it gives no permission by itself


# ---- resource limits -----------------------------------------------------------------------------------------------------
LIMITED = """
import json, os, subprocess, sys
sys.path.insert(0, sys.argv[1])
import limits
limits.enter(sys.argv)
groups = limits.Groups(("a", "b"), 2, 200 * 1024 ** 2, slower=4)
busy = "import time,os,json; t=time.monotonic(); n=time.process_time()\\nwhile time.monotonic()-t<1.5: pass\\n" \\
       "print(json.dumps([time.process_time()-n, sorted(os.sched_getaffinity(0))]))"
a = subprocess.run([sys.executable, "-c", busy], preexec_fn=groups.join("a"), capture_output=True, text=True)
b = subprocess.run([sys.executable, "-c", "x = bytearray(400 * 1024 ** 2)"], preexec_fn=groups.join("b"))
print(json.dumps({"busy": json.loads(a.stdout), "too_big": b.returncode, "own": sorted(os.sched_getaffinity(0)),
                  "sample": groups.sample(), **groups.result()}))
"""


@pytest.mark.skipif(sys.platform != "linux" or not shutil.which("systemd-run") or subprocess.run(
    ["systemd-run", "--user", "--scope", "-q", "true"], capture_output=True).returncode != 0, reason="needs systemd user groups")
def test_the_limits_really_hold(tmp_path):
    script = tmp_path / "limited.py"
    script.write_text(LIMITED)
    env = {k: v for k, v in os.environ.items() if k != "GWM_ONBOARD_SCOPE"}
    done = subprocess.run([sys.executable, str(script), str(ROOT / "onboard/tools")], capture_output=True, text=True, env=env)
    assert done.returncode == 0, done.stderr
    out = json.loads(done.stdout)
    used, processors = out["busy"]
    assert 0.25 < used < 0.55 and processors == [0, 1] and not set(out["own"]) & {0, 1}  # a quarter of 1.5 s
    assert out["groups"]["a"]["stopped_by_the_limit"] > 50 and out["groups"]["a"]["stopped_s"] > 0.5
    assert out["too_big"] == -9 and out["groups"]["b"]["killed_for_memory"] == 1 and out["memory_max_bytes"] == 200 * 1024 ** 2
    assert Counter(out["sample"].keys()) == Counter(["a", "b"])
