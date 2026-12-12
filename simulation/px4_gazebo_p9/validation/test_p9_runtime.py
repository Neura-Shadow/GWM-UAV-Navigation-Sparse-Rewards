"""P9 flight runtime, offline: the flight worlds, the vehicle model, `gz_env.sh`, the runner's hooks, the manifest's
bindings and authorizations, the classification, the assessment and the block rules.

Nothing is launched: runner hooks run on objects without a namespace, launches are recorded, and the base world is a
synthetic stand-in for PX4's `default.sdf` (the pinned one is checked read-only in the M2 report).
"""
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import types

import numpy as np
import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation")]
import p9_classify as CL  # noqa: E402
import p9_flight_assets as FA  # noqa: E402
import p9_flight_evaluate as FE  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_runner as R  # noqa: E402
import p9_v0_assets as A  # noqa: E402
import run_p9_block as B  # noqa: E402

BASE_WORLD = ('<sdf version="1.9"><world name="default"><physics type="ode"/>'
              '<model name="ground_plane"><static>true</static></model></world></sdf>')
DOC = FA.scenarios()
GZ_ENV = "\n".join(["#!/usr/bin/env bash", "export PX4_GZ_MODELS=/px4/Tools/simulation/gz/models",
                    "export PX4_GZ_WORLDS=/px4/Tools/simulation/gz/worlds", "export PX4_GZ_PLUGINS=/px4/plugins",
                    "export PX4_GZ_SERVER_CONFIG=/px4/server.config", "",
                    "export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:$PX4_GZ_WORLDS",
                    "export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:$PX4_GZ_PLUGINS",
                    "export GZ_SIM_SERVER_CONFIG_PATH=$PX4_GZ_SERVER_CONFIG"]) + "\n"
PLUGIN = '    <plugin entity_name="*" entity_type="world" filename="gz-sim-%s-system" name="gz::sim::systems::%s"/>\n'
SERVER_CONFIG = ("<server_config>\n  <plugins>\n" + PLUGIN % ("physics", "Physics") + PLUGIN % ("imu", "Imu")
                 + PLUGIN % ("navsat", "NavSat") + PLUGIN % ("magnetometer", "Magnetometer")
                 + '    <plugin entity_name="*" entity_type="world" filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
                   "      <render_engine>ogre2</render_engine>\n    </plugin>\n"
                   '    <!-- <plugin entity_name="*" entity_type="world" filename="libTemplatePlugin.so" name="custom::TemplateSystem"/> -->\n'
                   "  </plugins>\n</server_config>\n")


def sha(text):
    return hashlib.sha256(text.encode()).hexdigest()


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value) + "\n")


def scenario(sid):
    return FA.scenario(sid, DOC)


def first(kind, moving):
    return next(s for s in DOC["scenarios"] if s["kind"] == kind and bool(s["obstacles"]) == moving)


# ---- the flight worlds (addendum F-CT-1 §5) and the vehicle ----------------------------------------------------------
def test_every_generated_world_carries_each_contact_topic_where_gazebo_reads_it():
    assert len(DOC["scenarios"]) == 39
    for s in DOC["scenarios"]:
        text, decl = FA.world(s, BASE_WORLD, DOC["envelope"])
        assert FA.contact_topics_where_read(text) == [], s["id"]
        names = [b["name"] for b in s["boxes"]] + [o["id"] for o in s["obstacles"]]
        assert decl["contact_topics"] == {n: "/gwm/p9/contacts/" + n for n in names}, s["id"]
        assert decl["scenario"] == s["id"] and decl["scenario_sha256"] == s["sha256"] and decl["vehicle_name"] == FA.VEHICLE


def test_a_contact_topic_written_the_p4_way_is_refused():
    text, _ = FA.world(first("v4", False), BASE_WORLD, DOC["envelope"])
    p4_form = text.replace("<contact><collision>collision</collision><topic>", "<contact><collision>collision</collision><x>", 1)
    p4_form = p4_form.replace("</topic></contact>", "</x></contact><topic>/gwm/p4/contacts/x</topic>", 1)
    assert FA.contact_topics_where_read(p4_form) == [first("v4", False)["boxes"][0]["name"]]


def test_static_boxes_are_four_metres_tall_and_obstacles_have_their_system():
    s = first("v4", True)
    text, decl = FA.world(s, BASE_WORLD, DOC["envelope"])
    assert all(b["size_m"][2] == 4.0 and b["center_m"][2] == 2.0 for b in decl["boxes"])
    assert text.count("gz::sim::systems::PythonSystemLoader") == len(s["obstacles"])
    assert "<world name=\"default\">" in text and FA.world(s, BASE_WORLD, DOC["envelope"])[0] == text


def test_the_base_world_must_be_plain():
    with pytest.raises(ValueError):
        FA.world(first("v4", True), BASE_WORLD.replace("<physics", '<plugin name="x" filename="y"/><physics'), DOC["envelope"])
    with pytest.raises(ValueError):
        FA.world(first("v4", True), BASE_WORLD.replace('name="default"', 'name="other"'), DOC["envelope"])


def test_the_vehicle_is_v0b_c3_and_the_bridge_feeds_the_stack_scan_topic():
    plan = json.loads(FA.V0B_PLAN.read_text())
    _, files = A.lidar_model(plan, "C3")
    sdf = FA.vehicle_model()["x500_depth/model.sdf"]
    assert sdf == next(t for r, t in files.items() if r.endswith("/model.sdf"))
    assert "<samples>1080</samples>" in sdf and "<update_rate>30</update_rate>" in sdf and "/gwm/p9/lidar/scan" in sdf
    impl = json.loads((P9 / "configs/p9_impl_params.json").read_text())
    bridge = FA.bridge(impl)
    assert "ros_topic_name: " + impl["topics"]["scan"] in bridge and "gz_topic_name: /gwm/p9/lidar/scan" in bridge


def test_gz_env_points_px4_at_the_run_and_exports_the_obstacle_system_only_with_obstacles():
    text, pinned = FA.gz_env(GZ_ENV, "/run/world", "/run/models", server_config="/run/p9_gz_server.config")
    assert pinned == "/px4/Tools/simulation/gz/models"
    assert "export PX4_GZ_WORLDS=/run/world" in text and "export PX4_GZ_MODELS=/run/models" in text
    assert "GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:/px4/Tools/simulation/gz/models:$PX4_GZ_WORLDS" in text
    assert "GWM_P9_OBSTACLES" not in text and "PYTHONPATH" not in text
    moving, _ = FA.gz_env(GZ_ENV, "/run/world", "/run/models", "/run/world/systems", "/run/world/obstacles.json",
                          server_config="/run/p9_gz_server.config")
    assert "export PYTHONPATH=/run/world/systems${PYTHONPATH:+:$PYTHONPATH}" in moving
    assert "export GWM_P9_OBSTACLES=/run/world/obstacles.json" in moving
    with pytest.raises(ValueError):
        FA.gz_env(GZ_ENV, "/run/world", "/run/models", "/run/world/systems", server_config="/s")
    with pytest.raises(ValueError):
        FA.gz_env(GZ_ENV.replace("$PX4_GZ_MODELS:$PX4_GZ_WORLDS", "$PX4_GZ_WORLDS"), "/w", "/m", server_config="/s")
    with pytest.raises(TypeError):  # the server configuration is never left to PX4's pinned file
        FA.gz_env(GZ_ENV, "/w", "/m")


def test_gz_env_gives_gazebo_the_runs_server_configuration():
    """F2b (the V2 design §17): PX4_GZ_SERVER_CONFIG is the run's copy, and GZ_SIM_SERVER_CONFIG_PATH follows it."""
    text, _ = FA.gz_env(GZ_ENV, "/run/world", "/run/models", server_config="/run/p9_gz_server.config")
    lines = text.splitlines()
    assert lines.count("export PX4_GZ_SERVER_CONFIG=/run/p9_gz_server.config") == 1
    assert "/px4/server.config" not in text
    assert lines.index("export PX4_GZ_SERVER_CONFIG=/run/p9_gz_server.config") < \
        lines.index("export GZ_SIM_SERVER_CONFIG_PATH=$PX4_GZ_SERVER_CONFIG")
    for bad in (GZ_ENV.replace("export GZ_SIM_SERVER_CONFIG_PATH=$PX4_GZ_SERVER_CONFIG\n", ""),
                GZ_ENV.replace("GZ_SIM_SERVER_CONFIG_PATH=$PX4_GZ_SERVER_CONFIG", "GZ_SIM_SERVER_CONFIG_PATH=/px4/server.config"),
                GZ_ENV.replace("export PX4_GZ_SERVER_CONFIG=/px4/server.config\n", ""),
                GZ_ENV + "export PX4_GZ_SERVER_CONFIG=/other\n"):
        with pytest.raises(ValueError, match="SERVER_CONFIG"):
            FA.gz_env(bad, "/w", "/m", server_config="/s")


def test_the_server_configuration_drops_exactly_the_magnetometer_system():
    """F2b: one line fewer, every other line byte for byte, every other system kept in order."""
    out = FA.server_config(SERVER_CONFIG)
    dropped = [line for line in SERVER_CONFIG.splitlines(keepends=True) if line not in out.splitlines(keepends=True)]
    assert dropped == [PLUGIN % ("magnetometer", "Magnetometer")]
    assert out == SERVER_CONFIG.replace(PLUGIN % ("magnetometer", "Magnetometer"), "")
    assert FA._plugin_names(out) == ["gz::sim::systems::Physics", "gz::sim::systems::Imu", "gz::sim::systems::NavSat",
                                     "gz::sim::systems::Sensors"]
    assert "TemplateSystem" in out and "<render_engine>ogre2</render_engine>" in out
    with pytest.raises(ValueError, match="exactly once"):
        FA.server_config(out)  # none left
    with pytest.raises(ValueError, match="exactly once"):
        FA.server_config(SERVER_CONFIG.replace(PLUGIN % ("imu", "Imu"), PLUGIN % ("magnetometer", "Magnetometer")))
    with pytest.raises(ValueError, match="exactly once"):  # a commented-out declaration is not the system
        FA.server_config(out.replace("custom::TemplateSystem", FA.MAGNETOMETER_SYSTEM))
    split = SERVER_CONFIG.replace('filename="gz-sim-magnetometer-system" name', 'filename="gz-sim-magnetometer-system"\n      name')
    with pytest.raises(ValueError):
        FA.server_config(split)


# ---- the manifest ---------------------------------------------------------------------------------------------
def test_specs_identity_is_the_approved_bundle_and_detects_a_changed_file(tmp_path, monkeypatch):
    assert M.specs_identity()["canonical_sha256"] == M.APPROVED_SPECS
    copy = tmp_path / "p9_stack_params.json"
    copy.write_text((P9 / "configs/p9_stack_params.json").read_text() + " ")
    paths = {k: dict(v) for k, v in M.SPEC_PATHS.items()}
    paths["bound_sha256"]["stack_params"] = copy
    monkeypatch.setattr(M, "SPEC_PATHS", paths)
    with pytest.raises(ValueError, match="stack_params"):
        M.specs_identity()


def test_world_bindings_cover_the_flown_scenarios_and_are_pure():
    b = M.world_bindings(BASE_WORLD, DOC)
    flown = [s["id"] for s in DOC["scenarios"] if s["kind"] in ("v3", "v4")]
    assert sorted(b) == sorted(flown) and len(b) == 34 and b == M.world_bindings(BASE_WORLD, DOC)
    assert all((r["trajectories_sha256"] is None) == (not scenario(k)["obstacles"]) for k, r in b.items())
    assert b["D1-1"]["world_sha256"] == sha(FA.world(scenario("D1-1"), BASE_WORLD, DOC["envelope"])[0])


def test_the_candidate_binds_the_derived_server_configuration(tmp_path, monkeypatch):
    """F2b: the worlds identity carries the SHA-256 of the pinned server.config without its Magnetometer system, from
    the same PX4 tree whose pins it checks; a pinned file without that system cannot be bound."""
    tree = tmp_path / "px4"
    (tree / "worlds").mkdir(parents=True)
    (tree / "worlds/default.sdf").write_text(BASE_WORLD)
    (tree / FA.SERVER_CONFIG).parent.mkdir(parents=True)
    (tree / FA.SERVER_CONFIG).write_text(SERVER_CONFIG)
    monkeypatch.setattr(M, "px4_gz_dirs", lambda root: (tree / "worlds", tree / "models", tree))
    monkeypatch.setattr(M, "asset_differences", lambda t, pins=None: [])
    ident = M.worlds_identity(tmp_path, ("v2",))
    assert ident["server_config_sha256"] == sha(FA.server_config(SERVER_CONFIG)) == M.server_config_sha256(tree)
    assert ident["server_config_sha256"] != M.digest(tree / FA.SERVER_CONFIG)
    (tree / FA.SERVER_CONFIG).write_text(FA.server_config(SERVER_CONFIG))
    with pytest.raises(ValueError, match="Magnetometer"):
        M.worlds_identity(tmp_path, ("v2",))
    pins = json.loads(FA.V0B_PLAN.read_text())["pinned_assets_sha256"]
    assert pins[FA.SERVER_CONFIG] == "60871c73e32ecde05e008aaf995e1b9c09906ca3dacb143c595522c68d399172"  # V0b pin


def test_offline_records_must_exist_and_pass(tmp_path, monkeypatch):
    monkeypatch.setattr(M, "REPO", tmp_path)
    monkeypatch.setattr(M, "OFFLINE_RECORDS", {"V1": "v1.json", "V2": "v2.json"})
    monkeypatch.setattr(M, "package_hash", lambda manifest=None: "p" * 64)
    with pytest.raises(ValueError, match="V1"):
        M.offline_records()
    here = {"hash": "p" * 64}
    write_json(tmp_path / "v1.json", {"summary": {"passed": True}, "package": here})
    write_json(tmp_path / "v2.json", {"summary": {"passed": False}, "package": here})
    with pytest.raises(ValueError, match="V2"):
        M.offline_records()
    write_json(tmp_path / "v2.json", {"summary": {"passed": True}, "package": {"hash": "q" * 64}})
    with pytest.raises(ValueError, match="another package"):  # FC-8: a record of an earlier package
        M.offline_records()
    write_json(tmp_path / "v2.json", {"summary": {"passed": True}, "package": here})
    assert set(M.offline_records()) == {"V1", "V2"}
    assert set(M.offline_records(M.record_stages(M.V2_STAGE))) == {"V1"}  # a V2 candidate binds V1 only
    assert M.record_stages() == ("V1", "V2")


def test_owner_copy_and_asset_pins(tmp_path):
    assert M.owner_identity()["sha256"] == M.digest(M.P3_OWNER)
    (tmp_path / "a").mkdir()
    (tmp_path / "a/f").write_text("x")
    assert M.asset_differences(tmp_path, {"a/f": sha("x")}) == []
    assert M.asset_differences(tmp_path, {"a/f": sha("y"), "a/missing": sha("x")}) == ["a/f", "a/missing"]


def test_schedule_slots_and_block_authorizations(tmp_path):
    sched = M.schedule()
    assert M.schedule_slot(1, 1)["scenario"] == sched["blocks"]["A"][0]
    assert M.schedule_slot(2, 16)["scenario"] == sched["blocks"]["B"][15]
    for block, slot in ((1, 0), (1, 17), (3, 1)):
        with pytest.raises(PermissionError):
            M.schedule_slot(block, slot)
    path = tmp_path / "auth.json"
    write_json(path, M.authorization_template(2, "s" * 64, "operator"))
    assert M.require_authorization(path, 2, "s" * 64)["block_name"] == "B"
    for block, sha_ in ((1, "s" * 64), (2, "t" * 64)):
        with pytest.raises(PermissionError):
            M.require_authorization(path, block, sha_)
    with pytest.raises(ValueError):
        M.authorization_template(3, "s" * 64, "operator")


def test_dry_runs_fly_the_v3_scenarios_on_a_development_candidate_only(tmp_path):
    path = tmp_path / "dry.json"
    write_json(path, M.dry_run_template("d" * 64, "operator", "statement", ["V3-1", "V3-2"], 2))
    assert M.require_dry_run_approval(path, "d" * 64, {"development": True})["items"] == ["V3-1", "V3-2"]
    with pytest.raises(PermissionError):
        M.require_dry_run_approval(path, "d" * 64, {"development": False})
    write_json(path, M.dry_run_template("d" * 64, "operator", "statement", ["D1-1"], 1))
    with pytest.raises(PermissionError, match="V3"):
        M.require_dry_run_approval(path, "d" * 64, {"development": True})


def test_live_locks_exclude_each_other(tmp_path):
    (tmp_path / "state").mkdir()
    M.acquire_live_lock(tmp_path, "a")
    with pytest.raises(SystemExit):
        M.acquire_live_lock(tmp_path, "a")
    assert M.live_locks(tmp_path) == [str(M.live_lock(tmp_path))]
    M.release_live_lock(tmp_path, "a")
    assert M.live_locks(tmp_path) == []
    (tmp_path / M.p8_manifest.LIVE_LOCK).write_text("{}")
    with pytest.raises(SystemExit, match="P8"):
        M.acquire_live_lock(tmp_path, "a")


# ---- the runner (no runtime) --------------------------------------------------------------------------------------
def test_parse_keeps_the_accepted_runner_fields():
    a = R.parse(["--run", "--item", "D1-1", "--scope", M.SCOPE, "--block", "1", "--slot", "13", "--manifest", "m",
                 "--authorization", "a", "--allow-simulated-flight"])
    assert (a.controller, a.gate, a.scope, a.variant, a.fixture, a.scenario) == ("p4", "P9", "flight", None, None, "D1-1")
    with pytest.raises(SystemExit):
        R.parse(["--run", "--item", "V3-1", "--scope", "DRY", "--block", "1", "--manifest", "m", "--authorization", "a"])
    with pytest.raises(SystemExit):
        R.parse(["--run", "--item", "D1-1", "--scope", M.SCOPE, "--block", "3", "--slot", "1", "--manifest", "m",
                 "--authorization", "a"])


def test_flights_by_kind_and_retention_profile():
    def init(item, scope):
        obj = types.SimpleNamespace(args=types.SimpleNamespace(p7_scope=scope, block=0, slot=0, item=item))
        R.P9Flight.p7_init(obj)
        return obj
    assert init("V3-1", "DRY").dry and not init("D2-3", M.SCOPE).dry
    for item, scope in (("V2-D1", "DRY"), ("D1-1", "DRY"), ("V3-1", M.SCOPE)):
        with pytest.raises(ValueError):
            init(item, scope)
    assert R.profile_for("D1-1", False) == "FULL_VALIDATION" and R.profile_for("D1-2", False) == "SELECTIVE_RETENTION"
    assert R.profile_for("V3-1", True) == "FULL_VALIDATION"


def bare_runner(tmp_path, item="D1-1"):
    r = object.__new__(R.P9Runner)
    r.root, r.run, r.item, r.dry = tmp_path / "root", tmp_path / "run", item, False
    r.spec_doc, r.scn = DOC, scenario(item)
    r.sensors, r.marker, r.summary = {"model": "x500_depth_71"}, tmp_path / "marker.json", {"p9": {}}
    r.run.mkdir(parents=True)
    (r.run / "p9").mkdir()
    write_json(r.root / M.BUILD_RECEIPT, {"install": "/install"})
    return r


def test_sensing_launch_order_arguments_and_truth_independence(tmp_path):
    r = bare_runner(tmp_path)
    _, r.declaration = FA.world(r.scn, BASE_WORLD, DOC["envelope"])
    launched = []
    r.launch = lambda name, command, env, *a, **k: launched.append((name, command, env))
    r.environment = lambda extra=None: dict({"PATH": "/usr/bin"}, **(extra or {}))
    r.launch_p4_sensing()
    assert [n for n, _, _ in launched] == ["p9-truth-observer", "p9-lidar-recorder", "p9-lidar-bridge", "p9-perception"]
    truth = launched[0][1]
    assert truth[4:7] == [str(r.run), "default", "x500_depth_71"]
    assert [truth[i + 1] for i, x in enumerate(truth) if x == "--obstacle"] == [o["id"] for o in r.scn["obstacles"]]
    assert sorted(truth[i + 1] for i, x in enumerate(truth) if x == "--contact") == sorted(r.declaration["contact_topics"].values())
    assert launched[1][1][-2:] == ["--profile", "FULL_VALIDATION"]
    for name, command, env in launched:
        p9_gated = name in ("p9-truth-observer", "p9-lidar-recorder")
        assert (env.get("GWM_ALLOW_P9_RUNTIME") == "1") == p9_gated and "GWM_P9_OBSTACLES" not in env
    perception = launched[3][1]
    assert perception[0] == "/install/gwm_dynamic_navigation/lib/gwm_dynamic_navigation/p9_perception"
    assert perception[perception.index("--p9-stack-params-sha256") + 1] == M.digest(P9 / "configs/p9_stack_params.json")
    assert perception[perception.index("--p9-impl-params-sha256") + 1] == M.digest(P9 / "configs/p9_impl_params.json")


def test_the_controller_command_is_the_accepted_one_with_p9_control(tmp_path):
    class Accepted:
        def p4_controller_command(self, env):
            return ["/p4/p4_control", "--config", "c", "--run-dir", "r", "--flight"], dict(env, GWM_ALLOW_SITL_COMMANDS="1")

    class Runner(R.P9Flight, Accepted):
        pass

    r = object.__new__(Runner)
    r.root, r.run, r.v2 = tmp_path, tmp_path / "run", False
    write_json(tmp_path / M.BUILD_RECEIPT, {"install": "/install"})
    command, env = r.p4_controller_command({})
    assert command[0] == "/install/gwm_dynamic_navigation/lib/gwm_dynamic_navigation/p9_control"
    assert command[1:6] == ["--config", "c", "--run-dir", "r", "--flight"] and "--p9-impl-params" in command
    assert command[-2:] == ["--p9-mode", "transit"]  # the mode is always given
    assert env["GWM_ALLOW_SITL_COMMANDS"] == "1"
    r.v2 = True
    assert r.p4_controller_command({})[0][-2:] == ["--p9-mode", "v2"]


def px4_flight(tmp_path, shown):
    """A P9 flight over a stand-in for the accepted chain: `shown[command]` is what PX4's console prints for it (a list
    gives one reply per call)."""
    launched = []

    class Accepted:
        def environment(self, extra=None):
            return dict({"PATH": "/usr/bin"}, **(extra or {}))

        def launch(self, name, command, env, stop_method="SIGINT", grace=None, cwd=None):
            launched.append(name)
            return name

    class Runner(R.P9Flight, Accepted):
        pass

    def reply(command):
        value = shown[command]
        return value.pop(0) if isinstance(value, list) else value

    r = object.__new__(Runner)
    r.run, r.summary = tmp_path, {"p9": {}}
    r.console = types.SimpleNamespace(command=reply)
    return r, launched


def shown_param(name, value):
    return ("Symbols: x = used, + = saved, * = unsaved\r\n\x1b[0mx + %s [123,456] : %s\r\n\r\n 994/1920 parameters used.\r\n"
            "pxh> " % (name, value))


ESC = "\x1b[0m\x1b[0m"  # as PX4's console colours the listener's fields


def shown_mag(*instances):
    """What `listener sensor_mag -n 1` prints for these (device ID, timestamp) instances (PX4 v1.17 listener_main.cpp;
    timestamp None: advertised, nothing to copy yet)."""
    head = "listener sensor_mag -n 1\r\n"

    def message(device, stamp):
        if stamp is None:
            return ""
        return (ESC + " sensor_mag\r\n" + ESC + "    timestamp: " + ESC + "%d" % stamp + ESC + " (0.004000 seconds ago)\r\n"
                + ESC + "    timestamp_sample: " + ESC + "%d" % stamp + ESC + " (0 us before timestamp)\r\n"
                + ESC + "    device_id: " + ESC + "%d" % device + ESC + " (Type: 0x03, SIMULATION:1 (0x03))\r\n"
                + ESC + "    x: " + ESC + "0.21000" + ESC + "\r\n")

    if not instances:
        return head + "never published\r\npxh> "
    if len(instances) == 1:
        return head + "\r\nTOPIC: sensor_mag\r\n" + message(*instances[0]) + "pxh> "
    return head + "\r\nTOPIC: sensor_mag %d instances\r\n" % len(instances) + "".join(
        "\r\nInstance %d:\r\n" % i + message(*m) for i, m in enumerate(instances)) + "pxh> "


def good_px4(**changes):
    """PX4's console at boot under F2b: what P9 sets, EKF2's defaults, sensor_mag_sim running, and one magnetometer
    whose readings advance (a fresh list each call)."""
    shown = {"param show SENS_EN_MAGSIM": shown_param("SENS_EN_MAGSIM", "1"),
             "param show EKF2_DECL_TYPE": shown_param("EKF2_DECL_TYPE", "3"),
             "param show EKF2_MAG_DECL": shown_param("EKF2_MAG_DECL", "0.0000"),
             "param show EKF2_MAG_TYPE": shown_param("EKF2_MAG_TYPE", "0"),
             "sensor_mag_sim status": "sensor_mag_sim status\r\n\x1b[0mINFO  [sensor_mag_sim] running\r\npxh> ",
             "listener sensor_mag -n 1": [shown_mag((197388, 6431360)), shown_mag((197388, 6451360))]}
    shown.update(changes)
    return shown


def test_px4_alone_gets_its_own_magnetometer_and_ekf2_keeps_its_defaults(tmp_path):
    """F2b (the V2 design §17): PX4's launch alone gets SENS_EN_MAGSIM 1; no EKF2 parameter is set (H1's are gone)."""
    assert R.P9_PX4_PARAMS == {"SENS_EN_MAGSIM": 1}
    assert R.PX4_DEFAULTS == {"EKF2_DECL_TYPE": (3,), "EKF2_MAG_DECL": (0.0, 3.4058), "EKF2_MAG_TYPE": (0,)}
    r, _ = px4_flight(tmp_path, {})
    px4 = r.environment({"PX4_SIM_MODEL": "gz_x500_depth", "PX4_PARAM_SDLOG_MODE": "1"})
    assert {k: v for k, v in px4.items() if k.startswith("PX4_PARAM_")} == {"PX4_PARAM_SENS_EN_MAGSIM": "1",
                                                                            "PX4_PARAM_SDLOG_MODE": "1"}
    assert px4["PATH"] == "/usr/bin" and not [k for k in px4 if k.startswith("PX4_PARAM_EKF2")]
    for extra in (None, {}, {"FASTRTPS_DEFAULT_PROFILES_FILE": "p3_fastdds.xml"}, {"LD_LIBRARY_PATH": "/agent"}):
        assert not [k for k in r.environment(extra) if k.startswith("PX4_PARAM_")]


def test_the_magnetometer_setup_is_checked_before_the_first_ros_process(tmp_path, monkeypatch):
    monkeypatch.setattr(R, "MAG_CHECK_WAIT_S", 0)
    (tmp_path / "good").mkdir()
    shown = good_px4()
    r, launched = px4_flight(tmp_path / "good", dict(shown, **{"listener sensor_mag -n 1": list(shown["listener sensor_mag -n 1"])}))
    assert r.launch("dds-agent", [], {}) == "dds-agent" and not r.summary["p9"]  # nothing read before PX4's boot
    assert r.launch("clock-bridge", [], {}) == "clock-bridge" and launched == ["dds-agent", "clock-bridge"]
    params = r.summary["p9"]["px4_params"]
    assert params["applied"] is True and params["set"] == {"SENS_EN_MAGSIM": 1}
    assert params["effective"] == {"SENS_EN_MAGSIM": 1.0, "EKF2_DECL_TYPE": 3.0, "EKF2_MAG_DECL": 0.0, "EKF2_MAG_TYPE": 0.0}
    assert r.summary["p9"]["magnetometer"] == {"sensor_mag_sim_running": True,
                                               "readings": [[1, 197388, 6431360], [1, 197388, 6451360]],
                                               "expected_device_id": 197388, "ok": True}
    saved = {"param show " + n: "param_show_" + n for n in R.px4_readback_expected()}
    saved.update({"sensor_mag_sim status": "sensor_mag_sim_status"})
    for command, name in saved.items():
        assert (tmp_path / "good" / ("console-" + name + ".txt")).read_bytes() == shown[command].encode()
    for i, text in enumerate(shown["listener sensor_mag -n 1"]):
        assert (tmp_path / "good" / ("console-listener_sensor_mag-%d.txt" % (i + 1))).read_bytes() == text.encode()
    # under EKF2_DECL_TYPE 3 PX4 writes its table's declination into EKF2_MAG_DECL itself (findings §9)
    (tmp_path / "table").mkdir()
    r, launched = px4_flight(tmp_path / "table", good_px4(**{"param show EKF2_MAG_DECL": shown_param("EKF2_MAG_DECL", "3.4058")}))
    assert r.launch("clock-bridge", [], {}) == "clock-bridge"
    # an instance appears at its first message; the check waits for two readings in a row with data
    (tmp_path / "late").mkdir()
    replies = [shown_mag(), shown_mag((197388, None)), shown_mag((197388, 6431360)), shown_mag((197388, 6451360))]
    r, launched = px4_flight(tmp_path / "late", good_px4(**{"listener sensor_mag -n 1": replies}))
    assert r.launch("clock-bridge", [], {}) == "clock-bridge" and len(r.summary["p9"]["magnetometer"]["readings"]) == 4
    one, two = shown_mag((197388, 6431360)), shown_mag((197388, 6451360), (197388, 6450000))
    bad = {"magsim_off": {"param show SENS_EN_MAGSIM": shown_param("SENS_EN_MAGSIM", "0")},
           "magsim_missing": {"param show SENS_EN_MAGSIM": "pxh> "},
           "h1_decl_type": {"param show EKF2_DECL_TYPE": shown_param("EKF2_DECL_TYPE", "2")},
           "f1_decl_type": {"param show EKF2_DECL_TYPE": shown_param("EKF2_DECL_TYPE", "0")},
           "h1_decl": {"param show EKF2_MAG_DECL": shown_param("EKF2_MAG_DECL", "-2.5640")},
           "h1_init": {"param show EKF2_MAG_TYPE": shown_param("EKF2_MAG_TYPE", "6")},
           "decl_missing": {"param show EKF2_MAG_DECL": "pxh> "},
           "not_running": {"sensor_mag_sim status": "sensor_mag_sim status\r\nINFO  [sensor_mag_sim] not running\r\npxh> "},
           "two_magnetometers": {"listener sensor_mag -n 1": shown_mag((197388, 6431360), (197388, 6431000))},
           "second_appears": {"listener sensor_mag -n 1": [one, two]},  # the gz bridge's first message came later
           "stalled": {"listener sensor_mag -n 1": one},  # the same message twice: nothing is publishing
           "never_published": {"listener sensor_mag -n 1": shown_mag()},
           "advertised_only": {"listener sensor_mag -n 1": shown_mag((197388, None))},
           "other_device": {"listener sensor_mag -n 1": [shown_mag((197644, 6431360)), shown_mag((197644, 6451360))]}}
    attempts = {}
    for name, change in bad.items():
        (tmp_path / name).mkdir()
        r, launched = px4_flight(tmp_path / name, good_px4(**change))
        with pytest.raises(R.base.Abort, match="p9_px4_magnetometer_setup_not_applied"):
            r.launch("clock-bridge", [], {})
        assert launched == [], name
        assert not (r.summary["p9"]["px4_params"]["applied"] and r.summary["p9"]["magnetometer"]["ok"]), name
        attempts[name] = len(r.summary["p9"]["magnetometer"]["readings"])
    assert attempts["two_magnetometers"] == 1 and attempts["second_appears"] == attempts["stalled"] == 2
    assert attempts["never_published"] == attempts["advertised_only"] == R.MAG_CHECK_ATTEMPTS


def test_the_console_readings_are_parsed_as_px4_prints_them():
    assert R.sensor_mag_reading(shown_mag((197388, 6431360))) == (1, 197388, 6431360)
    assert R.sensor_mag_reading(shown_mag((197388, 5), (197388, 6), (1, 7))) == (3, None, None)
    assert R.sensor_mag_reading(shown_mag()) == (0, None, None)
    assert R.sensor_mag_reading(shown_mag((197388, None))) == (1, None, None)
    assert R.sensor_mag_reading("pxh> ") == (None, None, None)
    assert R.sensor_mag_reading("TOPIC: sensor_mag_extra\r\n") == (None, None, None)
    assert R.px4_module_running("INFO  [sensor_mag_sim] running\r\n")
    assert not R.px4_module_running("INFO  [sensor_mag_sim] not running\r\n") and not R.px4_module_running("pxh> ")
    assert R.px4_param_value(shown_param("EKF2_MAG_DECL", "3.4058"), "EKF2_MAG_DECL") == 3.4058


def mag_sim_body(declination_deg, inclination_deg, strength, heading_ned):
    """`SensorMagSim::Run` (SensorMagSim.cpp), noise left out: Dcmf(Eulerf(0, -inclination, declination)) * (strength,
    0, 0) from PX4's table at the ground-truth position, turned into the body by the ground-truth attitude (level)."""
    d, i, h = math.radians(declination_deg), math.radians(-inclination_deg), heading_ned

    def rz(a):
        return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])

    ry = np.array([[math.cos(i), 0.0, math.sin(i)], [0.0, 1.0, 0.0], [-math.sin(i), 0.0, math.cos(i)]])
    earth = rz(d) @ ry @ np.array([strength, 0.0, 0.0])  # Euler 3-2-1, roll 0
    return rz(h).T @ earth


@pytest.mark.parametrize("true_heading_deg", [-170.0, -90.0, -30.0, 0.0, 45.0, 120.0, 179.0])
def test_in_the_study_field_model_px4s_own_magnetometer_leaves_no_heading_offset(true_heading_deg):
    """F2b's prediction (the V2 design §17): EKF2 takes the heading at which the sensed field shows PX4's declination.
    With the field from PX4's table that is the true heading at every heading; with gz-sim 8 and the bridge (r1) it is
    5.97 deg off (findings F-HD-1). Inclination and strength as in the heading study."""
    sys.path.insert(0, str(REPO / "diagnostics/p9"))
    import p9_heading_study as HS
    px4_declination, h = 3.4058, math.radians(true_heading_deg)
    grid = h + np.radians(np.linspace(-10.0, 10.0, 10001))

    def ekf2_heading(m):
        return grid[int(np.argmin([abs(HS.wrap_deg(HS.apparent_field(m, g)[0] - px4_declination)) for g in grid]))]

    sensed = mag_sim_body(px4_declination, 63.2, 0.48, h)
    assert HS.apparent_field(sensed, h)[0] == pytest.approx(px4_declination)
    assert HS.apparent_field(sensed, h)[1] == pytest.approx(63.2)
    assert math.degrees(ekf2_heading(sensed) - h) == pytest.approx(0.0, abs=1.5e-3)
    gz = HS.px4_bridge(HS.gz_harmonic_body(2.5638, 63.2, 0.48, math.pi / 2 - h))
    assert math.degrees(ekf2_heading(gz) - h) == pytest.approx(HS.predicted_offset_deg(px4_declination, 2.5638), abs=1.5e-3)


PINNED_F2B = {"src/modules/simulation/sensor_mag_sim/SensorMagSim.cpp": "edf78345a7edbcb649b60b2c92f4919f7f5c9e4330551f2fe88660d2cc6a2053",
              "src/modules/simulation/sensor_mag_sim/SensorMagSim.hpp": "0581ec7a73d0d517feb57b8bd78a6083b6a2234022c1c7cc1cdf185a03529d11",
              "ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim": "dba9b8e3bfd4a5e7fef6cdb6ba7d6a23d593884886b6b91d132568f0ea4038eb",
              FA.SERVER_CONFIG: "60871c73e32ecde05e008aaf995e1b9c09906ca3dacb143c595522c68d399172"}


def test_f2b_rests_on_the_pinned_px4_files():
    """When the PX4 tree P9 flies from is on this host: the files F2b was specified from are the files there, and they
    hold what F2b relies on; the build's parameter defaults are the ones the readback requires."""
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    if not (root / M.PX4_RECEIPT).exists():
        pytest.skip("the pinned PX4 tree is not on this host")
    _worlds, _models, tree = M.px4_gz_dirs(root)
    assert {rel: M.digest(tree / rel) for rel in PINNED_F2B} == PINNED_F2B
    hpp = (tree / "src/modules/simulation/sensor_mag_sim/SensorMagSim.hpp").read_text()
    assert "PX4Magnetometer _px4_mag{%d, ROTATION_NONE};" % R.MAGSIM_DEVICE_ID in hpp
    assert "ORB_ID(vehicle_attitude_groundtruth)" in hpp and "ORB_ID(vehicle_global_position_groundtruth)" in hpp
    cpp = (tree / "src/modules/simulation/sensor_mag_sim/SensorMagSim.cpp").read_text()
    assert "_mag_earth_pred = Dcmf(Eulerf(0, -inclination_rad, declination_rad)) * Vector3f(field_strength_gauss, 0, 0);" in cpp
    assert "Vector3f expected_field = Dcmf{Quatf{attitude.q}} .transpose() * _mag_earth_pred;" in cpp
    rc = (tree / "ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim").read_text()
    assert "if param compare -s SENS_EN_MAGSIM 1\nthen\n\tsensor_mag_sim start\nfi" in rc
    pinned = (tree / FA.SERVER_CONFIG).read_text()
    out = FA.server_config(pinned)
    assert FA.MAGNETOMETER_SYSTEM not in out and len(pinned.splitlines()) - len(out.splitlines()) == 1
    assert M.server_config_sha256(tree) == sha(out)
    build = Path(json.loads((root / M.PX4_RECEIPT).read_text())["build"])
    defaults = {q["name"]: q["default"] for q in json.loads((build / "parameters.json").read_text())["parameters"]}
    assert defaults["SENS_EN_MAGSIM"] == 0  # off unless P9 sets it
    assert {name: (defaults[name],) for name in R.PX4_DEFAULTS} == {"EKF2_DECL_TYPE": (3,), "EKF2_MAG_DECL": (0.0,),
                                                                    "EKF2_MAG_TYPE": (0,)}
    assert all(defaults[name] == R.PX4_DEFAULTS[name][0] for name in R.PX4_DEFAULTS)


def test_stop_order_consumers_before_sources_and_truth_through_landing(tmp_path):
    r = object.__new__(R.P9Runner)
    order = []

    class Owned:
        def __init__(self, name):
            self.name, self.record = name, {"grace_s": 1}

        def poll(self):
            return None

        def request_stop(self, sig):
            order.append(self.name)

        def wait(self, grace):
            return True

    r.owned = [Owned(n) for n in ("p9-perception", "p9-lidar-bridge", "sensor-bridge", "clock-bridge",
                                  "p9-truth-observer", "p9-lidar-recorder")]
    r.stop("sensor-bridge")
    r.stop("clock-bridge")
    assert order == ["p9-perception", "p9-lidar-bridge", "sensor-bridge", "clock-bridge", "p9-truth-observer",
                     "p9-lidar-recorder"]


def world_runner(tmp_path, monkeypatch, item):
    r = bare_runner(tmp_path, item)
    worlds = tmp_path / "px4/worlds"
    worlds.mkdir(parents=True)
    (worlds / "default.sdf").write_text(BASE_WORLD)
    (tmp_path / "px4" / FA.SERVER_CONFIG).parent.mkdir(parents=True)
    (tmp_path / "px4" / FA.SERVER_CONFIG).write_text(SERVER_CONFIG)
    monkeypatch.setattr(M, "px4_gz_dirs", lambda root: (worlds, tmp_path / "px4/models", tmp_path / "px4"))
    monkeypatch.setattr(M, "asset_differences", lambda tree, pins=None: [])
    r.frozen = {"runtime": {"assets": {"Tools/simulation/gz/worlds/default.sdf": M.digest(worlds / "default.sdf")}}}
    r.p9_frozen = {"worlds": {"scenarios": M.world_bindings(BASE_WORLD, DOC), "vehicle": M.vehicle_identity(),
                              "server_config_sha256": M.server_config_sha256(tmp_path / "px4")}}
    for name, rel in M.PARAM_FILES.items():
        (r.run / Path(rel).name).write_text((P9 / rel).read_text())
    return r


def test_prepare_world_writes_the_bound_world_model_and_system(tmp_path, monkeypatch):
    r = world_runner(tmp_path, monkeypatch, "D5-2")
    r.prepare_world()
    assert all(r.summary["p9"]["world"]["checks"].values())
    assert (r.run / "models/x500_depth/model.sdf").exists() and (r.run / "world/systems/p9_obstacle_system.py").exists()
    assert json.loads((r.run / "p9/scenario.json").read_text())["scenario"] == "D5-2"
    (r.run / "rootfs").mkdir()
    (r.run / "rootfs/gz_env.sh").write_text(GZ_ENV)
    copy = r.run / "p9_gz_server.config"
    assert copy.read_text() == FA.server_config(SERVER_CONFIG) and r.summary["p9"]["world"]["checks"]["server_config"]
    assert r.summary["p9"]["world"]["server_config_sha256"] == M.digest(copy)
    r.point_px4_at_world()
    text = (r.run / "rootfs/gz_env.sh").read_text()
    assert "PX4_GZ_MODELS=" + str(r.run / "models") in text and "GWM_P9_OBSTACLES=" + str(r.run / "world/obstacles.json") in text
    assert ("export PX4_GZ_SERVER_CONFIG=%s" % copy) in text.splitlines() and "/px4/server.config" not in text
    assert r.summary["px4_world"]["server_config_sha256"] == M.digest(copy) == r.p9_frozen["worlds"]["server_config_sha256"]


def test_prepare_world_refuses_a_world_the_candidate_does_not_bind(tmp_path, monkeypatch):
    r = world_runner(tmp_path, monkeypatch, "S-2")
    r.p9_frozen["worlds"]["scenarios"]["S-2"] = dict(r.p9_frozen["worlds"]["scenarios"]["S-2"], world_sha256="0" * 64)
    with pytest.raises(R.base.Abort, match="world"):
        r.prepare_world()
    assert not (r.run / "world/systems").exists()  # a static scenario has no obstacle system


def test_prepare_world_refuses_a_server_configuration_the_candidate_does_not_bind(tmp_path, monkeypatch):
    r = world_runner(tmp_path, monkeypatch, "S-2")
    r.p9_frozen["worlds"]["server_config_sha256"] = M.digest(tmp_path / "px4" / FA.SERVER_CONFIG)  # the pinned file
    with pytest.raises(R.base.Abort, match="server_config"):
        r.prepare_world()
    assert r.summary["p9"]["world"]["checks"] == {"world": True, "vehicle_model": True, "bridge": True,
                                                  "obstacle_system": True, "server_config": False}


# ---- classification, assessment and block rules -------------------------------------------------------------------
def classified_run(tmp_path, failures, ledger_events=(), takeoff=True, record=None):
    run = tmp_path / "run"
    write_json(run / "summary.json", {"controller_result": {"transitions": [{"to": "TAKEOFF"}] if takeoff else []},
                                      "p9": {"item": "D1-2", "kind": "v4", "family": "D1", "dry_run": False}})
    write_json(run / "p9-evaluation.json", {"failures": failures, "status": "failed" if failures else "passed",
                                            "native_commands": {}, "p2_integrity": {"final_landed": True, "final_disarmed": True},
                                            "safety": {"min_truth_clearance_m": 0.9, "record": record or {"success": True}}})
    rows = [{"kind": "header"}] + [{"kind": "decision", "decision": {"events": [{"event": e}]}} for e in ledger_events]
    (run / "p9").mkdir()
    (run / "p9/decision-ledger.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows))
    return run


def classify(run, armed=True):
    return CL.build_record(run, ulog_reader=lambda s: armed, p2_facts_reader=lambda s: None)


def test_classification_reuses_the_frozen_classes_and_adds_fc6_fc7(tmp_path):
    rec = classify(classified_run(tmp_path, []))
    assert rec["validity"] == "valid" and rec["stop_reasons"] == [] and rec["outcome"] == "goal_success"
    rec = classify(classified_run(tmp_path / "a", ["safety:collision_contact", "p9:h3_imminent_contact"]))
    assert rec["stop_reasons"] == ["safety_event:safety:collision_contact"]
    assert rec["classes"]["hard_failures"] == ["p9:h3_imminent_contact"] and rec["outcome"] == "failure"
    rec = classify(classified_run(tmp_path / "b", ["p9:h8_subscriptions", "safety:contact_ledger_missing"]))
    assert set(rec["stop_reasons"]) == {CL.FC7_STOP, "safety_unverified:safety:contact_ledger_missing"}
    rec = classify(classified_run(tmp_path / "c", [], ledger_events=["p9_no_safe_action", "p9_safety_unverified_stale"]))
    assert rec["stop_reasons"] == ["safety_event:fc6:no_safe_action", "safety_event:fc6:stale_near_obstacle"]
    rec = classify(classified_run(tmp_path / "d", ["p9:h9_envelope"], record={"success": True, "H9_max_deviation_m": 0.2}))
    assert rec["stop_reasons"] == [] and rec["fc9"] == {"envelope_breach": True, "max_deviation_m": 0.2}


def test_a_flight_that_never_armed_is_infrastructure_invalid_without_stops(tmp_path):
    rec = classify(classified_run(tmp_path, ["safety:truth_clearance"], takeoff=False), armed=False)
    assert rec["validity"] == "infrastructure_invalid" and rec["stop_reasons"] == []


def assessed(tmp_path, record, h10_ok=True, fsynced=True):
    run = tmp_path / "run"
    write_json(run / "summary.json", {"finalized": True, "processes": [{"name": "ros-controller"}]})
    ledger = run / "p9/decision-ledger.jsonl"
    ledger.parent.mkdir(parents=True, exist_ok=True)
    ledger.write_text('{"kind": "header"}\n{"kind": "decision"}\n')
    write_json(run / "controller-result.json", {"p9": {"records": 2, "fsynced": fsynced}})
    h10 = {"ok": h10_ok, "decisions": 1, "reproduced": 1, "violations": [] if h10_ok else ["S1"]}
    return B.assess(run, record=record, h10=h10, params={})


def record(validity="valid", stops=(), breach=False, item="D1-2", classes=None):
    return {"validity": validity, "stop_reasons": list(stops), "outcome": "goal_success", "item": item,
            "armed_evidence": {"ulog_armed": True}, "fc9": {"envelope_breach": breach, "max_deviation_m": 0.1},
            "classes": classes or {}, "p9": {"dry_run": False}}


def test_assessment_applies_fc9_fc5_and_the_retention_profile(tmp_path):
    out = assessed(tmp_path / "a", record())
    assert (out["validity"], out["stop_reasons"], out["retention_profile"]) == ("valid", [], "SELECTIVE_RETENTION")
    out = assessed(tmp_path / "b", record(breach=True))
    assert out["validity"] == "infrastructure_invalid" and out["fc9"]["applied"] and out["stop_reasons"] == []
    out = assessed(tmp_path / "c", record(), h10_ok=False)
    assert out["stop_reasons"] == [B.FC5] and out["retention_profile"] == "FULL_VALIDATION"
    out = assessed(tmp_path / "d", record(), fsynced=False)
    assert out["stop_reasons"] == [B.FC5_FSYNC]
    assert assessed(tmp_path / "e", record(item="D1-1"))["retention_profile"] == "FULL_VALIDATION"
    assert assessed(tmp_path / "f", record(classes={"integrity_events": ["x"]}))["retention_profile"] == "FULL_VALIDATION"


def test_block_rules_replace_at_most_two_per_block():
    flights = B.plan_flights(M.schedule(), 1)
    assert len(flights) == 16 and [f["layout"] for f in flights] == M.schedule()["blocks"]["A"]
    rules = B.P9BlockRules(16)
    assert rules.cap == 2 and B.P9BlockRules(2, replacements_allowed=False).cap == 0
    invalid = {"run": "r", "classification": {"validity": "infrastructure_invalid", "stop_reasons": []}}
    for f in flights[:2]:
        rules.after(f, invalid)
    assert rules.stop is None and len(rules.replacements) == 2
    rules.after(flights[2], invalid)
    assert rules.stop == "replacement_cap"  # FC-9: a third invalid flight stops the block
    again = B.P9BlockRules(16)
    again.after(dict(flights[0], attempt=2), invalid)
    assert again.stop == "replacement_limit_per_flight"


def test_a_block_with_two_invalid_flights_completes_and_accounts_for_all(tmp_path):
    flights = B.plan_flights(M.schedule(), 2)
    bad = {flights[3]["plan_index"], flights[9]["plan_index"]}

    def fly(f):
        valid = f["attempt"] == 2 or f["plan_index"] not in bad
        return dict(f, run="r", classification={"validity": "valid" if valid else "infrastructure_invalid", "stop_reasons": []})

    rules, result = B.P9BlockRules(16), {}
    ledger = B.p7eb.Ledger(tmp_path / "ledger.jsonl")
    B.p7eb.sequence(result, flights, rules, fly, lambda: [], lambda: [], ledger)
    assert rules.stop is None and len(result["flights"]) == 18
    check = B.p7eb.accounting(flights, result["flights"], result["not_flown"], rules.missing, result["interrupted"], False)
    assert check["complete"] and check["all_flown_or_missing"]


def test_fly_one_records_the_flight_without_raising(tmp_path):
    run = tmp_path / "20261205T000000Z-p9-D1-2-abcd"
    run.mkdir()
    (run / "summary.json").write_text("{}\n")
    calls = []
    receipt = Path(str(run) + ".u2-copy.json")  # U2 (every scope): the copy back, verified
    files = {"summary.json": {"memory_sha256": M.digest(run / "summary.json"), "disk_sha256": M.digest(run / "summary.json")}}
    write_json(receipt, {"status": "verified", "run": str(run), "mounts": [{"kind": "run", "files": files}]})
    stdout = "P9 evidence: %s\nP9_U2_COPY verified %s\n" % (run, receipt)

    def fake(command, **kwargs):
        calls.append(command)
        return types.SimpleNamespace(returncode=0, stdout=stdout, stderr="")

    flight = B.plan_flights(M.schedule(), 2)[0]
    out = B.fly_one(flight, M.SCOPE, "m", "a", judge=lambda p: {"validity": "valid", "stop_reasons": []}, run=fake)
    assert out["run"] == str(run) and out["classification"]["validity"] == "valid" and out["summary_sha256"]
    assert out["u2_copy"]["verified"] and out["u2_copy"]["receipt_sha256"] == M.digest(receipt)
    assert calls[0][:8] == ["bash", str(B.RUN_P9), "--run", "--item", flight["layout"], "--scope", M.SCOPE, "--block"]
    assert calls[1] == ["bash", str(B.EVIDENCE), "evaluate", str(run)]
    assert "--block" not in B.runtime_command(B.dry_flights({"items": ["V3-1"]})[0], "DRY", "m", "a")
    stdout = "P9 evidence: %s\n" % run  # FC-10: without the copy-back line the flight is failed, not evaluated
    out = B.fly_one(flight, M.SCOPE, "m", "a", judge=lambda p: {"validity": "valid", "stop_reasons": []}, run=fake)
    assert out["classification"]["stop_reasons"] == ["evidence_lost:no_status_line"] and len(calls) == 3


def truth_run(tmp_path, gap_at=None, contact=False):
    """A synthetic finalized flight of S-1 far from its boxes: truth every 0.04 s at 2 m, one optional 0.1 s gap."""
    run = tmp_path / "run"
    rows, t = [], 10.0
    for i in range(200):
        t += 0.1 if i == gap_at else 0.04
        rows.append({"stamp_ns": int(round(t * 1e9)), "poses": {"x500_depth_71": {"position": [-40.0 + 0.01 * i, 0.0, 2.0]}}})
    (run / "p9").mkdir(parents=True)
    (run / "p9/truth_poses.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    pair = [["x500_depth_71::base_link::collision", "s1_box::obstacle_link::collision", 1]] if contact else []
    (run / "p9/contacts.jsonl").write_text(json.dumps({"stamp_ns": 1, "topic": "/gwm/p9/contacts/b", "contacts": pair}) + "\n")
    write_json(run / "p9/truth-closed.json", {"error": None})
    (run / "p9/decision-ledger.jsonl").write_text('{"kind": "header"}\n')
    write_json(run / "controller-result.json", {"p4_outcome": "completed", "p4": {"goal_reached_sim_s": 15.0}})
    for node in ("control", "perception"):
        write_json(run / ("p9/subscriptions-%s.json" % node), {"topics": ["/clock", "/gwm/p9/scan"]})
    events = [{"event": "transition", "to": "PRESTREAM_SAFE_SETPOINTS", "sim_s": 10.04, "evidence": {"origin_ned": [0.0, -40.0, 0.0]}}]
    (run / "ros-events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    return run


def test_the_truth_side_uses_the_p9_ledger_with_the_accepted_limits(tmp_path):
    settings = json.loads((REPO / "simulation/px4_gazebo_p4/configs/p4_validation.yaml").read_text())["safety"]
    envelope = json.loads((REPO / "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml").read_text())["envelope"]
    _, decl = FA.world(scenario("S-1"), BASE_WORLD, DOC["envelope"])
    f = FE.Failures()
    out = FE.safety(truth_run(tmp_path / "a"), decl, "S-1", settings, envelope, f)
    assert out["truth_interval_max_s"] == pytest.approx(0.04) and out["min_truth_clearance_m"] > 5
    assert not [i for i in f.items if i != "safety:tracking"]  # no decisions, so tracking is not shown (a mission item)
    f = FE.Failures()
    FE.safety(truth_run(tmp_path / "b", gap_at=100, contact=True), decl, "S-1", settings, envelope, f)
    assert {"safety:truth_pose_interval", "safety:collision_contact"} <= set(f.items)
    assert "safety:truth_clearance" not in f.items


def test_evaluation_json_has_no_infinity():
    assert FE.finite({"a": float("inf"), "b": [1.0, float("nan")], "c": "x"}) == {"a": None, "b": [1.0, None], "c": "x"}


# ---- N2: Gazebo's shutdown (the V2 design §22) ----------------------------------------------------------------------
GZ_LINE = "(t) (t) [Dbg] [X.cc:1] %s\n"
GZ_NORMAL = ["Received signal[2].", "SensorsPrivate::Stop", "SensorsPrivate::RenderThread stopped",
             "Shutting down gz-sim-server", "Exiting postupdate worker thread (1)", "Exiting postupdate worker thread (2)",
             "SensorsPrivate::Stop"]
GZ_HUNG = ["Received signal[2].", "SensorsPrivate::Stop", "Shutting down gz-sim-server", "SensorsPrivate::Stop",
           "SensorsPrivate::RenderThread stopped"]


def gz_log(folder, name, tail):
    path = folder / name / R.GZ_CONSOLE
    path.parent.mkdir(parents=True)
    path.write_text("".join(GZ_LINE % line for line in ["Exiting postupdate worker thread (8)"] + tail))
    return path


def test_gazebos_console_log_is_found_open_or_by_start_time_and_its_order_read(tmp_path):
    import datetime
    logs = tmp_path / "gzlog"
    log = gz_log(logs, "2026-12-06T11:06:42.181304962", GZ_HUNG)
    gz_log(logs, "2026-12-06T11:01:40.419831745", GZ_NORMAL)  # the flight before
    gz_log(logs, "2026-12-06T11:11:54.537998244", GZ_NORMAL)  # the flight after
    (tmp_path / "proc/5083/fd").mkdir(parents=True)
    (tmp_path / "proc/5083/fd/1").symlink_to("/dev/null")
    (tmp_path / "proc/5083/fd/7").symlink_to(log)
    assert R.gz_console_open(5083, tmp_path / "proc") == log
    assert R.gz_console_open(5084, tmp_path / "proc") is None
    start = datetime.datetime(2026, 12, 6, 11, 6, 37).timestamp()  # local time, as Gazebo names its logs
    assert R.gz_console_by_start(start, logs) == log
    assert R.gz_console_by_start(start - 300, logs).parent.name.startswith("2026-12-06T11:01:40")  # 11:01:37
    assert R.gz_console_by_start(start + 3600, logs) is None
    assert R.gz_shutdown_order(log.read_text()) == ["signal", "sensors_stop", "main_loop_returned", "sensors_stop",
                                                    "render_stopped"]
    assert R.gz_shutdown_order(GZ_LINE % "Exiting postupdate worker thread (8)") is None
    run = tmp_path / "run"
    run.mkdir()
    kept = R.keep_gz_console(logs / "2026-12-06T11:11:54.537998244" / R.GZ_CONSOLE, "open_file", run)
    assert kept["copied"] == R.RUN_GZ_CONSOLE and kept["normal_order"] and kept["shutdown_order"] == R.GZ_NORMAL_ORDER
    assert kept["sha256"] == M.digest(run / R.RUN_GZ_CONSOLE)
    assert R.keep_gz_console(None, "start_time", run) == {"source": None, "found_by": None, "copied": None}


def fake_proc_thread(root, tid, comm, state, blocked, syscall=True):
    task = root / "task" / str(tid)
    task.mkdir(parents=True)
    (task / "stat").write_text("%d (%s) %s 1 2 3" % (tid, comm, state))
    (task / "status").write_text("Name:\t%s\nSigPnd:\t0000000000000000\nSigBlk:\t%s\n" % (comm, blocked))
    (task / "wchan").write_text("futex_wait_queue")
    if syscall:
        (task / "syscall").write_text("202 0x1 0x2")


def test_gazebos_threads_name_the_one_with_sigint_blocked(tmp_path):
    import subprocess
    root = tmp_path / "proc/77"
    root.mkdir(parents=True)
    (root / "status").write_text("Name:\tgz\nShdPnd:\t0000000000000000\nSigIgn:\t0000000000001000\nSigCgt:\t0000000000004002\n")
    fake_proc_thread(root, 77, "gz", "S", "0000000000000000")
    fake_proc_thread(root, 78, "gz:render (x)", "D", "0000000000000002", syscall=False)  # inside the SIGINT handler
    out = R.gz_threads(77, tmp_path / "proc")
    assert [t["tid"] for t in out["threads"]] == [77, 78] and out["threads"][1]["comm"] == "gz:render (x)"
    assert [t["sigint_blocked"] for t in out["threads"]] == [False, True] and out["threads"][1]["state"] == "D"
    assert out["threads"][0]["syscall"] == "202 0x1 0x2" and out["threads"][1]["syscall"].startswith("unreadable:")
    assert out["caught"] == "0000000000004002" and R.has_sigint(out["caught"]) and not out["sigint_shared_pending"]
    assert R.has_sigint(None) is None
    child = subprocess.Popen(["sleep", "5"])
    try:  # the real /proc of a process this test owns
        real = R.gz_threads(child.pid)
        assert [(t["tid"], t["comm"]) for t in real["threads"]] == [(child.pid, "sleep")]
        assert real["threads"][0]["sigint_blocked"] is False and real["threads"][0]["state"] in "SR"
    finally:
        child.kill()
        child.wait()


def test_the_backtrace_is_batch_bounded_and_fetches_nothing(tmp_path):
    import subprocess
    seen = {}

    def ran(command, **kwargs):
        seen.update(command=command, **kwargs)
        return subprocess.CompletedProcess(command, 0, "Thread 2 (Thread 0x7f) ...\n#0 futex_wait\n"
                                           "[Inferior 1 (process 77) detached]\n", "")

    out = R.gdb_backtrace(77, tmp_path / "a.txt", run=ran, which=lambda name: "/usr/bin/gdb")
    c = seen["command"]
    assert c[:3] == ["/usr/bin/gdb", "-nx", "-batch"] and c[c.index("-p") + 1] == "77" and c[-1] == "thread apply all bt"
    assert c[c.index("-iex") + 1] == "set debuginfod enabled off" and seen["env"]["DEBUGINFOD_URLS"] == ""
    assert seen["timeout"] == R.GDB_TIMEOUT_S and out["exit_code"] == 0 and not out["timed_out"]
    assert out["sha256"] == M.digest(tmp_path / "a.txt") and out["attached"] and not out["attach_refused"]

    def refused(command, **kwargs):  # as gdb 15 prints it under ptrace_scope 1, exiting 0
        return subprocess.CompletedProcess(command, 0, "", "Could not attach to process.  If your uid matches the uid "
                                           "of the target\nptrace: Inappropriate ioctl for device.\n")

    no = R.gdb_backtrace(77, tmp_path / "b.txt", run=refused, which=lambda n: "gdb")
    assert no["attach_refused"] and not no["attached"] and no["exit_code"] == 0

    def hangs(command, **kwargs):
        raise subprocess.TimeoutExpired(command, kwargs["timeout"], output=b"Thread 1", stderr=None)

    late = R.gdb_backtrace(77, tmp_path / "c.txt", run=hangs, which=lambda n: "gdb")
    assert late["timed_out"] and late["exit_code"] is None and (tmp_path / "c.txt").read_text() == "Thread 1"
    assert R.gdb_backtrace(77, tmp_path / "d.txt", run=ran, which=lambda n: None) == {"ran": False,
                                                                                        "reason": "gdb_not_found"}


def test_recording_a_hang_never_raises(tmp_path):
    def threads(pid):
        return {"threads": [{"tid": 1, "sigint_blocked": False}, {"tid": 2, "sigint_blocked": True}]}

    out = R.record_gz_hang(9, tmp_path, threads=threads, backtrace=lambda pid, out: {"ran": True})
    assert out["sigint_blocked_tids"] == [2] and out["threads"]["count"] == 2 and out["gdb"] == {"ran": True}
    assert out["threads"]["sha256"] == M.digest(tmp_path / R.RUN_GZ_THREADS) and out["errors"] == []

    def broken(*args):
        raise OSError("gone")

    out = R.record_gz_hang(9, tmp_path / "missing", threads=broken, backtrace=broken)
    assert out["threads"] is None and out["gdb"] is None and len(out["errors"]) == 2


def gazebo_runner(tmp_path, monkeypatch, alive=True, exits_in_grace=True, log=True):
    r = object.__new__(R.P9Runner)
    r.run = tmp_path / "run"
    r.run.mkdir(parents=True)
    r.summary = {"p9": {}, "started_unix_ns": 0}
    events = []

    class Owned:
        name, pid, record = "gazebo", 4242, {"grace_s": 15.0}

        def poll(self):
            return None if alive else 0

        def request_stop(self, sig):
            events.append(("signal", sig))

        def wait(self, grace):
            events.append(("wait", grace))
            return exits_in_grace

        def force(self):
            events.append("kill")

    r.owned = [Owned()]
    source = gz_log(tmp_path / "gzlog", "2026-12-06T11:06:42.1", GZ_NORMAL if exits_in_grace else GZ_HUNG)
    monkeypatch.setattr(R, "gz_console_open", lambda pid: source if log else None)
    monkeypatch.setattr(R, "gz_console_by_start", lambda started: source)
    monkeypatch.setattr(R, "record_gz_hang", lambda pid, run: events.append(("record", pid)) or {"sigint_blocked_tids": []})
    return r, events


def test_gazebos_stop_is_p3s_with_the_records_added(tmp_path, monkeypatch):
    import signal
    r, events = gazebo_runner(tmp_path / "a", monkeypatch)
    r.stop("gazebo")  # graceful: P3's signal and grace, no record, no kill
    assert events == [("signal", signal.SIGINT), ("wait", 15.0)]
    g = r.summary["p9"]["gazebo_shutdown"]
    assert g["hang"] is None and g["console_log"]["normal_order"] and g["console_log"]["found_by"] == "open_file"
    assert (r.run / R.RUN_GZ_CONSOLE).exists() and g["errors"] == []
    r, events = gazebo_runner(tmp_path / "b", monkeypatch, exits_in_grace=False)
    r.stop("gazebo")  # a hang: the record, then P3's kill
    assert events == [("signal", signal.SIGINT), ("wait", 15.0), ("record", 4242), "kill"]
    g = r.summary["p9"]["gazebo_shutdown"]
    assert g["hang"] == {"sigint_blocked_tids": []} and g["console_log"]["normal_order"] is False
    r, events = gazebo_runner(tmp_path / "c", monkeypatch, alive=False, log=False)
    r.stop("gazebo")  # already gone: nothing sent, the log still kept (found by its start time)
    assert events == [] and r.summary["p9"]["gazebo_shutdown"]["console_log"]["found_by"] == "start_time"


def test_a_failed_log_copy_never_fails_the_stop(tmp_path, monkeypatch):
    r, events = gazebo_runner(tmp_path, monkeypatch, exits_in_grace=False)

    def broken(*args):
        raise OSError("disk")

    monkeypatch.setattr(R, "keep_gz_console", broken)
    monkeypatch.setattr(R, "gz_console_open", broken)
    r.stop("gazebo")
    assert events[-1] == "kill"
    errors = r.summary["p9"]["gazebo_shutdown"]["errors"]
    assert [e.split(":")[0] for e in errors] == ["console_log_locate", "console_log_copy"]
