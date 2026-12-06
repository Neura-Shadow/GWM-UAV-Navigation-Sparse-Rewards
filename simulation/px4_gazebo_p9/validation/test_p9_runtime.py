"""P9 flight runtime, offline: the flight worlds, the vehicle model, `gz_env.sh`, the runner's hooks, the manifest's
bindings and authorizations, the classification, the assessment and the block rules.

Nothing is launched: runner hooks run on objects without a namespace, launches are recorded, and the base world is a
synthetic stand-in for PX4's `default.sdf` (the pinned one is checked read-only in the M2 report).
"""
import hashlib
import json
from pathlib import Path
import sys
import types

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
                    "export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:$PX4_GZ_PLUGINS"]) + "\n"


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
    text, pinned = FA.gz_env(GZ_ENV, "/run/world", "/run/models")
    assert pinned == "/px4/Tools/simulation/gz/models"
    assert "export PX4_GZ_WORLDS=/run/world" in text and "export PX4_GZ_MODELS=/run/models" in text
    assert "GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:/px4/Tools/simulation/gz/models:$PX4_GZ_WORLDS" in text
    assert "GWM_P9_OBSTACLES" not in text and "PYTHONPATH" not in text
    moving, _ = FA.gz_env(GZ_ENV, "/run/world", "/run/models", "/run/world/systems", "/run/world/obstacles.json")
    assert "export PYTHONPATH=/run/world/systems${PYTHONPATH:+:$PYTHONPATH}" in moving
    assert "export GWM_P9_OBSTACLES=/run/world/obstacles.json" in moving
    with pytest.raises(ValueError):
        FA.gz_env(GZ_ENV, "/run/world", "/run/models", "/run/world/systems")
    with pytest.raises(ValueError):
        FA.gz_env(GZ_ENV.replace("$PX4_GZ_MODELS:$PX4_GZ_WORLDS", "$PX4_GZ_WORLDS"), "/w", "/m")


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
    """A P9 flight over a stand-in for the accepted chain: `shown[name]` is what `param show name` prints."""
    launched = []

    class Accepted:
        def environment(self, extra=None):
            return dict({"PATH": "/usr/bin"}, **(extra or {}))

        def launch(self, name, command, env, stop_method="SIGINT", grace=None, cwd=None):
            launched.append(name)
            return name

    class Runner(R.P9Flight, Accepted):
        pass

    r = object.__new__(Runner)
    r.run, r.summary = tmp_path, {"p9": {}}
    r.console = types.SimpleNamespace(command=lambda cmd: shown[cmd.split()[-1]])
    return r, launched


def shown_param(name, value):
    return ("Symbols: x = used, + = saved, * = unsaved\r\n\x1b[0mx + %s [123,456] : %s\r\n\r\n 994/1920 parameters used.\r\n"
            "pxh> " % (name, value))


def test_px4_alone_gets_the_simulators_declination(tmp_path):
    """H1 (F-HD-1, F-V2-5): EKF2_MAG_DECL the gz-sim 8 declination at the world with its sign reversed, EKF2_DECL_TYPE 2
    (use that parameter) and EKF2_MAG_TYPE 6 (the magnetometer sets only the initial heading)."""
    sys.path.insert(0, str(REPO / "diagnostics/p9"))
    import p9_heading_study as HS
    assert R.P9_PX4_PARAMS == {"EKF2_DECL_TYPE": 2,
                               "EKF2_MAG_DECL": -round(HS.gz_sim8_declination(47.397971, 8.546163), 3),
                               "EKF2_MAG_TYPE": 6}
    r, _ = px4_flight(tmp_path, {})
    px4 = r.environment({"PX4_SIM_MODEL": "gz_x500_depth", "PX4_PARAM_SDLOG_MODE": "1"})
    assert px4["PX4_PARAM_EKF2_DECL_TYPE"] == "2" and px4["PX4_PARAM_EKF2_MAG_DECL"] == "-2.564"
    assert px4["PX4_PARAM_EKF2_MAG_TYPE"] == "6"
    assert px4["PX4_PARAM_SDLOG_MODE"] == "1" and px4["PATH"] == "/usr/bin"
    for extra in (None, {}, {"FASTRTPS_DEFAULT_PROFILES_FILE": "p3_fastdds.xml"}, {"LD_LIBRARY_PATH": "/agent"}):
        assert not [k for k in r.environment(extra) if k.startswith("PX4_PARAM_")]


def test_the_chosen_values_are_those_px4_v1_17_reads():
    """H1 rests on PX4 v1.17's code as the heading residual study recorded it (F-V2-5, findings §8): the parameter is
    used with bit 1 and without bit 0 (bit 0 would take PX4's table), and Init mode (6) is neither of the two modes in
    which the heading follows EKF2's table-seeded earth field (Auto 0, heading 1)."""
    decl_type, mag_type = R.P9_PX4_PARAMS["EKF2_DECL_TYPE"], R.P9_PX4_PARAMS["EKF2_MAG_TYPE"]
    assert decl_type & 2 and not decl_type & 1 and mag_type == 6
    study = json.loads((REPO / "docs/evidence/v3_sim_p9_heading_residual_study.json").read_text())
    for check in ("declination_bit0_wmm_bit1_parameter_else_0", "heading_reset_uses_getMagDeclination",
                  "heading_fusion_only_in_auto_or_heading_mode", "in_flight_alignment_resets_the_field_states"):
        assert study["code_checks"][check]["found"] is True, check


def test_the_declination_is_read_back_before_the_first_ros_process(tmp_path):
    good = {"EKF2_DECL_TYPE": shown_param("EKF2_DECL_TYPE", "2"), "EKF2_MAG_DECL": shown_param("EKF2_MAG_DECL", "-2.5640"),
            "EKF2_MAG_TYPE": shown_param("EKF2_MAG_TYPE", "6")}
    r, launched = px4_flight(tmp_path / "good", good)
    (tmp_path / "good").mkdir()
    assert r.launch("dds-agent", [], {}) == "dds-agent" and not r.summary["p9"]  # nothing read before PX4's boot
    assert r.launch("clock-bridge", [], {}) == "clock-bridge" and launched == ["dds-agent", "clock-bridge"]
    assert r.summary["p9"]["px4_params"] == {"expected": R.P9_PX4_PARAMS, "applied": True,
                                             "effective": {"EKF2_DECL_TYPE": 2.0, "EKF2_MAG_DECL": -2.564,
                                                           "EKF2_MAG_TYPE": 6.0}}
    assert (tmp_path / "good/console-param_show_EKF2_MAG_DECL.txt").read_bytes() == good["EKF2_MAG_DECL"].encode()
    assert (tmp_path / "good/console-param_show_EKF2_MAG_TYPE.txt").read_bytes() == good["EKF2_MAG_TYPE"].encode()
    for name, bad in (("default", dict(good, EKF2_DECL_TYPE=shown_param("EKF2_DECL_TYPE", "3"))),
                      ("f1", dict(good, EKF2_DECL_TYPE=shown_param("EKF2_DECL_TYPE", "0"))),
                      ("table", dict(good, EKF2_MAG_DECL=shown_param("EKF2_MAG_DECL", "3.4058"))),
                      ("auto", dict(good, EKF2_MAG_TYPE=shown_param("EKF2_MAG_TYPE", "0"))),
                      ("missing", dict(good, EKF2_MAG_DECL="pxh> ")),
                      ("missing_type", dict(good, EKF2_MAG_TYPE="pxh> "))):
        (tmp_path / name).mkdir()
        r, launched = px4_flight(tmp_path / name, bad)
        with pytest.raises(R.base.Abort, match="declination"):
            r.launch("clock-bridge", [], {})
        assert launched == [] and r.summary["p9"]["px4_params"]["applied"] is False, name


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
    monkeypatch.setattr(M, "px4_gz_dirs", lambda root: (worlds, tmp_path / "px4/models", tmp_path / "px4"))
    monkeypatch.setattr(M, "asset_differences", lambda tree, pins=None: [])
    r.frozen = {"runtime": {"assets": {"Tools/simulation/gz/worlds/default.sdf": M.digest(worlds / "default.sdf")}}}
    r.p9_frozen = {"worlds": {"scenarios": M.world_bindings(BASE_WORLD, DOC), "vehicle": M.vehicle_identity()}}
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
    r.point_px4_at_world()
    text = (r.run / "rootfs/gz_env.sh").read_text()
    assert "PX4_GZ_MODELS=" + str(r.run / "models") in text and "GWM_P9_OBSTACLES=" + str(r.run / "world/obstacles.json") in text


def test_prepare_world_refuses_a_world_the_candidate_does_not_bind(tmp_path, monkeypatch):
    r = world_runner(tmp_path, monkeypatch, "S-2")
    r.p9_frozen["worlds"]["scenarios"]["S-2"] = dict(r.p9_frozen["worlds"]["scenarios"]["S-2"], world_sha256="0" * 64)
    with pytest.raises(R.base.Abort, match="world"):
        r.prepare_world()
    assert not (r.run / "world/systems").exists()  # a static scenario has no obstacle system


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

    def fake(command, **kwargs):
        calls.append(command)
        return types.SimpleNamespace(returncode=0, stdout="P9 evidence: %s\n" % run, stderr="")

    flight = B.plan_flights(M.schedule(), 2)[0]
    out = B.fly_one(flight, M.SCOPE, "m", "a", judge=lambda p: {"validity": "valid", "stop_reasons": []}, run=fake)
    assert out["run"] == str(run) and out["classification"]["validity"] == "valid" and out["summary_sha256"]
    assert calls[0][:8] == ["bash", str(B.RUN_P9), "--run", "--item", flight["layout"], "--scope", M.SCOPE, "--block"]
    assert calls[1] == ["bash", str(B.EVIDENCE), "evaluate", str(run)]
    assert "--block" not in B.runtime_command(B.dry_flights({"items": ["V3-1"]})[0], "DRY", "m", "a")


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
