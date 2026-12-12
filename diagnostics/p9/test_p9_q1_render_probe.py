"""Q1′ harness (`p9_q1_render_probe.py`), offline: nothing here launches Gazebo. The model variants, the environment
of each setting, the spawn request, the process check, the GPU and host samples, the wire decoding, the preparation
of the output directory and the refusals."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_q1_render_probe as P  # noqa: E402

FLOWN = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="p9_x500_depth_lidar_30hz_fov269">
    <include merge="true">
      <uri>model://x500</uri>
    </include>
    <include merge="true">
      <uri>model://OakD-Lite</uri>
      <pose>.12 .03 .242 0 0 0</pose>
    </include>
    <joint name="CameraJoint" type="fixed">
      <parent>base_link</parent>
      <child>camera_link</child>
      <pose relative_to="base_link">.12 .03 .242 0 0 0</pose>
    </joint>
    <link name="lidar_link">
      <visual name="lidar_visual">
        <geometry><mesh><uri>model://lidar_2d_v2/meshes/lidar_2d_v2.dae</uri></mesh></geometry>
      </visual>
      <sensor name="lidar_2d_v2" type="gpu_lidar">
        <topic>/gwm/p9/lidar/scan</topic>
        <update_rate>30</update_rate>
      </sensor>
    </link>
    <joint name="LidarJoint" type="fixed">
      <parent>base_link</parent>
      <child>lidar_link</child>
    </joint>
  </model>
</sdf>
"""
GZ_ENV = """#!/usr/bin/env bash
export PX4_GZ_MODELS=/run/models
export PX4_GZ_WORLDS=/run/world
export PX4_GZ_PLUGINS=/px4/build/gz_plugins
export PX4_GZ_SERVER_CONFIG=/run/p9_gz_server.config

export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:/px4/Tools/simulation/gz/models:$PX4_GZ_WORLDS
export GZ_SIM_SYSTEM_PLUGIN_PATH=$GZ_SIM_SYSTEM_PLUGIN_PATH:$PX4_GZ_PLUGINS
"""
PROFILE = {"environment": {"GALLIUM_DRIVER": "d3d12", "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA"},
           "gz_sim_preload": "/usr/lib/wsl/lib/libd3d12core.so", "pinned_libraries": {}}


def test_the_model_variants():
    assert P.model_variant(FLOWN, "as_flown") == FLOWN
    no_lidar = P.model_variant(FLOWN, "no_lidar")
    assert "gpu_lidar" not in no_lidar and "lidar_link" in no_lidar and "model://OakD-Lite" in no_lidar
    no_camera = P.model_variant(FLOWN, "no_camera")
    assert "OakD-Lite" not in no_camera and "CameraJoint" not in no_camera and "gpu_lidar" in no_camera
    assert "LidarJoint" in no_camera and "model://x500</uri>" in no_camera
    with pytest.raises(ValueError, match="found 0 times"):
        P.model_variant(no_lidar, "no_lidar")
    with pytest.raises(ValueError, match="unknown"):
        P.model_variant(FLOWN, "no_vehicle")


def test_the_environment_of_each_setting():
    pins = P.parse_gz_env(GZ_ENV)
    assert pins == {"plugins": "/px4/build/gz_plugins", "px4_models": "/px4/Tools/simulation/gz/models"}
    base = {"PATH": "/usr/bin", "PYTHONPATH": "/opt/ros/py", "HOME": "/home/u", "SECRET": "x"}
    s1, s4 = P.SETTINGS[0], P.SETTINGS[3]
    env = P.gazebo_env(base, s1, "/out/p9-q1-x", pins, PROFILE)
    assert "SECRET" not in env and env["GZ_IP"] == "127.0.0.1" and env["GZ_PARTITION"] == "q1-p9-q1-x-as_flown"
    assert env["GZ_SIM_RESOURCE_PATH"] == "/out/p9-q1-x/models-as_flown:/px4/Tools/simulation/gz/models:/out/p9-q1-x/world"
    assert env["GZ_SIM_SYSTEM_PLUGIN_PATH"] == "/px4/build/gz_plugins"
    assert env["GZ_SIM_SERVER_CONFIG_PATH"] == "/out/p9-q1-x/p9_gz_server.config"
    assert env["PYTHONPATH"] == "/out/p9-q1-x/world/systems:/opt/ros/py"
    assert env["GWM_P9_OBSTACLES"] == "/out/p9-q1-x/world/obstacles.json"
    assert env["GALLIUM_DRIVER"] == "d3d12" and env["MESA_D3D12_DEFAULT_ADAPTER_NAME"] == "NVIDIA"
    assert "LD_PRELOAD" not in env and P.gz_sim_env(env, s1, PROFILE)["LD_PRELOAD"] == PROFILE["gz_sim_preload"]
    soft = P.gazebo_env(base, s4, "/out/p9-q1-x", pins, PROFILE)
    assert soft["GALLIUM_DRIVER"] == "llvmpipe" and "MESA_D3D12_DEFAULT_ADAPTER_NAME" not in soft
    assert "LD_PRELOAD" not in P.gz_sim_env(soft, s4, PROFILE)
    with pytest.raises(ValueError):
        P.parse_gz_env(GZ_ENV.replace("export PX4_GZ_PLUGINS", "# "))


def test_the_settings_and_the_spawn_request():
    assert [s["name"] for s in P.SETTINGS] == ["as_flown", "depth_only", "lidar_only", "software_reference", "as_flown_again"]
    assert [s["renderer"] for s in P.SETTINGS].count("llvmpipe") == 1
    req = P.spawn_request(Path("/out/models-no_lidar"))
    assert req.startswith('name: "x500_depth_71", allow_renaming: false, sdf: \'<sdf version="1.6">')
    assert "<uri>file:///out/models-no_lidar/x500_depth/model.sdf</uri>" in req
    assert (P.WARMUP_WALL_S, P.MEASURE_WALL_S, P.GPU_PERIOD_MS) == (20.0, 120.0, 100)


def test_the_process_check(tmp_path):
    pattern = P.process_pattern()
    assert "gz sim" in pattern
    for pid, cmd in ((101, b"gz\0sim\0--verbose=1\0-r\0-s\0w.sdf\0"), (102, b"/usr/bin/bash\0"),
                     (103, b"/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge\0")):
        (tmp_path / str(pid)).mkdir()
        (tmp_path / str(pid) / "cmdline").write_bytes(cmd)
    found = P.simulator_processes(pattern, proc=tmp_path)
    assert sorted(p["pid"] for p in found) == [101, 103]


def test_gpu_lines_and_host_samples(tmp_path):
    row = P.parse_gpu_line("2026/12/11 15:00:00.100, P2, 2100, 8000, 37, 25.10, 51, 4\n")
    assert row["pstate"] == "P2" and row["clocks.gr"] == 2100.0 and row["power.draw"] == 25.1
    assert row["pcie.link.gen.gpucurrent"] == 4.0
    assert P.parse_gpu_line("garbage") is None
    assert P.parse_gpu_line("t, P8, 210, 405, 0, 5.6, 39") is None  # Q1′'s seven fields no longer parse
    assert P.parse_gpu_line("t, P8, [N/A], 405, 0, 5.6, 39, 1")["clocks.gr"] is None
    (tmp_path / "stat").write_text("cpu  10 0 20 300 4 0 1 7 0 0\ncpu0 1 0 2 3 0 0 0 0 0 0\n")
    (tmp_path / "loadavg").write_text("1.50 1.20 1.00 2/300 42\n")
    (tmp_path / "77").mkdir()
    (tmp_path / "77/stat").write_text("77 (gz sim) S 1 77 77 0 -1 4194560 1 0 0 0 250 50 0 0 20 0 31 0 1 1 1")
    power = tmp_path / "power_supply"
    (power / "AC1").mkdir(parents=True)
    (power / "AC1/online").write_text("1\n")
    (power / "BAT1").mkdir()
    (power / "BAT1/status").write_text("Charging\n")
    s = P.host_sample(77, proc=tmp_path, power=power)
    assert s["power"] == {"AC1.online": "1", "BAT1.status": "Charging"}
    assert P.power_source(tmp_path / "absent") is None
    assert s["cpu"][7] == 7 and s["loadavg"] == [1.5, 1.2, 1.0]
    assert s["gazebo"] == {"pid": 77, "utime": 250, "stime": 50, "threads": 31}
    assert P.host_sample(78, proc=tmp_path)["gazebo"] is None


def encode_varint(value):
    out = bytearray()
    while True:
        byte = value & 127
        value >>= 7
        out.append(byte | (128 if value else 0))
        if not value:
            return bytes(out)


def ld(number, payload):
    return encode_varint(number << 3 | 2) + encode_varint(len(payload)) + payload


def vi(number, value):
    return encode_varint(number << 3) + encode_varint(value)


def test_the_wire_decoding():
    stamp = vi(1, 150) + vi(2, 616_000_000)
    header = ld(1, stamp) + ld(2, ld(1, b"frame_id") + ld(2, b"camera_link"))
    image = ld(1, header) + vi(2, 640) + vi(3, 480) + ld(5, b"\0" * 4096) + vi(6, 13)
    assert P.stamp_ns(image) == 150_616_000_000
    clock = ld(1, ld(1, vi(1, 3))) + ld(3, vi(1, 99)) + ld(4, vi(1, 7) + vi(2, 4_000_000))
    assert P.clock_sim_ns(clock) == 7_004_000_000
    with pytest.raises(ValueError):
        P.stamp_ns(vi(2, 640))


def fake_source(root):
    run = root / "runs" / P.SOURCE_RUN
    (run / "world/systems/pkg").mkdir(parents=True)
    (run / "world/default.sdf").write_text("<sdf/>")
    (run / "world/obstacles.json").write_text("{}")
    (run / "world/systems/pkg/p9_obstacle_system.py").write_text("# system")
    (run / "p9_gz_server.config").write_text("<server_config/>")
    (run / "models/x500_depth").mkdir(parents=True)
    (run / "models/x500_depth/model.sdf").write_text(FLOWN)
    (run / "models/x500_depth/model.config").write_text("<model/>")
    (run / "rootfs").mkdir()
    (run / "rootfs/gz_env.sh").write_text(GZ_ENV)
    return run


def test_the_output_directory_is_prepared_once(tmp_path):
    fake_source(tmp_path)
    out = tmp_path / "diagnostics/p9-q1-x"
    copied, pins = P.prepare(tmp_path, out)
    assert copied["source_sha256"]["world/default.sdf"] == copied["copy_sha256"]["world/default.sdf"]
    assert copied["source_sha256"]["models/x500_depth/model.sdf"] == copied["copy_sha256"]["models-as_flown/x500_depth/model.sdf"]
    assert "gpu_lidar" not in (out / "models-no_lidar/x500_depth/model.sdf").read_text()
    assert (out / "world/systems/pkg/p9_obstacle_system.py").exists() and pins["plugins"] == "/px4/build/gz_plugins"
    with pytest.raises(FileExistsError):
        P.prepare(tmp_path, out)


def test_the_refusals(tmp_path, monkeypatch):
    with pytest.raises(SystemExit, match="authorization"):
        P.main(["run", "--authorization", "  ", "--root", str(tmp_path)])
    (tmp_path / "exists").mkdir()
    with pytest.raises(SystemExit, match="exists"):
        P.main(["run", "--authorization", "Authorize", "--root", str(tmp_path), "--out", str(tmp_path / "exists")])
    monkeypatch.setattr(P, "simulator_processes", lambda pattern: [{"pid": 9, "cmdline": "gz sim"}])
    with pytest.raises(SystemExit, match="simulator processes are running"):
        P.run(tmp_path, tmp_path / "new", "Authorize")
    assert not (tmp_path / "new").exists()


def test_the_settings_choice(tmp_path, monkeypatch):
    assert P.selected() == P.SETTINGS
    chosen = P.selected(["as_flown_again", "as_flown"])  # kept in the table's order
    assert [s["name"] for s in chosen] == ["as_flown", "as_flown_again"]
    for bad in (["as_flown", "as_flown"], ["nonsense"], []):
        with pytest.raises(SystemExit, match="--settings"):
            P.selected(bad)
    with pytest.raises(SystemExit, match="--settings"):
        P.main(["run", "--authorization", "Authorize", "--root", str(tmp_path), "--settings", "depth"])
    assert list(tmp_path.iterdir()) == []  # refused before anything was made
    ran = []
    monkeypatch.setattr(P, "simulator_processes", lambda pattern: [])
    monkeypatch.setattr(P, "prepare", lambda root, out: (Path(out).mkdir(), ({}, {}))[1])
    monkeypatch.setattr(P, "NVIDIA_SMI", "true")
    monkeypatch.setattr(P, "PAUSE_BETWEEN_S", 0)
    monkeypatch.setattr(P, "run_setting", lambda setting, out, profile, host: ran.append(setting["name"]) or
                        {"setting": setting, "completed": True, "left_running": []})
    assert P.main(["run", "--authorization", "Authorize", "--root", str(tmp_path), "--out", str(tmp_path / "o"),
                   "--settings", "as_flown", "as_flown_again"]) == 0
    assert ran == ["as_flown", "as_flown_again"]
    meta = json.loads((tmp_path / "o" / "meta.json").read_text())
    assert [s["name"] for s in meta["settings"]] == ran and meta["completed"] == ran
