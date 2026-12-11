"""Q1′ analysis (`p9_q1_render_analysis.py`) on a synthetic measurement directory: the render-wait split inside the
measurement window, the sensors, the GPU and host summaries, the renderer, the excess against the GPU clock, an
incomplete setting and the single write."""
import json
import shutil
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_q1_render_analysis as A  # noqa: E402
import p9_q1_render_probe as P  # noqa: E402

MS = 1_000_000


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def setting_dir(folder, setting, t0_ns, render_ms, gpu, depth=True, lidar=True, completed=True):
    """60 s of 4 ms steps starting at t0; a render every 8 steps; the step after it takes `render_ms` longer in the
    first half and 2 * `render_ms` in the second, when the GPU's clock is lower."""
    work = folder / setting["name"]
    clock, dep, lid = [], [], []
    mono = t0_ns
    for k in range(0, 15000):
        if k % 8 == 1:
            mono += int(render_ms * MS * (1 if k < 7500 else 2))
        mono += 4 * MS
        clock.append({"sim_ns": k * 4 * MS, "mono_ns": mono})
        if k % 8 == 0:
            (dep if depth else []).append({"sim_ns": k * 4 * MS, "mono_ns": mono + 30 * MS})
            (lid if lidar else []).append({"sim_ns": k * 4 * MS, "mono_ns": mono + 35 * MS})
        if k % 25 == 0:
            gpu.append({"mono_ns": mono, "pstate": "P5" if k < 7500 else "P8", "clocks.gr": 1800.0 if k < 7500 else 900.0,
                        "clocks.mem": 8000.0, "utilization.gpu": 20.0, "power.draw": 12.0, "temperature.gpu": 50.0})
    write_jsonl(work / "clock.jsonl", clock)
    write_jsonl(work / "depth.jsonl", dep)
    write_jsonl(work / "lidar.jsonl", lid)
    events = {"measure_start": clock[500]["mono_ns"], "measure_end": clock[-1]["mono_ns"]}
    (work / "setting.json").write_text(json.dumps({"setting": setting, "completed": completed, "events": events,
                                                   "gazebo_stop": {"exit_code": 0, "killed": False}, "left_running": []}))
    renderer = "llvmpipe (LLVM 20.1.2, 256 bits)" if setting["renderer"] == "llvmpipe" else "D3D12 (NVIDIA GeForce RTX 4060 Laptop GPU)"
    (work / "ogre2.log").write_text("12:00:00: GL_VERSION = 4.6\n12:00:00: GL_RENDERER = %s\n" % renderer)
    (work / "listener-closed.json").write_text(json.dumps({"errors": [], "counts": {"clock": len(clock)}}))
    return events, mono


def synthetic(folder):
    gpu, host = [], []
    t = 10_000 * MS * 1000
    marks = {}
    for i, s in enumerate(P.SETTINGS):
        if s["name"] == "as_flown_again":
            (folder / s["name"]).mkdir(parents=True)
            (folder / s["name"] / "setting.json").write_text(json.dumps({"setting": s, "completed": False,
                                                                       "error": "RuntimeError:gazebo_not_ready", "events": {}}))
            continue
        ms = {"as_flown": 2.0, "depth_only": 0.0, "lidar_only": 2.0, "software_reference": 1.0}[s["name"]]
        events, end = setting_dir(folder, s, t, ms, gpu, depth=s["model"] != "no_camera", lidar=s["model"] != "no_lidar")
        marks[s["name"]] = events
        for j in range(0, 70):
            host.append({"mono_ns": t + j * 1000 * MS, "cpu": [100 * j, 0, 50 * j, 1000 * j, 0, 0, 0, j, 0, 0],
                         "loadavg": [2.0, 2.0, 2.0], "gazebo": {"pid": 5, "utime": 80 * j, "stime": 20 * j, "threads": 40}})
        t = end + 10_000 * MS
    (folder / "meta.json").write_text(json.dumps({"contract": P.CONTRACT, "authorization": "Authorize Q1′ measurement",
                                                  "tool_sha256": "ab", "d3d12_libraries_match_profile": {"x": True},
                                                  "copies": {}, "uname": "6.18"}))
    write_jsonl(folder / "gpu.jsonl", gpu)
    write_jsonl(folder / "host.jsonl", host)
    return marks


def test_each_setting_inside_its_window(tmp_path):
    synthetic(tmp_path)
    doc = A.analyse(tmp_path)
    s = doc["settings"]
    flown = s["as_flown"]
    assert flown["completed"] and flown["renderer"].startswith("D3D12")
    assert flown["render_wait"]["mean_ms"] == pytest.approx(4 + 3.0, abs=0.1)  # 2 ms, then 4 ms, about half each
    assert flown["other_steps"]["mean_ms"] == pytest.approx(4.0, abs=1e-3)
    assert flown["sensors"]["both_steps"] == flown["sensors"]["render_steps"] and flown["sensors"]["depth_per_sim_s"] == pytest.approx(31.25, abs=0.1)
    assert s["depth_only"]["render_wait"]["excess_ms_per_sim_s"] == 0.0 and s["depth_only"]["rtf"] == pytest.approx(1.0, abs=1e-3)
    assert s["depth_only"]["sensors"]["lidar_per_sim_s"] == 0.0
    assert s["lidar_only"]["sensors"]["depth_per_sim_s"] == 0.0 and s["lidar_only"]["render_wait"]["long_share"] == 1.0
    assert s["software_reference"]["renderer"].startswith("llvmpipe") and "subwindows" not in s["software_reference"]
    assert s["as_flown_again"]["completed"] is False and s["as_flown_again"]["error"] == "RuntimeError:gazebo_not_ready"
    assert flown["gpu"]["pstate_share"]["P5"] == pytest.approx(0.5, abs=0.05) and flown["gpu"]["clock_gr_mhz"]["p90"] == 1800.0
    assert flown["host"]["gazebo_cores"] == pytest.approx(100 / A.CLK_TCK, rel=1e-3) and flown["host"]["steal_share"] > 0


def test_the_excess_follows_the_gpu_clock(tmp_path):
    synthetic(tmp_path)
    doc = A.analyse(tmp_path)
    line = doc["d3d12_both_sensors_excess_on_gpu_clock"]
    assert line["r"] < -0.9 and line["slope_per_mhz"] < 0 and line["windows"] >= 10
    assert doc["settings"]["as_flown"]["excess_on_gpu_clock"]["r"] < -0.9
    assert doc["settings"]["depth_only"]["excess_on_gpu_clock"] is None  # no excess to follow
    assert doc["authorization"] == "Authorize Q1′ measurement"
    pooled_from = sum(len(doc["settings"][n].get("subwindows") or []) for n in ("as_flown",))
    assert line["windows"] == pooled_from  # lidar_only renders one sensor: not pooled


def test_the_render_wait_by_gpu_power_state(tmp_path):
    synthetic(tmp_path)
    states = A.analyse(tmp_path)["settings"]["as_flown"]["render_wait_by_gpu_state"]
    assert set(states) == {"P5", "P8"}
    assert states["P5"]["mean_ms"] == pytest.approx(6.0, abs=0.05) and states["P8"]["mean_ms"] == pytest.approx(8.0, abs=0.05)
    assert states["P5"]["steps"] + states["P8"]["steps"] == A.analyse(tmp_path)["settings"]["as_flown"]["render_wait"]["steps"]


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        A.main([str(tmp_path), "--out", str(out)])


def test_a_run_of_chosen_settings(tmp_path):
    """R1's check (V2 design §36) runs only the as-flown settings; the others are absent, not failed."""
    synthetic(tmp_path)
    for name in ("depth_only", "lidar_only", "software_reference"):
        shutil.rmtree(tmp_path / name, ignore_errors=True)
    doc = A.analyse(tmp_path)
    assert doc["settings"]["depth_only"] is None and doc["settings"]["software_reference"] is None
    assert doc["settings"]["as_flown"]["completed"] and set(doc["settings"]["as_flown"]["render_wait_by_gpu_state"])
    assert doc["d3d12_both_sensors_excess_on_gpu_clock"]["windows"] == len(doc["settings"]["as_flown"]["subwindows"])
    out = tmp_path / "record.json"
    assert A.main([str(tmp_path), "--out", str(out)]) in (0, None) and out.exists()
    with pytest.raises(SystemExit):
        A.main([str(tmp_path), "--out", str(out)])  # written once
