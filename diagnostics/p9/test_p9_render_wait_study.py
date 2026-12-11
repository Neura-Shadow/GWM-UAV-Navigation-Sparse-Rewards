"""Render-wait study (`p9_render_wait_study.py`) on synthetic runs: the split into render-wait and other steps, the
excess and the RTF it explains, the scan latency, Gazebo's cores, the clock ratio, the frame view and the single
write."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_render_wait_study as RW  # noqa: E402


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def synthetic_run(root, render_ms=2.0, unix0=1_000_000_000_000_000_000, mono0=100.0, clock_rate=1.0):
    """Steps of 4 ms from 50 to 150 s simulated; a scan every 8 steps, and the step after each scan takes `render_ms`
    longer; the scan reaches the recorder 30 ms after its step's clock; Gazebo uses 1.1 cores."""
    run = root
    trace, scans, res = [], [], []
    wall = mono0
    for k in range(12500, 37500):
        sim = k * RW.STEP_S
        if k % 8 == 1:
            wall += render_ms / 1e3
        wall += RW.STEP_S
        trace.append({"operation": RW.RS.INDEX_OPERATION, "start_wall_s": wall, "duration_wall_s": 20e-6, "sim_s": sim})
        if k % 8 == 0:
            scans.append({"stamp_ns": int(round(sim * 1e9)), "receipt_monotonic_ns": int((wall + 0.03) * 1e9)})
        if k % 250 == 0:
            res.append({"monotonic_s": wall, "processes": {"gazebo": {"cpu_s": 1.1 * (wall - mono0)}}})
    write_jsonl(run / "timing-trace.jsonl", trace)
    write_jsonl(run / "p9/lidar-scans.jsonl", scans)
    write_jsonl(run / "resources.jsonl", res)
    (run / "summary.json").write_text(json.dumps({"started_unix_ns": unix0, "startup": {"origin_monotonic_ns": int(mono0 * 1e9)}}))
    frames = [{"observation_id": i, "acquisition_sim_s": round(150.0 + 0.1 * i, 3), "compute_wall_s": 0.02, "compute_thread_cpu_s": 0.02,
               "involuntary_context_switches": 0, "counts": {"free": 10}, "tracks": [1], "grid": {"nx": 145, "ny": 100}}
              for i in range(7)]
    frames[3]["compute_wall_s"], frames[3]["compute_thread_cpu_s"] = 0.116, 0.126
    write_jsonl(run / "p4/local_map.jsonl", frames)
    return run


def test_the_render_wait_step_carries_the_excess(tmp_path):
    out = RW.measure(synthetic_run(tmp_path / "a", render_ms=2.0), "V2-D1", "r5")
    rw = out["render_wait"]
    assert rw["steps"] == pytest.approx(20000 / 8, abs=2) and rw["mean_ms"] == pytest.approx(6.0, abs=1e-3)
    assert rw["long_share"] == 1.0 and rw["share_of_positive_excess"] == pytest.approx(1.0)
    assert rw["excess_ms_per_sim_s"] == pytest.approx(2.0 * 250 / 8, rel=1e-3)  # 62.5 ms per simulated second
    assert out["other_steps"]["mean_ms"] == pytest.approx(4.0, abs=1e-3) and out["other_steps"]["long_share"] == 0.0
    assert out["rtf_window"] == pytest.approx(1 / 1.0625, abs=1e-3)
    assert out["scan_latency_ms"]["median"] == pytest.approx(30.0, abs=0.01)
    assert out["gazebo_cores"] == pytest.approx(1.1, abs=0.01) and out["index_us"] == pytest.approx(20.0)
    assert out["unchanged"]


def test_rtf_follows_the_render_wait_across_flights(tmp_path):
    flights = [RW.measure(synthetic_run(tmp_path / str(ms), render_ms=ms), "V2-D%d" % i, "r5" if i < 3 else "r7")
               for i, ms in enumerate((0.5, 1.0, 2.0, 3.0), start=1)]
    s = RW.summarise(flights)
    assert s["rtf_on_render_wait_excess"]["r"] < -0.99 and s["files_unchanged"]
    assert s["by_sequence"]["r7"]["render_wait_mean_ms_median"] == pytest.approx(6.5, abs=1e-3)
    assert s["by_sequence"]["r5"]["other_steps_mean_ms_median"] == pytest.approx(4.0, abs=1e-3)


def test_the_clock_ratio_between_runs_of_a_sequence(tmp_path):
    a = RW.measure(synthetic_run(tmp_path / "a", unix0=0, mono0=100.0), "V2-D1", "r6")
    b = RW.measure(synthetic_run(tmp_path / "b", unix0=int(309e9), mono0=400.0), "V2-D2", "r6")  # real 309 s, monotonic 300 s
    c = RW.measure(synthetic_run(tmp_path / "c", unix0=int(400e9), mono0=50.0), "V2-D1", "r7")  # another sequence
    assert RW.clock_ratios([a, b, c]) == [{"sequence": "r6", "from": "V2-D1", "to": "V2-D2", "ratio": 1.03}]


def test_the_frame_and_its_neighbours(tmp_path):
    f = RW.frame(synthetic_run(tmp_path), 150.3)
    assert [x["observation_id"] for x in f["frames"]] == [1, 2, 3, 4, 5]
    assert f["frames"][2]["compute_wall_s"] == 0.116 and f["frames"][2]["grid_nx_ny"] == [145, 100]
    assert f["next_largest_compute_wall_s"] == 0.02 and f["flight_frames"] == 7


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        RW.main(["--root", str(tmp_path), "--out", str(out)])
