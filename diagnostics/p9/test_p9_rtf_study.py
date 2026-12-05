"""RTF study (`p9_rtf_study.py`) on synthetic runs: the inherited RTF, stalls, the windows and the host-speed index,
the process CPU, the fit and the single write."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_rtf_study as RS  # noqa: E402


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def synthetic_run(root, slow=(None, None), slow_rtf=0.9, base_rtf=0.98, base_us=22.0, slow_us=31.0):
    """A run from sim 3 to 223 s at 0.1 s steps: RTF and the index's cost drop together inside `slow` (sim s); one
    1.5 s start-up stall at 4 s."""
    run = root / "run"
    clock, trace, res = [], [], []
    wall, sim, seq = 1000.0, 3.0, 0
    clock.append({"sim_s": sim, "receipt_monotonic_ns": int(wall * 1e9), "id": 0})
    while sim < 223.0:
        inside = slow[0] is not None and slow[0] <= sim < slow[1]
        rtf, us = (slow_rtf, slow_us) if inside else (base_rtf, base_us)
        dw = 1.5 if abs(sim - 4.0) < 1e-6 else 0.1 / rtf
        ds = 0.0 if abs(sim - 4.0) < 1e-6 else 0.1
        wall, sim = wall + dw, round(sim + ds, 6) if ds else sim + 0.004
        clock.append({"sim_s": sim, "receipt_monotonic_ns": int(wall * 1e9), "id": len(clock)})
        for _ in range(25):
            seq += 1
            trace.append({"seq": seq, "operation": RS.INDEX_OPERATION, "duration_wall_s": us / 1e6, "sim_s": sim})
        trace.append({"seq": seq + 1, "operation": "mission_tick", "duration_wall_s": 1e-3, "sim_s": sim})
        if len(clock) % 10 == 0:
            n = len(res)
            res.append({"monotonic_s": wall, "loadavg": [3.0, 3.0, 3.0],
                        "processes": {"px4": {"cpu_s": 0.27 * n}, "gazebo": {"cpu_s": 1.1 * n}}})
    write_jsonl(run / "source/clock.jsonl", clock)
    write_jsonl(run / "timing-trace.jsonl", trace)
    write_jsonl(run / "resources.jsonl", res)
    return run


def test_one_run_windows_index_stalls_and_motion(tmp_path):
    run = synthetic_run(tmp_path, slow=(50.0, 140.0))
    out = RS.measure(run, "V2-D5")
    assert out["unchanged"] and out["first_obstacle_motion_sim_s"] == pytest.approx(69.2)
    assert out["stalls"]["count"] >= 1 and out["stalls"]["lost_wall_s"] == pytest.approx(1.5, abs=0.01)
    by = {w["sim_s"]: w for w in out["windows"]}
    assert min(by) == 20.0 and max(by) == 210.0
    assert by[30.0]["rtf"] == pytest.approx(0.98, abs=1e-3) and by[30.0]["index_us"] == pytest.approx(22.0)
    assert by[100.0]["rtf"] == pytest.approx(0.90, abs=1e-3) and by[100.0]["index_us"] == pytest.approx(31.0)
    assert out["rtf"] < 0.98
    assert set(out["phases"]) == {"20-60", "60-140", "140-220"} and out["phases"]["20-60"]["loadavg_1min"] == 3.0


def test_the_fit_puts_a_host_slowdown_on_the_common_line(tmp_path):
    flights = [RS.measure(synthetic_run(tmp_path / "a"), "V2-D1"),
               RS.measure(synthetic_run(tmp_path / "b", base_us=24.0, base_rtf=0.96), "V2-D2"),
               RS.measure(synthetic_run(tmp_path / "c", slow=(50.0, 140.0)), "V2-D5")]
    s = RS.summarise(flights)
    assert s["pooled_fit"]["r"] < -0.9 and s["files_unchanged"]
    assert all(abs(v) < 0.01 for v in s["pooled_residual_mean"].values())
    assert s["rtf"]["V2-D5"] < s["rtf"]["V2-D1"]


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        RS.main(["--root", str(tmp_path), "--out", str(out)])
