"""Render-source study (`p9_render_source_study.py`) on synthetic runs: depth-only against depth-and-lidar flights,
the steps the two sensors share, the selection of retained runs, the window floor and the single write."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_render_source_study as RSS  # noqa: E402


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


def synthetic_run(run, render_ms=0.0, lidar=False, end_s=110.0, lidar_offset=0):
    """Steps of 4 ms from 10 s to `end_s` simulated; a depth frame every 8 steps; the step after each frame takes
    `render_ms` longer; with `lidar`, a scan on the frame steps shifted by `lidar_offset` steps."""
    trace, depth, scans = [], [], []
    wall = 50.0
    for k in range(2500, int(end_s * 250)):
        if k % 8 == 1:
            wall += render_ms / 1e3
        wall += 0.004
        trace.append({"operation": RSS.RS.INDEX_OPERATION, "start_wall_s": wall, "duration_wall_s": 2e-5, "sim_s": k * 0.004})
        if k % 8 == 0:
            depth.append({"stamp_ns": k * 4_000_000})
            if lidar:
                scans.append({"stamp_ns": (k + lidar_offset) * 4_000_000})
    write_jsonl(run / "timing-trace.jsonl", trace)
    write_jsonl(run / "source/depth-headers.jsonl", depth)
    if lidar:
        write_jsonl(run / "p9/lidar-scans.jsonl", scans)
    (run / "summary.json").write_text(json.dumps({"renderer": {"strings": ["D3D12 (GPU)", "Microsoft Corporation"], "software": False}}))
    return run


def test_a_depth_only_flight_does_not_wait(tmp_path):
    m = RSS.measure(synthetic_run(tmp_path / "p8"), "P8")
    assert m["rtf_window"] == pytest.approx(1.0, abs=1e-4) and m["render_wait"]["excess_ms_per_sim_s"] == 0.0
    assert m["renderer"] == {"strings": ["D3D12 (GPU)", "Microsoft Corporation"], "software": False}
    assert "lidar_vs_depth_steps" not in m and m["unchanged"]


def test_a_lidar_flight_waits_on_the_shared_steps(tmp_path):
    m = RSS.measure(synthetic_run(tmp_path / "v2", render_ms=2.5, lidar=True), "V2 r7", lidar=True)
    assert m["render_wait"]["mean_ms"] == pytest.approx(6.5, abs=1e-3) and m["render_wait"]["long_share"] == 1.0
    assert m["render_wait"]["excess_ms_per_sim_s"] == pytest.approx(2.5 * 250 / 8, rel=1e-3)
    assert m["lidar_vs_depth_steps"] == {"lidar": 2500, "depth": 2500, "same": 2500}
    shifted = RSS.measure(synthetic_run(tmp_path / "v2s", lidar=True, lidar_offset=1), "V2 r1", lidar=True)
    assert shifted["lidar_vs_depth_steps"]["same"] == 0
    s = RSS.summarise([m, shifted, RSS.measure(synthetic_run(tmp_path / "p6"), "P6")])
    assert list(s["by_group"]) == ["V2 r7", "V2 r1", "P6"] and s["files_unchanged"]
    assert s["v2_lidar_vs_depth_steps"] == {"lidar": 5000, "depth": 5000, "same": 2500}
    assert s["by_group"]["P6"]["rtf_window_median"] == pytest.approx(1.0, abs=1e-4)


def test_short_flights_are_skipped_and_runs_are_selected_by_phase(tmp_path):
    assert RSS.measure(synthetic_run(tmp_path / "short", end_s=50.0), "P8") is None
    runs = tmp_path / "root/runs"
    for name in ("20261128T000000Z-p8-p8_p4r-p7c-4000349-aaaaaaaa", "20261115T000000Z-p6-A-1-bbbbbbbb",
                 "20261122T000000Z-p7e-p5-p7c-4000351-cccccccc", "20261115T000000Z-p6dry-A-1-dddddddd",
                 "20261211T000000Z-p9v2-V2-D1-eeeeeeee"):
        synthetic_run(runs / name)
    (runs / "20261128T000001Z-p8-p8_p4r-p7c-4000350-ffffffff").mkdir()  # no files: not selected
    found = RSS.depth_only_runs(tmp_path / "root")
    assert {g: [r.name[17:21] for r in rs] for g, rs in found.items()} == {"P6": ["p6-A"], "P7-E": ["p7e-"], "P8": ["p8-p"]}


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        RSS.main(["--root", str(tmp_path), "--out", str(out)])
