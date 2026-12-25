"""RTF study 2 (`p9_rtf_f2b_study.py`) on the first study's synthetic runs: CPU per simulated second, the baseline line
telling a slower host from a stack cost, and the single write."""
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_rtf_f2b_study as R2  # noqa: E402
from test_p9_rtf_study import synthetic_run  # noqa: E402


def test_cpu_per_simulated_second(tmp_path):
    cpu = R2.cpu_per_sim_s(synthetic_run(tmp_path))
    assert cpu["px4"] == pytest.approx(0.27, rel=0.02) and cpu["gazebo"] == pytest.approx(1.1, rel=0.02)
    slow = R2.cpu_per_sim_s(synthetic_run(tmp_path / "slow", base_rtf=0.9))  # per simulated second, not per wall second
    assert slow["px4"] == pytest.approx(cpu["px4"], rel=0.02)


def test_a_slower_host_lies_on_the_baseline_line_and_a_stack_cost_below_it(tmp_path):
    base = [R2.measure(synthetic_run(tmp_path / "a"), "V2-D1", "r1"),
            R2.measure(synthetic_run(tmp_path / "b", base_us=24.0, base_rtf=0.96), "V2-D2", "r2"),
            R2.measure(synthetic_run(tmp_path / "c", base_us=23.0, base_rtf=0.97), "V2-D3", "r2")]
    host = R2.measure(synthetic_run(tmp_path / "d", base_us=27.0, base_rtf=0.93), "V2-D4", "F2b")
    cost = R2.measure(synthetic_run(tmp_path / "e", base_us=22.0, base_rtf=0.94), "V2-D5", "F2b")
    s = R2.compare(base + [host])
    assert s["baseline_fit"]["r"] < -0.9 and abs(s["studied_residual_mean"]) < 0.005
    assert s["flights"]["F2b V2-D4"]["rtf_predicted_from_index"] == pytest.approx(0.93, abs=0.005)
    assert s["index_ratio_studied_to_baseline"] == pytest.approx(27.0 / 23.0, abs=0.01)
    assert s["cpu_per_sim_s_ratio"] == {"gazebo": pytest.approx(1.0, abs=0.02), "px4": pytest.approx(1.0, abs=0.02)}
    assert s["files_unchanged"]
    c = R2.compare(base + [cost])
    assert c["studied_residual_mean"] == pytest.approx(-0.04, abs=0.005)


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        R2.main(["--root", str(tmp_path), "--out", str(out)])
