"""The diagnostic V2 re-evaluation (`p9_v2_reevaluate.py`) on stand-in runs: what it keeps, the unchanged check and
the single write."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_v2_reevaluate as RE  # noqa: E402


def doc(met5=False):
    met = {c: True for c in RE.CRITERIA}
    met["V2-5"] = met5
    return {"met": met, "passed": all(met.values()),
            "V2-0": {"validity": "valid", "outcome": "goal_success", "stop_reasons": [], "safety_events": [],
                     "integrity_events": [], "met": True},
            "V2-3": {"scans": 10, "scans_without_ranges": 0, "per_obstacle": {"o1": {"beams": 400, "good": 400, "fraction": 1.0}}},
            "V2-5": {"all": {"position_p95_m": 0.9}, "confirmations": 3, "confirmation_max_s": 0.2, "missed_intervals": 0,
                     "samples": 50, "intervals": []},
            "V2-7": {"rtf": 0.97, "met": True},
            "descriptive": {"heading_vs_truth": {"mean_rad": -0.1}}}


def runs(tmp_path, n=2):
    flights = []
    for k in range(n):
        run = tmp_path / ("run%d" % k)
        (run / "p9").mkdir(parents=True)
        (run / RE.V2E.OUTPUT).write_text(json.dumps({"contract": "p9-v2-evaluation-v1", "met": {"V2-0": False}}))
        flights.append({"layout": "V2-D%d" % (k + 1), "run": str(run), "classification": {"validity": "valid"}})
    return {"flights": flights}


def test_it_keeps_both_revisions_and_checks_the_runs_unchanged(tmp_path):
    flights, met = RE.reevaluate(runs(tmp_path), evaluate=lambda run: doc())
    one = flights["V2-D1"]
    assert one["unchanged"] and one["revision_1"]["met"] == {"V2-0": False} and one["revision_1"]["sha256"]
    assert one["revision_2"]["V2-3"]["per_obstacle"] == {"o1": {"beams": 400, "fraction": 1.0}}
    assert one["revision_2"]["heading_vs_truth"] == {"mean_rad": -0.1} and "intervals" not in one["revision_2"]["V2-5"]
    assert met == {**{c: True for c in RE.CRITERIA}, "V2-5": False}

    def touching(run):
        (Path(run) / "p9/new.json").write_text("{}")
        return doc(True)
    flights, met = RE.reevaluate(runs(tmp_path / "t", 1), evaluate=touching)
    assert not flights["V2-D1"]["unchanged"] and met["V2-5"]


def test_a_failed_evaluation_is_recorded_not_raised(tmp_path):
    def broken(run):
        raise FileNotFoundError("lidar-stream")
    flights, met = RE.reevaluate(runs(tmp_path, 1), evaluate=broken)
    assert flights["V2-D1"]["revision_2"]["error"].startswith("FileNotFoundError") and not any(met.values())


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        RE.main(["--root", str(tmp_path), "--out", str(out)])
