"""Gazebo shutdown study (`p9_gz_shutdown_study.py`): the shutdown order read from Gazebo's console log, the match of
a log to its run, the chance of the kills falling in one world, and the single write."""
import datetime
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_gz_shutdown_study as G  # noqa: E402

LINE = "(t) (t) [Dbg] [X.cc:1] %s\n"
NORMAL_TAIL = ["Received signal[2].", "SensorsPrivate::Stop", "SensorsPrivate::RenderThread stopped",
               "Shutting down gz-sim-server", "Exiting postupdate worker thread (1)",
               "Exiting postupdate worker thread (2)", "SensorsPrivate::Stop"]
HUNG_TAIL = ["Received signal[2].", "SensorsPrivate::Stop", "Shutting down gz-sim-server", "SensorsPrivate::Stop",
             "SensorsPrivate::RenderThread stopped"]
STARTUP = ["Exiting postupdate worker thread (8)", "Creating PostUpdate worker threads: 10"]


def log_text(tail):
    return "".join(LINE % line for line in STARTUP + tail)


def test_the_shutdown_order():
    assert G.shutdown_order(log_text(NORMAL_TAIL)) == G.NORMAL
    assert G.shutdown_order(log_text(HUNG_TAIL)) == ("signal", "sensors_stop", "main_loop_returned", "sensors_stop",
                                                     "render_stopped")
    assert G.shutdown_order(log_text(HUNG_TAIL[:2])) == ("signal", "sensors_stop")
    assert G.shutdown_order(log_text([])) == G.NO_SIGNAL  # startup worker exits are before any signal


def make_run(root, name, forced, gz_logs=None, local=None, tail=None):
    run = root / "runs" / name
    run.mkdir(parents=True)
    gazebo = {"name": "gazebo", "forced": forced, "exit_code": -9 if forced else 0, "stop_signal": "SIGINT",
              "stop_requested_monotonic_s": 10.0, "exit_observed_monotonic_s": 25.2 if forced else 10.5}
    (run / "summary.json").write_text(json.dumps({"processes": [{"name": "px4"}, gazebo]}))
    if gz_logs is not None:
        log = gz_logs / (local + ".123456789")
        log.mkdir(parents=True)
        (log / "server_console.log").write_text(log_text(tail))


def test_runs_are_matched_to_their_log_and_summarized(tmp_path):
    logs = tmp_path / "gz"
    make_run(tmp_path, "20261206T030637Z-p9v2-V2-D4-aaaa", True, logs, "2026-12-06T11:06:42", HUNG_TAIL)
    make_run(tmp_path, "20261206T031149Z-p9v2-V2-D5-bbbb", False, logs, "2026-12-06T11:11:54", NORMAL_TAIL)
    make_run(tmp_path, "20261205T132953Z-p9v2-V2-D4-cccc", False, logs, "2026-12-05T21:29:58", NORMAL_TAIL)
    make_run(tmp_path, "20261128T072958Z-p8-p8_p5r-dddd", False)  # no log in the window
    (tmp_path / "runs/20261128T000000Z-p8-nogz").mkdir()
    (tmp_path / "runs/20261128T000000Z-p8-nogz/summary.json").write_text(json.dumps({"processes": [{"name": "px4"}]}))
    items = G.runs(tmp_path / "runs", G.log_dirs(logs), datetime.timedelta(hours=8))
    assert [r["run"][-4:] for r in items] == ["dddd", "cccc", "aaaa", "bbbb"]
    by = {r["run"][-4:]: r for r in items}
    assert by["aaaa"]["gz_log"].startswith("2026-12-06T11:06:42") and by["aaaa"]["stop_to_exit_s"] == 15.2
    assert by["dddd"]["order"] is None and by["dddd"]["phase"] == "p8" and by["aaaa"]["v2_world"] == "V2-D4"
    s = G.summarize(items)
    assert s["forced_kills"] == 1 and s["forced_kill_rate"] == 0.25 and s["kills_with_normal_order"] == 0
    assert s["graceful_with_normal_order"] == 2 == s["graceful_with_a_log"]
    assert s["v2_flights_by_world"] == {"V2-D4": 2, "V2-D5": 1} and s["v2_kills_by_world"] == {"V2-D4": 1}
    assert s["kills"][0]["order"] == list(G.shutdown_order(log_text(HUNG_TAIL)))


def test_the_chance_of_all_kills_in_one_world():
    worlds = {"V2-D1": 4, "V2-D2": 3, "V2-D3": 3, "V2-D4": 3, "V2-D5": 3}
    assert G.same_world_chance(worlds, 2) == pytest.approx((6 + 4 * 3) / 120, abs=1e-4)
    assert G.same_world_chance(worlds, 1) == 1.0 and G.same_world_chance(worlds, 0) is None


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        G.main(["--root", str(tmp_path), "--gz-log", str(tmp_path), "--out", str(out)])
