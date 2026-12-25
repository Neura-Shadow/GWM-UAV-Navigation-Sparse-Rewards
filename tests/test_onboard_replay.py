"""P10-M2: recorded P9 flights through the onboard runtime (M1 §11). Needs the flight records, so it runs only where they are.

One flight is replayed here. All eleven reference flights take a few minutes:
  python3 -m gwm_onboard.replay <run directories>
"""
import json
import os
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "onboard"))
import gwm_onboard  # noqa: E402,F401
from gwm_onboard import config, replay  # noqa: E402
from gwm_onboard.perception import OnboardProcessor  # noqa: E402

RUNS = Path(os.environ.get("GWM_RUNS", Path.home() / "uav_autonomy/runs"))
FLIGHT = next(iter(sorted(RUNS.glob("20261213T071137Z-p9-D1-1-db52b0d1"))), None) if RUNS.exists() else None
needs_flight = pytest.mark.skipif(FLIGHT is None, reason="the recorded flight is not on this machine")


def test_a_difference_is_found():
    a = {"grid": [1, 2], "x": 1.0, "state": "HOLD", "ok": True, "reason": None}
    for change in ({"x": 1.0000001}, {"state": "YIELD"}, {"ok": False}, {"grid": [1, 3]}, {"grid": [1]}, {"reason": "r"}):
        d = replay.Difference()
        assert not d.check("map 1", a, {**a, **change}) and d.first.startswith("map 1")
    near = replay.Difference(1e-6)
    assert near.check("map 1", a, {**a, "x": 1.0000001}) and near.largest > 0
    for change in ({"x": 1.00001}, {"state": "YIELD"}, {"ok": 1}, {"grid": [1, 3]}):  # only numbers have a tolerance
        assert not near.check("map 1", a, {**a, **change})
    missing = dict(a)
    missing.pop("x")
    assert not near.check("map 1", a, missing)


@needs_flight
def test_one_recorded_flight_is_repeated_exactly():
    result = replay.replay(FLIGHT, config.load(replay.REPLAY_CONFIG, "replay"))
    assert replay.identical(result), json.dumps(result, indent=1)
    assert result["maps"]["compared"] == 1267 and result["maps"]["after_control_stopped"] == 87
    for chain in ("mission", "whole_chain"):
        r = result[chain]
        assert r["outcome"] == "completed"
        assert [r[k]["compared"] for k in ("decisions", "targets", "commands", "phases")] == [949, 2296, 3, 18]


@needs_flight
def test_the_replay_notices_a_changed_input():
    settings = config.load(replay.REPLAY_CONFIG, "replay")
    flight = replay.Flight(FLIGHT)
    _, plain = replay.replay_maps(flight, settings, processor=OnboardProcessor, limit=60)
    assert plain["different"] == 0 and plain["compared"] == 60
    for m in flight.maps[:60]:
        if m["usable"]:
            m["position_ned"] = [m["position_ned"][0] + 0.2, *m["position_ned"][1:]]
    _, moved = replay.replay_maps(flight, settings, limit=60)
    assert moved["different"] > 0
    flight = replay.Flight(FLIGHT)
    d = flight.ledger[400]["decision"]
    d["action"] = "HOLD" if d["action"] != "HOLD" else "TRANSLATE"
    assert replay.replay_mission(flight, settings)["decisions"]["different"] == 1
