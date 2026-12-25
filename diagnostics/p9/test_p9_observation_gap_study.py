"""Observation-gap study (`p9_observation_gap_study.py`): long spans and stalls from the controller's timing trace,
the other writers' gaps across a stall, the sample jump at the abort, the census and the single write."""
import json
from pathlib import Path
import sys

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_observation_gap_study as S  # noqa: E402

T0 = 1000.0


def span(seq, operation, start, duration, sim, **extra):
    return json.dumps({"seq": seq, "operation": operation, "start_wall_s": start, "end_wall_s": start + duration,
                       "duration_wall_s": duration, "sim_s": sim, "call_index": 1, **extra})


def write_lines(path, lines):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(line + "\n" for line in lines))


def make_run(root, name, failure="observation_gap", stall_s=0.55):
    """A controller that ticks at 25 Hz on 50 Hz positions, stalls in a bag write at T0, then drains and aborts."""
    run = root / "runs" / name
    lines, seq, t, sim = [], 0, T0 - 0.5, 99.5
    while t < T0:
        seq += 1
        lines.append(span(seq, "subscription_callback:vehicle_local_position", t, 0.0002, sim,
                          source_timestamp=round(sim * 1e6)))
        if seq % 2 == 0:
            lines.append(span(seq, "mission_tick", t + 0.001, 0.0005, sim, phase="TRANSIT",
                              selected_source_timestamp=round(sim * 1e6)))
        t, sim = t + 0.02, round(sim + 0.02, 3)
    lines.append(span(seq + 1, "clock_callback", T0, stall_s, sim))
    lines.append(span(seq + 2, "bag_write:/clock", T0 + 0.0001, stall_s - 0.0002, sim))
    after = T0 + stall_s + 0.001
    lines.append(span(seq + 3, "mission_tick", after, 0.0005, sim, phase="TRANSIT",
                      selected_source_timestamp=round((sim - 0.02) * 1e6)))
    late = round(sim + stall_s, 3)
    lines.append(span(seq + 4, "subscription_callback:vehicle_local_position", after + 0.001, 0.0002, late,
                      source_timestamp=round(sim * 1e6)))
    lines.append(span(seq + 5, "mission_tick", after + 0.03, 0.0005, late, phase="TRANSIT",
                      selected_source_timestamp=round(late * 1e6)))
    write_lines(run / "timing-trace.jsonl", lines)
    events = [json.dumps({"event": "startup", "monotonic_s": T0 - 10})]
    if failure:
        events.append(json.dumps({"ros_sim_s": late, "monotonic_s": after + 0.03, "event": "abort", "reason": failure,
                                  "sim_s": late}))
    write_lines(run / "ros-events.jsonl", events)
    (run / "controller-result.json").write_text(json.dumps({"failure": failure, "flight": "failed" if failure else "passed"}))
    # another writer, blocked with the controller; one far gap that must be ignored
    stamps = [T0 - 5.0, T0 - 2.0] + [T0 - 0.2 + 0.02 * i for i in range(10)] + [T0 + stall_s + 0.01, T0 + stall_s + 0.03]
    write_lines(run / "sensors/observations.jsonl", [json.dumps({"receipt_wall_s": s}) for s in stamps])
    write_lines(run / "resources.jsonl", [json.dumps({"monotonic_s": T0 - 1.0, "loadavg": [4.9, 2, 1]}),
                                          json.dumps({"monotonic_s": T0 + 1.45, "loadavg": [5.3, 2, 1]})])
    return run


def test_long_spans_and_stalls(tmp_path):
    path = tmp_path / "trace.jsonl"
    write_lines(path, [span(1, "clock_callback", 10.0, 0.0002, 1.0), span(6, "bag_write:/clock", 10.5, 5.5e-05, 1.5),
                       span(2, "clock_callback", 11.0, 0.3, 2.0),
                       span(3, "bag_write:/clock", 11.0001, 0.2998, 2.0), span(4, "graph_check", 20.0, 0.06, 3.0),
                       '{"seq": 5, "operation": "x", "start_wall_s": 30.0, "duration_wall_s": 1.5, "sim_s": 4.0}'])
    spans = S.long_spans(path)
    assert [s[0] for s in spans] == ["clock_callback", "bag_write:/clock", "graph_check", "x"]
    merged = S.stalls(spans)
    assert len(merged) == 3
    assert merged[0]["duration_wall_s"] == pytest.approx(0.3) and merged[0]["operations"][0][0] == "clock_callback"
    assert [o[0] for o in merged[0]["operations"]] == ["clock_callback", "bag_write:/clock"]


def test_the_abort_detail(tmp_path):
    run = make_run(tmp_path, "20261206T000000Z-p9v2-V2-D1-aaaaaaaa")
    detail = S.detail(run, S.stalls(S.long_spans(run / "timing-trace.jsonl")))
    stall = detail["stall"]
    assert detail["abort"]["reason"] == "observation_gap"
    assert stall["duration_wall_s"] == pytest.approx(0.55)
    assert stall["sample_jump"]["jump_s"] == pytest.approx(0.57, abs=1e-6)  # the drained sample against the stale one
    assert stall["across_stall"]["px4_time_advance_s"] == pytest.approx(0.02, abs=1e-6)  # PX4 itself did not pause
    assert stall["across_stall"]["ros_time_advance_s"] > 0.5
    gap = stall["writer_gaps"]["sensors/observations.jsonl"]
    assert gap["gap_s"] == pytest.approx(0.55 + 0.01 + 0.02, abs=1e-6) and gap["to_s"] == pytest.approx(0.56)
    assert stall["resources"][1]["interval_s"] == pytest.approx(2.45)
    assert stall["chain"] == "clock_callback > bag_write:/clock"
    assert stall["writers_blocked"] == ["sensors/observations.jsonl"]
    assert not S.blocked_with({"gap_s": 0.2, "from_s": 0.3, "to_s": 0.5}, 0.55)  # too short
    assert not S.blocked_with({"gap_s": 0.6, "from_s": 0.3, "to_s": 0.9}, 0.55)  # ends long after the stall


def test_the_census_and_the_single_write(tmp_path):
    make_run(tmp_path, "20261206T000000Z-p9v2-V2-D1-aaaaaaaa")
    make_run(tmp_path, "20261206T000100Z-p9v2-V2-D3-bbbbbbbb", failure=None, stall_s=0.1)
    make_run(tmp_path, "20261121T000000Z-p7-p5-cccccccc", failure="observation_gap", stall_s=0.3)
    items = S.census(tmp_path / "runs", {"20261206T000100Z-p9v2-V2-D3-bbbbbbbb"})
    summary = S.summarize(items, 0.2)
    assert summary["runs_with_trace"] == 3 and summary["runs_with_stall_over_report"] == 2
    assert summary["families"]["p9v2"] == {"runs": 2, "runs_with_stall_over_report": 1, "max_stall_wall_s": 0.55,
                                           "observation_gap_failures": 1, "stale_state_failures": 0}
    assert summary["stalls_over_report_by_longest_operation"] == {"clock_callback > bag_write:/clock": 2}
    assert summary["stalls_over_report_ending_in_controller_failure"] == 2
    assert [(r["writers_present"], r["writers_blocked"]) for r in summary["stalled_runs"]] == [(1, 1), (1, 1)]
    assert {g["run"] for g in summary["observation_gap_failures"]} == {"20261206T000000Z-p9v2-V2-D1-aaaaaaaa",
                                                                       "20261121T000000Z-p7-p5-cccccccc"}
    quiet = next(i for i in items if i["run"].endswith("bbbbbbbb"))
    assert quiet["detail"]["abort"] is None and quiet["detail"]["stall"] is None  # 0.1 s is under the reported size
    out = tmp_path / "study.json"
    assert S.main(["--root", str(tmp_path), "--out", str(out)]) == 0
    assert json.loads(out.read_text())["contract"] == S.CONTRACT
    with pytest.raises(SystemExit):
        S.main(["--root", str(tmp_path), "--out", str(out)])
