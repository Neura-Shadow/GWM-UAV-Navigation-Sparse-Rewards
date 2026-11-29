"""Offline tests of the independent evaluator `stream_eval_v2` (step R2-3): valid streams pass, every defect fails with
its code, and wherever the R2-1 reader also checks, both reject.

Run: cd /tmp && PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m pytest -q -p no:cacheprovider THIS_FILE
"""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gws_codecs as C  # noqa: E402
import gws_format as F  # noqa: E402
import recorder as R  # noqa: E402
import stream_eval_v2 as E  # noqa: E402
import test_recorder_v2 as T1  # noqa: E402  (the R2-1 fixtures: edge frames and a synthetic V1 run)
import v1_compat as V  # noqa: E402

H, W, FRAME_NS = T1.H, T1.W, 33_333_333


def frames(n):
    base = list(T1.edge_frames().values())
    return [base[i % len(base)] for i in range(n)]


def stream(path, n=6, profile="FULL_VALIDATION", drops=(), unstored=()):
    w = F.StreamWriter(path, "depth", "depth_f32", (H, W), profile=profile, segment_max_frames=2)
    for i, raw in enumerate(frames(n), 1):
        if i in drops:
            w.account(i, "dropped", raw_sha256=F.sha256(raw), raw_len=len(raw), sensor_stamp_ns=i * FRAME_NS, reason="queue_full")
        elif i in unstored:
            w.account(i, "not_stored_by_profile", raw_sha256=F.sha256(raw), raw_len=len(raw), sensor_stamp_ns=i * FRAME_NS)
        else:
            w.write(i, raw, i * FRAME_NS, i * FRAME_NS, i)
    w.close()
    return path


def codes(path, **kw):
    out = E.evaluate(path, **kw)
    return out["status"], set(out["failure_counts"])


def reader_rejects(path):
    try:
        list(F.read_stream(path))
    except F.FormatError:
        return True
    return False


# ---- valid streams --------------------------------------------------------------------------------------------------
def test_a_recorder_stream_passes_with_metrics(tmp_path):
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30, queue_seconds=10)
    for i, raw in enumerate(frames(50), 1):
        rec.submit(i, raw, i * FRAME_NS, i * FRAME_NS, i)
    rec.close()
    out = E.evaluate(tmp_path / "s")
    assert out["status"] == "passed", out["failures"]
    assert out["metrics"]["stored"] == out["metrics"]["frames_received"] == 50
    assert abs(out["metrics"]["stamp_gap_max_ms"] - FRAME_NS / 1e6) < 1e-6


def test_a_v1_archive_passes(tmp_path):
    run = T1.make_v1_run(tmp_path)
    V.v1_to_v2(run, tmp_path / "a")
    assert E.evaluate(tmp_path / "a")["status"] == "passed"


def test_operational_monitoring_passes_and_its_drop_budget_applies(tmp_path):
    p = stream(tmp_path / "s", 8, "OPERATIONAL_MONITORING", drops={3}, unstored={4, 5})
    assert codes(p) == ("passed", set())
    assert codes(p, drop_budget=1) == ("passed", set())
    assert codes(p, drop_budget=0) == ("failed", {"profile:drop_budget"})


def test_full_validation_allows_no_drop_and_no_unstored_frame(tmp_path):
    assert codes(stream(tmp_path / "a", 6, drops={2})) == ("failed", {"profile:drops_not_allowed"})
    assert codes(stream(tmp_path / "b", 6, unstored={2})) == ("failed", {"profile:not_stored_not_allowed"})


# ---- defects: the evaluator's code, and the reader agrees where it checks --------------------------------------------
def damage_payload(p):
    seg = p / "segment-00000.gws"
    data = bytearray(seg.read_bytes())
    data[F.SEGMENT_HEADER.size + F.FRAME_HEADER.size + 3] ^= 0x10
    seg.write_bytes(bytes(data))
    T1.refresh_segment_hash(p, seg.name)


def truncate(p):
    seg = p / "segment-00002.gws"
    seg.write_bytes(seg.read_bytes()[:-5])
    T1.refresh_segment_hash(p, seg.name)


def drop_index_row(p):
    lines = (p / "index.jsonl").read_text().splitlines()
    (p / "index.jsonl").write_text("\n".join(lines[:2] + lines[3:]) + "\n")
    T1.rewrite_closed(p, index_sha256=F.file_sha(p / "index.jsonl"))


def duplicate_seq(p):
    lines = (p / "index.jsonl").read_text().splitlines()
    row = json.loads(lines[1])
    row["seq"] = 1
    lines[1] = json.dumps(row)
    (p / "index.jsonl").write_text("\n".join(lines) + "\n")
    T1.rewrite_closed(p, index_sha256=F.file_sha(p / "index.jsonl"))


def hide_drop(p):
    T1.rewrite_closed(p, counts={"stored": 6, "dropped": 1, "not_stored_by_profile": 0}, frames_received=7)


def incomplete(p):
    T1.rewrite_closed(p, complete=False)


def trailing(p):
    seg = p / "segment-00001.gws"
    seg.write_bytes(seg.read_bytes() + b"\x00\x01")
    T1.refresh_segment_hash(p, seg.name)


def version(p):
    h = json.loads((p / "stream.json").read_text())
    h["format_version"] = 9
    (p / "stream.json").write_text(json.dumps(h))


def index_hash(p):
    (p / "index.jsonl").write_text((p / "index.jsonl").read_text() + "\n")


def extra_segment(p):
    (p / "segment-00099.gws").write_bytes(b"GWS2SEG\x00")


CASES = [
    (damage_payload, {"frame:crc"}),
    (truncate, {"frame:truncated"}),
    (drop_index_row, {"segment:unindexed_or_misplaced"}),
    (duplicate_seq, {"order:seq_not_increasing"}),
    (hide_drop, {"accounting:closed_counts"}),
    (incomplete, {"closed:incomplete"}),
    (trailing, {"segment:trailing_or_unindexed_bytes"}),
    (version, {"stream:format_version"}),
    (index_hash, {"index:sha256"}),
    (extra_segment, {"segment:set"}),
]


@pytest.mark.parametrize("damage,expected", CASES, ids=[c[0].__name__ for c in CASES])
def test_each_defect_fails_with_its_code_and_the_reader_agrees(tmp_path, damage, expected):
    p = stream(tmp_path / "s", 6)
    damage(p)
    status, got = codes(p)
    assert status == "failed" and expected <= got, got
    assert reader_rejects(p)


def test_stricter_than_the_reader_on_stamps_and_unhashed_rows(tmp_path):
    p = tmp_path / "s"
    w = F.StreamWriter(p, "depth", "depth_f32", (H, W), profile="OPERATIONAL_MONITORING")
    f = frames(3)
    w.write(1, f[0], 2 * FRAME_NS, 0, 0)
    w.write(2, f[1], 1 * FRAME_NS, 0, 0)  # the sensor clock goes backwards
    w.account(3, "dropped", raw_sha256=None, raw_len=len(f[2]), sensor_stamp_ns=3 * FRAME_NS)  # a drop without its hash
    w.close()
    assert codes(p)[1] >= {"order:stamp_backwards", "accounting:unhashed_dropped"}


def test_a_missing_header_or_close_marker_fails(tmp_path):
    p = stream(tmp_path / "a", 4)
    (p / "closed.json").write_text("not json")
    assert "closed:unreadable" in codes(p)[1]
    q = stream(tmp_path / "b", 4)
    (q / "stream.json").write_text("{")
    assert codes(q) == ("failed", {"stream:header_unreadable"})


# ---- independence and the verdict --------------------------------------------------------------------------------------
def test_the_evaluator_imports_neither_the_writer_nor_the_codecs():
    code = ("import sys; sys.path.insert(0, %r); import stream_eval_v2; "
            "print(sorted(m for m in ('gws_format', 'gws_codecs', 'recorder', 'v1_compat') if m in sys.modules))" % str(HERE))
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert done.stdout.strip() == "[]"


@pytest.mark.parametrize("codec", C.CODECS)
def test_its_own_decoder_equals_the_codecs_module(codec):
    for raw in T1.edge_frames().values():
        enc = C.encode(codec, raw, W)
        assert E._decode(codec, enc, len(raw), W) == C.decode(codec, enc, len(raw), W) == raw


def test_the_verdict_is_written_once(tmp_path):
    p = stream(tmp_path / "s", 3)
    out = tmp_path / "verdict.json"
    assert E.main([str(p), "--out", str(out)]) == 0
    v = json.loads(out.read_text())
    assert v["contract"] == "gwm-stream-eval-v2" and v["evaluator_version"] == "2.0.0" and v["status"] == "passed"
    with pytest.raises(FileExistsError):
        E.main([str(p), "--out", str(out)])
