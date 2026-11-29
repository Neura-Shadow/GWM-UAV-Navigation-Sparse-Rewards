"""Offline tests of Evidence Recorder V2 step R2-2: the asynchronous pipeline, backpressure and the profiles.

Run: cd /tmp && PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m pytest -q -p no:cacheprovider THIS_FILE
"""
import hashlib
from pathlib import Path
import sys
import threading
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gws_codecs as C  # noqa: E402
import gws_format as F  # noqa: E402
import recorder as R  # noqa: E402

H, W = 24, 32
FRAME_NS = 33_333_333


def frame(i):
    a = np.full((H, W), np.inf, dtype="<f4")
    a[: (i % H) + 1, : (i % W) + 1] = np.float32(i) / 7
    return a.tobytes()


def record(path, n, **kw):
    rec = R.Recorder(path, "depth", "depth_f32", (H, W), rate_hz=30, **kw)
    results = [rec.submit(i, frame(i), i * FRAME_NS, i * FRAME_NS, i) for i in range(1, n + 1)]
    return rec, results


def read(path):
    return list(F.read_stream(path))


def test_full_validation_stores_every_frame_in_order(tmp_path):
    rec, ok = record(tmp_path / "s", 200, segment_max_frames=64, queue_seconds=10)  # an instant burst of 200 fits
    closed = rec.close()
    assert all(ok) and closed["complete"] and closed["counts"] == {"stored": 200, "dropped": 0, "not_stored_by_profile": 0}
    out = read(tmp_path / "s")
    assert [r["seq"] for r, _ in out] == list(range(1, 201)) and [raw for _, raw in out] == [frame(i) for i in range(1, 201)]
    h = closed["extra"]["recorder"]
    assert h["submitted"] == h["stored"] == 200 and h["dropped"] == 0 and h["error"] is None


def test_several_encoders_keep_the_submission_order(tmp_path):
    rec, _ = record(tmp_path / "s", 300, encoder_workers=3, queue_seconds=10)
    rec.close()
    assert [r["seq"] for r, _ in read(tmp_path / "s")] == list(range(1, 301))


def slow_codec(monkeypatch, delay):
    real = C.encode

    def slow(codec, raw, width=None):
        time.sleep(delay)
        return real(codec, raw, width)

    monkeypatch.setattr(R.C, "encode", slow)


def test_a_full_queue_drops_with_accounting_and_never_blocks(tmp_path, monkeypatch):
    slow_codec(monkeypatch, 0.02)
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30, queue_seconds=0.1)  # 3 frames
    t0 = time.perf_counter()
    ok = [rec.submit(i, frame(i), i * FRAME_NS) for i in range(1, 41)]
    assert time.perf_counter() - t0 < 0.5  # 40 submits against a 20 ms encoder: the callback does not wait
    closed = rec.close()
    out = read(tmp_path / "s")
    dropped = [r for r, _ in out if r["status"] == "dropped"]
    assert not all(ok) and len(dropped) == ok.count(False) == closed["counts"]["dropped"] > 0
    assert all(r["drop_reason"] == "queue_full" for r in dropped)
    assert {r["seq"]: r["raw_sha256"] for r in dropped} == {i: hashlib.sha256(frame(i)).hexdigest()
                                                           for i, good in zip(range(1, 41), ok) if not good}
    assert [r["seq"] for r, _ in out] == list(range(1, 41)) and closed["complete"]


def test_the_byte_bound_also_drops(tmp_path, monkeypatch):
    slow_codec(monkeypatch, 0.02)
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30, queue_seconds=10, max_queue_bytes=2 * H * W * 4)
    ok = [rec.submit(i, frame(i), i * FRAME_NS) for i in range(1, 20)]
    rec.close()
    assert ok.count(False) > 0 and rec.health()["raw_q_high_bytes"] <= 2 * H * W * 4


def test_operational_monitoring_keeps_key_frames_and_trigger_windows(tmp_path):
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30, profile="OPERATIONAL_MONITORING",
                     queue_seconds=1, pre_s=1.0, post_s=1.0, key_frame_hz=1.0)
    n = 30 * 6  # 6 s at 30 Hz
    for i in range(n):
        rec.submit(i + 1, frame(i), i * FRAME_NS)
        if i == 90:  # t = 3.0 s
            rec.trigger()
        time.sleep(0.0005)
    closed = rec.close()
    rows = [r for r, _ in read(tmp_path / "s")]
    stored = [r for r in rows if r["status"] == "stored"]
    trig = 90 * FRAME_NS  # the stamp of the frame submitted just before trigger()
    in_window = {r["seq"] for r in rows if trig - 1_000_000_000 <= r["sensor_stamp_ns"] <= trig + 1_000_000_000}
    keys = {next(r["seq"] for r in rows if r["sensor_stamp_ns"] // 1_000_000_000 == k) for k in range(6)}
    assert {r["seq"] for r in stored} == in_window | keys
    assert closed["counts"]["not_stored_by_profile"] == n - len(in_window | keys) and closed["counts"]["dropped"] == 0
    assert all(r["raw_sha256"] for r in rows) and [r["seq"] for r in rows] == list(range(1, n + 1))


def test_writer_error_marks_the_recording_incomplete(tmp_path):
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30)
    rec.submit(5, frame(5), 5 * FRAME_NS)
    rec.submit(4, frame(4), 4 * FRAME_NS)  # seq goes backwards: the writer refuses it
    closed = rec.close(timeout_s=10)
    assert closed["complete"] is False and "seq must increase" in closed["error"]
    with pytest.raises(F.FormatError):
        read(tmp_path / "s")


def test_submit_after_close_is_refused(tmp_path):
    rec, _ = record(tmp_path / "s", 3)
    rec.close()
    with pytest.raises(RuntimeError):
        rec.submit(9, frame(9), 9 * FRAME_NS)


def test_health_reports_latency_and_cpu(tmp_path):
    rec, _ = record(tmp_path / "s", 60, fsync_interval_s=0.0)
    h = rec.close()["extra"]["recorder"]
    assert h["encode_ms"]["p50"] is not None and h["e2e_ms"]["max"] >= h["e2e_ms"]["p50"]
    assert h["fsyncs"] >= 1 and h["encoder_cpu_s"] > 0 and h["writer_cpu_s"] > 0


def test_submit_from_another_thread(tmp_path):
    rec = R.Recorder(tmp_path / "s", "depth", "depth_f32", (H, W), rate_hz=30)
    t = threading.Thread(target=lambda: [rec.submit(i, frame(i), i * FRAME_NS) for i in range(1, 50)])
    t.start()
    t.join()
    assert rec.close()["counts"]["stored"] == 49
