"""Offline tests of Evidence Recorder V2 step R2-1: codecs, the stream format and V1 compatibility.
One test reads a real retained V1 recording (read-only); the full 3-recording round trip is run by the CLI.

Run: cd /tmp && PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m pytest -q -p no:cacheprovider THIS_FILE
"""
import hashlib
import json
import os
from pathlib import Path
import sys
import zlib

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gws_codecs as C  # noqa: E402
import gws_format as F  # noqa: E402
import v1_compat as V  # noqa: E402

W, H = 64, 48


def bits(values, shape=(H, W)):
    return np.asarray(values, dtype="<u4").reshape(shape).tobytes()


def edge_frames():
    rng = np.random.default_rng(7)
    f = {}
    f["random_bits"] = rng.integers(0, 2**32, size=H * W, dtype=np.uint64).astype("<u4").tobytes()
    f["nan_payloads"] = bits(np.full(H * W, 0x7FC00000, dtype=np.uint64) + rng.integers(0, 2**22, H * W))
    f["neg_nan"] = bits(np.full(H * W, 0xFFC00001, dtype=np.uint64))
    f["inf_and_neg_inf"] = bits(np.where(rng.random(H * W) < 0.5, 0x7F800000, 0xFF800000))
    f["neg_zero"] = bits(np.full(H * W, 0x80000000, dtype=np.uint64))
    f["denormals"] = bits(rng.integers(1, 0x007FFFFF, H * W))
    f["all_zero"] = bytes(H * W * 4)
    f["all_max"] = b"\xff" * (H * W * 4)
    depth = np.full((H, W), np.inf, dtype="<f4")
    depth[10:30, 5:50] = np.linspace(0.2, 19.1, 20 * 45, dtype="<f4").reshape(20, 45)
    f["rendered_like"] = depth.tobytes()
    return f


# ---- codecs ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("codec", C.CODECS)
def test_every_edge_case_round_trips_byte_exact(codec):
    for name, raw in edge_frames().items():
        enc = C.encode(codec, raw, W)
        assert C.decode(codec, enc, len(raw), W) == raw, (codec, name)


@pytest.mark.parametrize("shape", [(1, 1), (1, 641), (3, 641), (480, 640)])
def test_odd_and_real_shapes(shape):
    raw = np.random.default_rng(1).integers(0, 2**32, size=shape[0] * shape[1], dtype=np.uint64).astype("<u4").tobytes()
    assert C.decode("hds-zlib1", C.encode("hds-zlib1", raw, shape[1]), len(raw), shape[1]) == raw


def test_hds_refuses_a_size_that_is_not_rows_of_width():
    with pytest.raises(C.CodecError):
        C.encode("hds-zlib1", b"\x00" * 10, 4)
    with pytest.raises(C.CodecError):
        C.decode("hds-zlib1", C.encode("hds-zlib1", bytes(64), 4), 60, 4)
    with pytest.raises(C.CodecError):
        C.decode("zlib1", b"not zlib", 8)
    with pytest.raises(C.CodecError):
        C.encode("lossy", b"")


def test_hds_is_smaller_than_zlib1_on_rendered_depth():
    raw = edge_frames()["rendered_like"]
    assert len(C.encode("hds-zlib1", raw, W)) < len(C.encode("zlib1", raw))


def test_zlib1_equals_the_v1_recorder_compression():
    raw = edge_frames()["rendered_like"]
    assert C.encode("zlib1", raw) == zlib.compress(raw, 1)


# ---- the stream format ---------------------------------------------------------------------------------------------
def write_stream(path, frames, **kw):
    w = F.StreamWriter(path, "depth", "depth_f32", (H, W), **kw)
    for i, raw in enumerate(frames, 1):
        w.write(i, raw, i * 33_000_000, i * 33_000_000, i * 33_000_001)
    return w


def frames(n=7):
    base = list(edge_frames().values())
    return [base[i % len(base)] for i in range(n)]


def test_write_and_read_with_segment_rollover(tmp_path):
    w = write_stream(tmp_path / "s", frames(7), segment_max_frames=3)
    w.account(8, "dropped", raw_sha256="0" * 64, raw_len=H * W * 4, reason="queue_full")
    w.account(9, "not_stored_by_profile", raw_sha256="1" * 64, raw_len=H * W * 4)
    closed = w.close()
    assert [s["frames"] for s in closed["segments"]] == [3, 3, 1]
    assert closed["counts"] == {"stored": 7, "dropped": 1, "not_stored_by_profile": 1}
    out = list(F.read_stream(tmp_path / "s"))
    assert [raw for _r, raw in out[:7]] == frames(7) and [raw for _r, raw in out[7:]] == [None, None]
    assert out[7][0]["drop_reason"] == "queue_full"


def test_seq_must_increase(tmp_path):
    w = write_stream(tmp_path / "s", frames(2))
    with pytest.raises(F.FormatError):
        w.write(2, frames(1)[0], 0, 0, 0)


def closed_stream(tmp_path, n=5):
    write_stream(tmp_path / "s", frames(n), segment_max_frames=2).close()
    return tmp_path / "s"


def reread(path):
    return list(F.read_stream(path))


def rewrite_closed(path, **change):
    c = json.loads((path / "closed.json").read_text())
    c.update(change)
    (path / "closed.json").write_text(json.dumps(c))


def refresh_segment_hash(path, name):
    c = json.loads((path / "closed.json").read_text())
    for s in c["segments"]:
        if s["name"] == name:
            s["sha256"] = F.file_sha(path / name)
            s["bytes"] = (path / name).stat().st_size
    (path / "closed.json").write_text(json.dumps(c))


def test_flipped_payload_byte_is_rejected_even_with_a_fresh_segment_hash(tmp_path):
    p = closed_stream(tmp_path)
    seg = p / "segment-00000.gws"
    data = bytearray(seg.read_bytes())
    data[F.SEGMENT_HEADER.size + F.FRAME_HEADER.size + 5] ^= 0x01
    seg.write_bytes(bytes(data))
    with pytest.raises(F.FormatError):  # the segment hash catches it
        reread(p)
    refresh_segment_hash(p, seg.name)
    with pytest.raises(F.FormatError, match="CRC"):  # and so does the CRC, with the hash forged
        reread(p)


def test_truncated_segment_is_rejected(tmp_path):
    p = closed_stream(tmp_path)
    seg = p / "segment-00002.gws"
    seg.write_bytes(seg.read_bytes()[:-3])
    refresh_segment_hash(p, seg.name)
    with pytest.raises(F.FormatError):
        reread(p)


def test_missing_index_row_is_rejected(tmp_path):
    p = closed_stream(tmp_path)
    lines = (p / "index.jsonl").read_text().splitlines()
    (p / "index.jsonl").write_text("\n".join(lines[:2] + lines[3:]) + "\n")
    rewrite_closed(p, index_sha256=F.file_sha(p / "index.jsonl"))
    with pytest.raises(F.FormatError):
        reread(p)


def test_duplicate_seq_is_rejected(tmp_path):
    p = closed_stream(tmp_path)
    lines = (p / "index.jsonl").read_text().splitlines()
    row = json.loads(lines[1])
    row["seq"] = 1
    lines[1] = json.dumps(row)
    (p / "index.jsonl").write_text("\n".join(lines) + "\n")
    rewrite_closed(p, index_sha256=F.file_sha(p / "index.jsonl"))
    with pytest.raises(F.FormatError):
        reread(p)


def test_hidden_drop_breaks_the_accounting(tmp_path):
    p = closed_stream(tmp_path)
    rewrite_closed(p, counts={"stored": 5, "dropped": 1, "not_stored_by_profile": 0}, frames_received=6)
    with pytest.raises(F.FormatError, match="accounting"):
        reread(p)


def test_trailing_bytes_and_missing_close_marker_are_rejected(tmp_path):
    p = closed_stream(tmp_path)
    seg = p / "segment-00001.gws"
    seg.write_bytes(seg.read_bytes() + b"x")
    refresh_segment_hash(p, seg.name)
    with pytest.raises(F.FormatError, match="trailing"):
        reread(p)
    q = closed_stream(tmp_path / "q")
    rewrite_closed(q, complete=False)
    with pytest.raises(F.FormatError):
        reread(q)


def test_wrong_format_version_is_rejected(tmp_path):
    p = closed_stream(tmp_path)
    h = json.loads((p / "stream.json").read_text())
    h["format_version"] = 2
    (p / "stream.json").write_text(json.dumps(h))
    with pytest.raises(F.FormatError):
        reread(p)


# ---- V1 compatibility ------------------------------------------------------------------------------------------------
def make_v1_run(root, compression="zlib-1", n=6, width=W, height=H):
    run = root / "20260101T000001Z-p8-p8_p4r-x-0001"
    (run / "sensors").mkdir(parents=True)
    rng = np.random.default_rng(3)
    rows, offset, blob = [], 0, b""
    for i in range(1, n + 1):
        depth = np.full((height, width), np.inf, dtype="<f4")
        depth[: height // 2, : width // 2] = rng.random((height // 2, width // 2), dtype=np.float32)
        raw = depth.tobytes()
        stored = zlib.compress(raw, 1) if compression == "zlib-1" else raw
        rows.append({"receipt_id": i, "acquisition_stamp_ns": i * 33_000_000, "receipt_wall_s": 100.0 + i / 30,
                     "receipt_sim_s": i / 30, "width": width, "height": height, "encoding": "32FC1", "step": width * 4,
                     "is_bigendian": 0, "accepted": i % 5 != 0, "offset": offset, "stored_bytes": len(stored),
                     "raw_bytes": len(raw), "compression": compression, "raw_sha256": hashlib.sha256(raw).hexdigest(),
                     "stored_sha256": hashlib.sha256(stored).hexdigest()})
        offset += len(stored)
        blob += stored
    (run / "sensors/depth.bin").write_bytes(blob)
    (run / "sensors/depth-index.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return run


@pytest.mark.parametrize("compression", ["zlib-1", "none"])
def test_v1_to_v2_to_v1_restores_byte_identically(tmp_path, compression):
    run = make_v1_run(tmp_path, compression)
    before = F.file_sha(run / "sensors/depth.bin")
    result = V.roundtrip(run, (tmp_path / "work").mkdir() or tmp_path / "work")
    assert result["restored_identical"] and result["restored"]["sha256"] == before
    assert result["frames_verified_by_reader"] == result["frames"] == 6
    assert F.file_sha(run / "sensors/depth.bin") == before  # the run is never written


def test_v2_archive_keeps_the_v1_rows(tmp_path):
    run = make_v1_run(tmp_path)
    V.v1_to_v2(run, tmp_path / "s")
    rows = [r for r, _raw in F.read_stream(tmp_path / "s")]
    assert [r["extra"]["v1"] for r in rows] == V.v1_index(run)
    assert [r["accepted"] for r in rows] == [r["accepted"] for r in V.v1_index(run)]


@pytest.mark.parametrize("damage", ["receipt_gap", "offset_gap", "stored_hash", "raw_hash", "trailing"])
def test_v1_reader_applies_the_frozen_checks(tmp_path, damage):
    run = make_v1_run(tmp_path)
    rows = V.v1_index(run)
    if damage == "receipt_gap":
        rows[2]["receipt_id"] = 9
    elif damage == "offset_gap":
        rows[2]["offset"] += 1
    elif damage == "stored_hash":
        rows[1]["stored_sha256"] = "0" * 64
    elif damage == "raw_hash":
        rows[1]["raw_sha256"] = "0" * 64
    else:
        with open(run / "sensors/depth.bin", "ab") as f:
            f.write(b"x")
    with pytest.raises(V.V1Error):
        list(V.v1_frames(run, rows))


def test_restore_refuses_another_zlib_and_an_existing_output(tmp_path, monkeypatch):
    run = make_v1_run(tmp_path)
    V.v1_to_v2(run, tmp_path / "s")
    (tmp_path / "exists.bin").write_bytes(b"")
    with pytest.raises(V.V1Error, match="exists"):
        V.v2_to_v1(tmp_path / "s", tmp_path / "exists.bin")
    monkeypatch.setattr(V.zlib, "ZLIB_RUNTIME_VERSION", "0.0.0")
    with pytest.raises(V.V1Error, match="zlib"):
        V.v2_to_v1(tmp_path / "s", tmp_path / "out.bin")
    assert not (tmp_path / "out.bin").exists()


def test_restore_leaves_nothing_when_the_archive_is_damaged(tmp_path):
    run = make_v1_run(tmp_path)
    V.v1_to_v2(run, tmp_path / "s")
    seg = tmp_path / "s/segment-00000.gws"
    data = bytearray(seg.read_bytes())
    data[-2] ^= 0xFF
    seg.write_bytes(bytes(data))
    with pytest.raises(F.FormatError):
        V.v2_to_v1(tmp_path / "s", tmp_path / "out.bin")
    assert not (tmp_path / "out.bin").exists() and not list(tmp_path.glob(".restore-*"))


def test_roundtrip_refuses_a_non_empty_work_directory(tmp_path):
    run = make_v1_run(tmp_path)
    (tmp_path / "work").mkdir()
    (tmp_path / "work/x").write_text("x")
    with pytest.raises(V.V1Error):
        V.roundtrip(run, tmp_path / "work")


# ---- one real retained V1 recording (read-only) ---------------------------------------------------------------------
REAL = Path.home() / "uav_autonomy/runs/20261128T105108Z-p8-p8_p4r-p7c-4000351-4e029132"


@pytest.mark.skipif(not (REAL / "sensors/depth.bin").exists(), reason="no retained V1 recording on this host")
def test_real_frames_round_trip_and_match_the_v1_raw_hash():
    rows = V.v1_index(REAL)
    width = rows[0]["width"]
    n = 0
    for row, _stored, raw in V.v1_frames(REAL, rows):
        enc = C.encode("hds-zlib1", raw, width)
        back = C.decode("hds-zlib1", enc, len(raw), width)
        assert back == raw and hashlib.sha256(back).hexdigest() == row["raw_sha256"]
        n += 1
        if n == 300:
            break
    assert n == 300
