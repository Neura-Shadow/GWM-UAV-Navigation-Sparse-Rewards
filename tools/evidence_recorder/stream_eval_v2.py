"""Evidence Recorder V2: the independent stream evaluator, contract `gwm-stream-eval-v2` (spec §1.5), step R2-3.

**Independent by construction.** It does not import the writer or reader (`gws_format`) or the codecs module. It
parses the format from the specification and decodes with its own implementation, so a defect shared by the writer
and the reader cannot certify itself. It never trusts the recorder's counters; it recomputes everything from the
bytes on disk.

**It checks** (each failure is a code, with detail):
* `stream:*` — the header: contract, format version, shape, dtype, byte order, codec;
* `closed:*` — the close marker: contract, `complete`, no recorded error;
* `index:*` — the index is readable, its rows have the required fields, and its SHA-256 equals the close marker's;
* `segment:*` — the segment files equal the close marker's list; each SHA-256, header, byte length and frame count;
  no trailing or unindexed bytes;
* `frame:*` — each frame header against its index row; the payload CRC and length; decode; the decoded length and
  `raw_sha256`, for **every** stored frame;
* `order:*` — strictly increasing `seq`; non-decreasing `sensor_stamp_ns`;
* `accounting:*` — received = stored + dropped + not stored, equal to the close marker; first and last seq; every
  frame that is not stored still carries its `raw_sha256`;
* `profile:*` — FULL_VALIDATION and SELECTIVE_RETENTION allow no drop and no `not_stored_by_profile`;
  OPERATIONAL_MONITORING allows drops up to the given budget.

**The verdict** is JSON (status `passed` or `failed`, failures, metrics), written once (exclusive create).

Usage: `python3 stream_eval_v2.py STREAM_DIR --out VERDICT.json [--drop-budget N]`
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import zlib

import numpy as np

CONTRACT = "gwm-stream-eval-v2"
EVALUATOR_VERSION = "2.0.0"
STREAM_CONTRACT, CLOSED_CONTRACT, FORMAT_VERSION = "gwm-evidence-stream-v2", "gwm-evidence-stream-v2-closed", 1
SEGMENT = struct.Struct("<8sHH16sI")
FRAME = struct.Struct("<4sHHQqqHHIII16s")
CODEC_IDS = {"raw": 0, "zlib1": 1, "hds-zlib1": 2}
ROW_FIELDS = ("seq", "sensor_stamp_ns", "sim_ns", "status", "segment", "offset", "enc_len", "enc_crc32", "raw_len",
              "raw_sha256", "codec")
STATUSES = ("stored", "dropped", "not_stored_by_profile")
STRICT_PROFILES = ("FULL_VALIDATION", "SELECTIVE_RETENTION", "ARCHIVE_OF_V1")
MAX_DETAIL = 20


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _file_sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 22), b""):
            h.update(block)
    return h.hexdigest()


def _decode(codec, enc, raw_len, width):
    """The evaluator's own decoder (spec §1.2)."""
    if codec == "raw":
        return bytes(enc)
    if codec == "zlib1":
        return zlib.decompress(enc)
    if codec == "hds-zlib1":
        planes = np.frombuffer(zlib.decompress(enc), dtype=np.uint8)
        if width <= 0 or planes.size != raw_len or raw_len % (4 * width):
            raise ValueError("hds-zlib1 size")
        d = planes.reshape(4, raw_len // 4).T.copy().view("<u4").reshape(raw_len // (4 * width), width)
        return np.cumsum(d, axis=1, dtype=np.uint32).astype("<u4").tobytes()
    raise ValueError("unknown codec")


class Verdict:
    def __init__(self):
        self.failures, self.counts = [], {}

    def fail(self, code, detail=None):
        n = self.counts.get(code, 0)
        self.counts[code] = n + 1
        if n < MAX_DETAIL:
            self.failures.append({"code": code, "detail": detail})


def evaluate(directory, drop_budget=None):
    d, v = Path(directory), Verdict()
    metrics = {"frames_received": 0, "stored": 0, "dropped": 0, "not_stored_by_profile": 0, "raw_bytes": 0,
               "payload_bytes": 0, "stamp_gap_max_ms": None, "stamp_span_s": None}
    try:
        header = json.loads((d / "stream.json").read_text())
    except (OSError, ValueError) as exc:
        v.fail("stream:header_unreadable", str(exc))
        return _result(d, v, metrics, None)
    for key, want in (("contract", STREAM_CONTRACT), ("format_version", FORMAT_VERSION), ("byte_order", "little")):
        if header.get(key) != want:
            v.fail("stream:" + key, header.get(key))
    codec, shape, profile = header.get("codec"), header.get("shape") or [], header.get("profile")
    if codec not in CODEC_IDS:
        v.fail("stream:codec", codec)
    if len(shape) < 1 or not all(isinstance(x, int) and x > 0 for x in shape):
        v.fail("stream:shape", shape)
    width = shape[-1] if shape else 0
    frame_bytes = 4 * int(np.prod(shape)) if shape and header.get("dtype") == "<f4" else None
    try:
        closed = json.loads((d / "closed.json").read_text())
    except (OSError, ValueError) as exc:
        v.fail("closed:unreadable", str(exc))
        closed = {}
    if closed.get("contract") != CLOSED_CONTRACT:
        v.fail("closed:contract", closed.get("contract"))
    if closed.get("complete") is not True:
        v.fail("closed:incomplete", closed.get("error"))
    if closed.get("error"):
        v.fail("closed:error", closed.get("error"))
    try:
        index_bytes = (d / "index.jsonl").read_bytes()
        rows = [json.loads(line) for line in index_bytes.decode("utf-8").splitlines() if line.strip()]
    except (OSError, ValueError) as exc:
        v.fail("index:unreadable", str(exc))
        return _result(d, v, metrics, header)
    if _sha(index_bytes) != closed.get("index_sha256"):
        v.fail("index:sha256")
    listed = {s.get("name"): s for s in closed.get("segments") or []}
    on_disk = sorted(p.name for p in d.glob("segment-*.gws"))
    if sorted(listed) != on_disk:
        v.fail("segment:set", {"closed": sorted(listed), "disk": on_disk})
    handles, sizes = {}, {}
    for name in on_disk:
        if name not in listed:
            continue
        sizes[name] = (d / name).stat().st_size
        if _file_sha(d / name) != listed[name].get("sha256"):
            v.fail("segment:sha256", name)
        if sizes[name] != listed[name].get("bytes"):
            v.fail("segment:bytes", name)
        h = open(d / name, "rb")
        handles[name] = h
        head = h.read(SEGMENT.size)
        if len(head) < SEGMENT.size:
            v.fail("segment:header", name)
            continue
        magic, version, hlen, sid, _num = SEGMENT.unpack(head)
        if magic != b"GWS2SEG\x00" or version != FORMAT_VERSION or hlen != SEGMENT.size or \
                sid != hashlib.sha256(str(header.get("stream_id")).encode()).digest()[:16]:
            v.fail("segment:header", name)
    try:
        _check_rows(rows, handles, sizes, listed, header, codec, width, frame_bytes, profile, closed, drop_budget, v, metrics)
    finally:
        for h in handles.values():
            h.close()
    return _result(d, v, metrics, header)


def _check_rows(rows, handles, sizes, listed, header, codec, width, frame_bytes, profile, closed, drop_budget, v, metrics):
    cursor = {name: SEGMENT.size for name in handles}
    per_seg = {name: 0 for name in handles}
    counts = {s: 0 for s in STATUSES}
    last_seq = last_stamp = first_stamp = None
    gap_max = 0
    for row in rows:
        missing = [f for f in ROW_FIELDS if f not in row]
        if missing:
            v.fail("index:row_fields", {"seq": row.get("seq"), "missing": missing})
            continue
        seq, status, stamp = row["seq"], row["status"], row["sensor_stamp_ns"]
        if status not in STATUSES:
            v.fail("index:status", {"seq": seq, "status": status})
            continue
        counts[status] += 1
        if not isinstance(seq, int) or (last_seq is not None and seq <= last_seq):
            v.fail("order:seq_not_increasing", {"seq": seq, "after": last_seq})
        last_seq = seq if isinstance(seq, int) else last_seq
        if isinstance(stamp, int):
            if last_stamp is not None:
                if stamp < last_stamp:
                    v.fail("order:stamp_backwards", {"seq": seq})
                gap_max = max(gap_max, stamp - last_stamp)
            first_stamp = stamp if first_stamp is None else first_stamp
            last_stamp = stamp
        sha_ok = isinstance(row.get("raw_sha256"), str) and len(row["raw_sha256"]) == 64
        if status != "stored":
            if not sha_ok:
                v.fail("accounting:unhashed_" + status, {"seq": seq})
            continue
        name, offset = row["segment"], row["offset"]
        h = handles.get(name)
        if h is None or offset != cursor.get(name):
            v.fail("segment:unindexed_or_misplaced", {"seq": seq, "segment": name, "offset": offset, "expected": cursor.get(name)})
            continue
        h.seek(offset)
        head = h.read(FRAME.size)
        if len(head) < FRAME.size:
            v.fail("frame:truncated", {"seq": seq})
            cursor[name] = sizes[name]
            continue
        magic, version, flags, fseq, fstamp, fsim, cid, _r, raw_len, enc_len, crc, prefix = FRAME.unpack(head)
        expect_sim = -1 if row["sim_ns"] is None else row["sim_ns"]
        if (magic != b"GWSF" or version != FORMAT_VERSION or fseq != seq or fstamp != stamp or fsim != expect_sim
                or row["codec"] != codec or cid != CODEC_IDS.get(codec) or raw_len != row["raw_len"]
                or enc_len != row["enc_len"] or crc != row["enc_crc32"] or not sha_ok
                or prefix != bytes.fromhex(row["raw_sha256"])[:16]
                or ("accepted" in row and bool(flags & 1) != bool(row["accepted"]))):
            v.fail("frame:header_mismatch", {"seq": seq})
        start = offset + FRAME.size
        enc = h.read(enc_len)
        cursor[name] = start + enc_len
        per_seg[name] += 1
        if len(enc) != enc_len:
            v.fail("frame:truncated", {"seq": seq})
            continue
        if (zlib.crc32(enc) & 0xFFFFFFFF) != row["enc_crc32"]:
            v.fail("frame:crc", {"seq": seq})
            continue
        try:
            raw = _decode(codec, enc, row["raw_len"], width)
        except (ValueError, zlib.error) as exc:
            v.fail("frame:decode", {"seq": seq, "error": str(exc)})
            continue
        if len(raw) != row["raw_len"] or (frame_bytes is not None and len(raw) != frame_bytes):
            v.fail("frame:raw_len", {"seq": seq})
        if not sha_ok or _sha(raw) != row["raw_sha256"]:
            v.fail("frame:raw_sha256", {"seq": seq})
        metrics["raw_bytes"] += len(raw)
        metrics["payload_bytes"] += enc_len
    for name in handles:
        if cursor[name] != sizes[name]:
            v.fail("segment:trailing_or_unindexed_bytes", {"segment": name, "indexed_to": cursor[name], "bytes": sizes[name]})
        if per_seg[name] != listed[name].get("frames"):
            v.fail("segment:frames", {"segment": name, "indexed": per_seg[name], "closed": listed[name].get("frames")})
    received = sum(counts.values())
    if counts != closed.get("counts") or received != closed.get("frames_received"):
        v.fail("accounting:closed_counts", {"recomputed": counts, "closed": closed.get("counts")})
    if rows and (closed.get("first_seq") != rows[0].get("seq") or closed.get("last_seq") != rows[-1].get("seq")):
        v.fail("accounting:first_last_seq")
    if profile in STRICT_PROFILES:
        if counts["dropped"]:
            v.fail("profile:drops_not_allowed", counts["dropped"])
        if counts["not_stored_by_profile"]:
            v.fail("profile:not_stored_not_allowed", counts["not_stored_by_profile"])
    elif profile == "OPERATIONAL_MONITORING":
        if drop_budget is not None and counts["dropped"] > drop_budget:
            v.fail("profile:drop_budget", {"dropped": counts["dropped"], "budget": drop_budget})
    else:
        v.fail("stream:profile", profile)
    metrics.update(frames_received=received, stored=counts["stored"], dropped=counts["dropped"],
                   not_stored_by_profile=counts["not_stored_by_profile"],
                   stamp_gap_max_ms=gap_max / 1e6 if last_stamp is not None else None,
                   stamp_span_s=(last_stamp - first_stamp) / 1e9 if last_stamp is not None else None,
                   payload_over_raw=metrics["payload_bytes"] / metrics["raw_bytes"] if metrics["raw_bytes"] else None)


def _result(d, v, metrics, header):
    return {"contract": CONTRACT, "evaluator_version": EVALUATOR_VERSION, "evaluator_sha256": _file_sha(Path(__file__)),
            "stream": str(d), "stream_header": {k: (header or {}).get(k) for k in ("contract", "format_version", "stream_id",
                                                                                  "stream_type", "shape", "codec", "profile")},
            "status": "passed" if not v.failures else "failed", "failures": v.failures, "failure_counts": v.counts,
            "metrics": metrics}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("stream", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--drop-budget", type=int)
    args = parser.parse_args(argv)
    result = evaluate(args.stream, args.drop_budget)
    with open(args.out, "x", encoding="utf-8") as f:
        f.write(json.dumps(result, indent=1, sort_keys=True) + "\n")
    print(json.dumps({"status": result["status"], "failure_counts": result["failure_counts"], "metrics": result["metrics"]}))
    return 0 if result["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
