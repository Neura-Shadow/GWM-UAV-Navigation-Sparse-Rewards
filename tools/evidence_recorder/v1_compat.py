"""Evidence Recorder V2: compatibility with the frozen V1 depth recordings (spec §1.6). Never writes into a run.

* `v1_frames(run)` reads `sensors/depth.bin` with `sensors/depth-index.jsonl` exactly as the frozen
  `p3_stream_eval.read_frames` requires: contiguous `receipt_id` and `offset`, `stored_sha256`, the inflated
  `raw_sha256`, the raw length, and no trailing data.
* `v1_to_v2(run, out)` writes a V2 `hds-zlib1` stream. Every frame is decoded again and compared byte for byte
  before it is written. Each index row embeds the V1 row, so nothing of V1 is lost.
* `v2_to_v1(stream, out)` restores `depth.bin` **byte-identically**: each frame is decoded, checked against its
  `raw_sha256`, recompressed as V1 stored it, and checked against its V1 `stored_sha256`; the whole file must equal
  the recorded SHA-256. It writes to a temporary name and renames only after every check passed, and it refuses when
  the running zlib differs from the one recorded (a different zlib could produce different bytes).

CLI (offline): `python3 v1_compat.py roundtrip --run RUN_DIR --work EMPTY_DIR [--out RESULT.json]`
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import zlib

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import gws_codecs as C  # noqa: E402
import gws_format as F  # noqa: E402

V1_LAYOUT = {"encoding": "32FC1", "is_bigendian": 0}


class V1Error(ValueError):
    """A V1 recording fails the frozen reader's checks."""


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def v1_index(run):
    path = Path(run) / "sensors/depth-index.jsonl"
    return [json.loads(l) for l in path.read_text().splitlines() if l.strip()]


def v1_frames(run, rows=None):
    """Yield (row, stored bytes, raw bytes), verified as the frozen reader verifies them."""
    rows = v1_index(run) if rows is None else rows
    offset = 0
    with open(Path(run) / "sensors/depth.bin", "rb") as data:
        for number, row in enumerate(rows, 1):
            if row.get("receipt_id") != number or row.get("offset") != offset:
                raise V1Error("raw_index_continuity at receipt %s" % number)
            stored = data.read(row["stored_bytes"])
            if len(stored) != row["stored_bytes"] or sha256(stored) != row["stored_sha256"]:
                raise V1Error("raw_stored_hash at receipt %s" % number)
            if row["compression"] == "zlib-1":
                raw = zlib.decompress(stored)
            elif row["compression"] == "none":
                raw = stored
            else:
                raise V1Error("unsupported V1 compression %r" % row["compression"])
            if len(raw) != row["raw_bytes"] or sha256(raw) != row["raw_sha256"]:
                raise V1Error("raw_payload_hash at receipt %s" % number)
            offset += len(stored)
            yield row, stored, raw
        if data.read(1) != b"":
            raise V1Error("raw_trailing_data")


def _width(row):
    if row.get("encoding") != V1_LAYOUT["encoding"] or row.get("is_bigendian") != V1_LAYOUT["is_bigendian"] \
            or row.get("step") != 4 * row.get("width", 0):
        raise V1Error("unexpected V1 layout at receipt %s" % row.get("receipt_id"))
    return int(row["width"])


def v1_to_v2(run, out, codec="hds-zlib1", stream_id="depth"):
    """Write the V2 archive of one V1 recording; returns a summary."""
    run = Path(run)
    rows = v1_index(run)
    if not rows:
        raise V1Error("empty V1 index")
    width, height = _width(rows[0]), int(rows[0]["height"])
    depth = run / "sensors/depth.bin"
    source = {"v1_run": run.name, "v1_depth_bin_bytes": depth.stat().st_size, "v1_depth_bin_sha256": F.file_sha(depth),
              "v1_index_sha256": F.file_sha(run / "sensors/depth-index.jsonl"),
              "v1_compressions": sorted({r["compression"] for r in rows}), "v1_frames": len(rows)}
    w = F.StreamWriter(out, stream_id, "depth_f32", (height, width), codec=codec, profile="ARCHIVE_OF_V1", source=source,
                       producer={"tool": "tools/evidence_recorder/v1_compat.py", "sha256": F.file_sha(Path(__file__))})
    raw_bytes = enc_bytes = 0
    t_enc = 0.0
    for row, _stored, raw in v1_frames(run, rows):
        if _width(row) != width or int(row["height"]) != height:
            raise V1Error("frame size changes at receipt %s" % row["receipt_id"])
        t0 = time.perf_counter()
        enc = C.encode(codec, raw, width)
        t_enc += time.perf_counter() - t0
        if C.decode(codec, enc, len(raw), width) != raw:  # never write a frame that does not round-trip
            raise V1Error("round trip failed at receipt %s" % row["receipt_id"])
        w.write(row["receipt_id"], raw, int(row["acquisition_stamp_ns"]), round(row["receipt_sim_s"] * 1e9),
                round(row["receipt_wall_s"] * 1e9), accepted=bool(row.get("accepted")), extra={"v1": row}, enc=enc)
        raw_bytes += len(raw)
        enc_bytes += len(enc)
    closed = w.close({"v1_source": source})
    return {"frames": closed["frames_received"], "raw_bytes": raw_bytes, "v2_payload_bytes": enc_bytes,
            "v2_total_bytes": sum(s["bytes"] for s in closed["segments"]), "v1_bytes": source["v1_depth_bin_bytes"],
            "encode_s": t_enc, "encode_mb_per_s": raw_bytes / 1e6 / t_enc if t_enc else None, "source": source}


def v2_to_v1(stream, out):
    """Restore the V1 depth.bin of an archive, byte-identically, or refuse. Returns {bytes, sha256}."""
    stream, out = Path(stream), Path(out)
    header = F.stream_header(stream)
    source = header.get("source") or {}
    if header.get("zlib_version") != zlib.ZLIB_RUNTIME_VERSION:
        raise V1Error("zlib %s differs from the archive's %s; restore refused" % (zlib.ZLIB_RUNTIME_VERSION, header.get("zlib_version")))
    if out.exists():
        raise V1Error("output exists: %s" % out)
    fd, tmp = tempfile.mkstemp(prefix=".restore-", dir=out.parent)
    whole = hashlib.sha256()
    total = 0
    try:
        with os.fdopen(fd, "wb") as dest:
            for row, raw in F.read_stream(stream, decode=True):
                v1 = (row.get("extra") or {}).get("v1")
                if row["status"] != "stored" or not v1:
                    raise V1Error("archive row without its V1 row at seq %s" % row["seq"])
                stored = zlib.compress(raw, 1) if v1["compression"] == "zlib-1" else raw
                if sha256(stored) != v1["stored_sha256"] or len(stored) != v1["stored_bytes"] or total != v1["offset"]:
                    raise V1Error("recompressed frame differs from V1 at receipt %s" % v1["receipt_id"])
                dest.write(stored)
                whole.update(stored)
                total += len(stored)
            dest.flush()
            os.fsync(dest.fileno())
        if total != source.get("v1_depth_bin_bytes") or whole.hexdigest() != source.get("v1_depth_bin_sha256"):
            raise V1Error("restored file differs from the recorded V1 depth.bin")
        os.link(tmp, out)  # exclusive: fails if out appeared meanwhile
    finally:
        os.unlink(tmp)
    return {"bytes": total, "sha256": whole.hexdigest()}


def roundtrip(run, work):
    """V1 -> V2 -> V1 on one recording inside an empty work directory; returns the measurements."""
    work = Path(work)
    if any(work.iterdir()):
        raise V1Error("work directory is not empty: %s" % work)
    t0 = time.perf_counter()
    summary = v1_to_v2(run, work / "stream")
    t1 = time.perf_counter()
    verified = sum(1 for _row, raw in F.read_stream(work / "stream", decode=True) if raw is not None)
    t2 = time.perf_counter()
    restored = v2_to_v1(work / "stream", work / "depth.bin")
    t3 = time.perf_counter()
    same = restored["sha256"] == summary["source"]["v1_depth_bin_sha256"]
    return dict(summary, frames_verified_by_reader=verified, restored=restored, restored_identical=same,
                v2_over_v1=summary["v2_total_bytes"] / summary["v1_bytes"], seconds={"v1_to_v2": t1 - t0, "read_verify": t2 - t1,
                                                                                     "v2_to_v1": t3 - t2})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    r = sub.add_parser("roundtrip")
    r.add_argument("--run", type=Path, required=True)
    r.add_argument("--work", type=Path, required=True)
    r.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    result = roundtrip(args.run, args.work)
    text = json.dumps(result, indent=1, sort_keys=True)
    if args.out:
        with open(args.out, "x", encoding="utf-8") as stream:
            stream.write(text + "\n")
    print(text)
    return 0 if result["restored_identical"] and result["frames_verified_by_reader"] == result["frames"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
