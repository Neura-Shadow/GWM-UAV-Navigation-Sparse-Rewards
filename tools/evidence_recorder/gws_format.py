"""Evidence Recorder V2: the recording format `gwm-evidence-stream-v2` (spec §1.1), writer and verifying reader.

A stream is a directory:

| file | content |
|---|---|
| `stream.json` | header: contract, format version, stream id and type, dtype, shape, byte order, codec, profile, producer, zlib version, segment limits, optional source |
| `segment-NNNNN.gws` | a 32-byte segment header, then frames: a 64-byte frame header and the encoded payload |
| `index.jsonl` | one row per received frame (`status` stored / dropped / not_stored_by_profile) |
| `closed.json` | the close marker: counts, the segment and index SHA-256, first and last seq and stamps, `complete` |

Frame header (little-endian, 64 bytes): magic `GWSF`, version u16, flags u16, seq u64, sensor_stamp_ns i64, sim_ns i64,
codec u16, reserved u16, raw_len u32, enc_len u32, enc_crc32 u32, raw_sha256[:16].

The reader trusts nothing: it checks the header, every index row against the segment bytes, the CRC of every
payload and, with `decode=True`, the `raw_sha256` of every decoded frame, the accounting, strictly increasing `seq`,
the closed marker against the segments, and that no segment holds trailing or unindexed bytes.
"""
import hashlib
import json
import os
from pathlib import Path
import struct
import zlib

import gws_codecs as C

CONTRACT = "gwm-evidence-stream-v2"
CLOSED_CONTRACT = "gwm-evidence-stream-v2-closed"
FORMAT_VERSION = 1
SEGMENT_MAGIC, FRAME_MAGIC = b"GWS2SEG\x00", b"GWSF"
SEGMENT_HEADER = struct.Struct("<8sHH16sI")          # magic, version, header length, stream-id hash, segment number
FRAME_HEADER = struct.Struct("<4sHHQqqHHIII16s")     # 64 bytes
FLAG_ACCEPTED, FLAG_PROCESSED = 1, 2
NO_SIM = -1  # frame header value when a frame has no simulation stamp (the index row holds null)
STATUSES = ("stored", "dropped", "not_stored_by_profile")
assert FRAME_HEADER.size == 64 and SEGMENT_HEADER.size == 32


class FormatError(ValueError):
    """The stream does not conform to the format."""


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def file_sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 22), b""):
            h.update(block)
    return h.hexdigest()


def _fsync_write(path, text):
    with open(path, "x", encoding="utf-8") as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())


class StreamWriter:
    """Synchronous writer (the asynchronous pipeline of R2-2 feeds it). Everything is exclusive-create."""

    def __init__(self, directory, stream_id, stream_type, shape, dtype="<f4", codec="hds-zlib1", profile="FULL_VALIDATION",
                 producer=None, source=None, segment_max_frames=1024, segment_max_bytes=64 << 20):
        if codec not in C.CODECS:
            raise FormatError("unknown codec %r" % codec)
        self.dir = Path(directory)
        self.dir.mkdir(parents=True, exist_ok=False)
        self.codec, self.width = codec, int(shape[-1])
        self.limits = (int(segment_max_frames), int(segment_max_bytes))
        self.header = {"contract": CONTRACT, "format_version": FORMAT_VERSION, "stream_id": stream_id,
                       "stream_type": stream_type, "dtype": dtype, "shape": list(shape), "byte_order": "little",
                       "codec": codec, "codec_params": {"zlib_level": C.ZLIB_LEVEL}, "profile": profile,
                       "producer": producer or {}, "zlib_version": zlib.ZLIB_RUNTIME_VERSION,
                       "segment_max_frames": self.limits[0], "segment_max_bytes": self.limits[1], "source": source}
        _fsync_write(self.dir / "stream.json", json.dumps(self.header, indent=1, sort_keys=True) + "\n")
        self.id_hash = hashlib.sha256(stream_id.encode()).digest()[:16]
        self.index = open(self.dir / "index.jsonl", "x", encoding="utf-8")
        self.segments, self.segment, self.seg_frames, self.seg_bytes = [], None, 0, 0
        self.counts = {s: 0 for s in STATUSES}
        self.first = self.last = None
        self.last_seq = None

    def _roll(self):
        if self.segment is not None:
            self._close_segment()
        name = "segment-%05d.gws" % len(self.segments)
        self.segment = open(self.dir / name, "xb")
        self.segment.write(SEGMENT_HEADER.pack(SEGMENT_MAGIC, FORMAT_VERSION, SEGMENT_HEADER.size, self.id_hash, len(self.segments)))
        self.segments.append({"name": name, "frames": 0})
        self.seg_frames, self.seg_bytes = 0, SEGMENT_HEADER.size

    def _close_segment(self):
        self.segment.flush()
        os.fsync(self.segment.fileno())
        self.segment.close()
        self.segments[-1].update(frames=self.seg_frames, bytes=self.seg_bytes)
        self.segment = None

    def _row(self, row):
        self.index.write(json.dumps(row, allow_nan=False, separators=(",", ":"), sort_keys=True) + "\n")

    def _seq_check(self, seq):
        if self.last_seq is not None and seq <= self.last_seq:
            raise FormatError("seq must increase: %d after %d" % (seq, self.last_seq))
        self.last_seq = seq

    def write(self, seq, raw, sensor_stamp_ns, sim_ns, receipt_wall_ns, accepted=True, processed=None, extra=None, enc=None):
        """Encode (unless `enc` is given, already encoded with this stream's codec) and store one frame."""
        enc = C.encode(self.codec, raw, self.width) if enc is None else enc
        return self.write_encoded(seq, enc, len(raw), sha256(raw), sensor_stamp_ns, sim_ns, receipt_wall_ns, accepted,
                                  processed, extra)

    def write_encoded(self, seq, enc, raw_len, raw_sha, sensor_stamp_ns, sim_ns, receipt_wall_ns, accepted=True,
                      processed=None, extra=None):
        """Store a frame already encoded with this stream's codec (the pipeline's encoders produce these)."""
        self._seq_check(seq)
        if self.segment is None or self.seg_frames >= self.limits[0] or self.seg_bytes + FRAME_HEADER.size + len(enc) > self.limits[1]:
            self._roll()
        flags = (FLAG_ACCEPTED if accepted else 0) | (FLAG_PROCESSED if processed else 0)
        crc = zlib.crc32(enc) & 0xFFFFFFFF
        offset = self.seg_bytes
        self.segment.write(FRAME_HEADER.pack(FRAME_MAGIC, FORMAT_VERSION, flags, seq, sensor_stamp_ns,
                                             NO_SIM if sim_ns is None else sim_ns, C.CODEC_IDS[self.codec], 0, raw_len, len(enc),
                                             crc, bytes.fromhex(raw_sha)[:16]))
        self.segment.write(enc)
        self.seg_frames += 1
        self.seg_bytes += FRAME_HEADER.size + len(enc)
        row = {"seq": seq, "sensor_stamp_ns": sensor_stamp_ns, "sim_ns": sim_ns, "receipt_wall_ns": receipt_wall_ns,
               "status": "stored", "drop_reason": None, "segment": self.segments[-1]["name"], "offset": offset,
               "enc_len": len(enc), "enc_crc32": crc, "raw_len": raw_len, "raw_sha256": raw_sha, "codec": self.codec,
               "accepted": bool(accepted), "processed": processed}
        if extra:
            row["extra"] = extra
        self._row(row)
        self._count("stored", seq, sensor_stamp_ns)
        return row

    def account(self, seq, status, raw_sha256=None, raw_len=None, sensor_stamp_ns=None, sim_ns=None, receipt_wall_ns=None,
                reason=None):
        """Index a received frame that is not stored (dropped, or outside the profile's windows)."""
        if status not in ("dropped", "not_stored_by_profile"):
            raise FormatError("account() is for frames that are not stored")
        self._seq_check(seq)
        self._row({"seq": seq, "sensor_stamp_ns": sensor_stamp_ns, "sim_ns": sim_ns, "receipt_wall_ns": receipt_wall_ns,
                   "status": status, "drop_reason": reason, "segment": None, "offset": None, "enc_len": None,
                   "enc_crc32": None, "raw_len": raw_len, "raw_sha256": raw_sha256, "codec": None})
        self._count(status, seq, sensor_stamp_ns)

    def _count(self, status, seq, stamp):
        self.counts[status] += 1
        self.first = self.first or (seq, stamp)
        self.last = (seq, stamp)

    def sync(self):
        """Flush and fsync the open segment and the index (the pipeline calls this every few seconds)."""
        self.index.flush()
        os.fsync(self.index.fileno())
        if self.segment is not None:
            self.segment.flush()
            os.fsync(self.segment.fileno())

    def close(self, extra=None, complete=True, error=None):
        if self.segment is not None:
            self._close_segment()
        self.index.flush()
        os.fsync(self.index.fileno())
        self.index.close()
        for s in self.segments:
            s["sha256"] = file_sha(self.dir / s["name"])
        closed = {"contract": CLOSED_CONTRACT, "frames_received": sum(self.counts.values()), "counts": self.counts,
                  "segments": self.segments, "index_sha256": file_sha(self.dir / "index.jsonl"),
                  "first_seq": self.first[0] if self.first else None, "last_seq": self.last[0] if self.last else None,
                  "first_stamp_ns": self.first[1] if self.first else None, "last_stamp_ns": self.last[1] if self.last else None,
                  "zlib_version": zlib.ZLIB_RUNTIME_VERSION, "complete": bool(complete) and error is None, "error": error,
                  "extra": extra or {}}
        _fsync_write(self.dir / "closed.json", json.dumps(closed, indent=1, sort_keys=True) + "\n")
        return closed


def read_stream(directory, decode=True):
    """Verify a stream and yield (index row, raw bytes or None) per received frame, in order."""
    d = Path(directory)
    try:
        header = json.loads((d / "stream.json").read_text())
        closed = json.loads((d / "closed.json").read_text())
        rows = [json.loads(l) for l in (d / "index.jsonl").read_text().splitlines() if l.strip()]
    except (OSError, ValueError) as exc:
        raise FormatError("unreadable stream files: %s" % exc)
    if header.get("contract") != CONTRACT or header.get("format_version") != FORMAT_VERSION:
        raise FormatError("not a %s v%d stream" % (CONTRACT, FORMAT_VERSION))
    if closed.get("contract") != CLOSED_CONTRACT or closed.get("complete") is not True:
        raise FormatError("missing or incomplete close marker")
    if file_sha(d / "index.jsonl") != closed.get("index_sha256"):
        raise FormatError("index SHA-256 differs from the close marker")
    codec, width = header["codec"], int(header["shape"][-1])
    id_hash = hashlib.sha256(header["stream_id"].encode()).digest()[:16]
    segs = {s["name"]: s for s in closed.get("segments") or []}
    if sorted(segs) != sorted(p.name for p in d.glob("segment-*.gws")):
        raise FormatError("segment files differ from the close marker")
    counts = {s: 0 for s in STATUSES}
    last_seq, handles, cursor, per_segment = None, {}, {}, {}
    try:
        for name, s in segs.items():
            if file_sha(d / name) != s.get("sha256"):
                raise FormatError("segment SHA-256 differs: %s" % name)
            h = open(d / name, "rb")
            handles[name] = h
            magic, version, hlen, sid, number = SEGMENT_HEADER.unpack(h.read(SEGMENT_HEADER.size))
            if magic != SEGMENT_MAGIC or version != FORMAT_VERSION or hlen != SEGMENT_HEADER.size or sid != id_hash:
                raise FormatError("bad segment header: %s" % name)
            cursor[name] = SEGMENT_HEADER.size
        for row in rows:
            seq, status = row.get("seq"), row.get("status")
            if status not in STATUSES:
                raise FormatError("bad status at seq %s" % seq)
            if last_seq is not None and not (isinstance(seq, int) and seq > last_seq):
                raise FormatError("seq not strictly increasing at %s" % seq)
            last_seq = seq
            counts[status] += 1
            if status != "stored":
                yield row, None
                continue
            name = row.get("segment")
            if name not in handles or row.get("offset") != cursor[name]:
                raise FormatError("index row does not follow its segment at seq %s" % seq)
            h = handles[name]
            hdr = h.read(FRAME_HEADER.size)
            if len(hdr) != FRAME_HEADER.size:
                raise FormatError("truncated frame header at seq %s" % seq)
            magic, version, flags, fseq, stamp, sim, cid, _r, raw_len, enc_len, crc, prefix = FRAME_HEADER.unpack(hdr)
            if (magic != FRAME_MAGIC or version != FORMAT_VERSION or fseq != seq or stamp != row["sensor_stamp_ns"]
                    or sim != (NO_SIM if row["sim_ns"] is None else row["sim_ns"])
                    or cid != C.CODEC_IDS.get(row["codec"]) or row["codec"] != codec
                    or raw_len != row["raw_len"] or enc_len != row["enc_len"] or crc != row["enc_crc32"]
                    or prefix != bytes.fromhex(row["raw_sha256"])[:16] or bool(flags & FLAG_ACCEPTED) != row["accepted"]):
                raise FormatError("frame header differs from the index at seq %s" % seq)
            enc = h.read(enc_len)
            if len(enc) != enc_len or (zlib.crc32(enc) & 0xFFFFFFFF) != crc:
                raise FormatError("payload CRC or length mismatch at seq %s" % seq)
            cursor[name] += FRAME_HEADER.size + enc_len
            per_segment[name] = per_segment.get(name, 0) + 1
            raw = None
            if decode:
                try:
                    raw = C.decode(codec, enc, raw_len, width)
                except C.CodecError as exc:
                    raise FormatError("decode failed at seq %s: %s" % (seq, exc))
                if sha256(raw) != row["raw_sha256"]:
                    raise FormatError("raw SHA-256 mismatch at seq %s" % seq)
            yield row, raw
        for name, h in handles.items():
            if h.read(1) != b"" or cursor[name] != segs[name].get("bytes") or per_segment.get(name, 0) != segs[name].get("frames"):
                raise FormatError("unindexed or trailing bytes in %s" % name)
        if counts != closed.get("counts") or sum(counts.values()) != closed.get("frames_received"):
            raise FormatError("accounting differs from the close marker")
    finally:
        for h in handles.values():
            h.close()


def stream_header(directory):
    return json.loads((Path(directory) / "stream.json").read_text())
