"""Evidence Recorder V2: lossless frame codecs (spec `docs/v3_sim_evidence_recorder_v2_spec.md` §1.2).

Each codec maps raw frame bytes to encoded bytes and back, **byte for byte**: every bit pattern survives, including
NaN payloads, ±inf, -0.0 and denormals, because the transforms work on the uint32 bit patterns, never on float values.

| id | encode |
|---|---|
| `raw` | identity |
| `zlib1` | zlib level 1, exactly as the V1 recorder stores a frame |
| `hds-zlib1` | uint32 bit patterns → row-wise difference mod 2**32 → 4 byte planes (shuffle) → zlib level 1 |

`hds-zlib1` needs 4-byte elements and a row length (`width`); a payload whose size is not `rows * width * 4` is
refused. Only Python's zlib and numpy are used, so the same code runs on x86-64 and ARM64.
"""
import zlib

import numpy as np

CODECS = ("raw", "zlib1", "hds-zlib1")
CODEC_IDS = {"raw": 0, "zlib1": 1, "hds-zlib1": 2}
ZLIB_LEVEL = 1


class CodecError(ValueError):
    """A payload cannot be encoded or decoded by the named codec."""


def _rows(raw_len, width):
    if width <= 0 or raw_len % (4 * width):
        raise CodecError("hds-zlib1 needs rows of %s 4-byte elements; got %d bytes" % (width, raw_len))
    return raw_len // (4 * width)


def _hds_encode(raw, width):
    rows = _rows(len(raw), width)
    a = np.frombuffer(raw, dtype="<u4").reshape(rows, width)
    d = np.empty_like(a)
    d[:, 0] = a[:, 0]
    np.subtract(a[:, 1:], a[:, :-1], out=d[:, 1:])  # uint32 arithmetic wraps mod 2**32
    planes = np.ascontiguousarray(d.view(np.uint8).reshape(-1, 4).T)  # byte plane k holds byte k of every element
    return zlib.compress(planes.tobytes(), ZLIB_LEVEL)


def _hds_decode(enc, raw_len, width):
    rows = _rows(raw_len, width)
    planes = np.frombuffer(zlib.decompress(enc), dtype=np.uint8)
    if planes.size != raw_len:
        raise CodecError("hds-zlib1 payload inflates to %d bytes, expected %d" % (planes.size, raw_len))
    d = np.ascontiguousarray(planes.reshape(4, -1).T).view("<u4").reshape(rows, width)
    return np.cumsum(d, axis=1, dtype=np.uint32).astype("<u4", copy=False).tobytes()


def encode(codec, raw, width=None):
    raw = bytes(raw)
    if codec == "raw":
        return raw
    if codec == "zlib1":
        return zlib.compress(raw, ZLIB_LEVEL)
    if codec == "hds-zlib1":
        return _hds_encode(raw, int(width or 0))
    raise CodecError("unknown codec %r" % codec)


def decode(codec, enc, raw_len, width=None):
    if codec == "raw":
        out = bytes(enc)
    elif codec == "zlib1":
        try:
            out = zlib.decompress(enc)
        except zlib.error as exc:
            raise CodecError("zlib1 payload: %s" % exc)
    elif codec == "hds-zlib1":
        try:
            out = _hds_decode(enc, raw_len, int(width or 0))
        except zlib.error as exc:
            raise CodecError("hds-zlib1 payload: %s" % exc)
    else:
        raise CodecError("unknown codec %r" % codec)
    if len(out) != raw_len:
        raise CodecError("decoded %d bytes, expected %d" % (len(out), raw_len))
    return out
