"""Evidence Recorder V2: the asynchronous recording pipeline (spec §1.3, §1.4), step R2-2.

`sensor callback → submit() → [raw queue] → encoder worker(s) → [encoded queue] → writer → gws_format.StreamWriter`

* **`submit()` never blocks and never encodes.** It enqueues a reference to the frame bytes with its stamps. When the
  raw queue is full (by frames or by bytes) the frame is **not stored, but accounted**: the writer indexes it as
  `dropped` (`queue_full`) with its `raw_sha256`, in its place in the sequence. A drop is never silent.
* **Encoders** hash and encode (numpy and zlib release the GIL). With several workers, the writer restores the
  submission order.
* **The writer** emits every index row in submission order, fsyncs every `fsync_interval_s` and at segment close, and
  writes the close marker last. An error anywhere makes the close marker `complete: false` with the error.
* **Profiles:** FULL_VALIDATION and SELECTIVE_RETENTION store every frame. OPERATIONAL_MONITORING passes encoded frames
  through a delay line of `pre_s` seconds. A frame leaving the line is stored if it is a key frame (the first of each
  1/`key_frame_hz` slot of the sensor clock) or lies in a trigger window [t − pre_s, t + post_s]; otherwise it is
  indexed as `not_stored_by_profile` with its `raw_sha256`. So a trigger keeps the `pre_s` seconds before it.
* **`health()`** reports queue occupancy and high-water marks, drops, encode and end-to-end latency, writer lag and
  fsync latency, and the encoder and writer threads' CPU time.
"""
from collections import deque
import hashlib
import heapq
import queue
import threading
import time

import gws_codecs as C
import gws_format as F

PROFILES = ("FULL_VALIDATION", "SELECTIVE_RETENTION", "OPERATIONAL_MONITORING")
_STOP = object()


def _pct(values, p):
    if not values:
        return None
    v = sorted(values)
    return v[min(len(v) - 1, int(round(p / 100.0 * (len(v) - 1))))]


class Recorder:
    def __init__(self, directory, stream_id, stream_type, shape, rate_hz, profile="FULL_VALIDATION", codec="hds-zlib1",
                 queue_seconds=3.0, max_queue_bytes=None, encoder_workers=1, fsync_interval_s=2.0, key_frame_hz=1.0,
                 pre_s=3.0, post_s=3.0, producer=None, source=None, segment_max_frames=1024, segment_max_bytes=64 << 20,
                 clock=time.perf_counter):
        if profile not in PROFILES:
            raise ValueError("unknown profile %r" % profile)
        self.profile, self.codec, self.width = profile, codec, int(shape[-1])
        self.clock = clock
        self.writer = F.StreamWriter(directory, stream_id, stream_type, shape, codec=codec, profile=profile,
                                     producer=producer, source=source, segment_max_frames=segment_max_frames,
                                     segment_max_bytes=segment_max_bytes)
        frame_bytes = 4 * int(shape[0]) * int(shape[-1])
        self.max_frames = max(1, int(round(queue_seconds * rate_hz)))
        self.max_bytes = int(max_queue_bytes or self.max_frames * frame_bytes)
        self.raw_q, self.enc_q = queue.Queue(), queue.Queue(maxsize=self.max_frames)
        self.lock = threading.Lock()
        self.raw_frames = self.raw_bytes = 0
        self.n = 0
        self.closed = None
        self.error = None
        self.fsync_interval_s = fsync_interval_s
        self.key_ns = int(1e9 / key_frame_hz) if key_frame_hz else None
        self.pre_ns, self.post_ns = int(pre_s * 1e9), int(post_s * 1e9)
        self.windows, self.last_stamp = [], None
        self.dropped = deque()
        self.stats = {"submitted": 0, "dropped": 0, "stored": 0, "not_stored_by_profile": 0, "raw_q_high_frames": 0,
                      "raw_q_high_bytes": 0, "enc_q_high": 0, "submit_s_max": 0.0, "encode_s": [], "e2e_s": [],
                      "fsync_s": [], "encoder_cpu_s": 0.0, "writer_cpu_s": 0.0, "stored_payload_bytes": 0}
        self.encoders = [threading.Thread(target=self._encode_loop, name="gws-encoder-%d" % i, daemon=True)
                         for i in range(int(encoder_workers))]
        self.writer_thread = threading.Thread(target=self._write_loop, name="gws-writer", daemon=True)
        for t in self.encoders + [self.writer_thread]:
            t.start()

    # ---- the callback side ------------------------------------------------------------------------------------
    def submit(self, seq, raw, sensor_stamp_ns, sim_ns=None, receipt_wall_ns=None, accepted=True, extra=None):
        """Non-blocking. Returns True if queued for storage, False if accounted as dropped."""
        t0 = self.clock()
        if self.closed is not None:
            raise RuntimeError("recorder closed")
        item = {"n": None, "seq": seq, "raw": raw, "stamp": sensor_stamp_ns, "sim": sim_ns, "wall": receipt_wall_ns,
                "accepted": accepted, "extra": extra, "t": t0}
        with self.lock:
            item["n"] = self.n
            self.n += 1
            self.stats["submitted"] += 1
            self.last_stamp = sensor_stamp_ns
            fits = self.raw_frames < self.max_frames and self.raw_bytes + len(raw) <= self.max_bytes
            if fits:
                self.raw_frames += 1
                self.raw_bytes += len(raw)
                self.stats["raw_q_high_frames"] = max(self.stats["raw_q_high_frames"], self.raw_frames)
                self.stats["raw_q_high_bytes"] = max(self.stats["raw_q_high_bytes"], self.raw_bytes)
        if fits:
            self.raw_q.put_nowait(item)
        else:
            item.update(kind="drop", raw_sha=hashlib.sha256(raw).hexdigest(), raw_len=len(raw), raw=None)
            self.dropped.append(item)
        self.stats["submit_s_max"] = max(self.stats["submit_s_max"], self.clock() - t0)
        return fits

    def trigger(self, stamp_ns=None):
        """OPERATIONAL_MONITORING: keep [t - pre_s, t + post_s] of the sensor clock (t = the last submitted stamp)."""
        t = self.last_stamp if stamp_ns is None else stamp_ns
        if t is not None:
            with self.lock:
                self.windows.append((t - self.pre_ns, t + self.post_ns))

    # ---- encoders ----------------------------------------------------------------------------------------------
    def _encode_loop(self):
        try:
            while True:
                item = self.raw_q.get()
                if item is _STOP:
                    break
                raw = item.pop("raw")
                t0 = self.clock()
                item["raw_sha"] = hashlib.sha256(raw).hexdigest()
                item["enc"] = C.encode(self.codec, raw, self.width)
                item["raw_len"] = len(raw)
                item["kind"] = "frame"
                self.stats["encode_s"].append(self.clock() - t0)
                with self.lock:
                    self.raw_frames -= 1
                    self.raw_bytes -= len(raw)
                del raw
                self.enc_q.put(item)  # bounded: a slow writer backs up into the raw queue, so submit() drops
                self.stats["enc_q_high"] = max(self.stats["enc_q_high"], self.enc_q.qsize())
        except BaseException as exc:
            self.error = self.error or "encoder:%s:%s" % (type(exc).__name__, exc)
        finally:
            self.stats["encoder_cpu_s"] += time.thread_time()

    # ---- the writer --------------------------------------------------------------------------------------------
    def _in_window(self, stamp):
        with self.lock:
            return any(a <= stamp <= b for a, b in self.windows)

    def _emit(self, item):
        if item["kind"] == "drop":
            self.writer.account(item["seq"], "dropped", raw_sha256=item["raw_sha"], raw_len=item["raw_len"],
                                sensor_stamp_ns=item["stamp"], sim_ns=item["sim"], receipt_wall_ns=item["wall"],
                                reason="queue_full")
            self.stats["dropped"] += 1
        elif item.get("store", True):
            self.writer.write_encoded(item["seq"], item["enc"], item["raw_len"], item["raw_sha"], item["stamp"], item["sim"],
                                      item["wall"], item["accepted"], None, item["extra"])
            self.stats["stored"] += 1
            self.stats["stored_payload_bytes"] += len(item["enc"])
            self.stats["e2e_s"].append(self.clock() - item["t"])
        else:
            self.writer.account(item["seq"], "not_stored_by_profile", raw_sha256=item["raw_sha"], raw_len=item["raw_len"],
                                sensor_stamp_ns=item["stamp"], sim_ns=item["sim"], receipt_wall_ns=item["wall"])
            self.stats["not_stored_by_profile"] += 1

    def _route(self, item, line, slot):
        """Store directly, or pass through the OPERATIONAL_MONITORING delay line."""
        if self.profile != "OPERATIONAL_MONITORING" or item["kind"] == "drop":
            if line:  # keep the order: a drop or frame never overtakes the delay line
                line.append(item)
                return slot
            self._emit(item)
            return slot
        if self.key_ns:
            this_slot = item["stamp"] // self.key_ns
            item["key"] = this_slot != slot
            slot = this_slot
        line.append(item)
        while line and line[-1]["stamp"] - line[0]["stamp"] > self.pre_ns:
            self._release(line.popleft())
        return slot

    def _release(self, item):
        if item["kind"] == "frame" and self.profile == "OPERATIONAL_MONITORING":
            item["store"] = bool(item.get("key")) or self._in_window(item["stamp"])
        self._emit(item)

    def _write_loop(self):
        heap, next_n, line, slot, last_sync, stopping = [], 0, deque(), None, self.clock(), False
        try:
            while True:
                try:
                    got = self.enc_q.get(timeout=0.05)
                    if got is _STOP:
                        stopping = True
                    else:
                        heapq.heappush(heap, (got["n"], id(got), got))
                except queue.Empty:
                    pass
                while self.dropped:
                    d = self.dropped.popleft()
                    heapq.heappush(heap, (d["n"], id(d), d))
                while heap and heap[0][0] == next_n:
                    slot = self._route(heapq.heappop(heap)[2], line, slot)
                    next_n += 1
                if self.clock() - last_sync >= self.fsync_interval_s:
                    t0 = self.clock()
                    self.writer.sync()
                    self.stats["fsync_s"].append(self.clock() - t0)
                    last_sync = self.clock()
                if stopping and not heap and not self.dropped and next_n >= self.n:
                    break
            while line:
                self._release(line.popleft())
        except BaseException as exc:
            self.error = self.error or "writer:%s:%s" % (type(exc).__name__, exc)
            while not stopping:  # keep draining so that no encoder blocks on the bounded queue; nothing more is written
                try:
                    stopping = self.enc_q.get(timeout=0.05) is _STOP
                except queue.Empty:
                    pass
        finally:
            self.stats["writer_cpu_s"] += time.thread_time()

    # ---- close and health --------------------------------------------------------------------------------------
    def close(self, timeout_s=60.0):
        if self.closed is not None:
            return self.closed
        self.closed = {"closing": True}
        for _ in self.encoders:
            self.raw_q.put(_STOP)
        for t in self.encoders:
            t.join(timeout_s)
        self.enc_q.put(_STOP)
        self.writer_thread.join(timeout_s)
        alive = [t.name for t in self.encoders + [self.writer_thread] if t.is_alive()]
        if alive:
            self.error = self.error or "threads did not finish: %s" % alive
        self.closed = self.writer.close(extra={"recorder": self.health()}, error=self.error)
        return self.closed

    def health(self):
        s = self.stats
        return {"profile": self.profile, "submitted": s["submitted"], "stored": s["stored"], "dropped": s["dropped"],
                "not_stored_by_profile": s["not_stored_by_profile"], "queue_frames_limit": self.max_frames,
                "queue_bytes_limit": self.max_bytes, "raw_q_frames": self.raw_frames, "raw_q_high_frames": s["raw_q_high_frames"],
                "raw_q_high_bytes": s["raw_q_high_bytes"], "enc_q_high": s["enc_q_high"],
                "writer_lag_frames": s["submitted"] - s["stored"] - s["dropped"] - s["not_stored_by_profile"],
                "encode_ms": {"p50": _ms(_pct(s["encode_s"], 50)), "p99": _ms(_pct(s["encode_s"], 99)),
                              "max": _ms(max(s["encode_s"], default=None))},
                "e2e_ms": {"p50": _ms(_pct(s["e2e_s"], 50)), "p99": _ms(_pct(s["e2e_s"], 99)), "max": _ms(max(s["e2e_s"], default=None))},
                "fsync_ms_max": _ms(max(s["fsync_s"], default=None)), "fsyncs": len(s["fsync_s"]),
                "submit_ms_max": _ms(s["submit_s_max"]), "encoder_cpu_s": s["encoder_cpu_s"], "writer_cpu_s": s["writer_cpu_s"],
                "stored_payload_bytes": s["stored_payload_bytes"], "error": self.error}


def _ms(x):
    return None if x is None else round(x * 1000.0, 3)
