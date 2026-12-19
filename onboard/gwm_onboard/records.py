"""Records that never delay control (M1 §8).

`LineRecorder.put` encodes a record and appends it to memory. A separate thread writes the files. The buffer holds a
whole mission, so a blocked disk loses nothing. If writing fails for good, the flight goes on and the record is marked
incomplete. `FrameRecorder` keeps the depth and lidar frames that perception used, with Evidence Recorder V2.
"""
from collections import deque
import json
import os
from pathlib import Path
import threading
import time

import numpy as np

import recorder as recorder_v2


def encode(record):
    return json.dumps(record, sort_keys=True, allow_nan=False)


class LineRecorder:
    def __init__(self, directory, streams, capacity, fsync_interval_s=2.0, before_write=None, name="records"):
        self.directory, self.capacity, self.interval, self.before_write = Path(directory), capacity, fsync_interval_s, before_write
        self.directory.mkdir(parents=True, exist_ok=True)
        self.name = name
        self.files = {s: (self.directory / (s + ".jsonl")).open("x", encoding="utf-8", newline="\n") for s in streams}
        self.put_count, self.written = {s: 0 for s in streams}, {s: 0 for s in streams}
        self.dropped = self.high_water = 0
        self.max_put_s = self.max_write_s = 0.0
        self.error = self.closed = None
        self.queue, self.wake, self.stopping = deque(), threading.Event(), False
        self.thread = threading.Thread(target=self._run, name=name, daemon=True)
        self.thread.start()

    def put(self, stream, record):
        """Never blocks and never touches a file. Returns False if the record was lost."""
        entry = time.perf_counter()
        line = record if isinstance(record, str) else encode(record)
        self.put_count[stream] += 1
        fits = len(self.queue) < self.capacity and self.error is None and self.closed is None
        if fits:
            self.queue.append((stream, line))
            self.high_water = max(self.high_water, len(self.queue))
            self.wake.set()
        else:
            self.dropped += 1
        self.max_put_s = max(self.max_put_s, time.perf_counter() - entry)
        return fits

    def _run(self):
        last_sync = time.perf_counter()
        while True:
            self.wake.wait(0.1)
            self.wake.clear()
            stopping = self.stopping  # read before the queue: nothing is put after it is set
            entry = time.perf_counter()
            try:
                if self.before_write and self.queue:
                    self.before_write()
                while self.queue:
                    stream, line = self.queue[0]
                    self.files[stream].write(line + "\n")
                    self.written[stream] += 1
                    self.queue.popleft()
                if stopping or entry - last_sync >= self.interval:
                    for f in self.files.values():
                        f.flush()
                        os.fsync(f.fileno())
                    last_sync = entry
            except (OSError, ValueError) as exc:
                self.error = "%s:%s" % (type(exc).__name__, exc)
                self.dropped += len(self.queue)
                self.queue.clear()
                return
            self.max_write_s = max(self.max_write_s, time.perf_counter() - entry)
            if stopping and not self.queue:
                return

    def close(self, timeout_s=60.0):
        if self.closed is None:
            self.stopping = True
            self.wake.set()
            self.thread.join(timeout_s)
            if self.thread.is_alive():
                self.error = self.error or "writer_did_not_finish"
            for f in self.files.values():
                try:
                    f.close()
                except (OSError, ValueError) as exc:
                    self.error = self.error or "%s:%s" % (type(exc).__name__, exc)
            self.closed = {"put": self.put_count, "written": self.written, "dropped": self.dropped, "error": self.error,
                           "complete": self.error is None and self.dropped == 0 and self.put_count == self.written,
                           "buffer_records": self.capacity, "buffer_high_water": self.high_water,
                           "put_max_s": self.max_put_s, "write_max_s": self.max_write_s}
            try:
                (self.directory / (self.name + "-closed.json")).write_text(json.dumps(self.closed, indent=1) + "\n")
            except OSError:
                pass  # the caller also has the summary
        return self.closed


class _Stalling:
    """The recorder's file writer with `before` called first. Only for the storage-stall test."""

    def __init__(self, writer, before):
        self._writer, self._before = writer, before

    def __getattr__(self, name):
        value = getattr(self._writer, name)
        if name not in ("write_encoded", "account", "sync"):
            return value

        def call(*args, **kwargs):
            self._before()
            return value(*args, **kwargs)
        return call


class FrameRecorder:
    """The depth images and lidar scans that went into a map, lossless, with sequence numbers and stamps."""

    def __init__(self, directory, run_id, sensors, beams, buffer_s=3.0, fsync_interval_s=2.0, before_write=None):
        rate = sensors["processing_hz"]
        self.streams = {
            "depth": recorder_v2.Recorder(Path(directory) / "depth-stream", "onboard-depth-" + run_id, "depth32f",
                                          (sensors["height"], sensors["width"]), rate, codec="hds-zlib1",
                                          queue_seconds=buffer_s, fsync_interval_s=fsync_interval_s),
            "lidar": recorder_v2.Recorder(Path(directory) / "lidar-stream", "onboard-lidar-" + run_id, "lidar32f",
                                          (1, beams), rate, codec="hds-zlib1", queue_seconds=buffer_s,
                                          fsync_interval_s=fsync_interval_s)}
        if before_write:
            for stream in self.streams.values():
                stream.writer = _Stalling(stream.writer, before_write)
        self.count = {k: 0 for k in self.streams}

    def submit(self, stream, array, stamp_ns, extra=None):
        self.count[stream] += 1
        raw = memoryview(np.ascontiguousarray(array, dtype="<f4")).cast("B")
        return self.streams[stream].submit(self.count[stream], raw, stamp_ns, sim_ns=stamp_ns, extra=extra)

    def close(self, timeout_s=60.0):
        return {k: s.close(timeout_s) for k, s in self.streams.items()}


def stall_once(after_s, duration_s, clock=time.monotonic):
    """A `before_write` that blocks once, like a disk that stops answering."""
    start, state = clock(), {"done": False}
    lock = threading.Lock()

    def before():
        with lock:  # every writer waits, as they did when WSL's disk blocked
            if not state["done"] and clock() - start >= after_s:
                state["done"] = True
                time.sleep(duration_s)
    before.state = state
    return before
