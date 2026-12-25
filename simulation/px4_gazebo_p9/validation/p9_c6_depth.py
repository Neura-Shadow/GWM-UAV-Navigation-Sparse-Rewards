"""P9-C6 depth sampler: per frame, the nearest optical depth in each of 16 column bins of the rows above the horizon.

A passive Gazebo-transport subscriber. No pixel is stored: the evaluator only needs to know whether the depth camera sees
a moving obstacle where it should be.

Run: p9_c6_depth.py RUN TOPIC
"""
import json
import os
from pathlib import Path
import signal
import sys
import threading

import numpy as np

BINS, ROWS = 16, (160, 235)  # above the horizon: the parked vehicle sees the ground 2.7 m ahead in the rows below


def main(argv):
    run, topic = Path(argv[0]), argv[1]
    if os.environ.get("GZ_PARTITION") != run.name:
        raise ValueError("c6_depth_partition_identity")
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    (run / "p9").mkdir(exist_ok=True)
    out = (run / "p9/depth-bins.jsonl").open("x", buffering=1)
    stopping, state = threading.Event(), {"error": None, "frames": 0}

    def image(msg):
        if stopping.is_set():
            return
        try:
            d = np.frombuffer(msg.data, dtype="<f4").reshape(msg.height, msg.width)[ROWS[0]:ROWS[1]]
            near = np.where(np.isfinite(d), d, np.inf).reshape(d.shape[0], BINS, -1).min(axis=(0, 2))
            state["frames"] += 1
            out.write(json.dumps({"stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec, "width": msg.width,
                                  "near_m": [None if not np.isfinite(v) else round(float(v), 4) for v in near]}) + "\n")
        except Exception as exc:
            state["error"] = state["error"] or type(exc).__name__ + ":" + str(exc)

    node = Node()
    if not node.subscribe(Image, topic, image):
        state["error"] = "subscription_failed"
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stopping.set())
    stopping.wait()
    node.unsubscribe(topic)
    out.flush()
    os.fsync(out.fileno())
    out.close()
    (run / "p9/depth-bins-closed.json").write_text(json.dumps(state) + "\n")
    return 0 if state["error"] is None else 3


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
