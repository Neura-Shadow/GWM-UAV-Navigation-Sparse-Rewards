"""Record every depth image that the simulator makes (P10-M4A, scope amendment §4.3).

  depth_recorder.py RUN_DIR

It stands in place of P3's depth adapter, which must not run next to the onboard perception. It listens to Gazebo's own
topic, so it shows what was made, whatever the cable or the onboard side did with it. The images go to `depth-stream`
(Recorder V2, without loss). `sensors/health.jsonl` tells the runner that images arrive. It sends nothing.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "simulation/px4_gazebo/validation"), str(REPO / "tools/evidence_recorder")]
import p3_source_probe as probe  # noqa: E402  (frozen P3, unchanged)
import recorder as R  # noqa: E402

TOPIC, SHAPE, RATE_HZ, QUEUE_S, HEALTH_S = "/depth_camera", (480, 640), 30, 3.0, 1.0
IMAGE = {1: (2, False), 2: (0, False), 3: (0, False), 4: (0, False), 5: (2, False), 6: (0, False)}


def pixels(raw):
    """The image's bytes, 32-bit distances in metres."""
    return bytes(probe.fields(memoryview(raw), IMAGE, probe.MAX_IMAGE)[5][0])


class DepthRecorder:
    def __init__(self, run):
        self.run, self.count, self.error, self.stop, self.told = Path(run), 0, None, threading.Event(), 0.0
        (self.run / "sensors").mkdir(exist_ok=True)
        self.health = (self.run / "sensors/health.jsonl").open("x", buffering=1)
        self.recorder = R.Recorder(self.run / "depth-stream", "m4a-depth-" + self.run.name, "depth32f", SHAPE, RATE_HZ,
                                   queue_seconds=QUEUE_S, producer={"name": "m4a_depth_recorder"}, source={"gz_topic": TOPIC})

    def image(self, raw, _info=None):
        now = time.monotonic()
        try:
            row = probe.decode_image(raw)
            if (row["height"], row["width"]) != SHAPE or row["frame_id"] != "camera_link":
                raise ValueError("another_camera")
            self.count += 1
            self.recorder.submit(row["seq"], pixels(raw), row["stamp_ns"], sim_ns=row["stamp_ns"], receipt_wall_ns=time.time_ns())
            if now - self.told >= HEALTH_S:
                self.told = now
                self.health.write(json.dumps({"status": "fresh", "sim_s": row["stamp_ns"] / 1e9, "wall_s": now, "images": self.count}) + "\n")
        except Exception as exc:
            self.error = self.error or "%s:%s" % (type(exc).__name__, exc)
            self.stop.set()

    def close(self):
        closed = self.recorder.close()
        self.health.close()
        if closed["counts"]["dropped"] or closed["counts"]["stored"] != self.count:
            self.error = self.error or "images_not_stored"
        result = {"contract": "p10-m4a-depth-recorder-v1", "run_id": self.run.name, "gz_topic": TOPIC, "images": self.count,
                  "recorder_closed": closed, "error": self.error or closed["error"]}
        with (self.run / "sensors/depth-recorder-closed.json").open("x") as stream:
            stream.write(json.dumps(result, indent=1) + "\n")
        return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    args = parser.parse_args(argv)
    if os.environ.get("GWM_P3_OWNED_NAMESPACE") != "1" or os.environ.get("GZ_PARTITION") != args.run.name:
        raise SystemExit("the depth recorder is started by runner.py")
    from gz.transport13 import Node, SubscribeOptions
    recorder = DepthRecorder(args.run)
    for name in (signal.SIGINT, signal.SIGTERM):
        signal.signal(name, lambda *_: recorder.stop.set())
    node = Node()
    if not node.subscribe_raw(TOPIC, recorder.image, "gz.msgs.Image", SubscribeOptions()):
        recorder.error = "subscription_failed"
        recorder.stop.set()
    recorder.stop.wait()
    node.unsubscribe(TOPIC)
    time.sleep(0.2)  # an image that is just arriving
    return 0 if recorder.close()["error"] is None else 4


if __name__ == "__main__":
    raise SystemExit(main())
