"""Evaluator-only Gazebo ground truth for P9 (contract B4, H2, H9). Never read by the vehicle.

It records, from **one** Gazebo pose message per row, the vehicle and every obstacle, so H2's clearance is
time-synchronised by construction (`p9/truth_poses.jsonl`, at least every 0.05 s of simulation time). It also
records every contact message of the given contact topics (`p9/contacts.jsonl`), then a close record. It subscribes
only to Gazebo transport topics, publishes nothing, and imports nothing of the P9 stack. The ledger class is the
frozen P4 one (read-only).

Run: p9_truth_observer.py RUN WORLD VEHICLE --obstacle NAME ... [--contact TOPIC ...] [--pose-topic dynamic_pose|pose]
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "simulation/px4_gazebo_p4/validation"))
from p4_truth_observer import Ledger  # noqa: E402  (frozen P4, read-only)

GATES = ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_ALLOW_P9_RUNTIME")
MIN_POSE_INTERVAL_NS = 20_000_000


def pose_row(stamp_ns, poses, names):
    found = {p.name: {"position": [p.position.x, p.position.y, p.position.z],
                      "q_wxyz": [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z]}
             for p in poses if p.name in names}
    return {"stamp_ns": stamp_ns, "receipt_monotonic_ns": time.monotonic_ns(), "poses": found} if found else None


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("world")
    parser.add_argument("vehicle")
    parser.add_argument("--obstacle", action="append", default=[])
    parser.add_argument("--contact", action="append", default=[])
    parser.add_argument("--pose-topic", choices=("dynamic_pose", "pose"), default="dynamic_pose")
    args = parser.parse_args(argv)
    missing = [k for k in GATES if os.environ.get(k) != "1"]
    if missing or os.environ.get("GWM_P9_OWNED_NAMESPACE") != "1" or os.getpid() == 1:
        raise ValueError("Use the owned P9 namespace launcher with explicit gates")
    if os.environ.get("GZ_PARTITION") != args.run.name:
        raise ValueError("truth_observer_partition_identity")
    for value in (args.world, args.vehicle, *args.obstacle):
        if not re.fullmatch(r"[A-Za-z0-9_]+", value):
            raise ValueError("truth_observer_identity")
    from gz.msgs10.contacts_pb2 import Contacts
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    folder = args.run / "p9"
    folder.mkdir(exist_ok=True)
    poses, contacts = Ledger(folder / "truth_poses.jsonl"), Ledger(folder / "contacts.jsonl")
    names = {args.vehicle, *args.obstacle}
    stopping = threading.Event()
    state = {"error": None, "last_pose_ns": None, "max_pose_gap_ns": 0, "incomplete_rows": 0}

    def fail(exc):
        state["error"] = state["error"] or type(exc).__name__ + ":" + str(exc)
        stopping.set()

    def on_poses(msg):
        if stopping.is_set():
            return
        try:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec
            last = state["last_pose_ns"]
            if last is not None and stamp - last < MIN_POSE_INTERVAL_NS:
                return
            row = pose_row(stamp, msg.pose, names)
            if row is not None:
                if set(row["poses"]) != names:
                    state["incomplete_rows"] += 1
                if last is not None:
                    state["max_pose_gap_ns"] = max(state["max_pose_gap_ns"], stamp - last)
                state["last_pose_ns"] = stamp
                poses.write(row)
        except Exception as exc:
            fail(exc)

    def contact_receiver(topic):
        def receive(msg):
            if stopping.is_set():
                return
            try:
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec
                pairs = [[c.collision1.name, c.collision2.name, len(c.position)] for c in msg.contact]
                contacts.write({"stamp_ns": stamp, "topic": topic, "receipt_monotonic_ns": time.monotonic_ns(),
                                "contacts": pairs})
            except Exception as exc:
                fail(exc)
        return receive

    node = Node()
    topics = {"poses": "/world/%s/%s/info" % (args.world, args.pose_topic)}
    subscribed = {"poses": bool(node.subscribe(Pose_V, topics["poses"], on_poses))}
    for topic in args.contact:
        topics["contact:" + topic] = topic
        subscribed["contact:" + topic] = bool(node.subscribe(Contacts, topic, contact_receiver(topic)))
    if not all(subscribed.values()):
        fail(ValueError("subscription_failed:" + ",".join(k for k, v in subscribed.items() if not v)))
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    started = time.monotonic()
    while not stopping.wait(0.1):
        pass
    unsubscribed = {}
    for key, topic in topics.items():
        try:
            unsubscribed[key] = bool(node.unsubscribe(topic))
        except Exception:
            unsubscribed[key] = False
    for ledger in (poses, contacts):
        ledger.close()
    closed = {"contract": "p9-truth-observer-v1", "subscribed": subscribed, "unsubscribed": unsubscribed,
              "error": state["error"], "pose_rows": poses.count, "contact_rows": contacts.count,
              "incomplete_rows": state["incomplete_rows"], "max_pose_gap_s": state["max_pose_gap_ns"] / 1e9,
              "wall_duration_s": time.monotonic() - started, "vehicle": args.vehicle, "obstacles": args.obstacle,
              "pose_topic": topics["poses"]}
    (folder / "truth-closed.json").write_text(json.dumps(closed, indent=2, allow_nan=False) + "\n")
    return 0 if closed["error"] is None else 3


if __name__ == "__main__":
    raise SystemExit(main())
