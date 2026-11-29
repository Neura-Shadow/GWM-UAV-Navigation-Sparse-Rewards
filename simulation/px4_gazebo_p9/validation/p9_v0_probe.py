"""P9 V0 native probe: a passive Gazebo-transport subscriber for the clock, the vehicle pose, the depth headers and the
lidar scans.

It never publishes. Depth payloads are skipped with the frozen P3 wire parser (`p3_source_probe.decode_image`, used
read-only); no pixel is retained. Every lidar scan is ledgered (stamp, sequence, beam statistics, the sensor's world
pose) and its ranges go, as float32, to a Recorder V2 stream (FULL_VALIDATION, hds-zlib1) for the codec measurement.
Whether float32 is lossless for these ranges is measured per scan (`cast_inexact`), not assumed.
The vehicle's pose is the simulator's own truth (`/world/<world>/pose/info`, as the P3 probe recorded it), one row per
`pose_row_min_sim_s`; the evaluator places the lidar from it. The scan's own `world_pose` is ledgered for comparison only.

Run: p9_v0_probe.py RUN_DIR WORLD MODEL --plan PLAN --lidar-hz HZ   (HZ 0: no lidar; the topic must then be absent)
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

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "simulation/px4_gazebo/validation"), str(REPO / "tools/evidence_recorder")]
from p3_source_probe import Stream, decode_image  # noqa: E402  (frozen P3, read-only)
import recorder as R  # noqa: E402

STATIC_FIELDS = ("angle_min", "angle_max", "angle_step", "range_min", "range_max", "count", "vertical_count")


def header_value(header, key):
    for item in header.data:
        if item.key == key and item.value:
            return item.value[0]
    return None


def scan_row(msg, n, receipt_ns):
    """(ledger row, float32 little-endian range bytes) for one gz.msgs.LaserScan."""
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    f32 = ranges.astype("<f4")
    back = f32.astype(np.float64)
    inexact = int(np.count_nonzero(~((back == ranges) | (np.isnan(back) & np.isnan(ranges)))))
    finite = np.isfinite(ranges)
    seq = header_value(msg.header, "seq")
    p, q = msg.world_pose.position, msg.world_pose.orientation
    row = {"n": n, "stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec,
           "seq": int(seq) if seq is not None and re.fullmatch(r"[0-9]{1,20}", seq) else None,
           "frame_id": header_value(msg.header, "frame_id"), "receipt_monotonic_ns": receipt_ns,
           "count": int(msg.count), "ranges": int(ranges.size), "finite": int(finite.sum()),
           "min_finite": float(ranges[finite].min()) if finite.any() else None, "cast_inexact": inexact,
           "pose": {"position": [p.x, p.y, p.z], "q_wxyz": [q.w, q.x, q.y, q.z]}}
    return row, f32.tobytes()


def static_info(msg):
    return {k: getattr(msg, k) for k in STATIC_FIELDS}


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("world")
    parser.add_argument("model")
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--config", default=None)  # its lidar overrides (V0b: samples, angles) apply
    parser.add_argument("--lidar-hz", type=int, required=True)
    args = parser.parse_args(argv)
    if os.environ.get("GZ_PARTITION") != args.run.name:
        raise ValueError("probe_partition_identity")
    for value in (args.world, args.model):
        if not re.fullmatch(r"[A-Za-z0-9_]+", value):
            raise ValueError("probe_identity")
    plan = json.loads(args.plan.read_text())
    depth, rec = plan["depth"], plan["recorder"]
    lidar = dict(plan["lidar"], **(plan["configurations"][args.config].get("lidar", {}) if args.config else {}))
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node, SubscribeOptions

    folder = args.run / "source"
    folder.mkdir()
    stopping = threading.Event()
    state = {"error": None, "last_clock_wall": None, "last_pose_sim": None, "pose_missing": 0, "lidar_info": None,
             "lidar_info_changed": 0, "n": 0}
    streams = {"clock": Stream(folder / "clock.jsonl"), "pose": Stream(folder / "poses.jsonl"),
               "depth": Stream(folder / "depth-headers.jsonl")}
    costs = {"depth": 0, "lidar": 0}
    recorder = None
    if args.lidar_hz:
        streams["lidar"] = Stream(folder / "lidar-scans.jsonl")
        recorder = R.Recorder(args.run / "lidar-stream", "p9-v0-lidar-" + args.run.name, rec["lidar_stream_type"],
                              (1, int(lidar["samples"])), args.lidar_hz, profile=rec["profile"], codec=rec["codec"],
                              queue_seconds=rec["queue_seconds"],
                              producer={"name": "p9_v0_probe", "plan": plan["contract"]},
                              source={"gz_topic": lidar["gz_topic"], "model": args.model, "world": args.world})

    def fail(exc):
        state["error"] = state["error"] or (type(exc).__name__ + ":" + str(exc))
        stopping.set()

    def clock(msg):
        now = time.monotonic_ns()
        if state["last_clock_wall"] is not None and now - state["last_clock_wall"] < plan["timing"]["clock_row_min_wall_s"] * 1e9:
            return
        state["last_clock_wall"] = now
        try:
            streams["clock"].write({"sim_s": msg.sim.sec + msg.sim.nsec / 1e9, "receipt_monotonic_ns": now})
        except Exception as exc:
            fail(exc)

    def poses(msg):
        try:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nsec
            if state["last_pose_sim"] is not None and stamp - state["last_pose_sim"] < plan["timing"]["pose_row_min_sim_s"] * 1e9:
                return
            found = [p for p in msg.pose if p.name == args.model]
            if len(found) != 1:
                state["pose_missing"] += 1
                return
            state["last_pose_sim"] = stamp
            p = found[0]
            streams["pose"].write({"stamp_ns": stamp, "receipt_monotonic_ns": time.monotonic_ns(),
                                   "pose": {"position": [p.position.x, p.position.y, p.position.z],
                                            "q_wxyz": [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z]}})
        except Exception as exc:
            fail(exc)

    def depth_image(raw, _info):
        begin = time.monotonic_ns()
        try:
            row = decode_image(raw)
            if (row["width"], row["height"]) != (depth["width"], depth["height"]) or row["frame_id"] != depth["frame_id"]:
                raise ValueError("depth_identity")
            row.pop("header_hex")
            row["receipt_monotonic_ns"] = begin
            streams["depth"].write(row)
        except Exception as exc:
            fail(exc)
        finally:
            costs["depth"] = max(costs["depth"], time.monotonic_ns() - begin)

    def scan(msg):
        begin = time.monotonic_ns()
        try:
            info = static_info(msg)
            if state["lidar_info"] is None:
                state["lidar_info"] = info
                (folder / "lidar-info.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
            elif info != state["lidar_info"]:
                state["lidar_info_changed"] += 1
            state["n"] += 1
            row, raw = scan_row(msg, state["n"], begin)
            if row["ranges"] != int(lidar["samples"]):
                raise ValueError("lidar_sample_count:%d" % row["ranges"])
            row["recorded"] = recorder.submit(state["n"], raw, row["stamp_ns"], sim_ns=row["stamp_ns"],
                                              receipt_wall_ns=time.time_ns())
            streams["lidar"].write(row)
        except Exception as exc:
            fail(exc)
        finally:
            costs["lidar"] = max(costs["lidar"], time.monotonic_ns() - begin)

    node = Node()
    clock_topic = "/world/%s/clock" % args.world
    pose_topic = "/world/%s/pose/info" % args.world
    subscribed = {"clock": bool(node.subscribe(Clock, clock_topic, clock)),
                  "pose": bool(node.subscribe(Pose_V, pose_topic, poses)),
                  "depth": bool(node.subscribe_raw(depth["gz_topic"], depth_image, "gz.msgs.Image", SubscribeOptions()))}
    if args.lidar_hz:
        subscribed["lidar"] = bool(node.subscribe(LaserScan, lidar["gz_topic"], scan))
    if not all(subscribed.values()):
        fail(ValueError("subscription_failed:" + ",".join(k for k, v in subscribed.items() if not v)))
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    started = time.monotonic()
    stopping.wait()
    advertised = sorted(node.topic_list())
    for topic in [clock_topic, pose_topic, depth["gz_topic"]] + ([lidar["gz_topic"]] if args.lidar_hz else []):
        node.unsubscribe(topic)
    time.sleep(0.2)  # let in-flight transport callbacks return before closing the ledgers
    recorder_closed = recorder_health = None
    if recorder is not None:
        try:
            recorder_closed = recorder.close()
            recorder_health = recorder.health()
        except Exception as exc:
            fail(exc)
    for stream in streams.values():
        stream.close()
    closed = {"contract": "p9-v0-native-probe-v1", "run_id": args.run.name, "world": args.world, "model": args.model,
              "lidar_hz": args.lidar_hz, "subscribed": subscribed, "counts": {k: s.count for k, s in streams.items()},
              "lidar_info_changed": state["lidar_info_changed"], "pose_missing": state["pose_missing"],
              "lidar_topic_advertised": lidar["gz_topic"] in advertised, "advertised_topics": advertised[:200],
              "max_callback_ns": costs, "recorder_closed": recorder_closed, "recorder_health": recorder_health,
              "error": state["error"], "wall_s": time.monotonic() - started, "pixels_retained": False}
    with (folder / "probe-closed.json").open("x") as stream:
        stream.write(json.dumps(closed, indent=2, allow_nan=False, default=str) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    return 0 if state["error"] is None and state["lidar_info_changed"] == 0 else 4


if __name__ == "__main__":
    raise SystemExit(main())
