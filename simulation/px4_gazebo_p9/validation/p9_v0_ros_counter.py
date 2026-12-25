"""P9 V0 ROS receipt counter: what a ROS consumer of the bridge receives (stamps and receipt times only).

It subscribes with the SENSOR_DATA profile, as the P9 stack would, and keeps no payload. One ledger row per message:
the header stamp and the monotonic receipt time.

Run: p9_v0_ros_counter.py RUN_DIR --plan PLAN [--lidar]
"""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "simulation/px4_gazebo/validation"))
from p3_source_probe import Stream  # noqa: E402  (frozen P3, read-only)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--lidar", action="store_true")
    args = parser.parse_args(argv)
    plan = json.loads(args.plan.read_text())
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import Image, LaserScan

    folder = args.run / "ros"
    folder.mkdir()
    streams = {"depth": Stream(folder / "depth-receipts.jsonl")}
    if args.lidar:
        streams["lidar"] = Stream(folder / "lidar-receipts.jsonl")
    state = {"error": None}
    stopping = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    node = rclpy.create_node("p9_v0_ros_counter")
    qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=8, reliability=QoSReliabilityPolicy.BEST_EFFORT,
                     durability=QoSDurabilityPolicy.VOLATILE)

    def receiver(kind):
        def receive(msg):
            try:
                streams[kind].write({"stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                                     "receipt_monotonic_ns": time.monotonic_ns(), "frame_id": msg.header.frame_id})
            except Exception as exc:
                state["error"] = state["error"] or (type(exc).__name__ + ":" + str(exc))
                stopping.set()
        return receive

    node.create_subscription(Image, plan["depth"]["ros_topic"], receiver("depth"), qos)
    if args.lidar:
        node.create_subscription(LaserScan, plan["lidar"]["ros_topic"], receiver("lidar"), qos)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    started = time.monotonic()
    while not stopping.is_set():
        executor.spin_once(timeout_sec=0.1)
    executor.remove_node(node)
    node.destroy_node()
    rclpy.shutdown()
    for stream in streams.values():
        stream.close()
    closed = {"contract": "p9-v0-ros-counter-v1", "run_id": args.run.name, "lidar": args.lidar,
              "counts": {k: s.count for k, s in streams.items()}, "error": state["error"],
              "wall_s": time.monotonic() - started}
    with (folder / "counter-closed.json").open("x") as stream:
        stream.write(json.dumps(closed, indent=2, allow_nan=False) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    return 0 if state["error"] is None else 4


if __name__ == "__main__":
    raise SystemExit(main())
