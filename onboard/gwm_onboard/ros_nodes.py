"""The three processes as ROS 2 nodes. Thin shells: they convert messages and call the cores (M1 §2, §3)."""
import gc
import json
import os
from pathlib import Path
import signal
import threading
import time

import numpy as np

from gwm_px4_control.contracts import TOPICS, gates, topic_name
from gwm_px4_control.execution_timing import controller_transport_env

from .control import FIELDS, ControlCore
from .fast import FastProcessor
from .monitor import Board, graph_facts, loaded_libraries
from .perception import PerceptionCore
from .records import FrameRecorder, LineRecorder, stall_once

GRAPH_PERIOD_S, BOARD_PERIOD_S = 0.5, 1.0
PERCEPTION_FIELDS = {
    "vehicle_local_position": ("timestamp", "timestamp_sample", "x", "y", "z", "heading", "xy_valid", "z_valid",
                               "xy_reset_counter", "z_reset_counter", "heading_reset_counter", "ref_timestamp"),
    "vehicle_attitude": ("timestamp", "timestamp_sample", "q", "quat_reset_counter")}


def plain(message, names):
    out = {}
    for name in names:
        value = getattr(message, name)
        out[name] = value.tolist() if hasattr(value, "tolist") else value
    return out


def stamp_ns(header):
    return header.stamp.sec * 1000000000 + header.stamp.nanosec


class Process:
    """What the three processes share: the node, best-effort topics, /clock, the records and a clean stop."""

    def __init__(self, name, settings, records, streams, capacity):
        import px4_msgs.msg
        import rclpy
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        self.rclpy, self.px4, self.settings = rclpy, px4_msgs.msg, settings
        self.folder = Path(records) / name
        self.folder.mkdir(parents=True, exist_ok=False)
        stall = settings.recording["test_stall"]
        self.before_write = stall_once(**stall) if stall else None
        self.lines = LineRecorder(self.folder, streams, capacity, settings.recording["fsync_interval_s"], self.before_write)
        self.stop = threading.Event()
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, lambda *_: self.stop.set())
        self.node = rclpy.create_node("onboard_" + name, namespace="/gwm")
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.qos = lambda depth: QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, durability=DurabilityPolicy.VOLATILE,
                                            reliability=ReliabilityPolicy.BEST_EFFORT)
        self.topics = {}
        for key, (direction, cls) in TOPICS.items():
            version = getattr(getattr(self.px4, cls), "MESSAGE_VERSION", 0)
            self.topics[key] = topic_name(settings.p2["ros_prefix"], key, direction, version)

    def subscribe(self, cls, topic, callback, depth):
        return self.node.create_subscription(cls, topic, callback, self.qos(depth))

    def px4_class(self, key):
        return getattr(self.px4, TOPICS[key][1])

    def clock(self, callback):
        from rosgraph_msgs.msg import Clock
        self.subscribe(Clock, "/clock", lambda m: callback((m.clock.sec * 1000000000 + m.clock.nanosec) / 1e9), 50)

    def text_publisher(self, topic):
        from std_msgs.msg import String
        publisher = self.node.create_publisher(String, topic, self.qos(10))
        return lambda text: publisher.publish(String(data=text))

    def every(self, period_s, callback):
        return self.node.create_timer(period_s, callback, clock=self.steady)

    def facts(self):
        """What this process listens to and which program code it uses. Written at the start, because a killed process writes
        no result, and again at the end."""
        return {"pid": os.getpid(), "subscriptions": sorted({s.topic_name for s in self.node.subscriptions}),
                "libraries": loaded_libraries()}

    def run(self, finished=lambda: False):
        """Spin until told to stop. Returns the error, if one ended it."""
        (self.folder / "process.json").write_text(json.dumps(self.facts(), indent=1) + "\n")
        gc.collect()
        gc.freeze()  # everything loaded so far stays: the garbage collector need not scan it during the flight
        try:
            while self.rclpy.ok() and not self.stop.is_set() and not finished():
                self.rclpy.spin_once(self.node, timeout_sec=0.1)
        except Exception as exc:
            return "%s:%s" % (type(exc).__name__, exc)
        return None

    def finish(self, result, frames=None):
        """After the last message: close the records, then write the result. Control has ended by now."""
        result.update(self.facts())
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()
        result["records"] = self.lines.close()
        if frames:
            result["frames"] = {k: {n: v[n] for n in ("complete", "error", "counts", "frames_received")}
                                for k, v in frames.close().items()}
        result["records_complete"] = result["records"]["complete"] and all(
            f["complete"] and not f["counts"]["dropped"] for f in result.get("frames", {}).values())
        try:
            (self.folder / "result.json").write_text(json.dumps(result, indent=1, allow_nan=False) + "\n")
        except OSError as exc:
            result.update(records_complete=False, result_error=str(exc))
        return result


def perception(settings, records):
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    c = settings.sensors
    p = Process("perception", settings, records, ("local_map", "map_inputs"), 20000)
    run_id = Path(records).name
    frames = FrameRecorder(p.folder, run_id, c, int(settings.p9["contract"]["lidar"]["samples"]),
                           settings.recording["frame_buffer_s"], settings.recording["fsync_interval_s"],
                           p.before_write) if settings.recording["frames"] else None
    senders = {k: p.text_publisher(settings.topics[k]) for k in ("local_map", "health")}
    core = PerceptionCore(FastProcessor, settings, run_id, lambda key, text: senders[key](text), p.lines, frames)

    def info(m):
        roi = {k: getattr(m.roi, k) for k in ("x_offset", "y_offset", "height", "width", "do_rectify")}
        core.processor.on_camera_info({"width": m.width, "height": m.height, "distortion_model": m.distortion_model,
                                       "d": list(m.d), "k": list(m.k), "p": list(m.p), "r": list(m.r),
                                       "binning_x": m.binning_x, "binning_y": m.binning_y, "roi": roi},
                                      {"stamp_ns": stamp_ns(m.header), "frame_id": m.header.frame_id})

    def image(m):
        core.on_image({"width": m.width, "height": m.height, "encoding": m.encoding, "is_bigendian": m.is_bigendian,
                       "step": m.step, "data": memoryview(m.data).cast("B")}, stamp_ns(m.header), m.header.frame_id)

    def scan(m):
        core.processor.on_scan({"ranges": np.asarray(m.ranges, dtype=float), "angle_min": m.angle_min,
                                "angle_increment": m.angle_increment, "range_min": m.range_min, "range_max": m.range_max},
                               stamp_ns(m.header))

    p.clock(core.on_clock)
    p.subscribe(Image, settings.topics["image"], image, c["sensor_queue_depth"])
    p.subscribe(CameraInfo, settings.topics["camera_info"], info, c["sensor_queue_depth"])
    p.subscribe(LaserScan, settings.topics["scan"], scan, c["sensor_queue_depth"])
    for key, sink in (("vehicle_local_position", core.processor.on_position), ("vehicle_attitude", core.processor.on_attitude)):
        p.subscribe(p.px4_class(key), p.topics[key], lambda m, k=key, f=sink: f(plain(m, PERCEPTION_FIELDS[k])),
                    c["state_queue_depth"])
    p.every(c["poll_wall_s"], core.poll)
    error = p.run()
    result = p.finish({"process": "perception", "mode": settings.mode, "error": error, **core.result()}, frames)
    return 0 if error is None and result["records_complete"] else 1


def control(settings, records):
    from std_msgs.msg import String
    if settings.mode == "sitl":
        gates(os.environ, flight=settings.rehearse is None)
    transport = controller_transport_env(settings.timing)
    if {k: os.environ.get(k) for k in transport} != transport:
        raise ValueError("control needs P2's transport settings: " + ", ".join("%s=%s" % i for i in transport.items()))
    # 420 s at 20 Hz, with at most a decision, a step, a target and a few events each: 40,000 records
    p = Process("control", settings, records, ("decisions", "control_events", "control_steps"), 40000)
    publishers = {}

    def start():
        for key, (direction, _) in TOPICS.items():
            if direction == "in":
                publishers[key] = p.node.create_publisher(p.px4_class(key), p.topics[key], p.qos(50))

    def publish(key, fields):
        message = p.px4_class(key)()
        for name, value in fields.items():
            setattr(message, name, value)
        publishers[key].publish(message)

    core = ControlCore(settings, publish, p.lines.put, own_node=p.node.get_fully_qualified_name(), on_start=start)
    if core.started:  # a replay has no start gate, and its topics are not a PX4's
        start()
    p.clock(core.on_clock)
    for key, (direction, _) in TOPICS.items():
        if direction == "out":
            p.subscribe(p.px4_class(key), p.topics[key], lambda m, k=key: core.on_px4(k, plain(m, FIELDS[k])), 50)
    p.subscribe(String, settings.topics["local_map"], lambda m: core.on_map(m.data), 10)
    p.subscribe(String, settings.topics["health"], lambda m: core.on_health(m.data), 10)
    p.subscribe(String, settings.topics["graph"], lambda m: core.on_graph(m.data), 10)
    p.every(1 / settings.p2["rate_hz"], core.tick)
    error = p.run(lambda: core.done)
    if error or not core.done:
        core.fail("control_process_error:" + error if error else "control_process_interrupted")
    result = p.finish({"process": "control", "mode": settings.mode, "error": error, **core.result()})
    if result["outcome"] == "refused":
        return 2
    return 0 if result["outcome"] in ("completed", "supervisor_abort", "rehearsed") else 1


def monitor(settings, records):
    p = Process("monitor", settings, records, ("board",), 5000)
    send, board = p.text_publisher(settings.topics["graph"]), Board()

    def graph():
        send(json.dumps(graph_facts(p.node, p.topics, time.monotonic())))

    p.every(GRAPH_PERIOD_S, graph)
    p.every(BOARD_PERIOD_S, lambda: p.lines.put("board", {"wall_s": time.monotonic(), **board.sample()}))
    error = p.run()
    p.finish({"process": "monitor", "mode": settings.mode, "error": error})
    return 0 if error is None else 1
