"""Play one recorded P9 flight over ROS 2 in real time, for a paced replay (M1 §11, §12 step 2).

  player.py RUN_DIR [--prefix /gwm_replay] [--speed 1.0] [--out result.json] [--wait]
                    [--drop depth@95+0.5 ...] [--lose 0.1] [--mark 2.0]

It publishes what the flight's processes received, at the recorded times: depth images, camera information, lidar scans,
/clock and PX4's output topics. It plays the part of PX4 only under the replay prefix, never on a real PX4's topics.

PX4's answer to a command must not come before the command. If the runtime is a little later than in the flight, the player
repeats the last 2 s of the record, with continuing time stamps, until the command arrives. It then goes on from there.
If the runtime lands much earlier than the flight did, the player goes on from the recorded landing.
At each such step it sends PX4's rare states once more, as they were there, because the runtime allows them an age of 1.5 s.
The recorded vehicle does not react to the runtime, so the decisions are similar to the flight's but not the same. The
exact comparison is `gwm_onboard.replay`.

**Faults (P10-M3A).** `--drop` leaves out a stream for a time: its name (depth, lidar, px4, clock), the start in the recorded
simulation time, and the duration. `--lose` leaves out that share of the depth frames and lidar scans at random; the
choice is the same in every run.

**Several flights.** With `--wait` the player loads the flight, says so, and waits for a line with the time to add to every
stamp. So the next flight can begin at once, with stamps that go on.

**Faults from outside (P10-M4A).** With `--mark` the player prints `mark TIME` once, when the recorded vehicle has moved that many
metres. SIGINT or SIGTERM ends it early, with a result. The result says when each of PX4's inputs last received something.
"""
import argparse
import array
from collections import Counter, deque
import json
import math
from pathlib import Path
import random
import re
import signal
import sys
import threading
import time
import zlib

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import gwm_onboard  # noqa: E402,F401
from gwm_onboard.replay import Flight, lines  # noqa: E402
from gwm_px4_control.contracts import TOPICS, topic_name  # noqa: E402

REPEAT_S, GIVE_UP_S = 2.0, 20.0
MARGIN_S = 0.05  # each jump raises the stamps by this; a PX4 state may come before /clock, and P2 allows it 0.1 s ahead
SETTLE_S = 0.3  # two jumps at once would add up
LEAD_S = 0.05  # after a jump /clock must arrive before PX4's answer
LAND = 21
RARE = ("vehicle_status", "vehicle_land_detected", "estimator_status_flags", "failsafe_flags")  # some come every 1.4 s only
OURS = (176, 400, LAND)
STREAMS = {"depth": ("depth",), "lidar": ("scan",), "px4": ("vehicle_local_position", "vehicle_attitude"), "clock": ("clock",)}


def timeline(flight):
    """[(wall, sim, kind, payload)] in the recorded order, from control's first message to its last."""
    trace = [t for t in lines(flight.run / "timing-trace.jsonl") if t["operation"] == "clock_callback"]
    wall, sim = np.array([t["start_wall_s"] for t in trace]), np.array([t["sim_s"] for t in trace])
    sim_at = lambda w: float(np.interp(w, wall, sim))
    items = [(t["start_wall_s"], t["sim_s"], "clock", t["sim_s"]) for t in trace]
    items += [(e["monotonic_s"], sim_at(e["monotonic_s"]), e["topic_key"], e["fields"]) for e in flight.received]
    for r in lines(flight.run / "sensors/depth-index.jsonl"):
        items.append((r["receipt_wall_s"], sim_at(r["receipt_wall_s"]), "depth", r))
    for stamp, raw in flight.scans().items():
        w = float(np.interp(stamp / 1e9, sim, wall)) + 0.01  # a scan arrives a little after it was measured
        items.append((w, sim_at(w), "scan", (stamp, raw)))
    return sorted((i for i in items if wall[0] <= i[0] <= wall[-1]), key=lambda i: i[0])


def drop(text):
    """`depth@95+0.5` as (stream, first second, last second)."""
    m = re.fullmatch(r"(%s)@([0-9.]+)\+([0-9.]+)" % "|".join(STREAMS), text)
    if not m:
        raise argparse.ArgumentTypeError("expected STREAM@START+DURATION with one of " + ", ".join(STREAMS))
    return m[1], float(m[2]), float(m[2]) + float(m[3])


def without(items, drops, lose):
    """The timeline without what is dropped or lost, and how many messages of each kind are missing."""
    chance, kept, missing = random.Random(1), [], Counter()
    for item in items:
        _, sim, kind, _ = item
        gone = any(kind in STREAMS[s] and a <= sim < b for s, a, b in drops)
        if kind in ("depth", "scan"):
            gone |= chance.random() < lose
        if gone:
            missing[kind] += 1
        else:
            kept.append(item)
    return kept, missing


class Player:
    def __init__(self, flight, prefix, speed):
        import px4_msgs.msg
        import rclpy
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        if not prefix.startswith("/gwm_replay"):
            raise SystemExit("the player never uses the topics of a real PX4: " + prefix)
        self.flight, self.speed, self.px4 = flight, speed, px4_msgs.msg
        self.Clock, self.CameraInfo, self.Image, self.LaserScan = Clock, CameraInfo, Image, LaserScan
        self.node = rclpy.create_node("replay_player", namespace="/gwm")
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.commands, self.sent, self.repeats, self.late, self.last_sim = [], Counter(), 0, 0.0, None
        self.pubs = {}
        for key, (direction, cls_name) in TOPICS.items():
            cls = getattr(self.px4, cls_name)
            topic = topic_name(prefix, key, direction, getattr(cls, "MESSAGE_VERSION", 0))
            if direction == "out":
                self.pubs[key] = self.node.create_publisher(cls, topic, qos)
            else:
                self.node.create_subscription(cls, topic, lambda m, k=key: self.on_input(k, m), qos)
        for key, cls, topic in (("clock", Clock, "/clock"), ("depth", Image, "/gwm/sensors/front_depth/image_raw"),
                                ("info", CameraInfo, "/gwm/sensors/front_depth/camera_info"),
                                ("scan", LaserScan, "/gwm/p9/scan")):
            self.pubs[key] = self.node.create_publisher(cls, topic, qos)
        s = flight.calibration["static"]
        self.info = CameraInfo(width=s["width"], height=s["height"], distortion_model=s["distortion_model"], d=s["d"],
                               k=s["k"], p=s["p"], r=s["r"])
        self.inputs, self.last_input, self.stopped = Counter(), {}, False
        self.mark, self.start_position = None, None
        self.depth = open(flight.run / "sensors/depth.bin", "rb")
        self.images = {}

    def on_input(self, key, m):
        self.inputs[key] += 1
        self.last_input[key] = time.monotonic()
        if key == "vehicle_command":
            self.commands.append(m.command)

    def prefetch(self, rows):
        """Unpack the next images in another thread; unpacking one takes several milliseconds."""
        for r in rows:
            if r["receipt_id"] in self.images:
                continue
            self.depth.seek(r["offset"])
            raw = self.depth.read(r["stored_bytes"])
            self.images[r["receipt_id"]] = array.array("B", zlib.decompress(raw) if r["compression"] == "zlib-1" else raw)

    def publish(self, kind, payload, shift_ns):
        self.sent[kind] += 1
        if kind == "clock":
            m = self.Clock()
            m.clock.sec, m.clock.nanosec = divmod(int(round(payload * 1e9)) + shift_ns, 1000000000)
        elif kind == "depth":
            data = self.images.get(payload["receipt_id"])
            if data is None:
                self.sent["depth_not_ready"] += 1
                return
            m = self.Image(height=payload["height"], width=payload["width"], encoding=payload["encoding"], step=payload["step"])
            m.header.frame_id = payload["frame_id"]
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(payload["acquisition_stamp_ns"] + shift_ns, 1000000000)
            m.data = data
            self.info.header = m.header
            self.pubs["info"].publish(self.info)
        elif kind == "scan":
            m = self.LaserScan(scan_time=0.0, time_increment=0.0, **self.flight.lidar)
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(payload[0] + shift_ns, 1000000000)
            m.ranges = np.frombuffer(payload[1], "<f4")
        else:
            m = getattr(self.px4, TOPICS[kind][1])()
            for name, value in payload.items():
                if isinstance(value, list):
                    value = [math.nan if v is None else v for v in value]
                elif value is None:
                    value = math.nan
                elif name in ("timestamp", "timestamp_sample"):
                    value += shift_ns // 1000
                setattr(m, name, value)
        self.pubs[kind].publish(m)
        if self.mark and kind == "vehicle_local_position":
            place = (payload["x"], payload["y"])
            self.start_position = self.start_position or place
            if math.dist(place, self.start_position) >= self.mark:
                print("mark %r" % time.monotonic(), flush=True)
                self.mark = None

    def play(self, items, offset=0.0):
        wall0, base, shift = items[0][0], time.monotonic() + 0.5, offset
        i, last_sim, waiting, done, jumped = 0, items[0][1] + offset, None, set(), -math.inf
        upcoming = [x[3] for x in items if x[2] == "depth"]
        position = {r["receipt_id"]: n for n, r in enumerate(upcoming)}
        ready, stop = deque(), threading.Event()

        def unpack():
            while not stop.is_set():
                if ready:
                    n = ready.pop()
                    ready.clear()
                    keep = {r["receipt_id"] for r in upcoming[max(0, n - 90):n + 40]}  # 90 images: the 2 s that may repeat
                    self.prefetch(upcoming[n:n + 30])
                    for k in [k for k in self.images if k not in keep]:
                        self.images.pop(k, None)
                time.sleep(0.002)
        thread = threading.Thread(target=unpack, daemon=True)
        ready.append(0)
        thread.start()

        def jump(to):
            """Continue at item `to` now, with stamps after every stamp sent so far."""
            nonlocal base, shift, jumped
            base = time.monotonic() - (items[to][0] - wall0) / self.speed
            shift = last_sim + MARGIN_S - items[to][1]
            shift = round(shift * 250) / 250  # whole 4 ms steps, as Gazebo's clock
            jumped = last_sim
            for kind in RARE:
                last = next((x for x in reversed(items[:to]) if x[2] == kind), None)
                after = next((x for x in items[to:] if x[2] == kind), None)
                if last:  # some states arrived up to 0.2 s after their own stamp: stay older than the next one
                    stamp = int(items[to][1] * 1e6) - 20000
                    stamp = min(stamp, after[3]["timestamp"] - 4000) if after else stamp
                    self.publish(kind, {**last[3], "timestamp": stamp}, int(round(shift * 1e9)))
            return to
        at = lambda wall: next(n for n, x in enumerate(items) if x[0] >= wall)
        answer = lambda item, command: item[2] == "vehicle_command_ack" and item[3]["command"] == command \
            and item[3]["target_system"] == 201
        landing = next((n for n, x in enumerate(items) if answer(x, LAND)), 0)
        while i < len(items):
            if self.stopped:
                stop.set()
                return "stopped from outside"
            wall, sim, kind, payload = items[i]
            early = LAND in self.commands and LAND not in done and items[landing][0] - wall > REPEAT_S
            if early and last_sim - jumped >= SETTLE_S:
                i, waiting = jump(at(items[landing][0] - LEAD_S)), None
                continue
            if kind == "vehicle_command_ack" and payload["command"] in OURS and payload["target_system"] == 201:
                command = payload["command"]
                if command in done:  # answered before the player went back
                    i += 1
                    continue
                if command not in self.commands:
                    waiting = waiting or (i, command, time.monotonic())
                    if time.monotonic() - waiting[2] > GIVE_UP_S:
                        stop.set()
                        return "the runtime never sent command %d" % command
                    self.repeats += 1
                    i = jump(at(wall - REPEAT_S))
                    continue
                done.add(command)
                waiting = None
            if waiting and waiting[1] in self.commands and last_sim - jumped >= SETTLE_S:
                i, waiting = jump(at(items[waiting[0]][0] - LEAD_S)), None
                continue
            delay = base + (wall - wall0) / self.speed - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                self.late = max(self.late, -delay)
            if kind == "depth":
                ready.append(position[payload["receipt_id"]])
            self.publish(kind, payload, int(round(shift * 1e9)))
            last_sim = self.last_sim = max(last_sim, sim + shift)
            i += 1
        stop.set()
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--prefix", default="/gwm_replay")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--wait", action="store_true", help="after loading, read the time offset from the standard input")
    parser.add_argument("--drop", type=drop, action="append", default=[], metavar="STREAM@START+DURATION")
    parser.add_argument("--lose", type=float, default=0.0, metavar="SHARE")
    parser.add_argument("--mark", type=float, metavar="METRES")
    args = parser.parse_args(argv)
    import rclpy
    import rclpy.signals
    flight = Flight(args.run)
    items, missing = without(timeline(flight), args.drop, args.lose)
    offset = 0.0
    if args.wait:
        print("loaded", flush=True)
        offset = float(sys.stdin.readline())
    rclpy.init(args=None, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    player = Player(flight, args.prefix, args.speed)
    player.mark = args.mark
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: setattr(player, "stopped", True))
    receiving = threading.Thread(target=rclpy.spin, args=(player.node,), daemon=True)
    receiving.start()
    deadline = time.monotonic() + 30  # every topic needs its reader before the first message
    quiet = lambda: [k for k, p in player.pubs.items() if p.get_subscription_count() == 0]
    while quiet() and time.monotonic() < deadline:
        time.sleep(0.05)
    error = "nobody reads: " + ",".join(quiet()) if quiet() else None
    start, cpu = time.monotonic(), time.process_time()
    error = error or player.play(items, offset)
    result = {"run": args.run.name, "error": error, "start_wall_s": start, "end_wall_s": time.monotonic(),
              "last_sim_s": player.last_sim, "offset_s": offset, "left_out": missing, "cpu_s": time.process_time() - cpu,
              "sent": player.sent, "received": player.inputs, "last_received_wall_s": player.last_input, "commands": player.commands, "repeated_segments": player.repeats,
              "latest_s": player.late}
    if args.out:
        args.out.write_text(json.dumps(result, indent=1) + "\n")
    print(json.dumps(result))
    rclpy.shutdown()
    receiving.join(5)  # a thread still inside rclpy would abort the process at its end
    return 0 if error is None else 1


if __name__ == "__main__":
    raise SystemExit(main())
