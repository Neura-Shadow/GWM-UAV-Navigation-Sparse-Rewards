"""P9 flight lidar recorder (contract §9: "the lidar stream (Recorder V2, hds-zlib1)"). Evidence only, never read by the
vehicle.

A passive Gazebo-transport subscriber to the vehicle's lidar topic. Every scan is ledgered (stamp, sequence, beam
statistics, the sensor's world pose) in `p9/lidar-scans.jsonl`, and its ranges go, as float32, to a Recorder V2 stream
(`lidar-stream`, hds-zlib1) under the flight's retention profile: FULL_VALIDATION for the reference flights,
SELECTIVE_RETENTION otherwise. Whether float32 is lossless for these ranges is counted per scan (`cast_inexact`). The
scan's static fields go once to `p9/lidar-info.json`; a later change is counted. It publishes nothing and imports
nothing of the P9 stack; the row format is the V0 probe's (`p9_v0_probe.scan_row`, read-only).

Run: p9_lidar_recorder.py RUN --profile FULL_VALIDATION|SELECTIVE_RETENTION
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
P9 = REPO / "simulation/px4_gazebo_p9"
sys.path[:0] = [str(P9 / "validation"), str(P9 / "scripts"), str(REPO / "simulation/px4_gazebo/validation"),
                str(REPO / "tools/evidence_recorder")]
from p3_source_probe import Stream  # noqa: E402  (frozen P3, read-only)
import p9_flight_assets as FA  # noqa: E402
from p9_v0_probe import scan_row, static_info  # noqa: E402
import recorder as R  # noqa: E402

PROFILES = ("FULL_VALIDATION", "SELECTIVE_RETENTION")
GATES = ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_ALLOW_P9_RUNTIME")


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("--profile", choices=PROFILES, required=True)
    args = parser.parse_args(argv)
    missing = [g for g in GATES if os.environ.get(g) != "1"]
    if missing or os.environ.get("GWM_P9_OWNED_NAMESPACE") != "1" or os.getpid() == 1:
        raise SystemExit("Use the owned P9 namespace launcher with explicit gates")
    if os.environ.get("GZ_PARTITION") != args.run.name:
        raise ValueError("recorder_partition_identity")
    plan = json.loads(FA.V0B_PLAN.read_text())
    rec, lidar = plan["recorder"], FA.lidar_spec(plan)
    hz = int(plan["configurations"][FA.V0B_CONFIG]["lidar_hz"])
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.transport13 import Node

    folder = args.run / "p9"
    folder.mkdir(exist_ok=True)
    stopping = threading.Event()
    state = {"error": None, "info": None, "info_changed": 0, "n": 0, "max_callback_ns": 0}
    scans = Stream(folder / "lidar-scans.jsonl")
    recorder = R.Recorder(args.run / "lidar-stream", "p9-lidar-" + args.run.name, rec["lidar_stream_type"],
                          (1, int(lidar["samples"])), hz, profile=args.profile, codec=rec["codec"],
                          queue_seconds=rec["queue_seconds"], producer={"name": "p9_lidar_recorder"},
                          source={"gz_topic": lidar["gz_topic"], "model": FA.VEHICLE, "world": FA.WORLD_NAME})

    def fail(exc):
        state["error"] = state["error"] or (type(exc).__name__ + ":" + str(exc))
        stopping.set()

    def scan(msg):
        begin = time.monotonic_ns()
        try:
            info = static_info(msg)
            if state["info"] is None:
                state["info"] = info
                (folder / "lidar-info.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
            elif info != state["info"]:
                state["info_changed"] += 1
            state["n"] += 1
            row, raw = scan_row(msg, state["n"], begin)
            if row["ranges"] != int(lidar["samples"]):
                raise ValueError("lidar_sample_count:%d" % row["ranges"])
            row["recorded"] = recorder.submit(state["n"], raw, row["stamp_ns"], sim_ns=row["stamp_ns"],
                                              receipt_wall_ns=time.time_ns())
            scans.write(row)
        except Exception as exc:
            fail(exc)
        finally:
            state["max_callback_ns"] = max(state["max_callback_ns"], time.monotonic_ns() - begin)

    node = Node()
    subscribed = bool(node.subscribe(LaserScan, lidar["gz_topic"], scan))
    if not subscribed:
        fail(ValueError("subscription_failed:" + lidar["gz_topic"]))
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    started = time.monotonic()
    stopping.wait()
    node.unsubscribe(lidar["gz_topic"])
    time.sleep(0.2)  # let in-flight transport callbacks return before closing the ledgers
    closed_rec = health = None
    try:
        closed_rec, health = recorder.close(), recorder.health()
    except Exception as exc:
        fail(exc)
    scans.close()
    closed = {"contract": "p9-lidar-recorder-v1", "run_id": args.run.name, "gz_topic": lidar["gz_topic"],
              "profile": args.profile, "subscribed": subscribed, "scans": scans.count, "info_changed": state["info_changed"],
              "max_callback_ns": state["max_callback_ns"], "recorder_closed": closed_rec, "recorder_health": health,
              "error": state["error"], "wall_s": time.monotonic() - started}
    with (folder / "lidar-closed.json").open("x") as stream:
        stream.write(json.dumps(closed, indent=2, allow_nan=False, default=str) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    return 0 if state["error"] is None and state["info_changed"] == 0 else 4


if __name__ == "__main__":
    raise SystemExit(main())
