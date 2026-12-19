"""Perception without ROS: the accepted P9 processor, its depth health message, and the records (M1 §2, §8).

The accepted depth step also computes image statistics and 35 sample points that only go into the simulation's records.
`LeanDepth` leaves them out (M1 §11.2). Frame intake, matching with the PX4 state, the grid and the tracks are unchanged.
"""
import time

from gwm_dynamic_navigation.perception9 import P9Processor
from gwm_obstacle_avoidance.contracts import strict_json
from gwm_sensor_adapter.association import Associator
from gwm_sensor_adapter.pipeline import DepthProcessor

HEALTH_PERIOD_WALL_S = 1.0


class NotingAssociator(Associator):
    """Keeps the last answer, so that the record holds the PX4 state of the lidar scan too."""
    last = None

    def associate(self, acquisition_us):
        self.last = super().associate(acquisition_us)
        return self.last


class LeanDepth(DepthProcessor):
    frame = None

    def observe(self, frame, sim_now, wall_now):
        a = self.accounting
        a.processed += 1
        a.max_observation_age_sim_s = max(a.max_observation_age_sim_s, sim_now - frame["stamp_ns"] / 1e9)
        self.frame = frame
        self.last_processed_id = frame["receipt_id"]
        self.observation_id += 1
        return {"observation_id": self.observation_id, "calibration_identity": self.calibration.calibration["identity"],
                "association": self.associator.associate(int(frame["stamp_ns"] // 1000))}


class OnboardProcessor(P9Processor, LeanDepth):
    """P9's processor on top of `LeanDepth` instead of P3's `DepthProcessor`."""

    def __init__(self, sensors, p4, p9, run_id):
        super().__init__(sensors, p4, p9, run_id)
        self.associator = NotingAssociator(sensors["state_capacity"], sensors["state_mismatch_s"])
        self.used_scan = self.depth_state = self.lidar_state = None

    def observe(self, frame, sim_now, wall_now):
        self.used_scan = self.lidar_state = None
        snapshot = super().observe(frame, sim_now, wall_now)
        if self.used_scan is None:  # no lidar step: the last answer belongs to the depth frame
            self.depth_state = self.associator.last
        return snapshot

    def _fuse_lidar(self):
        self.depth_state, self.used_scan = self.associator.last, self.scan
        super()._fuse_lidar()
        if self.used_scan is not None:
            self.lidar_state = self.associator.last


class PerceptionCore:
    """One process's worth of perception. `publish(topic_key, text)` sends a message; records go to memory only.
    `processor` is `fast.FastProcessor` on board; `OnboardProcessor` is the plain version it is checked against."""

    def __init__(self, processor, settings, run_id, publish, lines=None, frames=None, clock=time.monotonic):
        self.processor = processor(settings.sensors, settings.p4, settings.p9, run_id)
        self.publish, self.lines, self.frames, self.clock = publish, lines, frames, clock
        self.sim = None
        self.health_wall = self.image_wall = None
        self.gap = 0.0
        self.compute, self.latency, self.maps = [], [], 0

    def on_clock(self, sim):
        if self.sim is None or sim >= self.sim:
            self.sim = sim

    def on_image(self, fields, stamp_ns, frame_id):
        entry = self.clock()
        if self.image_wall is not None:
            self.gap = max(self.gap, entry - self.image_wall)
        self.image_wall = entry
        return self.processor.on_image(fields, stamp_ns, frame_id, entry, self.sim)

    def poll(self):
        entry, cpu = self.clock(), time.thread_time()
        p = self.processor
        changed, snapshot = p.poll(self.sim, entry)
        if snapshot is not None:
            self._send_map(snapshot, entry, cpu)
        if changed or self.health_wall is None or entry - self.health_wall >= HEALTH_PERIOD_WALL_S:
            self.health_wall = entry
            self.publish("health", strict_json(p.health(self.sim, entry)))
        return snapshot

    def _send_map(self, snapshot, entry, cpu):
        compute = self.clock() - entry
        latency = self.sim - snapshot["acquisition_sim_s"]
        pending = 0.0 if self.image_wall is None else entry - self.image_wall
        snapshot.update(compute_wall_s=compute, compute_thread_cpu_s=time.thread_time() - cpu, publication_sim_s=self.sim,
                        latency_sim_s=latency, publication_wall_s=self.clock(), receipt_gap_max_wall_s=max(self.gap, pending))
        self.gap = 0.0
        self.compute.append(compute)
        self.latency.append(latency)
        self.maps += 1
        text = strict_json(snapshot)
        self.publish("local_map", text)
        p = self.processor
        if self.lines:
            self.lines.put("local_map", text)
            self.lines.put("map_inputs", {
                "observation_id": snapshot["observation_id"], "processing_sim_s": snapshot["processing_sim_s"],
                "depth_stamp_ns": p.frame["stamp_ns"], "depth_state": p.depth_state,
                "lidar_stamp_ns": p.used_scan["stamp_ns"] if p.used_scan else None, "lidar_state": p.lidar_state})
        if self.frames:
            self.frames.submit("depth", p.frame["image"], p.frame["stamp_ns"], {"observation_id": snapshot["observation_id"]})
            if p.used_scan:
                self.frames.submit("lidar", p.used_scan["ranges"], p.used_scan["stamp_ns"],
                                   {"observation_id": snapshot["observation_id"],
                                    **{k: p.used_scan[k] for k in ("angle_min", "angle_increment", "range_min", "range_max")}})

    def result(self):
        p = self.processor
        return {"maps": self.maps, "usable": p.usable, "unusable_reasons": p.unusable_reasons, "lidar": p.lidar,
                "accounting": p.accounting.as_dict(), "health_transitions": p.transitions,
                "calibration": p.calibration.calibration, "compute_wall_s": percentiles(self.compute),
                "latency_sim_s": percentiles(self.latency)}


def percentiles(values):
    if not values:
        return {"count": 0}
    v = sorted(values)
    pick = lambda q: v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))]
    return {"count": len(v), "mean": sum(v) / len(v), "p50": pick(0.5), "p95": pick(0.95), "p99": pick(0.99), "max": v[-1]}
