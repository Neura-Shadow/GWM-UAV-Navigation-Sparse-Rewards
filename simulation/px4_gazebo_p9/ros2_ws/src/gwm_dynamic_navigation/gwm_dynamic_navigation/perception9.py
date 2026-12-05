"""P9 perception core (contract §5 adapter, fusion grid and tracker), without ROS.

The frozen P3 `DepthProcessor` keeps the depth path unchanged: frame intake, calibration lock, 10 Hz simulation-time
processing, health, and the association of each frame with the PX4 state of its acquisition time. The frozen P4
`extract_scan` turns a matched frame into rays. This module adds:
* **the lidar:** scans are validated (stamp, beam count, angles) and only the newest is kept. At each processing tick it
  is associated with the PX4 state of its own stamp, by the same associator, and projected with the full attitude.
  Returns at ground height are dropped.
* **the fused grid, the tracks and the lidar health** in the published snapshot.
"""
import math

import numpy as np

from gwm_obstacle_avoidance.contracts import MAP_CONTRACT
from gwm_obstacle_avoidance.perception import FREE_RAY, HIT, TOO_CLOSE_RAY, extract_scan
from gwm_sensor_adapter.geometry import FLU_TO_FRD, quaternion_matrix
from gwm_sensor_adapter.pipeline import DepthProcessor

from .fusion import FusionGrid
from .tracker import Tracker

NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


class ScanRejected(ValueError):
    pass


def lidar_world(scan, position_ned, q_wxyz, sensor_flu, free_cap, ground_up, ground_exclusion):
    """(sensor_xy, yaw, ends_xy, hits) of one scan in local ENU. Invalid beams (NaN, below range_min) and returns within
    `ground_exclusion` of the ground are left out: they neither clear nor mark."""
    r = np.asarray(scan["ranges"], dtype=float)
    a = scan["angle_min"] + np.arange(r.size) * scan["angle_increment"]
    to_enu = NED_TO_ENU @ quaternion_matrix(q_wxyz) @ FLU_TO_FRD
    sensor = NED_TO_ENU @ np.asarray(position_ned, dtype=float) + to_enu @ np.asarray(sensor_flu, dtype=float)
    finite = np.isfinite(r)
    hit = finite & (r >= scan["range_min"]) & (r <= scan["range_max"])
    clear = np.isposinf(r) | (finite & (r > scan["range_max"]))
    length = np.where(hit, np.where(finite, r, 0.0), min(free_cap, scan["range_max"]))
    directions = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], axis=1) @ to_enu.T
    ends = sensor + directions * length[:, None]
    use = (hit | clear) & (ends[:, 2] - ground_up > ground_exclusion)
    yaw = math.atan2(to_enu[1, 0], to_enu[0, 0])
    return sensor[:2], yaw, ends[use, :2], hit[use]


class P9Processor(DepthProcessor):
    def __init__(self, sensors_config, p4_config, params, run_id):
        super().__init__(sensors_config, run_id, require_state=True)
        self.p4, self.p9 = p4_config, params
        lidar = params["contract"]["lidar"]
        base = np.asarray(sensors_config["base_origin_model_m"], dtype=float)
        self.sensor_flu = np.asarray(lidar["mount_model_m"], dtype=float) + np.asarray(lidar["sensor_in_link_m"]) - base
        self.beams, self.angle_min = int(lidar["samples"]), float(lidar["min_angle_rad"])
        self.max_lidar_age = params["contract"]["freshness"]["snapshot_max_age_sim_s"]
        self.scan = None
        self.last_scan_ns = self.used_scan_s = None
        self.lidar = {"received": 0, "used": 0, "rejected": {}, "unmatched": {}}
        self.fused = self.tracker = self.anchor = self.ground_up = None
        self.tracks = []
        self.consecutive_unusable, self.unusable_reasons, self.usable = 0, {}, 0

    # Inputs -----------------------------------------------------------------
    def on_scan(self, scan, stamp_ns):
        """Keep the newest valid scan; count every rejection."""
        self.lidar["received"] += 1
        try:
            if not isinstance(stamp_ns, int) or stamp_ns <= 0:
                raise ScanRejected("missing_stamp")
            if self.last_scan_ns is not None and stamp_ns <= self.last_scan_ns:
                raise ScanRejected("stamp_not_newer")
            if len(scan["ranges"]) != self.beams or abs(scan["angle_min"] - self.angle_min) > 1e-3:
                raise ScanRejected("unexpected_geometry")
        except ScanRejected as exc:
            self.lidar["rejected"][str(exc)] = self.lidar["rejected"].get(str(exc), 0) + 1
            return False
        self.last_scan_ns, self.scan = stamp_ns, dict(scan, stamp_ns=stamp_ns)
        return True

    # Processing -------------------------------------------------------------
    def observe(self, frame, sim_now, wall_now):
        observation = super().observe(frame, sim_now, wall_now)
        association = observation["association"]
        snapshot = {"contract": MAP_CONTRACT, "run_id": self.run_id, "observation_id": observation["observation_id"],
                    "receipt_id": frame["receipt_id"], "acquisition_stamp_ns": frame["stamp_ns"],
                    "acquisition_sim_s": frame["stamp_ns"] / 1e9, "processing_sim_s": sim_now,
                    "association_status": association.get("status"),
                    "calibration_identity": observation["calibration_identity"], "usable": False, "reason": None}
        if association.get("status") != "matched":
            return self._unusable(snapshot, "association:" + str(association.get("status")), sim_now)
        position, q = association["position_ned"], association["q_wxyz"]
        if self.fused is None:
            self.anchor = (float(position[1]), float(position[0]))
            self.ground_up = -float(position[2]) - float(self.config["base_origin_model_m"][2])
            self.fused = FusionGrid.around(self.anchor, self.p4["geofence"], self.p4["perception"]["grid_margin_m"],
                                           self.p9["impl"])
            self.tracker = Tracker(self.p9)
        self._fuse_depth(frame, position, q)
        self._fuse_lidar()
        self.consecutive_unusable = 0
        self.usable += 1
        grid = self.fused.tri_state()
        snapshot.update(usable=True, position_ned=list(position), q_wxyz=list(q), reset_epoch=association.get("reset_epoch"),
                        anchor_enu=list(self.anchor), ground_up_m=self.ground_up, grid=grid.encode(), counts=grid.counts(),
                        tracks=self.tracks, lidar_health=self.lidar_health(sim_now))
        return snapshot

    def _fuse_depth(self, frame, position, q):
        camera, rays = extract_scan(frame["image"], self.calibration.calibration, self.extrinsic, position, q,
                                    self.p4["perception"], self.config["near_m"], self.config["far_m"], self.ground_up)
        used = [r for r in rays if r["kind"] in (FREE_RAY, TOO_CLOSE_RAY)
                or (r["kind"] == HIT and r["range_m"] <= self.p4["perception"]["max_hit_range_m"])]
        near = self.config["near_m"]
        starts = [(camera[0] + near * math.cos(r["azimuth"]), camera[1] + near * math.sin(r["azimuth"])) for r in used]
        self.fused.integrate(np.array(starts).reshape(-1, 2), [r["end"] for r in used],
                             [r["kind"] != FREE_RAY for r in used], frame["stamp_ns"] / 1e9)

    def _fuse_lidar(self):
        scan, self.scan = self.scan, None
        if scan is None:
            return
        state = self.associator.associate(int(scan["stamp_ns"] // 1000))
        if state.get("status") != "matched":
            self.lidar["unmatched"][state["status"]] = self.lidar["unmatched"].get(state["status"], 0) + 1
            return
        sim = scan["stamp_ns"] / 1e9
        xy, yaw, ends, hits = lidar_world(scan, state["position_ned"], state["q_wxyz"], self.sensor_flu,
                                          self.p9["impl"]["fusion"]["free_cap_m"], self.ground_up,
                                          self.p4["perception"]["ground_exclusion_m"])
        self.fused.integrate(xy, ends, hits, sim)
        self.tracks = self.tracker.update(sim, ends[hits], xy, yaw, lambda p: self.fused.static_points(p, sim))
        self.used_scan_s = sim
        self.lidar["used"] += 1

    def lidar_health(self, sim_now):
        if self.used_scan_s is None:
            return {"status": "unavailable", "sim_s": None}
        fresh = sim_now - self.used_scan_s <= self.max_lidar_age
        return {"status": "fresh" if fresh else "stale", "sim_s": self.used_scan_s}

    def _unusable(self, snapshot, reason, sim_now):
        self.consecutive_unusable += 1
        self.unusable_reasons[reason] = self.unusable_reasons.get(reason, 0) + 1
        snapshot.update(reason=reason, consecutive_unusable=self.consecutive_unusable, lidar_health=self.lidar_health(sim_now),
                        grid=self.fused.tri_state().encode() if self.fused is not None else None)
        return snapshot
