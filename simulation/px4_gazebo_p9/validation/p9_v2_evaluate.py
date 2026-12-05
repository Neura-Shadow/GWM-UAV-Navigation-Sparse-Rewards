"""P9 V2 evaluation (the V2 design `docs/v3_sim_p9_v2_plan.md` §1-§3; contract `p9-dynamic-fusion-v1` §6 V2): one
finalized V2 flight, offline. It never launches anything.

**The V2 script check** (`script_check`, FC-5 in place of H10, called by the sequencer): the script's phase machine
restated from the design (OBSERVE until 140.0 s, 3 legs of 2.0 m along +x each followed by a 6.0 s HOLD, the last leg to
the goal), replayed on the decision ledger. Every decision must be the script's, a stale tick the frozen HOLD, and an
ABORT one of the inherited reasons. The constants are restated here, not imported, so the check is independent of the
package; a test keeps them equal to `hover9.py`'s.

**The criteria** (`evaluate`), each per flight; the limits are the approved ones (C6's plan, the bound parameters, M1's
braking rule):
* **V2-0:** the flight is valid, with no stop reason, no safety event, no safety-unverified item and no integrity event
  (the P9 assessment and classification);
* **V2-1:** C6's K-1 on the flight's truth (`p9_c6_evaluate.motion`, unchanged): each obstacle within 1 mm of its
  trajectory, with one constant delay of at most 2 steps;
* **V2-2:** the largest interval between truth samples of each obstacle while airborne (vehicle z > 0.5 m, the flight
  evaluation's rule) is at most 0.05 s;
* **V2-3:** C6's K-3 rule per lidar scan, at the lidar's pose at the scan's stamp: the vehicle's truth (position
  interpolated, attitude interpolated by slerp, so its motion and tilt are in it) composed with the declared mount
  (`p9_stack_params.json` lidar `mount_model_m` + `sensor_in_link_m`). A beam whose ray, cast in 3-D against every
  obstacle's truth cylinder, first hits an obstacle inside the beam span and 0.1-30 m, with the two beams on each side
  hitting it too, must measure that range within 2 cm; at least 99 % of such beams per obstacle, every obstacle seen,
  every airborne scan's ranges present. (Revision 2, finding F-V2-2: the scan row's recorded `pose` is link-relative,
  a constant (0, 0, 0.055) with yaw 0, and is not used.);
* **V2-4:** C6's K-4 rule per depth frame, at the camera pose from the vehicle's truth (P3's optical origin): for an
  obstacle wholly inside the depth view (half angle 0.637 rad), with its near surface 0.2-19.1 m away and not
  occluded, the median depth of the 41 rows around its predicted image point in the column of its centre must be the
  predicted depth of its nearest surface within 5 cm; at least 95 % of such frames per obstacle, and at least one frame;
* **V2-5:** E-10 on the stack's tracks (decision ledger), at each tracker output, with `v1/p9_tracking_accuracy.py`'s
  definitions, the lidar's pose taken as in V2-3 at the tracker output's time: an obstacle counts within 15 m, inside
  the lidar's half angle, with its surface toward the sensor at least the lidar's 0.1 m minimum range away (E-8), where
  the first surface toward it is its own; it must have a confirmed track within 0.5 m within 1.0 s of starting to count (the track's own
  `confirmed_sim_s` is used when it was confirmed before it appeared in the ledger, which holds only tracks that have
  moved); the nearest confirmed track within 1.0 m gives the position, velocity and radius errors, whose p95 must be
  within 0.15 m, 0.10 m/s and 0.10 m;
* **V2-6:** E-11 by the M1 braking rule (`specs/p9_braking.py`'s speed window and limits) with P9's HOLD for P4's
  HOVER: every HOLD directly after NORMAL with an entry speed of at least 0.15 m/s is a braking event and must stop
  (≤ 0.05 m/s) within 2.5 s and 0.30 m; the 3 probe stops must all be such events;
* **V2-7:** the flight's inherited RTF (`p9-evaluation.json`) is at least 0.95.

**V2-0 reads the P9 classification** at `p9/flight-record.json`, where the P9 sequencer writes it (revision 2, finding
F-V2-1; revision 1 read `p7/`).

**Descriptive, credits nothing:** the stack's heading against truth (each ledger decision's `vehicle_yaw`, PX4's
estimate, minus the truth yaw at the decision's time), to show F-HD-1's offset and its correction (F1).

It imports nothing of the P9 stack (B4): C6's evaluator, the specs' truth geometry and braking rule, and P3's frame
reader, all read-only.

  p9_v2_evaluate.py RUN      writes p9/v2-evaluation.json (exclusive); exit 0 if every criterion is met
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
for _path in (P9 / "validation", P9 / "specs", REPO / "simulation/px4_gazebo/validation"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import p9_braking as B  # noqa: E402  (the M1 braking rule, read-only)
import p9_c6_evaluate as C6  # noqa: E402  (C6's K-1 and ray geometry, unchanged)
import p9_envelope as E  # noqa: E402  (truth geometry of the specs)

CONTRACT, SCRIPT_CONTRACT = "p9-v2-evaluation-v2", "p9-v2-script-check-v1"  # v2: F-V2-1, F-V2-2 (V2 design §10)
OUTPUT = "p9/v2-evaluation.json"
FLIGHT_RECORD = "p9/flight-record.json"  # `run_p9_block.RECORD`; a test keeps them equal
VEHICLE = "x500_depth_71"
# The V2 script (design §2), restated; `test_p9_v2.py` requires them equal to `hover9.py`'s.
OBSERVE_END_SIM_S, PROBE_LEG_M, PROBE_STOPS, PROBE_HOLD_S, HEADING_ENU = 140.0, 2.0, 3, 6.0, 0.0
ABORT_REASONS, STALE_ABORT = ("transit_deadline", "clearance_below_body_margin"), "stale_inputs:"
DECISION_TICK_S = 0.1  # slack for the transit start, which precedes the first ledger decision by at most a tick
AIRBORNE_TRUTH_Z_M = 0.5  # the flight evaluation's airborne rule (truth interval)
AIRBORNE_SENSOR_Z_M = 1.0  # scans and frames taken this high above the ground plane or higher
CONFIRM_MATCH_M, ERROR_MATCH_M = 0.5, 1.0  # `p9_tracking_accuracy.py`
DEPTH_HALF_ROWS = 20
C6_PLAN = P9 / "configs/p9_c6_plan.json"
STACK_PARAMS = P9 / "configs/p9_stack_params.json"
SCENARIOS = P9 / "configs/p9_scenarios.json"
OPTICAL_ORIGIN = REPO / "simulation/px4_gazebo/configs/p3_sensors.yaml"  # JSON text
EVALUATOR_FILES = (Path(__file__), P9 / "validation/p9_c6_evaluate.py", P9 / "specs/p9_braking.py",
                   P9 / "specs/p9_envelope.py")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text())


def scenario_by_id(sid):
    for s in read_json(SCENARIOS)["scenarios"]:
        if s["id"] == sid:
            return s
    raise KeyError(sid)


def contract_params():
    return read_json(STACK_PARAMS)["contract_derived"]


def lidar_mount(params=None):
    """The lidar's origin in the vehicle model's frame: the declared link mount plus the sensor in its link (no
    rotation; the V0b C3 model)."""
    lidar = (params or contract_params())["lidar"]
    return np.asarray(lidar["mount_model_m"], dtype=float) + np.asarray(lidar["sensor_in_link_m"], dtype=float)


def decisions_of(run):
    return [r for r in C6.jsonl(Path(run) / "p9/decision-ledger.jsonl") if r.get("kind") == "decision"]


# ---- the V2 script check (FC-5) ---------------------------------------------------------------------------------------
def _leg_end(k, origin, goal):
    return tuple(goal) if k > PROBE_STOPS else (origin[0] + PROBE_LEG_M * k, origin[1])


def _same(a, b):
    if isinstance(b, float) or isinstance(a, float):
        return a is not None and b is not None and abs(a - b) <= 1e-6
    if isinstance(b, (list, tuple)):
        return a is not None and len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return a == b


def script_check(run, params=None):
    """Replay the script on the ledger: every decision must be the one the script makes at that tick."""
    params = params or contract_params()
    deadline, stale_abort = params["mission"]["transit_deadline_sim_s"], params["freshness"]["stale_abort_sim_s"]
    decisions = decisions_of(run)
    out = {"contract": SCRIPT_CONTRACT, "run": Path(run).name, "decisions": len(decisions), "reproduced": 0,
           "violations": [], "probe_stops": 0, "goal_phase": False, "abort": None, "stale_decisions": 0, "ok": False}
    if not decisions:
        out["violations"].append({"why": "no_decisions"})
        return out
    phase, leg, stop_since, stale_since = "observe", 0, None, None
    start = decisions[0]["sim_s"]
    origin, goal = decisions[0]["origin"], decisions[0]["goal"]
    for i, rec in enumerate(decisions):
        sim, d = rec["sim_s"], rec["decision"]

        def bad(why):
            out["violations"].append({"index": i, "sim_s": sim, "why": why})
        if out["abort"] is not None:
            bad("decision_after_abort")
            continue
        if d.get("state") == "ABORT":
            reason = str(d.get("reason"))
            if reason == "transit_deadline":
                ok = sim - start > deadline - DECISION_TICK_S
            elif reason.startswith(STALE_ABORT):
                stale_since = sim if stale_since is None else stale_since
                ok = d.get("stale") is not None and sim - stale_since > stale_abort - 1e-9
            else:
                ok = reason in ABORT_REASONS
            out["abort"] = reason
            if ok:
                out["reproduced"] += 1
            else:
                bad("abort:" + reason)
            continue
        if sim - start > deadline + 1e-9:
            bad("past_transit_deadline")
        if d.get("stale"):
            out["stale_decisions"] += 1
            stale_since = sim if stale_since is None else stale_since
            if sim - stale_since > stale_abort + 1e-9:
                bad("stale_past_abort_time")
            expect = {"state": "HOLD", "action": "HOLD", "frozen_yaw": True, "kind": "stale", "reason": d["stale"]}
        else:
            stale_since = None
            target = rec["target"]
            if phase == "observe" and sim >= OBSERVE_END_SIM_S:
                phase, leg = "leg", 1
            if phase == "leg" and math.dist(target, _leg_end(leg, origin, goal)) < 1e-6:
                if leg > PROBE_STOPS:
                    phase = "at_goal"
                    out["goal_phase"] = True
                else:
                    phase, stop_since = "stop", sim
                    out["probe_stops"] += 1
            if phase == "stop" and sim - stop_since >= PROBE_HOLD_S - 1e-9:
                phase, leg = "leg", leg + 1
            if phase in ("observe", "stop"):
                expect = {"state": "HOLD", "action": "HOLD", "frozen_yaw": False, "kind": "v2_" + phase,
                          "reason": "v2_" + phase}
            elif phase == "at_goal":
                expect = {"state": "NORMAL", "action": "HOLD", "frozen_yaw": False, "kind": "at_goal", "reason": "at_goal"}
            else:
                end = _leg_end(leg, origin, goal)
                expect = {"state": "NORMAL", "action": "TRANSLATE", "frozen_yaw": False, "kind": "v2_leg",
                          "reason": "v2_leg_%d" % leg, "heading": HEADING_ENU, "end": list(end),
                          "length": math.dist(target, end)}
        differs = sorted(k for k, v in expect.items() if not _same(d.get(k), v))
        if differs:
            bad("differs:" + ",".join(differs))
        else:
            out["reproduced"] += 1
    out["ok"] = not out["violations"]
    return out


# ---- truth ------------------------------------------------------------------------------------------------------------
def rotation(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Truth:
    """The flight's truth ledger: the vehicle's pose and each obstacle's position, interpolated in time."""

    def __init__(self, run, obstacles):
        rows = [r for r in C6.jsonl(Path(run) / "p9/truth_poses.jsonl") if VEHICLE in r["poses"]]
        self.t = np.array([r["stamp_ns"] / 1e9 for r in rows])
        self.pos = np.array([r["poses"][VEHICLE]["position"] for r in rows]).reshape(-1, 3)
        self.q = np.array([r["poses"][VEHICLE]["q_wxyz"] for r in rows]).reshape(-1, 4)
        self.obstacles = {ob["id"]: C6.truth(run, ob["id"]) for ob in obstacles}

    def vehicle(self, t):
        """(position, rotation matrix) at t: the position interpolated, the attitude of the nearest sample."""
        p = np.array([np.interp(t, self.t, self.pos[:, k]) for k in range(3)])
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        i = i - 1 if abs(self.t[i - 1] - t) <= abs(self.t[i] - t) else i
        return p, rotation(self.q[i])

    def attitude(self, t):
        """The vehicle's attitude at t (w, x, y, z), interpolated by slerp between the two truth samples around it."""
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        t0, t1 = self.t[i - 1], self.t[i]
        a = float(np.clip((t - t0) / (t1 - t0), 0.0, 1.0)) if t1 > t0 else 0.0
        q0, q1 = self.q[i - 1] / np.linalg.norm(self.q[i - 1]), self.q[i] / np.linalg.norm(self.q[i])
        dot = float(q0 @ q1)
        if dot < 0.0:
            q1, dot = -q1, -dot
        if dot > 1.0 - 1e-12:  # the same attitude
            q = q0 + a * (q1 - q0)
        else:
            theta = math.acos(dot)
            q = (math.sin((1 - a) * theta) * q0 + math.sin(a * theta) * q1) / math.sin(theta)
        return q / np.linalg.norm(q)

    def lidar(self, t, mount):
        """(position, rotation matrix) of the lidar at t: the vehicle's truth composed with its mount (model frame)."""
        p = np.array([np.interp(t, self.t, self.pos[:, k]) for k in range(3)])
        rot = rotation(self.attitude(t))
        return p + rot @ np.asarray(mount, dtype=float), rot

    def yaw(self, t):
        """The vehicle's true ENU yaw at t."""
        rot = rotation(self.attitude(t))
        return math.atan2(rot[1, 0], rot[0, 0])

    def obstacle(self, name, t):
        ts, xy = self.obstacles[name]
        return np.array([np.interp(t, ts, xy[:, 0]), np.interp(t, ts, xy[:, 1])])

    def airborne(self):
        """[first, last] simulation time with the vehicle at least `AIRBORNE_SENSOR_Z_M` up."""
        up = self.t[self.pos[:, 2] >= AIRBORNE_SENSOR_Z_M]
        return (float(up[0]), float(up[-1])) if len(up) else (math.inf, -math.inf)


def truth_interval(run, obstacles):
    """V2-2: per obstacle, the largest gap between its truth samples while the vehicle is airborne."""
    rows = [r for r in C6.jsonl(Path(run) / "p9/truth_poses.jsonl")
            if VEHICLE in r["poses"] and r["poses"][VEHICLE]["position"][2] > AIRBORNE_TRUTH_Z_M]
    out = {}
    for ob in obstacles:
        stamps = [r["stamp_ns"] for r in rows if ob["id"] in r["poses"]]  # integer ns, as the flight evaluation
        out[ob["id"]] = {"samples": len(stamps),
                         "interval_max_s": max(((b - a) / 1e9 for a, b in zip(stamps, stamps[1:])), default=None)}
    return out


# ---- V2-3 lidar -------------------------------------------------------------------------------------------------------
def lidar(run, obstacles, truth, crit, frames=None, mount=None):
    run = Path(run)
    mount = lidar_mount() if mount is None else mount
    info = read_json(run / "p9/lidar-info.json")
    scans = C6.jsonl(run / "p9/lidar-scans.jsonl")
    if frames is None:
        import gws_format
        frames = {row["seq"]: raw for row, raw in gws_format.read_stream(run / "lidar-stream", decode=True) if raw is not None}
    first, last = truth.airborne()
    count = int(info["count"])
    angles = info["angle_min"] + np.arange(count) * info["angle_step"]
    local = np.stack([np.cos(angles), np.sin(angles), np.zeros(count)])
    per = {ob["id"]: {"beams": 0, "good": 0} for ob in obstacles}
    scanned = missing = 0
    for s in scans:
        t = s["stamp_ns"] / 1e9
        if not first <= t <= last:
            continue
        scanned += 1
        if s["n"] not in frames:
            missing += 1
            continue
        p, rot = truth.lidar(t, mount)  # not the scan row's `pose`, which is link-relative (F-V2-2)
        d = rot @ local
        h = np.hypot(d[0], d[1])
        circles = [(truth.obstacle(ob["id"], t), ob["radius"]) for ob in obstacles]
        with np.errstate(invalid="ignore", divide="ignore"):
            which, flat = C6.ray_circles(p[:2], np.arctan2(d[1], d[0]), circles)
            expected = flat / h
            z = p[2] + expected * d[2]  # a beam that hits nothing is infinite, and its height is not a number
        which = np.where((z >= 0.0) & (z <= E.C["height"]), which, -1)
        measured = np.frombuffer(frames[s["n"]], dtype="<f4").astype(float)
        for k, ob in enumerate(obstacles):
            hit = which == k
            inner = hit & np.roll(hit, 1) & np.roll(hit, -1) & np.roll(hit, 2) & np.roll(hit, -2) \
                & (expected >= info["range_min"]) & (expected < info["range_max"])
            per[ob["id"]]["beams"] += int(inner.sum())
            per[ob["id"]]["good"] += int((np.abs(measured[inner] - expected[inner]) <= crit["K-3_lidar_beam_error_m_max"]).sum())
    for v in per.values():
        v["fraction"] = v["good"] / v["beams"] if v["beams"] else None
    met = scanned > 0 and missing == 0 and all(v["beams"] > 0 and v["fraction"] >= crit["K-3_lidar_beams_fraction_min"]
                                                for v in per.values())
    return {"scans": scanned, "scans_without_ranges": missing, "per_obstacle": per, "met": bool(met)}


# ---- V2-4 depth -------------------------------------------------------------------------------------------------------
def camera_info(run):
    info = read_json(Path(run) / "source/camera-info.json")
    k = info.get("k") or info.get("K") or info["fields"]["k"]
    return {"fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5]}


def depth_prediction(cam, rot, centre, radius, circles, k, zones, intr):
    """(column, row, predicted depth) of obstacle k's nearest surface, or None outside E-8's depth coverage."""
    v = centre - cam[:2]
    dist = float(np.hypot(*v))
    if dist <= radius:
        return None
    rel_c = np.array([v[0], v[1], 0.0]) @ rot  # the centre at camera height, in the body axes (forward, left, up)
    if rel_c[0] <= 0:
        return None
    half = math.atan2(abs(rel_c[1]), rel_c[0]) + math.asin(min(1.0, radius / dist))
    near = dist - radius
    lo, hi = zones["depth_range_m"]
    if half > zones["depth_half_angle_rad"] or not lo <= near <= hi:
        return None
    which, _ = C6.ray_circles(cam[:2], np.array([math.atan2(v[1], v[0])]), circles)
    if which[0] != k:
        return None
    point = centre - radius * v / dist
    rel = np.array([point[0] - cam[0], point[1] - cam[1], 0.0]) @ rot
    column = intr["cx"] - intr["fx"] * rel[1] / rel[0]
    row = intr["cy"] - intr["fy"] * rel[2] / rel[0]
    return column, row, float(rel[0])


def depth(run, obstacles, truth, crit, zones, images=None):
    import p3_stream_eval
    run = Path(run)
    intr = camera_info(run)
    offset = np.array(read_json(OPTICAL_ORIGIN)["optical_origin_base_flu_m"], dtype=float)
    if images is None:
        index = C6.jsonl(run / "sensors/depth-index.jsonl")
        images = ((row["acquisition_stamp_ns"] / 1e9, image) for row, image in p3_stream_eval.read_frames(run, index)
                  if image is not None)
    first, last = truth.airborne()
    per = {ob["id"]: {"frames": 0, "good": 0} for ob in obstacles}
    seen = 0
    for t, image in images:
        if not first <= t <= last:
            continue
        seen += 1
        p, rot = truth.vehicle(t)
        cam = p + rot @ offset
        circles = [(truth.obstacle(ob["id"], t), ob["radius"]) for ob in obstacles]
        for k, ob in enumerate(obstacles):
            pred = depth_prediction(cam, rot, circles[k][0], ob["radius"], circles, k, zones, intr)
            if pred is None:
                continue
            column, row, expected = pred
            c, r = int(round(column)), int(round(row))
            if not (0 <= c < image.shape[1] and 0 <= r < image.shape[0]):
                continue
            values = image[max(0, r - DEPTH_HALF_ROWS):r + DEPTH_HALF_ROWS + 1, c]
            values = values[np.isfinite(values) & (values > 0)]
            per[ob["id"]]["frames"] += 1
            per[ob["id"]]["good"] += int(len(values) > 0 and abs(float(np.median(values)) - expected)
                                         <= crit["K-4_depth_error_m_max"])
    for v in per.values():
        v["fraction"] = v["good"] / v["frames"] if v["frames"] else None
    checked = sum(v["frames"] for v in per.values())
    met = checked > 0 and all(v["fraction"] is None or v["fraction"] >= crit["K-4_depth_frames_fraction_min"]
                              for v in per.values())
    return {"frames_airborne": seen, "frames_checked": checked, "per_obstacle": per, "met": bool(met)}


# ---- V2-5 E-10 --------------------------------------------------------------------------------------------------------
def tracker_outputs(decisions):
    """[(tracker time, tracks)], one per tracker output the control node held: the tracks' own time, or the lidar
    health's (the time of the tracker's last update) when there were none."""
    out = {}
    for rec in decisions:
        tracks = rec.get("tracks") or []
        tau = tracks[0]["sim_s"] if tracks else (rec.get("lidar_health") or {}).get("sim_s")
        if tau is not None and tau not in out:
            out[tau] = tracks
    return sorted(out.items())


def tracking(run, obstacles, truth, decisions, params):
    """E-10 against truth at each tracker output (the definitions of `p9_tracking_accuracy.py`), the lidar's pose from
    truth and its mount (F-V2-2)."""
    limits, zones = params["tracking_requirement"], params["blind_zones"]
    mount = lidar_mount(params)
    rows, intervals, open_ = [], [], {}

    def close(name):
        iv = open_.pop(name)
        intervals.append(iv)
    for tau, tracks in tracker_outputs(decisions):
        p, rot = truth.lidar(tau, mount)
        sensor, yaw = p[:2], math.atan2(rot[1, 0], rot[0, 0])
        circles = [(truth.obstacle(ob["id"], tau), ob["radius"]) for ob in obstacles]
        confirmed = [t for t in tracks if t["status"] == "CONFIRMED"]
        for k, ob in enumerate(obstacles):
            centre = circles[k][0]
            d = centre - sensor
            bearing = math.atan2(d[1], d[0])
            off = (bearing - yaw + math.pi) % (2 * math.pi) - math.pi
            rng = float(np.hypot(*d))
            visible = (rng <= limits["range_m"] and rng - ob["radius"] >= zones["lidar_range_m"][0]
                       and abs(off) <= zones["lidar_half_angle_rad"]
                       and C6.ray_circles(sensor, np.array([bearing]), circles)[0][0] == k)
            if not visible:
                if ob["id"] in open_:
                    close(ob["id"])
                continue
            iv = open_.setdefault(ob["id"], {"obstacle": ob["id"], "start_sim_s": tau, "end_sim_s": tau,
                                             "confirmed_sim_s": None, "latency_s": None, "blind_ids": []})
            iv["end_sim_s"] = tau
            iv["blind_ids"] = sorted(set(iv["blind_ids"]) | {t["id"] for t in tracks if t["status"] != "CONFIRMED"})
            if iv["confirmed_sim_s"] is None:
                match = [t for t in confirmed if math.dist(t["position"], centre) <= CONFIRM_MATCH_M]
                if match:
                    tr = min(match, key=lambda t: math.dist(t["position"], centre))
                    own = tr.get("confirmed_sim_s")
                    when = tau if own is None or tr["id"] in iv["blind_ids"] else max(iv["start_sim_s"], min(tau, own))
                    iv.update(confirmed_sim_s=when, latency_s=when - iv["start_sim_s"])
            near = [t for t in confirmed if math.dist(t["position"], centre) <= ERROR_MATCH_M]
            if near:
                tr = min(near, key=lambda t: math.dist(t["position"], centre))
                _, vel = E.state(ob, [tau])
                accel = float(np.hypot(*E.accel(ob, np.arange(tau - 2.0, tau + 1e-9, 0.1)).T).max())
                rows.append((math.dist(tr["position"], centre), math.dist(tr["velocity"], vel[0]),
                             abs(tr["radius"] - ob["radius"]), accel < 1e-9))
    for name in list(open_):
        close(name)
    for iv in intervals:
        iv["missed"] = (iv["latency_s"] > limits["confirm_within_s"] if iv["latency_s"] is not None
                        else iv["end_sim_s"] - iv["start_sim_s"] > limits["confirm_within_s"])

    def p95(a):
        return round(float(np.percentile(a, 95)), 4) if len(a) else None
    a = np.array([r[:3] for r in rows]).reshape(-1, 3)
    steady = np.array([r[3] for r in rows], dtype=bool)
    latencies = [iv["latency_s"] for iv in intervals if iv["latency_s"] is not None]
    out = {"limits": limits, "tracker_outputs": len(tracker_outputs(decisions)), "samples": len(rows),
           "intervals": [{k: v for k, v in iv.items() if k != "blind_ids"} for iv in intervals],
           "confirmations": len(latencies), "confirmation_max_s": max(latencies, default=None),
           "missed_intervals": sum(iv["missed"] for iv in intervals)}
    for name, m in (("all", np.ones(len(a), dtype=bool)), ("steady", steady)):
        out[name] = {"position_p95_m": p95(a[m, 0]), "velocity_p95_m_s": p95(a[m, 1]), "radius_p95_m": p95(a[m, 2])}
    s = out["all"]
    out["met"] = bool(rows and latencies and not out["missed_intervals"]
                      and out["confirmation_max_s"] <= limits["confirm_within_s"]
                      and s["position_p95_m"] <= limits["position_p95_m"]
                      and s["velocity_p95_m_s"] <= limits["velocity_p95_m_s"]
                      and s["radius_p95_m"] <= limits["radius_p95_m"])
    return out


# ---- V2-6 E-11 --------------------------------------------------------------------------------------------------------
def braking(truth, decisions):
    """The M1 rule on the ledger and the truth: HOLD directly after NORMAL is a braking event if the entry speed is at
    least 0.15 m/s; each must stop within the A1 limits. The probe stops (v2_stop after v2_leg) must all be events."""
    t, xy = truth.t, truth.pos[:, :2]
    half, lim = B.LIMITS["speed_half_window_s"], B.LIMITS
    events, probes, prev = [], [], None
    for rec in decisions:
        d = rec["decision"]
        state = d.get("state")
        if state == "HOLD" and prev is not None and prev["state"] == "NORMAL":
            t0 = rec["sim_s"]
            probe = d.get("kind") == "v2_stop" and prev.get("kind") == "v2_leg"
            i0 = int(np.searchsorted(t, t0))
            event = None
            if i0 < len(t) - 1:
                v0 = B.speed_at(t, xy, i0, half)
                if v0 >= lim["entry_speed_min_m_s"]:
                    j = i0
                    while j < len(t) - 1 and B.speed_at(t, xy, j, half) > lim["stop_speed_m_s"]:
                        j += 1
                    w = (t >= t0) & (t <= t0 + lim["displacement_window_s"])
                    event = {"decision_sim_s": t0, "kind": d.get("kind"), "reason": d.get("reason"), "probe": probe,
                             "entry_speed_m_s": v0, "t_stop_s": float(t[j] - t0),
                             "d_stop_m": float(np.linalg.norm(xy[j] - xy[i0])),
                             "d_max_m": float(np.linalg.norm(xy[w] - xy[i0], axis=1).max())}
                    event["met"] = event["t_stop_s"] <= lim["t_stop_s_max"] and event["d_stop_m"] <= lim["d_stop_m_max"]
                    events.append(event)
            if probe:
                probes.append({"decision_sim_s": t0, "event": event is not None})
        if state is not None:
            prev = d
    met = all(e["met"] for e in events) and len(probes) == PROBE_STOPS and all(p["event"] for p in probes)
    return {"limits": lim, "events": events, "probe_stops": probes, "met": bool(met)}


# ---- the flight -------------------------------------------------------------------------------------------------------
def flight_state(run):
    """V2-0 from the P9 assessment and the classification record."""
    run = Path(run)
    assessment = read_json(run / "p9/flight-assessment.json") if (run / "p9/flight-assessment.json").exists() else {}
    path = run / FLIGHT_RECORD  # where the P9 sequencer writes the classification (F-V2-1)
    record = read_json(path) if path.exists() else {}
    classes = record.get("classes") or {}
    out = {"validity": assessment.get("validity"), "stop_reasons": assessment.get("stop_reasons"),
           "outcome": record.get("outcome"), "safety_events": classes.get("safety_events"),
           "safety_unverified": classes.get("safety_unverified"), "integrity_events": classes.get("integrity_events"),
           "v2_script_ok": (assessment.get("v2_script") or {}).get("ok")}
    out["met"] = bool(assessment and record and out["validity"] == "valid" and not out["stop_reasons"]
                      and not out["safety_events"] and not out["safety_unverified"] and not out["integrity_events"]
                      and out["v2_script_ok"] is True)
    return out


def heading(truth, decisions):
    """Descriptive (credits nothing): PX4's yaw as the stack held it (`vehicle_yaw`) minus the true yaw, per decision
    while airborne; F-HD-1's offset is about -0.10 rad without F1."""
    first, last = truth.airborne()
    diffs = [(rec["vehicle_yaw"] - truth.yaw(rec["sim_s"]) + math.pi) % (2 * math.pi) - math.pi for rec in decisions
             if rec.get("vehicle_yaw") is not None and rec.get("sim_s") is not None and first <= rec["sim_s"] <= last]
    a = np.array(diffs, dtype=float)
    return {"decisions": len(a), "mean_rad": round(float(a.mean()), 5) if len(a) else None,
            "sd_rad": round(float(a.std()), 5) if len(a) else None,
            "largest_abs_rad": round(float(np.abs(a).max()), 5) if len(a) else None}


def evaluate(run, frames=None, images=None):
    run = Path(run)
    summary = read_json(run / "summary.json")
    item = (summary.get("p9") or {}).get("item")
    scenario = scenario_by_id(item)
    if scenario.get("kind") != "v2":
        raise ValueError("%s is not a V2 world" % item)
    if scenario["boxes"]:
        raise ValueError("the V2 worlds have no boxes; this evaluation does not cast rays against them")
    obstacles, crit, params = scenario["obstacles"], read_json(C6_PLAN)["criteria"], contract_params()
    evaluation = read_json(run / "p9-evaluation.json")
    truth = Truth(run, obstacles)
    decisions = decisions_of(run)
    out = {"contract": CONTRACT, "run": run.name, "item": item, "scenario_sha256": scenario["sha256"],
           "frozen_manifest_sha256": summary.get("frozen_manifest_sha256"),
           "evaluator_sha256": {p.relative_to(REPO).as_posix(): digest(p) for p in EVALUATOR_FILES},
           "c6_plan_sha256": digest(C6_PLAN), "stack_params_sha256": digest(STACK_PARAMS),
           "flight_evaluation_sha256": digest(run / "p9-evaluation.json"), "airborne_sim_s": list(truth.airborne())}
    out["V2-0"] = flight_state(run)
    k1 = C6.motion(run, obstacles, crit)
    out["V2-1"] = {"per_obstacle": k1, "met": all(v["samples"] > 0 and v["max_error_m"] <= crit["K-1_motion_error_m_max"]
                                                 for v in k1.values())}
    interval = truth_interval(run, obstacles)
    out["V2-2"] = {"per_obstacle": interval, "flight_evaluation_vehicle_s": (evaluation.get("safety") or {}).get("truth_interval_max_s"),
                   "met": all(v["interval_max_s"] is not None and v["interval_max_s"] <= 0.05 for v in interval.values())}
    out["V2-3"] = lidar(run, obstacles, truth, crit, frames)
    out["V2-4"] = depth(run, obstacles, truth, crit, params["blind_zones"], images)
    out["V2-5"] = tracking(run, obstacles, truth, decisions, params)
    out["V2-6"] = braking(truth, decisions)
    rtf = (evaluation.get("rtf") or {}).get("rtf")
    out["V2-7"] = {"rtf": rtf, "met": rtf is not None and rtf >= crit["K-6_rtf_mean_min"]}
    out["met"] = {k: bool(out[k]["met"]) for k in ("V2-0", "V2-1", "V2-2", "V2-3", "V2-4", "V2-5", "V2-6", "V2-7")}
    out["passed"] = all(out["met"].values())
    out["descriptive"] = {"heading_vs_truth": heading(truth, decisions)}
    return out


def finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    if isinstance(value, np.generic):
        return finite(value.item())
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path)
    args = parser.parse_args(argv)
    output = args.run / OUTPUT
    if output.exists():
        raise SystemExit("A V2 evaluation exists; the first evaluation is retained")
    try:
        result = evaluate(args.run)
    except Exception as exc:  # incomplete evidence is recorded as not passed, never missing
        result = {"contract": CONTRACT, "run": args.run.name, "passed": False,
                  "error": type(exc).__name__ + ":" + str(exc)[:400]}
    with output.open("x") as stream:
        stream.write(json.dumps(finite(result), indent=1, sort_keys=True, allow_nan=False) + "\n")
    print("passed" if result["passed"] else "not passed", json.dumps(result.get("met")), flush=True)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
