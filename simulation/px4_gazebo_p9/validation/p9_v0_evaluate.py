"""P9 V0 evaluator (plan `configs/p9_v0_plan.json`): run records, limits and the D3 decision.

Independent of the runner: it reads only the files a run left behind and imports neither the runner nor the asset
generator. The lidar stream is checked by the independent Recorder V2 evaluator `stream_eval_v2`; its frames are read
with the verifying reader `gws_format.read_stream` for the range checks and the codec measurement. Process exits are
classified by the frozen P3 classifier.

The L-5 geometry, as P3 did it: the boxes and the ground come from the world SDF the run loaded, the lidar mount and
scan parameters from the model SDF it loaded (both cross-checked against the plan in V-7), and the vehicle pose from
the simulator's own truth (`source/poses.jsonl`). The analytic range of every beam is a 3D ray from that sensor pose
against every box and the ground; a beam belongs to a box only if the box is its first hit inside the range limits.
The scan's own `world_pose` is compared descriptively and never used. Time bases and the stall and configuration
rules are the plan's `definitions`.

  run RUN_DIR [--out PATH]                 one run record (validity V-1..V-7, metrics, per-run limits)
  report --records R... --out PATH         the configuration-level limits and the decision rule

Every output is created exclusively: an existing record is never overwritten.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "simulation/px4_gazebo/validation"), str(REPO / "tools/evidence_recorder")]
from p3_process_exit import classify  # noqa: E402  (frozen P3, read-only)
import gws_codecs  # noqa: E402
import gws_format  # noqa: E402
import stream_eval_v2  # noqa: E402

CONTRACT = "p9-v0-run-record-v1"
REPORT_CONTRACT = "p9-v0-report-v1"
RENDERER = "D3D12 (NVIDIA GeForce RTX 4060 Laptop GPU)"


def jsonl(path):
    path = Path(path)
    if not path.exists():
        return None
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def load(path):
    path = Path(path)
    return json.loads(path.read_text()) if path.exists() else None


def pct(values, p):
    values = sorted(values)
    if not values:
        return None
    k = (len(values) - 1) * p / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return values[lo] + (values[hi] - values[lo]) * (k - lo)


# ---- timing ----------------------------------------------------------------------------------------------------------
def clock_metrics(rows, begin, end, stall_below):
    """RTF and stalls from the native clock rows inside the window (plan `definitions`, D-4 to D-7).

    An interval is the time between two consecutive retained clock rows; its RTF is simulated over wall seconds. A
    stalled interval has RTF below `stall_below`. A maximal run of consecutive stalled intervals is one stall; its
    duration is the sum of their wall durations. The stall rate counts stalled intervals (the P7-E/P8 unit).
    """
    rows = [r for r in rows if begin <= r["sim_s"] <= end]
    if len(rows) < 2:
        return {"rows": len(rows), "rtf_mean": None}
    steps = []
    for a, b in zip(rows, rows[1:]):
        wall = (b["receipt_monotonic_ns"] - a["receipt_monotonic_ns"]) / 1e9
        if wall > 0:
            steps.append({"rtf": (b["sim_s"] - a["sim_s"]) / wall, "wall_s": wall, "sim_from_s": a["sim_s"], "sim_s": b["sim_s"]})
    wall = (rows[-1]["receipt_monotonic_ns"] - rows[0]["receipt_monotonic_ns"]) / 1e9
    stalls, current = [], None
    for s in steps:
        if s["rtf"] < stall_below:
            if current is None:
                current = {"from_sim_s": s["sim_from_s"], "intervals": 0, "wall_s": 0.0}
            current["intervals"] += 1
            current["wall_s"] += s["wall_s"]
            current["to_sim_s"] = s["sim_s"]
        elif current is not None:
            stalls.append(current)
            current = None
    if current is not None:
        stalls.append(current)
    intervals = sum(s["intervals"] for s in stalls)
    worst = min(steps, key=lambda s: s["rtf"]) if steps else None
    return {"rows": len(rows), "intervals": len(steps), "window_wall_s": wall,
            "rtf_mean": (rows[-1]["sim_s"] - rows[0]["sim_s"]) / wall if wall > 0 else None,
            "rtf_min_interval": worst and worst["rtf"], "rtf_min_at_sim_s": worst and worst["sim_s"],
            "stall_intervals": intervals, "stalls": len(stalls), "stall_wall_s_total": sum(s["wall_s"] for s in stalls),
            "longest_stall_wall_s": max((s["wall_s"] for s in stalls), default=0.0),
            "stall_intervals_per_100_wall_s": 100.0 * intervals / wall if wall > 0 else None,
            "stall_list": stalls[:50],
            "wall_bounds_monotonic_s": [rows[0]["receipt_monotonic_ns"] / 1e9, rows[-1]["receipt_monotonic_ns"] / 1e9]}


def stream_metrics(rows, begin, end):
    """Source-side delivery from sensor stamps (simulation seconds) inside the window."""
    rows = [r for r in rows if begin <= r["stamp_ns"] / 1e9 <= end]
    stamps = [r["stamp_ns"] / 1e9 for r in rows]
    out = {"frames": len(rows), "delivered_hz": None, "source_gap_sim_s_max": None,
           "non_increasing": sum(1 for a, b in zip(stamps, stamps[1:]) if b <= a)}
    if len(stamps) >= 2 and stamps[-1] > stamps[0]:
        out["delivered_hz"] = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        out["source_gap_sim_s_max"] = max(b - a for a, b in zip(stamps, stamps[1:]))
    seqs = [r.get("seq") for r in rows]
    if seqs and all(isinstance(s, int) for s in seqs):
        out["sequence_jumps"] = sum(1 for a, b in zip(seqs, seqs[1:]) if b != a + 1)
    return out


def ros_metrics(rows, begin, end):
    """What the ROS consumer received for the stamps inside the window, and its longest receipt gap (wall)."""
    rows = [r for r in rows if begin <= r["stamp_ns"] / 1e9 <= end]
    receipts = [r["receipt_monotonic_ns"] / 1e9 for r in rows]
    span = end - begin
    return {"messages": len(rows), "ros_hz": len(rows) / span if span > 0 else None,
            "receipt_stall_wall_s_max": max((b - a for a, b in zip(receipts, receipts[1:])), default=None)}


def resource_metrics(rows, bounds):
    lo, hi = bounds
    rows = [r for r in rows if lo - 1.0 <= r["monotonic_s"] <= hi + 1.0]
    out = {"samples": len(rows), "cpu_fraction": {}, "rss_kb_max": {}}
    if len(rows) >= 2:
        a, b = rows[0], rows[-1]
        span = b["monotonic_s"] - a["monotonic_s"]
        for name in a["processes"]:
            if name in b["processes"] and span > 0:
                out["cpu_fraction"][name] = (b["processes"][name]["cpu_s"] - a["processes"][name]["cpu_s"]) / span
    for r in rows:
        for name, p in r["processes"].items():
            out["rss_kb_max"][name] = max(out["rss_kb_max"].get(name, 0), p["rss_kb"])
    out["mem_available_kb_min"] = min((r["mem_available_kb"] for r in rows), default=None)
    out["load1_max"] = max((r["loadavg"][0] for r in rows), default=None)
    return out


def gpu_metrics(path):
    path = Path(path)
    if not path.exists():
        return {"available": False}
    mem, util = [], []
    for line in path.read_text().splitlines():
        parts = [p.strip() for p in line.split(",")]
        try:
            mem.append(float(parts[1]))
            util.append(float(parts[2]))
        except (IndexError, ValueError):
            continue
    return {"available": bool(mem), "samples": len(mem), "memory_used_mib_max": max(mem, default=None),
            "utilization_percent_mean": statistics.fmean(util) if util else None}


# ---- geometry from the SDF files the run loaded (independent of the asset generator) --------------------------------
def pose6(text):
    v = [float(x) for x in (text or "0 0 0 0 0 0").split()]
    if len(v) != 6:
        raise ValueError("pose needs six values")
    return v


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(q_wxyz):
    w, x, y, z = (float(v) for v in q_wxyz)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def world_geometry(text, vehicle_name):
    """Boxes, the ground plane height and the vehicle include, as the world SDF declares them."""
    w = ET.fromstring(text).find("world")
    out = {"world": w.get("name"), "boxes": [], "ground_z_m": None, "vehicle": None, "unsupported": []}
    for m in w.findall("model"):
        mp = pose6(m.findtext("pose"))
        for link in m.findall("link"):
            lp = pose6(link.findtext("pose"))
            for kind in ("visual", "collision"):
                for part in link.findall(kind):
                    g, pp = part.find("geometry"), pose6(part.findtext("pose"))
                    if any(abs(a) > 1e-12 for a in mp[3:] + lp[3:] + pp[3:]):
                        out["unsupported"].append("%s/%s rotated" % (m.get("name"), part.get("name")))
                        continue
                    centre = [mp[i] + lp[i] + pp[i] for i in range(3)]
                    if g.find("box") is not None and kind == "visual":
                        out["boxes"].append({"name": m.get("name"), "static": (m.findtext("static") or "").strip() == "true",
                                             "center_m": centre, "size_m": [float(v) for v in g.findtext("box/size").split()],
                                             "collision_size_m": [float(v) for v in (m.findtext("link/collision/geometry/box/size") or "").split()]})
                    elif g.find("plane") is not None and kind == "visual":
                        if [float(v) for v in (g.findtext("plane/normal") or "0 0 1").split()] == [0.0, 0.0, 1.0]:
                            out["ground_z_m"] = centre[2] if out["ground_z_m"] is None else min(out["ground_z_m"], centre[2])
    for inc in w.findall("include"):
        if inc.findtext("name") == vehicle_name:
            out["vehicle"] = {"uri": (inc.findtext("uri") or "").strip(), "pose": pose6(inc.findtext("pose"))}
    return out


def lidar_mount(text, link_name, sensor_name):
    """The lidar link and sensor poses (model frame) and scan parameters, as the model SDF declares them."""
    model = ET.fromstring(text).find("model")
    link = next((l for l in model.findall("link") if l.get("name") == link_name), None)
    if link is None:
        return None
    sensor = next((s for s in link.findall("sensor") if s.get("name") == sensor_name), None)
    if sensor is None or (link.find("pose") is not None and link.find("pose").get("relative_to")):
        return None
    lp, sp = pose6(link.findtext("pose")), pose6(sensor.findtext("pose"))
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(*lp[3:]) @ rpy_matrix(*sp[3:])
    t[:3, 3] = np.array(lp[:3]) + rpy_matrix(*lp[3:]) @ np.array(sp[:3])

    def num(path):
        return float(sensor.findtext(path))
    return {"type": sensor.get("type"), "link_pose": lp, "sensor_pose": sp, "model_T_sensor": t.tolist(),
            "topic": (sensor.findtext("topic") or "").strip(), "update_rate": num("update_rate"),
            "samples": int(sensor.findtext("ray/scan/horizontal/samples")),
            "min_angle": num("ray/scan/horizontal/min_angle"), "max_angle": num("ray/scan/horizontal/max_angle"),
            "range_min": num("ray/range/min"), "range_max": num("ray/range/max"), "noise_stddev": num("ray/noise/stddev"),
            "vertical": sensor.find("ray/scan/vertical") is not None}


def lidar_spec(plan, name):
    """The plan's lidar parameters with the configuration's own overrides (V0b: samples, angles)."""
    return dict(plan["lidar"], **plan["configurations"][name].get("lidar", {}))


def geometry_consistency(run, plan, config, lidar=None):
    """V-7 geometry: the loaded world and model SDF state exactly the plan's boxes, vehicle, mount and scan."""
    spec, lidar, failures = plan["world"], lidar or plan["lidar"], []
    path = run / "world" / (spec["name"] + ".sdf")
    if not path.exists():
        return {"passed": False, "failures": ["world_sdf_missing"]}
    world = world_geometry(path.read_text(), spec["vehicle_name"])
    planned = {b["name"]: ([b["center"][0], b["center"][1], spec["box_center_height_m"]],
                           [b["size"][0], b["size"][1], spec["box_height_m"]]) for b in spec["boxes"]}
    found = {b["name"]: b for b in world["boxes"]}
    if world["world"] != spec["name"]:
        failures.append("world_name")
    if set(found) != set(planned) or len(found) != len(world["boxes"]):
        failures.append("box_set")
    for name, (centre, size) in planned.items():
        b = found.get(name)
        if b is None or not b["static"] or not np.allclose(b["center_m"], centre, atol=1e-9) \
                or not np.allclose(b["size_m"], size, atol=1e-9) or b["collision_size_m"] != b["size_m"]:
            failures.append("box:" + name)
    if world["unsupported"]:
        failures.append("unsupported_geometry")
    if world["ground_z_m"] is None:
        failures.append("ground_plane")
    vehicle = world["vehicle"]
    if vehicle is None or vehicle["uri"] != "model://" + config["model"] \
            or not np.allclose(vehicle["pose"], spec["vehicle_pose_world"], atol=1e-9):
        failures.append("vehicle_include")
    mount = None
    if config["lidar_hz"]:
        model = run / "world/models" / config["model"] / "model.sdf"
        mount = lidar_mount(model.read_text(), lidar["link"], lidar["sensor"]) if model.exists() else None
        if mount is None:
            failures.append("lidar_mount_missing")
        else:
            expect = {"type": "gpu_lidar", "topic": lidar["gz_topic"], "update_rate": float(config["lidar_hz"]),
                      "samples": int(lidar["samples"]), "min_angle": lidar["min_angle_rad"], "max_angle": lidar["max_angle_rad"],
                      "range_min": lidar["range_min_m"], "range_max": lidar["range_max_m"],
                      "noise_stddev": lidar["noise_stddev_m"], "vertical": False}
            failures += ["lidar:" + k for k, v in expect.items() if mount[k] != v]
            if not np.allclose(mount["link_pose"], lidar["link_pose_model"], atol=1e-9) \
                    or not np.allclose(mount["sensor_pose"], lidar["sensor_pose_link"], atol=1e-9):
                failures.append("lidar_pose")
    return {"passed": not failures, "failures": failures, "ground_z_m": world["ground_z_m"], "boxes": world["boxes"],
            "mount": mount}


# ---- lidar geometry: 3D rays against the boxes and the ground ---------------------------------------------------------
def ray_aabb(origin, dirs, lo, hi):
    """Entry distance of each ray (rows of `dirs`) from `origin` into the box [lo, hi]; inf where it misses."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / dirs
        a, b = (np.asarray(lo) - origin) * inv, (np.asarray(hi) - origin) * inv
    near, far = np.fmin(a, b), np.fmax(a, b)
    for k in range(3):  # a ray parallel to a slab is inside it or misses
        parallel = np.abs(dirs[:, k]) < 1e-12
        inside = lo[k] <= origin[k] <= hi[k]
        near[parallel, k] = -np.inf if inside else np.inf
        far[parallel, k] = np.inf if inside else -np.inf
    t0, t1 = np.max(near, axis=1), np.min(far, axis=1)
    hit = (t0 <= t1) & (t1 > 0)
    return np.where(hit, np.maximum(t0, 0.0), np.inf)


def sensor_pose(vehicle_pose, model_T_sensor):
    """World origin and rotation of the sensor: the truth model pose composed with the declared mount."""
    r, p = quat_matrix(vehicle_pose["q_wxyz"]), np.array(vehicle_pose["position"], dtype=float)
    m = np.array(model_T_sensor)
    return p + r @ m[:3, 3], r @ m[:3, :3]


def first_hits(origin, rot, info, boxes, ground_z, range_min, range_max):
    """{box: [(beam index, analytic range)]}: beams whose first hit (boxes and ground) is that box, inside the limits."""
    angles = info["angle_min"] + np.arange(int(info["count"])) * info["angle_step"]
    dirs = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=1) @ rot.T
    names = [b["name"] for b in boxes]
    t = np.stack([ray_aabb(origin, dirs, np.array(b["center_m"]) - np.array(b["size_m"]) / 2,
                           np.array(b["center_m"]) + np.array(b["size_m"]) / 2) for b in boxes], axis=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = np.where(dirs[:, 2] < -1e-12, (ground_z - origin[2]) / dirs[:, 2], np.inf)
    t = np.concatenate([t, tg[:, None]], axis=1)
    k = np.argmin(t, axis=1)
    best = t[np.arange(len(k)), k]
    out = {}
    for i in np.nonzero((k < len(names)) & (best >= range_min) & (best <= range_max))[0]:
        out.setdefault(names[k[i]], []).append((int(i), float(best[i])))
    return out


def box_check(ranges, hits, names):
    """Per box: the analytic first-hit range against the measured minimum on the same beams."""
    out = {}
    for name in names:
        beams = hits.get(name, [])
        if not beams:
            out[name] = {"in_field": False}
            continue
        measured = [float(ranges[i]) for i, _ in beams if math.isfinite(float(ranges[i]))]
        analytic = min(r for _, r in beams)
        out[name] = {"in_field": True, "beams": len(beams), "analytic_m": analytic,
                     "measured_m": min(measured) if measured else None,
                     "error_m": abs(min(measured) - analytic) if measured else None}
    return out


def nearest_pose(poses, t):
    stamps = [p["stamp_ns"] / 1e9 for p in poses]
    i = int(np.argmin(np.abs(np.array(stamps) - t))) if stamps else None
    return (poses[i], abs(stamps[i] - t)) if i is not None else (None, None)


def vehicle_motion(poses, begin, end):
    """Descriptive: truth translation and rotation drift across the window, and the largest tilt from level."""
    rows = [p for p in poses if begin <= p["stamp_ns"] / 1e9 <= end]
    if len(rows) < 2:
        return {"rows": len(rows)}
    a, b = rows[0]["pose"], rows[-1]["pose"]
    ra, rb = quat_matrix(a["q_wxyz"]), quat_matrix(b["q_wxyz"])
    tilt = max(math.acos(max(-1.0, min(1.0, quat_matrix(p["pose"]["q_wxyz"])[2, 2]))) for p in rows)
    return {"rows": len(rows), "position_m": a["position"],
            "translation_drift_m": float(np.linalg.norm(np.array(b["position"]) - np.array(a["position"]))),
            "rotation_drift_rad": float(math.acos(max(-1.0, min(1.0, (np.trace(ra.T @ rb) - 1) / 2)))),
            "tilt_max_rad": tilt}


def lidar_metrics(run, plan, rows, begin, end, geometry, poses):
    info = load(run / "source/lidar-info.json")
    lim = plan["limits"]["L-5_lidar_data"]
    out = {"info": info, "stream_eval": None, "self_hit_beams": None, "box_checks": 0, "box_error_m_max": None,
           "boxes_not_seen": 0, "in_field": None, "cast_inexact": sum(r.get("cast_inexact", 0) for r in rows),
           "pose_offset_sim_s_max": None, "scan_world_pose_vs_truth": None, "codecs": None}
    ev = stream_eval_v2.evaluate(run / "lidar-stream")
    out["stream_eval"] = {"status": ev["status"], "failures": ev["failures"], "metrics": ev["metrics"]}
    if ev["status"] != "passed" or info is None or not geometry["passed"] or not poses:
        return out
    mount, boxes, names = geometry["mount"], geometry["boxes"], [b["name"] for b in geometry["boxes"]]
    by_n = {r["n"]: r for r in rows}
    frames, self_hit, errors, offsets, last_check = [], 0, [], [], None
    in_field, scan_pos, scan_yaw = set(), [], []
    for index, raw in gws_format.read_stream(run / "lidar-stream", decode=True):
        if raw is None:
            continue
        frames.append(raw)
        row = by_n.get(index["seq"])
        if row is None or not begin <= row["stamp_ns"] / 1e9 <= end:
            continue
        ranges = np.frombuffer(raw, dtype="<f4")
        if ranges.size != int(info["count"]):  # the scan does not match its own info: no geometry check on it
            out["frame_size_mismatch"] = out.get("frame_size_mismatch", 0) + 1
            out["boxes_not_seen"] += len(names)
            continue
        finite = np.isfinite(ranges)
        self_hit += int(np.count_nonzero(finite & (ranges < lim["self_hit_range_m"])))
        t = row["stamp_ns"] / 1e9
        if last_check is None or t - last_check >= lim["check_every_sim_s"]:
            last_check = t
            truth, offset = nearest_pose(poses, t)
            offsets.append(offset)
            out["box_checks"] += 1
            if offset > lim["check_every_sim_s"]:
                out["boxes_not_seen"] += len(names)  # no truth pose near this scan: the check cannot pass
                continue
            origin, rot = sensor_pose(truth["pose"], mount["model_T_sensor"])
            hits = first_hits(origin, rot, info, boxes, geometry["ground_z_m"], info["range_min"], info["range_max"])
            for name, c in box_check(ranges, hits, names).items():
                if c["in_field"]:
                    in_field.add(name)
                    if c["error_m"] is None:
                        out["boxes_not_seen"] += 1
                    else:
                        errors.append(c["error_m"])
                else:
                    out["boxes_not_seen"] += 1  # every declared box must be in the field at every check
            if row.get("pose"):
                scan_pos.append(float(np.linalg.norm(np.array(row["pose"]["position"]) - origin)))
                d = quat_matrix(row["pose"]["q_wxyz"]) @ rot.T
                scan_yaw.append(abs(math.atan2(d[1, 0], d[0, 0])))
    out.update(self_hit_beams=self_hit, box_error_m_max=max(errors, default=None), in_field=sorted(in_field),
               pose_offset_sim_s_max=max(offsets, default=None),
               scan_world_pose_vs_truth={"position_m_max": max(scan_pos, default=None), "yaw_rad_max": max(scan_yaw, default=None)},
               codecs=codec_metrics(frames, len(frames[0]) // 4 if frames else int(info["count"])))
    return out


def codec_metrics(frames, width):
    out = {}
    raw_total = sum(len(f) for f in frames)
    for codec in ("raw", "zlib1", "hds-zlib1"):
        sizes, times, exact = 0, [], True
        for f in frames:
            t0 = time.perf_counter()
            enc = gws_codecs.encode(codec, f, width)
            times.append(time.perf_counter() - t0)
            sizes += len(enc)
            exact = exact and gws_codecs.decode(codec, enc, len(f), width) == f
        out[codec] = {"frames": len(frames), "stored_over_raw": sizes / raw_total if raw_total else None,
                      "encode_ms_p50": pct(times, 50) and pct(times, 50) * 1e3,
                      "encode_ms_p99": pct(times, 99) and pct(times, 99) * 1e3, "round_trip_exact": exact}
    return out


# ---- one run ----------------------------------------------------------------------------------------------------------
def run_record(run):
    run = Path(run)
    s = load(run / "summary.json")
    plan = load(run / "p9_v0_plan.json")
    if s is None or plan is None:
        return {"contract": CONTRACT, "run": str(run), "valid": False, "validity": {"summary": False}}
    timing, validity = plan["timing"], plan["validity"]
    config = plan["configurations"][s["configuration"]]
    hz = config["lidar_hz"]
    v = {}
    r = s.get("renderer") or {}
    v["V-1"] = bool(r.get("identified")) and RENDERER in r.get("strings", []) and all((s["identity"].get("d3d12_pins") or {}).values())
    exits = []
    for p in s.get("processes", []):
        c, reason = classify(p)
        exits.append({"name": p["name"], "required": p.get("required", True), "classification": c, "reason": reason})
    v["V-2"] = bool(exits) and all(e["classification"] == "graceful" for e in exits if e["required"])
    miles = {m["name"]: m for m in s.get("milestones", [])}
    v["V-3"] = (s.get("status") == "completed" and "startup_complete" in miles and "window_end" in miles
                and miles["startup_complete"]["wall_since_start_s"] <= timing["startup_wall_s"]
                and miles["window_end"]["wall_since_start_s"] <= timing["run_wall_deadline_s"])
    probe, counter = load(run / "source/probe-closed.json"), load(run / "ros/counter-closed.json")
    v["V-4"] = (probe is not None and probe.get("error") is None and probe.get("lidar_info_changed") == 0
                and counter is not None and counter.get("error") is None)
    resources = jsonl(run / "resources.jsonl") or []
    mem_min = min((x["mem_available_kb"] * 1024 for x in resources), default=None)
    v["V-5"] = mem_min is not None and mem_min >= validity["mem_abort_floor_bytes"] and s.get("abort_reason") != "mem_available_below_floor"
    begin, end = (s.get("window_sim_s") or [None, None])
    metrics = {}
    if begin is not None:
        stall_below = plan["limits"]["L-2_stalls"]["stall_interval_rtf_below"]
        metrics["clock"] = clock_metrics(jsonl(run / "source/clock.jsonl") or [], begin, end, stall_below)
        metrics["depth"] = stream_metrics(jsonl(run / "source/depth-headers.jsonl") or [], begin, end)
        metrics["depth_ros"] = ros_metrics(jsonl(run / "ros/depth-receipts.jsonl") or [], begin, end)
        bounds = metrics["clock"].get("wall_bounds_monotonic_s")
        metrics["resources"] = resource_metrics(resources, bounds) if bounds else None
        metrics["gpu"] = gpu_metrics(run / "gpu.csv")
    lidar = lidar_spec(plan, s["configuration"])
    geometry = geometry_consistency(run, plan, config, lidar)
    poses = jsonl(run / "source/poses.jsonl") or []
    if begin is not None:
        metrics["vehicle"] = vehicle_motion(poses, begin, end)
    within = plan["limits"]["L-5_lidar_data"]["check_every_sim_s"]
    covered = bool(poses) and begin is not None and poses[0]["stamp_ns"] / 1e9 <= begin + within \
        and poses[-1]["stamp_ns"] / 1e9 >= end - within
    lidar_rows = jsonl(run / "source/lidar-scans.jsonl")
    if hz:
        lidar_rows = lidar_rows or []
        if begin is not None:
            metrics["lidar"] = stream_metrics(lidar_rows, begin, end)
            metrics["lidar_ros"] = ros_metrics(jsonl(run / "ros/lidar-receipts.jsonl") or [], begin, end)
            metrics["lidar_data"] = lidar_metrics(run, plan, lidar_rows, begin, end, geometry, poses)
        closed = (probe or {}).get("recorder_closed") or {}
        v["V-6"] = closed.get("complete") is True and (metrics.get("lidar_data") or {}).get("stream_eval", {}).get("status") == "passed"
        info = load(run / "source/lidar-info.json") or {}
        step = (lidar["max_angle_rad"] - lidar["min_angle_rad"]) / (lidar["samples"] - 1)
        v["V-7"] = (geometry["passed"] and covered
                    and (probe or {}).get("lidar_topic_advertised") is True and info.get("count") == lidar["samples"]
                    and info.get("vertical_count") in (0, 1)
                    and abs(info.get("angle_min", 0) - lidar["min_angle_rad"]) < 1e-5
                    and abs(info.get("angle_max", 0) - lidar["max_angle_rad"]) < 1e-5
                    and abs(info.get("angle_step", 0) - step) < 1e-7
                    and abs(info.get("range_min", 0) - lidar["range_min_m"]) < 1e-6
                    and abs(info.get("range_max", 0) - lidar["range_max_m"]) < 1e-6
                    and (metrics.get("depth") or {}).get("frames", 0) > 0)
    else:
        v["V-6"] = not (run / "lidar-stream").exists()
        v["V-7"] = (geometry["passed"] and (probe or {}).get("lidar_topic_advertised") is False and lidar_rows is None
                    and (metrics.get("depth") or {}).get("frames", 0) > 0)
    metrics["geometry"] = {"passed": geometry["passed"], "failures": geometry["failures"],
                           "ground_z_m": geometry.get("ground_z_m"), "truth_pose_covers_window": covered}
    valid = all(v.values())
    record = {"contract": CONTRACT, "run": run.name, "configuration": s["configuration"], "index": s["index"],
              "lidar_hz": hz, "plan_sha256": s["plan_sha256"], "status": s.get("status"),
              "abort_reason": s.get("abort_reason"), "valid": valid, "validity": v, "process_exits": exits,
              "metrics": metrics, "recorder": (probe or {}).get("recorder_health"), "renderer": r.get("strings"),
              "wall_duration_s": s.get("wall_duration_s"),
              "run_bytes": s.get("run_bytes"), "summary_sha256": hashlib.sha256((run / "summary.json").read_bytes()).hexdigest()}
    record["limits"] = run_limits(record, plan) if valid else None
    return record


def run_limits(record, plan):
    L, m, hz = plan["limits"], record["metrics"], record["lidar_hz"]
    out = {}
    clock = m["clock"]
    out["L-1"] = clock["rtf_mean"] is not None and clock["rtf_mean"] >= L["L-1_rtf"]["run_mean_min"]
    out["L-2"] = clock["longest_stall_wall_s"] <= L["L-2_stalls"]["longest_stall_wall_s_max"]
    d, dr, l3 = m["depth"], m["depth_ros"], L["L-3_depth"]
    out["L-3"] = (d["delivered_hz"] is not None and d["delivered_hz"] >= l3["delivered_hz_min"]
                  and d["source_gap_sim_s_max"] <= l3["source_gap_sim_s_max"] and dr["ros_hz"] >= l3["ros_hz_min"]
                  and dr["receipt_stall_wall_s_max"] is not None and dr["receipt_stall_wall_s_max"] <= l3["ros_receipt_stall_wall_s_max"])
    if hz:
        li, lr, l4 = m["lidar"], m["lidar_ros"], L["L-4_lidar"]
        out["L-4"] = (li["delivered_hz"] is not None and li["delivered_hz"] >= l4["delivered_fraction_of_nominal_min"] * hz
                      and li["source_gap_sim_s_max"] <= l4["source_gap_periods_max"] / hz
                      and lr["ros_hz"] >= l4["ros_fraction_of_nominal_min"] * hz
                      and lr["receipt_stall_wall_s_max"] is not None
                      and lr["receipt_stall_wall_s_max"] <= l4["ros_receipt_stall_wall_s_max"])
        ld, l5 = m["lidar_data"], L["L-5_lidar_data"]
        out["L-5"] = (ld["self_hit_beams"] is not None and ld["self_hit_beams"] <= l5["self_hit_beams_max"]
                      and ld["box_checks"] > 0 and ld["boxes_not_seen"] == 0 and ld["box_error_m_max"] is not None
                      and ld["box_error_m_max"] <= l5["box_range_error_m_max"])
        stream, health, l6 = ld["stream_eval"]["metrics"], record.get("recorder") or {}, L["L-6_recorder"]
        p99 = (health.get("encode_ms") or {}).get("p99")
        out["L-6"] = (stream.get("dropped", 1) <= l6["drops_max"] and health.get("dropped", 1) <= l6["drops_max"]
                      and ld["stream_eval"]["status"] == l6["stream_eval"] and p99 is not None and p99 <= l6["encode_p99_ms_max"])
    return out


# ---- the report ------------------------------------------------------------------------------------------------------
def report(records, plan):
    by = {c: [r for r in records if r["configuration"] == c] for c in plan["configurations"]}
    expected = {c: plan["order"].count(c) for c in plan["configurations"]}
    L = plan["limits"]
    summary = {}
    for c, rows in by.items():
        valid = [r for r in rows if r["valid"]]
        # Configuration level (plan `definitions` D-9): the mean of the run RTF means; stalled intervals pooled over the
        # pooled window wall time; the median of the per-run Gazebo RSS maxima.
        rtf = [r["metrics"]["clock"]["rtf_mean"] for r in valid]
        intervals = sum(r["metrics"]["clock"]["stall_intervals"] for r in valid)
        wall = sum(r["metrics"]["clock"]["window_wall_s"] for r in valid)
        gz_rss = [r["metrics"]["resources"]["rss_kb_max"].get("gazebo", 0) * 1024 for r in valid]
        gz_cpu = [r["metrics"]["resources"]["cpu_fraction"].get("gazebo") for r in valid]
        summary[c] = {"runs": len(rows), "expected": expected[c], "valid": len(valid),
                      "rtf_mean": statistics.fmean(rtf) if rtf else None,
                      "stall_intervals_per_100_wall_s": 100.0 * intervals / wall if wall else None,
                      "stalls": sum(r["metrics"]["clock"].get("stalls", 0) for r in valid),
                      "gazebo_rss_max_bytes_median": statistics.median(gz_rss) if gz_rss else None,
                      "gazebo_cpu_fraction_median": statistics.median([x for x in gz_cpu if x is not None]) if gz_cpu else None,
                      "per_run_limits": {r["run"]: r["limits"] for r in valid}}
    complete = all(summary[c]["runs"] == expected[c] for c in summary)
    c0 = summary["C0"]
    # Decision rule 1: every C0 run valid and meeting the absolute L-1 (run RTF mean), the absolute L-2 (longest stall)
    # and L-3; otherwise the baseline is unsuitable and D3 stays undecided.
    c0_ok = (complete and c0["valid"] == expected["C0"] and len(c0["per_run_limits"]) == expected["C0"]
             and all(lim and lim["L-1"] and lim["L-2"] and lim["L-3"] for lim in c0["per_run_limits"].values()))
    verdicts = {}
    preference = plan.get("decision_preference", ["C1", "C2"])  # V0: 30 Hz, then 10 Hz; V0b: the plan's order
    for c in preference:
        s = summary[c]
        config = {}
        if c0_ok and s["valid"] == expected[c]:
            config["L-1"] = s["rtf_mean"] >= c0["rtf_mean"] - L["L-1_rtf"]["config_mean_max_drop_vs_C0"]
            config["L-2"] = (s["stall_intervals_per_100_wall_s"] <= c0["stall_intervals_per_100_wall_s"]
                             + L["L-2_stalls"]["config_rate_per_100_wall_s_max_increase_vs_C0"])
            config["L-7"] = (s["gazebo_rss_max_bytes_median"] - c0["gazebo_rss_max_bytes_median"]
                             <= L["L-7_memory"]["gazebo_rss_max_increase_vs_C0_bytes"])
        runs_ok = s["valid"] == expected[c] and all(all(lim.values()) for lim in s["per_run_limits"].values())
        verdicts[c] = {"configuration_limits": config, "all_runs_meet_limits": runs_ok,
                       "meets_all": bool(c0_ok and runs_ok and config and all(config.values()))}
        if c0_ok and c0["gazebo_cpu_fraction_median"] is not None and s["gazebo_cpu_fraction_median"] is not None:
            verdicts[c]["gazebo_cpu_increase_vs_C0"] = s["gazebo_cpu_fraction_median"] - c0["gazebo_cpu_fraction_median"]
    adopted = None
    if not complete:
        decision = "undecided: the sequence is incomplete"
    elif not c0_ok:
        decision = "undecided: the C0 baseline is unsuitable (a C0 run is invalid or misses L-1, L-2 or L-3)"
    else:
        adopted = next((c for c in preference if verdicts[c]["meets_all"]), None)
        if adopted is not None:
            cfg = plan["configurations"][adopted]
            decision = cfg.get("decision_label") or "lidar at %d Hz" % cfg["lidar_hz"]
        else:
            decision = plan.get("decision_none", "neither rate: D3 returns to the operator")
    return {"contract": REPORT_CONTRACT, "plan_contract": plan["contract"], "complete": complete, "c0_baseline_ok": c0_ok,
            "preference": preference, "adopted": adopted,
            "configurations": summary, "verdicts": verdicts, "decision": decision,
            "records": [{"run": r["run"], "configuration": r["configuration"], "valid": r["valid"]} for r in records]}


def write_once(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as stream:
        stream.write(json.dumps(data, indent=1, sort_keys=True, allow_nan=False, default=str) + "\n")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    one = sub.add_parser("run")
    one.add_argument("run", type=Path)
    one.add_argument("--out", type=Path)
    rep = sub.add_parser("report")
    rep.add_argument("--plan", type=Path, required=True)
    rep.add_argument("--records", type=Path, nargs="+", required=True)
    rep.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.cmd == "run":
        record = run_record(args.run)
        write_once(args.out or args.run / "p9v0/run-record.json", record)
        print(json.dumps({"run": record.get("run"), "valid": record["valid"], "validity": record["validity"],
                          "limits": record.get("limits")}))
        return 0
    records = [json.loads(p.read_text()) for p in args.records]
    result = report(records, json.loads(args.plan.read_text()))
    write_once(args.out, result)
    print(json.dumps({"decision": result["decision"], "complete": result["complete"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
