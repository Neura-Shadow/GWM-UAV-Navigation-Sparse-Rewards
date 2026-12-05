"""Heading residual study (finding F-V2-5): why PX4's heading is still 3-4 degrees off truth in the V2 flights with F1,
and whether that rotation is E-10's whole error. Offline and read-only.

**The question.** F1 gave PX4 `EKF2_DECL_TYPE` 0 and `EKF2_MAG_DECL` -2.564 (the declination the simulated
magnetometer shows, F-HD-1). The readback confirmed both, yet the stack's heading was still -0.055 to -0.066 rad off
truth (V2 record r2), against about -0.100 rad without F1 (r1).

**What it reads.**
* **PX4's EKF2 source** in the tree the flights ran from (PX4 v1.17.0, the MC-trace build). It checks that the passages
  the explanation rests on are there (`CODE_CHECKS`): which declination EKF2 uses with each `EKF2_DECL_TYPE` bit, and
  how it resets its earth-field states.
* **The ten V2 flights.** These are the five of r1 (candidate `e2d28887...`, no F1) and the five of r2 (candidate
  `2937b0da...`, F1). For each, from its PX4 log and truth:
  * the parameters;
  * when EKF2's flags change (yaw alignment, in air, in-flight alignment, 3-axis fusion, declination fusion);
  * per window (the ground, the climb, then after the in-flight alignment): the heading minus truth (NED, degrees), and
    the declination of EKF2's earth-field state (`estimator_states` 16-17, `atan2(E, N)`);
  * the sensed declination on the ground (as `p9_heading_study`).
* **The consistency.** Each window's heading offset minus (field-state declination - sensed declination). An EKF whose
  heading agrees with its own field state gives about 0.
* **E-10 turned back** (diagnostic only, credits nothing). It runs the V2 evaluator's `tracking()`, unchanged, twice:
  * on the decisions as flown, which must reproduce the record;
  * on the same decisions with every track turned back about the stack's vehicle position by the stack's heading
    error at that decision (`vehicle_yaw` - truth yaw), its velocity turned with it.
  * If the rotation is E-10's whole error, the turned-back tracks meet E-10.
* **Files unchanged.** It checks that no file read changed (size and mtime).

It is not part of any candidate, changes no run, no frozen file and no accepted record, and sets or relaxes no threshold.
The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_heading_residual_study.py [--root SIM_ROOT] [--px4-tree DIR] [--out PATH]
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import re
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for _path in (HERE, REPO / "simulation/px4_gazebo_p9/validation"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import p9_heading_study as H  # noqa: E402  (the ULog reader, truth and the sensed-field rule)
import p9_v2_evaluate as V  # noqa: E402  (E-10's definition, unchanged)

CONTRACT = "p9-heading-residual-study-v1"
OUT = "docs/evidence/v3_sim_p9_heading_residual_study.json"
CANDIDATES = {"r1": "e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b",
              "r2": "2937b0da343d279e14a4e7c9148052e50992258aae3c5159eb01c8fee54ac6ee"}
TOPICS = ("vehicle_attitude", "estimator_states", "estimator_status_flags", "sensor_mag")
MAG_I = (16, 17)  # estimator_states.states: quat 0-3, vel 4-6, pos 7-9, gyro bias 10-12, accel bias 13-15, mag_I 16-18
FLAGS = ("cs_yaw_align", "cs_in_air", "cs_mag_hdg", "cs_mag_3d", "cs_mag_dec", "cs_mag_aligned_in_flight")
AFTER_ALIGNMENT_S = (10.0, 40.0)  # the first window after the in-flight alignment, then windows of this length
RUN_FILES = ("source/poses.jsonl", "p9/decision-ledger.jsonl", "p9/truth_poses.jsonl")

# The passages of PX4 v1.17.0 the explanation rests on (file, name, regular expression; whitespace-insensitive).
CODE_CHECKS = (
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "declination_bit0_wmm_bit1_parameter_else_0",
     r"float Ekf::getMagDeclination\(\)\s*\{.*?if \(_control_status\.flags\.mag_aligned_in_flight\)\s*\{.*?"
     r"return atan2f\(_state\.mag_I\(1\), _state\.mag_I\(0\)\);.*?GeoDeclinationMask::USE_GEO_DECL.*?"
     r"return _wmm_declination_rad;.*?GeoDeclinationMask::SAVE_GEO_DECL.*?return math::radians\(_params\.ekf2_mag_decl\);"
     r".*?return 0\.f;"),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "field_states_reset_from_the_wmm_table",
     r"void Ekf::resetMagStates\(.*?if \(_wmm_earth_field_gauss\.longerThan\(0\.f\) && _wmm_earth_field_gauss\.isAllFinite\(\)\)"
     r"\s*\{.*?const Vector3f mag_I = _wmm_earth_field_gauss;"),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "heading_reset_uses_getMagDeclination",
     r"void Ekf::resetMagHeading\(.*?const float declination = getMagDeclination\(\);"),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "declination_fusion_parameter_only_with_bit1_else_0",
     r"GeoDeclinationMask::SAVE_GEO_DECL\)\s*&& PX4_ISFINITE\(_params\.ekf2_mag_decl\).*?"
     r"fuseDeclination\(math::radians\(_params\.ekf2_mag_decl\), R_DECL.*?float declination_rad = 0\.f;\s*"
     r"fuseDeclination\(declination_rad, R_DECL\);"),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "in_flight_alignment_resets_the_field_states",
     r"checkHaglYawResetReq\(\) && \(_control_status\.flags\.mag_hdg \|\| _control_status\.flags\.mag_3D.*?"
     r"resetMagStates\(_mag_lpf\.getState\(\), reset_heading\);"),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "wmm_computed_whenever_the_origin_is_valid",
     r"if \(global_origin\(\)\.isInitialized\(\)\)\s*\{.*?updateWorldMagneticModel\("),
    ("src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp", "heading_fusion_only_in_auto_or_heading_mode",
     r"_control_status\.flags\.mag_3D = common_conditions_passing\s*&& \(_params\.ekf2_mag_type == MagFuseType::AUTO\).*?"
     r"_control_status\.flags\.mag_hdg = common_conditions_passing\s*&& \(\(_params\.ekf2_mag_type == MagFuseType::HEADING\)"),
    ("src/modules/ekf2/params_magnetometer.yaml", "documented_bit0_clear_uses_the_parameter",
     r"set\s+to\s+false\s+to\s+always\s+use\s+the\s+EKF2_MAG_DECL\s+value"),
)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def code_checks(tree):
    """{name: {file, sha256, found}} for each passage of `CODE_CHECKS` in the PX4 tree."""
    out = {}
    for rel, name, pattern in CODE_CHECKS:
        path = Path(tree) / rel
        text = path.read_text()
        out[name] = {"file": rel, "sha256": sha256(path),
                     "found": re.search(pattern, text, re.S) is not None}
    return out


def mean(values):
    v = np.asarray(values, dtype=float)
    return round(float(v.mean()), 4) if v.size else None


def transitions(rows):
    """[(seconds, flag, value)] whenever one of `FLAGS` changes, after its first value."""
    out, prev = [], {}
    for r in rows:
        for k in FLAGS:
            if k in r and r[k] != prev.get(k, r[k]):
                out.append((round(r["timestamp"] / 1e6, 3), k, bool(r[k])))
            if k in r:
                prev[k] = r[k]
    return out


def first_true(changes, flag, after=0.0):
    times = [t for t, k, v in changes if k == flag and v and t >= after]
    return times[0] if times else None


def windows(takeoff, aligned, landing):
    """[(label, start, end)]: the ground (from 10 s), the climb to the in-flight alignment, then after it."""
    out = [("ground", H.GROUND_FROM_S, takeoff)]
    if aligned is None:
        return out + [("airborne", takeoff, landing)]
    out.append(("climb", takeoff, aligned))
    edges = [aligned, aligned + AFTER_ALIGNMENT_S[0]]
    while edges[-1] + AFTER_ALIGNMENT_S[1] < landing:
        edges.append(edges[-1] + AFTER_ALIGNMENT_S[1])
    edges.append(landing)
    for a, b in zip(edges, edges[1:]):
        if b > a:
            out.append(("aligned+%.0f-%.0f" % (a - aligned, b - aligned), a, b))
    return out


def ekf(run, ulg):
    """EKF2's heading and earth-field declination against truth in one flight."""
    t, yaw_enu, z = H.truth_of(run)
    log = H.ULog(Path(ulg).read_bytes(), TOPICS)
    rest = z <= z[0] + H.REST_Z_M
    takeoff = float(t[np.argmax(~rest)]) if (~rest).any() else float(t[-1])
    up = t[z >= H.AIRBORNE_Z_M]
    landing = float(up[-1]) if len(up) else float(t[-1])

    def heading(ts):  # the true NED heading at PX4 times (lockstep)
        return math.pi / 2 - np.interp(ts, t, yaw_enu)
    att = log.data["vehicle_attitude"]
    ta = np.array([a["timestamp"] / 1e6 for a in att])
    off = np.array([H.wrap_deg(math.degrees(H.yaw_of(a["q"]) - h)) for a, h in zip(att, heading(ta))])
    states = log.data["estimator_states"]
    ts = np.array([s["timestamp"] / 1e6 for s in states])
    field = np.array([math.degrees(math.atan2(s["states"][MAG_I[1]], s["states"][MAG_I[0]])) for s in states])
    mags = [m for m in log.data["sensor_mag"] if H.GROUND_FROM_S <= m["timestamp"] / 1e6 < takeoff]
    sensed = mean([H.apparent_field((m["x"], m["y"], m["z"]), float(heading(m["timestamp"] / 1e6)))[0] for m in mags])
    changes = transitions(log.data["estimator_status_flags"])
    aligned = first_true(changes, "cs_mag_aligned_in_flight", after=takeoff - 5.0)
    rows = []
    for label, a, b in windows(takeoff, aligned, landing):
        h, f = mean(off[(ta >= a) & (ta < b)]), mean(field[(ts >= a) & (ts < b)])
        rows.append({"window": label, "sim_s": [round(a, 3), round(b, 3)], "heading_offset_deg": h,
                     "field_declination_deg": f,
                     "consistency_deg": round(h - (f - sensed), 4) if None not in (h, f, sensed) else None})
    airborne = np.interp(ta, t, z) >= H.AIRBORNE_Z_M
    return {"params": {k: log.params[k] for k in ("EKF2_DECL_TYPE", "EKF2_MAG_DECL", "EKF2_MAG_TYPE") if k in log.params},
            "takeoff_sim_s": round(takeoff, 3), "landing_sim_s": round(landing, 3),
            "yaw_align_sim_s": first_true(changes, "cs_yaw_align"), "in_flight_alignment_sim_s": aligned,
            "flag_changes": [list(c) for c in changes], "sensed_declination_deg": sensed,
            "airborne_heading_offset_deg": mean(off[airborne]), "windows": rows}


def turned_back(decisions, truth):
    """The decisions with every track turned back about the stack's vehicle position by the stack's heading error at
    that decision (`vehicle_yaw` - truth yaw), its velocity turned with it. Records without a yaw stay as they are."""
    out = []
    for rec in decisions:
        rec = copy.deepcopy(rec)
        if rec.get("vehicle_yaw") is not None and rec.get("tracks") and rec.get("vehicle") is not None:
            err = (rec["vehicle_yaw"] - truth.yaw(rec["sim_s"]) + math.pi) % (2 * math.pi) - math.pi
            c, s = math.cos(-err), math.sin(-err)
            rot = np.array([[c, -s], [s, c]])
            v = np.asarray(rec["vehicle"][:2], dtype=float)
            for tr in rec["tracks"]:
                tr["position"] = [float(x) for x in v + rot @ (np.asarray(tr["position"], dtype=float) - v)]
                tr["velocity"] = [float(x) for x in rot @ np.asarray(tr["velocity"], dtype=float)]
        out.append(rec)
    return out


def e10(run, item):
    """E-10 as flown and with the tracks turned back, and the stack's vehicle position against truth."""
    obstacles, params = V.scenario_by_id(item)["obstacles"], V.contract_params()
    truth, decisions = V.Truth(run, obstacles), V.decisions_of(run)

    def brief(out):
        return {"met": out["met"], "samples": out["samples"], "missed_intervals": out["missed_intervals"],
                "confirmation_max_s": out["confirmation_max_s"], "all": out["all"]}
    gaps = [math.dist(rec["vehicle"][:2], truth.vehicle(rec["sim_s"])[0][:2]) for rec in decisions
            if rec.get("vehicle") is not None and rec.get("sim_s") is not None]
    return {"as_flown": brief(V.tracking(run, obstacles, truth, decisions, params)),
            "turned_back": brief(V.tracking(run, obstacles, truth, turned_back(decisions, truth), params)),
            "heading_vs_truth": V.heading(truth, decisions),
            "vehicle_position_vs_truth_m": {"p50": round(float(np.percentile(gaps, 50)), 4),
                                            "p95": round(float(np.percentile(gaps, 95)), 4)} if gaps else None}


def snapshot(paths):
    return [(p.stat().st_size, p.stat().st_mtime_ns) for p in paths]


def flight(f):
    run = Path(f["run"])
    logs = sorted((run / "rootfs/log").rglob("*.ulg"))
    if len(logs) != 1:
        raise ValueError("%s: expected one PX4 log, found %d" % (run.name, len(logs)))
    files = [logs[0]] + [run / rel for rel in RUN_FILES]
    before = snapshot(files)
    row = {"run": run.name, "item": f["layout"], "ulog": str(logs[0].relative_to(run)),
           "files_sha256": {str(p.relative_to(run)): sha256(p) for p in files}}
    row["ekf2"] = ekf(run, logs[0])
    row["e10"] = e10(run, f["layout"])
    row["unchanged"] = snapshot(files) == before
    return row


def summarise(rows):
    out = {"files_unchanged": all(r["unchanged"] for r in rows)}
    for tag in CANDIDATES:
        rs = [r for r in rows if r["candidate"] == tag]
        if not rs:
            continue

        def window(name):
            vals = [w for r in rs for w in r["ekf2"]["windows"] if w["window"] == name]
            return {"heading_offset_deg": mean([w["heading_offset_deg"] for w in vals]),
                    "field_declination_deg": mean([w["field_declination_deg"] for w in vals])} if vals else None
        cons = [abs(w["consistency_deg"]) for r in rs for w in r["ekf2"]["windows"] if w["consistency_deg"] is not None]
        out[tag] = {"decl_type": sorted({r["ekf2"]["params"].get("EKF2_DECL_TYPE", {}).get("last") for r in rs}),
                    "sensed_declination_deg": mean([r["ekf2"]["sensed_declination_deg"] for r in rs]),
                    "ground": window("ground"), "climb": window("climb"),
                    "airborne_heading_offset_deg": mean([r["ekf2"]["airborne_heading_offset_deg"] for r in rs]),
                    "consistency_abs_max_deg": round(max(cons), 4) if cons else None,
                    "e10_position_p95_m": {"as_flown": [r["e10"]["as_flown"]["all"]["position_p95_m"] for r in rs],
                                           "turned_back": [r["e10"]["turned_back"]["all"]["position_p95_m"] for r in rs]},
                    "e10_missed_intervals": {"as_flown": sum(r["e10"]["as_flown"]["missed_intervals"] for r in rs),
                                             "turned_back": sum(r["e10"]["turned_back"]["missed_intervals"] for r in rs)},
                    "e10_met_turned_back": [r["e10"]["turned_back"]["met"] for r in rs]}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path.home() / "uav_autonomy")
    parser.add_argument("--px4-tree", type=Path, help="default: the tree of the selected MC-trace build")
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The heading residual study is written once; %s exists" % args.out)
    tree = args.px4_tree or H.px4_run_tree(args.root)
    rows, results = [], {}
    for tag, manifest in CANDIDATES.items():
        path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % manifest)
        result = json.loads(path.read_text())
        if result.get("manifest_sha256") != manifest:
            raise SystemExit("%s is not the V2 result of candidate %s" % (path.name, manifest[:8]))
        results[tag] = {"path": str(path), "sha256": sha256(path), "manifest_sha256": manifest}
        for f in result["flights"]:
            row = flight(f)
            row["candidate"] = tag
            rows.append(row)
    doc = {"contract": CONTRACT, "tool_sha256": sha256(__file__), "px4_tree": str(tree),
           "code_checks": code_checks(tree), "v2_results": results, "flights": rows, "summary": summarise(rows)}
    text = json.dumps(doc, indent=1, sort_keys=True, allow_nan=False) + "\n"
    with args.out.open("x") as stream:
        stream.write(text)
    print(json.dumps({"code_checks": {k: v["found"] for k, v in doc["code_checks"].items()}, "summary": doc["summary"]},
                     indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
