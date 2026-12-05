"""P9-C6 prototype evaluator (plan `configs/p9_c6_plan.json`): do the moving obstacles do what the validation needs?

It reads only the files the runs left, the plan and the approved truth geometry (`specs/p9_envelope.py`). The criteria are
the plan's, fixed before the runs:
* **K-1:** the simulator's truth follows the trajectory formula, with one constant delay of at most 2 steps;
* **K-2:** two identical runs put the obstacles at the same places at the same simulation times;
* **K-3, K-4:** the lidar and the depth camera see each obstacle where it is;
* **K-5:** driving an obstacle into the vehicle is reported as a contact;
* **K-6:** the simulation keeps its speed.

  p9_c6_evaluate.py RUN_M1 RUN_M1 RUN_M2 --plan PLAN [--out PATH]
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
sys.path[:0] = [str(P9 / "specs"), str(REPO / "tools/evidence_recorder")]
import p9_envelope as E  # noqa: E402

FX, WIDTH, BINS = 432.496042035043, 640, 16  # the pinned depth camera; `p9_c6_depth.py` bins


def jsonl(path):
    p = Path(path)
    return [json.loads(x) for x in p.read_text().splitlines() if x.strip()] if p.exists() else []


def truth(run, name):
    """(stamps_s, xy) of one obstacle's truth poses."""
    rows = [(r["stamp_ns"] / 1e9, r["poses"][name]["position"][:2]) for r in jsonl(run / "p9/truth_poses.jsonl") if name in r["poses"]]
    return np.array([r[0] for r in rows]), np.array([r[1] for r in rows]).reshape(-1, 2)


def motion(run, obstacles, crit):
    """K-1: per obstacle, the largest distance to the trajectory, at the constant delay that fits best."""
    out = {}
    for ob in obstacles:
        t, xy = truth(run, ob["id"])
        best = None
        for steps in range(crit["K-1_delay_steps_max"] + 1):
            error = np.hypot(*(xy - E.state(ob, t - steps * crit["sim_step_s"])[0]).T).max() if len(t) else math.inf
            if best is None or error < best[0]:
                best = (float(error), steps)
        out[ob["id"]] = {"max_error_m": best[0], "delay_steps": best[1], "samples": len(t)}
    return out


def repeat(a, b, obstacles):
    worst, common = 0.0, 0
    for ob in obstacles:
        (ta, xa), (tb, xb) = truth(a, ob["id"]), truth(b, ob["id"])
        stamps, ia, ib = np.intersect1d(np.round(ta, 6), np.round(tb, 6), return_indices=True)
        common += len(stamps)
        if len(stamps):
            worst = max(worst, float(np.hypot(*(xa[ia] - xb[ib]).T).max()))
    return {"common_stamps": common, "max_difference_m": worst}


def vehicle(run):
    rows = jsonl(run / "source/poses.jsonl")
    p, (w, x, y, z) = rows[0]["pose"]["position"], rows[0]["pose"]["q_wxyz"]
    return np.array(p[:2]), math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def ray_circles(origin, angles, circles):
    """(index of the first circle hit or -1, range) per ray."""
    best, which = np.full(len(angles), np.inf), np.full(len(angles), -1)
    u = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    for k, (c, r) in enumerate(circles):
        f = origin - c
        b = u @ f
        disc = b * b - (f @ f - r * r)
        t = -b - np.sqrt(np.maximum(disc, 0.0))
        hit = (disc > 0) & (t > 0) & (t < best)
        best[hit], which[hit] = t[hit], k
    return which, best


def lidar(run, obstacles, window, crit, frames=None):
    """K-3: beams that must hit an obstacle (its edge beams left out) measure its range."""
    info = json.loads((run / "source/lidar-info.json").read_text())
    scans = jsonl(run / "source/lidar-scans.jsonl")
    if frames is None:
        import gws_format
        frames = {row["seq"]: raw for row, raw in gws_format.read_stream(run / "lidar-stream", decode=True) if raw is not None}
    origin, yaw = vehicle(run)
    angles = yaw + info["angle_min"] + np.arange(int(info["count"])) * info["angle_step"]
    beams = good = 0
    per = {ob["id"]: 0 for ob in obstacles}
    for s in scans:
        t = s["stamp_ns"] / 1e9
        if not window[0] <= t <= window[1] or s["n"] not in frames:
            continue
        circles = [(E.state(ob, [t])[0][0], ob["radius"]) for ob in obstacles]
        which, expected = ray_circles(origin, angles, circles)
        measured = np.frombuffer(frames[s["n"]], dtype="<f4").astype(float)
        for k, ob in enumerate(obstacles):
            hit = which == k
            inner = hit & np.roll(hit, 1) & np.roll(hit, -1) & np.roll(hit, 2) & np.roll(hit, -2) & (expected < info["range_max"])
            beams += int(inner.sum())
            ok = np.abs(measured[inner] - expected[inner]) <= crit["K-3_lidar_beam_error_m_max"]
            good += int(ok.sum())
            per[ob["id"]] += int(ok.sum())
    return {"beams": beams, "fraction": good / beams if beams else 0.0, "beams_per_obstacle": per}


def depth(run, obstacles, window, crit):
    """K-4: with one obstacle in the middle of the view, the depth there is its distance."""
    origin, yaw = vehicle(run)
    frames = good = 0
    for r in jsonl(run / "p9/depth-bins.jsonl"):
        t = r["stamp_ns"] / 1e9
        if not window[0] <= t <= window[1]:
            continue
        for ob in obstacles:
            d = E.state(ob, [t])[0][0] - origin
            forward, left = d @ (math.cos(yaw), math.sin(yaw)), d @ (-math.sin(yaw), math.cos(yaw))
            near = forward - 0.13233 - ob["radius"]  # optical depth of its nearest point
            half = math.atan2(ob["radius"], forward)
            if near < 0.3 or abs(math.atan2(left, forward)) > 0.45:
                continue
            column = int((WIDTH / 2 - FX * left / forward) // (WIDTH / BINS))
            seen = r["near_m"][column]
            frames += 1
            good += int(seen is not None and abs(seen - near) <= crit["K-4_depth_error_m_max"] + ob["radius"] * (1 - math.cos(half)))
    return {"frames": frames, "fraction": good / frames if frames else 0.0}


def contacts(run, model):
    return [r for r in jsonl(run / "p9/contacts.jsonl") if any(model in a or model in b for a, b, _ in r["contacts"])]


def p4_contacts(run):
    """Messages per topic of a box with the P4-style contact sensor (C6b): its own topic, and Gazebo's default one."""
    declared = run / "world/declaration.json"
    topics = json.loads(declared.read_text()).get("p4_contact_topics", []) if declared.exists() else []
    rows = jsonl(run / "p9/contacts.jsonl")
    return {t: sum(r.get("topic") == t and bool(r["contacts"]) for r in rows) for t in topics}


def evaluate(runs, plan, frames=None):
    crit, configs = plan["criteria"], plan["configurations"]
    runs = [Path(r) for r in runs]
    m1, m2 = (configs[plan["order"][k]]["obstacles"] for k in (0, 2))
    window = json.loads((runs[0] / "summary.json").read_text())["window_sim_s"]
    rtf = [json.loads((r / "p9v0/run-record.json").read_text())["metrics"]["clock"]["rtf_mean"] for r in runs]
    out = {"contract": "p9-c6-record-v1", "runs": [r.name for r in runs], "K-1": {r.name: motion(r, o, crit) for r, o in zip(runs, (m1, m1, m2))},
           "K-2": repeat(runs[0], runs[1], m1), "K-3": lidar(runs[0], m1, window, crit, frames), "K-4": depth(runs[0], m1, window, crit),
           "K-5": {"contact_rows": len(contacts(runs[2], plan["world"]["vehicle_name"]))}, "K-6": {"rtf_mean": rtf},
           "p4_style_contact_rows": p4_contacts(runs[2])}
    out["met"] = {
        "K-1": all(v["max_error_m"] <= crit["K-1_motion_error_m_max"] and v["samples"] > 0 for r in out["K-1"].values() for v in r.values()),
        "K-2": out["K-2"]["common_stamps"] >= crit["K-2_common_stamps_min"] and out["K-2"]["max_difference_m"] <= crit["K-2_repeat_difference_m_max"],
        "K-3": out["K-3"]["fraction"] >= crit["K-3_lidar_beams_fraction_min"] and all(out["K-3"]["beams_per_obstacle"].values()),
        "K-4": out["K-4"]["fraction"] >= crit["K-4_depth_frames_fraction_min"],
        "K-5": out["K-5"]["contact_rows"] >= crit["K-5_contact_rows_min"],
        "K-6": all(v is not None and v >= crit["K-6_rtf_mean_min"] for v in rtf[:crit.get("K-6_runs", len(rtf))])}
    out["met"] = {k: bool(v) for k, v in out["met"].items()}
    missed = [k for k, v in out["met"].items() if not v]
    out["decision"] = "model system with contacts" if not missed else (
        "model system; H1 by truth clearance" if missed == ["K-5"] else "returns to the operator")
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", type=Path, nargs=3)
    parser.add_argument("--plan", type=Path, default=P9 / "configs/p9_c6_plan.json")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    out = evaluate(args.runs, json.loads(args.plan.read_text()))
    out["plan_sha256"] = hashlib.sha256(args.plan.read_bytes()).hexdigest()
    print(json.dumps(out, indent=1))
    if args.out:
        with args.out.open("x") as stream:
            stream.write(json.dumps(out, indent=1, sort_keys=True) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
