"""F-CT-1 re-check: the accepted P4 to P8 collision results without the contact sensors. Offline and read-only.

**Why it exists.** The P4 to P8 worlds name each obstacle's contact topic in `<sensor><topic>`, where Gazebo does not read
it (finding F-CT-1, confirmed by P9-C6b, `docs/v3_sim_p9_c6_plan.md` §7). The truth observers listened on that name, so
every contact ledger is empty whatever happened, and the "collisions" count each evaluation stored (`p4_evaluate.safety`)
is a count of those empty ledgers. The collision criterion has a second half (P4 contract §6: "truth envelope overlap"),
which the truth clearance measures. This tool re-checks it from what each run retained.

**What it does not do.** It is not part of any candidate (it lives in `diagnostics/`). It changes no run, no frozen file
and no accepted record, and it sets or relaxes no threshold. Whether the accepted results may rest on it is the operator's
decision (`docs/v3_sim_p9_fct1_addendum_draft.md`).

**Per run** with a P4 contact ledger:
* the clearance from the run's own `p4/truth_poses.jsonl` and `p4/scenario.json`, with the frozen P4 functions
  (`p4_evaluate.truth_track`, `box_clearance`) and the frozen limits; the same from an independent vectorised form; and the
  value the run's evaluation stored;
* whether the declared boxes are exactly the boxes of the world the run kept (names, centres, sizes);
* the distance without the motion allowance (an envelope overlap needs it below 0) and, as a supplement outside every
  criterion, the clearance with the envelope widened by its tilt (`z` extent · sin tilt);
* the largest airborne truth interval (the allowance assumes ≤ 0.05 s);
* the contact ledger, the observer's own count and subscriptions and, where the run kept its world, where each contact
  sensor names its topic;
* the SHA-256 of the truth and contact ledgers, and that no file read changed (size and mtime).

**Status** "re-confirmed" only if, for every accepted record: all its flights are retained; every flight with obstacles
reproduces its stored clearance, from both forms; every run with obstacles kept its world and declared exactly its boxes;
none is below the limit or overlaps; the truth interval is within its limit; every contact ledger is empty and no kept world names its topic where Gazebo reads it (F-CT-1 holds throughout); and
no run file changed. Otherwise "not re-confirmed". The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_fct1_recheck.py [--runs DIR] [--out PATH]
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

REPO = Path(__file__).resolve().parents[2]
P4 = REPO / "simulation/px4_gazebo_p4"
sys.path[:0] = [str(P4 / "validation")]
import p4_evaluate as P4E  # noqa: E402  (frozen; only its functions are called)

# The accepted records whose collision results counted the contact ledger: phase → (run-name tag, manifest prefix,
# flights in the record, the record).
ACCEPTED = {
    "P4": ("p4", "c110bd30", 7, "docs/v3_sim_p4_final_acceptance.md"),
    "P5": ("p5", "2becfbbb", 7, "docs/v3_sim_p5_plan.md"),
    "P6": ("p6", "22292775", 12, "docs/v3_sim_p6_final_acceptance.md"),
    "P7-E": ("p7e", "e9561f05", 60, "docs/v3_sim_p7e_e5_report.md"),
    "P8": ("p8", "fe2a0c6e", 60, "docs/v3_sim_p8_report.md"),
}
STORED = ("p4-evaluation.json", "p5-evaluation.json")  # the evaluation that holds the run's P4 safety section
READ = ("summary.json", "p4/contacts.jsonl", "p4/truth_poses.jsonl", "p4/scenario.json", "p4/truth-closed.json",
        "world/default.sdf") + STORED
FROZEN_INPUTS = ("simulation/px4_gazebo_p4/validation/p4_evaluate.py", "simulation/px4_gazebo_p4/configs/p4_validation.yaml",
                 "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml")


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def jsonl(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()] if Path(path).exists() else []


def stat(run):
    return {n: (s.st_size, s.st_mtime_ns) for n in READ if (run / n).exists() for s in [(run / n).stat()]}


def tilt(q):
    """Angle between the body z axis and the world vertical, from (w, x, y, z)."""
    w, x, y, z = q
    return math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))


def world_topics(path):
    """Per contact sensor: is its topic where Gazebo reads it (`<contact><topic>`) or where it is ignored (`<sensor><topic>`)."""
    if not path.exists():
        return None
    out = {"read": 0, "ignored": 0}
    for sensor in ET.parse(path).getroot().iter("sensor"):
        if sensor.get("type") != "contact":
            continue
        out["read"] += sensor.find("contact/topic") is not None
        out["ignored"] += sensor.find("topic") is not None
    return out


def world_boxes(path):
    """Every world-level model with a box collision: name → centre (x, y, z) and size (x, y, z)."""
    out = {}
    for model in ET.parse(path).getroot().find("world").findall("model"):
        size = model.findtext("link/collision/geometry/box/size")
        if size is not None:
            out[model.get("name")] = [float(v) for v in model.findtext("pose").split()[:3]] + [float(v) for v in size.split()]
    return out


def declared_is_world(path, boxes):
    if not path.exists():
        return None
    world = world_boxes(path)
    return set(world) == {b["name"] for b in boxes} and all(
        np.allclose(world[b["name"]], list(b["center_m"]) + list(b["size_m"]), rtol=0, atol=1e-6) for b in boxes)


def stored(run):
    for name in STORED:
        if (run / name).exists():
            safety = json.loads((run / name).read_text()).get("safety") or {}
            return {"file": name, "min_truth_clearance_m": safety.get("min_truth_clearance_m"),
                    "collisions": safety.get("collisions")}
    return None


def recheck(run, settings, envelope):
    """One run: its contact evidence and its truth clearance, recomputed."""
    run = Path(run)
    before = stat(run)
    summary = json.loads((run / "summary.json").read_text())
    contacts = jsonl(run / "p4/contacts.jsonl")
    closed = json.loads((run / "p4/truth-closed.json").read_text()) if (run / "p4/truth-closed.json").exists() else {}
    out = {"run": run.name, "gate": summary.get("gate"), "manifest": summary.get("frozen_manifest_sha256"),
           "scope": summary.get("p4_scope"), "runtime_status": summary.get("status"),
           "contacts_sha256": sha256(run / "p4/contacts.jsonl"),
           "contact_rows": len(contacts),
           "contact_rows_with_vehicle": sum(any(P4E.VEHICLE in a or P4E.VEHICLE in b for a, b, *_ in r["contacts"]) for r in contacts),
           "observer_contact_rows": closed.get("contact_rows"),
           "observer_contact_subscriptions": sorted(k for k, v in (closed.get("subscribed") or {}).items() if k.startswith("contact:") and v),
           "world_contact_topics": world_topics(run / "world/default.sdf"), "stored": stored(run)}
    declaration = json.loads((run / "p4/scenario.json").read_text()) if (run / "p4/scenario.json").exists() else None
    boxes = (declaration or {}).get("boxes") or []
    out["boxes"] = len(boxes)
    out["declared_is_world"] = declared_is_world(run / "world/default.sdf", boxes) if boxes else None
    track = P4E.truth_track(run) if boxes else []
    if track:
        out["truth_sha256"] = sha256(run / "p4/truth_poses.jsonl")
        out["truth_samples"] = len(track)
        frozen = [min(P4E.box_clearance(p[:2], b, envelope["r_body_m"]) for b in boxes) for _, p in track]
        xy = np.array([p[:2] for _, p in track])  # an independent, vectorised form of the same distance (no frozen code)
        mine = np.full(len(xy), np.inf)
        for b in boxes:
            d = np.maximum(np.abs(xy - b["center_m"][:2]) - np.array(b["size_m"][:2]) / 2, 0.0)
            mine = np.minimum(mine, np.hypot(*d.T) - envelope["r_body_m"])
        rows = {r["stamp_ns"]: r["poses"][P4E.VEHICLE]["q_wxyz"] for r in jsonl(run / "p4/truth_poses.jsonl") if P4E.VEHICLE in r["poses"]}
        tilts = np.array([tilt(rows[t]) for t, _ in track])
        reach = max(abs(envelope["z_min_m"]), abs(envelope["z_max_m"]))
        airborne = [t for t, p in track if p[2] > 0.5]
        allowance = settings["truth_motion_allowance_m"]
        out.update({
            "min_truth_clearance_m": min(frozen) - allowance,
            "independent_min_truth_clearance_m": float(mine.min()) - allowance,
            "min_overlap_distance_m": min(frozen),
            "tilt_max_deg": math.degrees(float(tilts.max())),
            "supplement_tilted_min_clearance_m": float((mine - reach * np.sin(tilts)).min()) - allowance,
            "truth_interval_max_s": max(((b - a) / 1e9 for a, b in zip(airborne, airborne[1:])), default=None),
        })
        s = (out["stored"] or {}).get("min_truth_clearance_m")  # None where the evaluation has no clearance (ground fixtures)
        out["matches_stored"] = None if s is None else abs(s - out["min_truth_clearance_m"]) < 1e-9
    out["files_unchanged"] = stat(run) == before
    return out


def phase(row):
    for name, (tag, prefix, *_rest) in ACCEPTED.items():
        if row["run"].split("-")[1] == tag and (row["manifest"] or "").startswith(prefix):
            return name
    return None


def summarise(rows, settings):
    out = {}
    for name, (tag, prefix, flights, record) in ACCEPTED.items():
        mine = [r for r in rows if phase(r) == name]
        measured = [r for r in mine if "min_truth_clearance_m" in r]
        flown = [r for r in measured if r["scope"] == "flight"]
        out[name] = {
            "record": record, "manifest_prefix": prefix, "flights_in_record": flights,
            "flights_retained": sum(r["scope"] == "flight" for r in mine), "runs_retained": len(mine),
            "contact_rows": sum(r["contact_rows"] for r in mine),
            "observer_contact_rows": sum(r["observer_contact_rows"] or 0 for r in mine),
            "worlds_kept": sum(r["world_contact_topics"] is not None for r in mine),
            "worlds_with_topic_where_read": sum(bool(r["world_contact_topics"] and r["world_contact_topics"]["read"]) for r in mine),
            "runs_with_obstacles": len(measured), "flights_with_obstacles": len(flown),
            "runs_with_obstacles_declared_as_world": sum(r["declared_is_world"] is True for r in measured),
            "ground_fixtures_with_obstacles": sum(r["scope"] == "fixture" for r in measured),
            "flights_compared_with_stored": sum(r["matches_stored"] is not None for r in flown),
            "flights_matching_stored": sum(r["matches_stored"] is True for r in flown),
            "all_match_independent": all(abs(r["independent_min_truth_clearance_m"] - r["min_truth_clearance_m"]) < 1e-9 for r in measured),
            "min_truth_clearance_m": min((r["min_truth_clearance_m"] for r in measured), default=None),
            "min_truth_clearance_run": min(measured, key=lambda r: r["min_truth_clearance_m"])["run"] if measured else None,
            "min_overlap_distance_m": min((r["min_overlap_distance_m"] for r in measured), default=None),
            "supplement_tilted_min_clearance_m": min((r["supplement_tilted_min_clearance_m"] for r in measured), default=None),
            "tilt_max_deg": max((r["tilt_max_deg"] for r in measured), default=None),
            "truth_interval_max_s": max((r["truth_interval_max_s"] for r in measured if r["truth_interval_max_s"] is not None), default=None),
            "below_limit": sum(r["min_truth_clearance_m"] < settings["min_truth_clearance_m"] for r in measured),
            "overlaps": sum(r["min_overlap_distance_m"] < 0 for r in measured),
            "files_unchanged": all(r["files_unchanged"] for r in mine),
        }
    return out


def overall(rows):
    """Every retained run with a contact ledger, accepted or not."""
    measured = [r for r in rows if "min_truth_clearance_m" in r]
    kept = [r["world_contact_topics"] for r in rows if r["world_contact_topics"] is not None]
    return {"runs": len(rows), "runs_with_obstacles": len(measured),
            "runs_with_obstacles_declared_as_world": sum(r["declared_is_world"] is True for r in measured),
            "contact_rows": sum(r["contact_rows"] for r in rows),
            "observer_contact_rows": sum(r["observer_contact_rows"] or 0 for r in rows),
            "min_truth_clearance_m": min((r["min_truth_clearance_m"] for r in measured), default=None),
            "overlaps": sum(r["min_overlap_distance_m"] < 0 for r in measured),
            "worlds_kept": len(kept), "contact_sensors_topic_where_read": sum(k["read"] for k in kept),
            "contact_sensors_topic_where_ignored": sum(k["ignored"] for k in kept),
            "files_unchanged": all(r["files_unchanged"] for r in rows)}


def status(accepted, settings):
    reasons = []
    for name, a in accepted.items():
        checks = {
            "flights retained": a["flights_retained"] == a["flights_in_record"],
            "stored clearance reproduced": a["flights_compared_with_stored"] == a["flights_matching_stored"] == a["flights_with_obstacles"] > 0,
            "independent form agrees": a["all_match_independent"],
            "declared boxes are the world's": a["runs_with_obstacles_declared_as_world"] == a["runs_with_obstacles"],
            "clearance within limit": a["below_limit"] == 0 and a["overlaps"] == 0,
            "truth interval within limit": a["truth_interval_max_s"] is not None and a["truth_interval_max_s"] <= settings["truth_pose_interval_max_s"],
            "F-CT-1 throughout": a["contact_rows"] == a["observer_contact_rows"] == a["worlds_with_topic_where_read"] == 0 and a["worlds_kept"] > 0,
            "no run file changed": a["files_unchanged"],
        }
        reasons += [f"{name}: {k}" for k, ok in checks.items() if not ok]
    return ("re-confirmed" if not reasons else "not re-confirmed"), reasons


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=Path.home() / "uav_autonomy/runs")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    if args.out and args.out.exists():
        parser.error(f"{args.out} exists")
    settings = json.loads((P4 / "configs/p4_validation.yaml").read_text())["safety"]
    envelope = json.loads((P4 / "configs/p4_avoidance.yaml").read_text())["envelope"]
    rows = [recheck(r, settings, envelope) for r in sorted(args.runs.iterdir())
            if (r / "p4/contacts.jsonl").exists() and (r / "summary.json").exists()]
    accepted = summarise(rows, settings)
    state, reasons = status(accepted, settings)
    out = {"contract": "p9-fct1-recheck-v1", "finding": "F-CT-1", "status": state, "reasons": reasons,
           "tool_sha256": sha256(__file__), "frozen_inputs_sha256": {n: sha256(REPO / n) for n in FROZEN_INPUTS},
           "limits": {k: settings[k] for k in ("min_truth_clearance_m", "truth_motion_allowance_m", "truth_pose_interval_max_s",
                                               "collisions_allowed")},
           "envelope": envelope, "all_runs": overall(rows), "accepted": accepted, "rows": rows}
    print(json.dumps({k: v for k, v in out.items() if k != "rows"}, indent=1))
    if args.out:
        with args.out.open("x") as stream:
            stream.write(json.dumps(out, indent=1, sort_keys=True) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
