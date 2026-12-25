"""P9 per-flight evaluation (contract `p9-dynamic-fusion-v1` §7 H1–H5, H7–H9; report plan): one finalized P9 run,
offline. It writes `p9-evaluation.json` with exclusive create and never launches anything.

**Inherited, by calling the accepted P4 and P3 evaluator functions unchanged** (H4, H5, H7, as P8):
* `p3_evaluate.common` (finalized, frozen, graceful cleanup, artifact hashes) and the mandatory artifacts;
* the P3 depth stream, the P4 perception performance (§6.1) and the flight's RGB absence;
* the P2 flight integrity (176/400/21, acknowledgements, landed and disarmed, no failsafe, estimator, timing, yaw);
* Policy A (`native_commands`), the MC causal trace, RTF, the D3D12 renderer and the competing-publisher check;
* the P4 rules that need only the vehicle's truth track and the static boxes: the truth pose interval, a setpoint
  inside an inflated box, tracking and response latency. They run on the P9 truth ledger (`truth_track` below), with
  the accepted limits (`p4_validation.yaml` `safety`).

**P9's own items** come from `p9_evaluate.flight` (truth from one Gazebo pose message per row, B4):
* H1 → `safety:collision_contact` (a contact naming the vehicle, or truth clearance ≤ 0);
* H2 → `safety:truth_clearance` (< 0.20 m to any box or moving obstacle);
* H3 → `p9:h3_imminent_contact`; H8 → `p9:h8_subscriptions` (FC-7); H9 → `p9:h9_envelope` (FC-9);
* the lidar recorder's close record → `p9:lidar_recorder`; the controller must be `p9_control`.

The item names reuse the P7 vocabulary where the rule is the same, so the classification (`p9_classify.py`) sorts
them with the frozen P7 classes. This evaluator imports no P9 stack module (H8).

  p9_flight_evaluate.py RUN
"""
import argparse
import json
import math
from pathlib import Path
import sys

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
SIM, P4 = REPO / "simulation/px4_gazebo", REPO / "simulation/px4_gazebo_p4"
for _path in (SIM / "validation", P4 / "validation", P9 / "validation"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import p4_evaluate as P4E  # noqa: E402  (accepted P4 evaluator, used unchanged)
import p9_evaluate as P9E  # noqa: E402
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402
from p3_stream_eval import Failures, evaluate_rgb_absence, evaluate_stream, native_rtf  # noqa: E402

CONTRACT = "p9-flight-evaluation-v1"
OUTPUT = "p9-evaluation.json"
VEHICLE = P4E.VEHICLE
INHERITED_ARTIFACTS = ("controller-result.json", "ros-events.jsonl", "rosbag/metadata.yaml", "mavlink/closed.json",
                       "source/probe-closed.json", "sensors/adapter-result.json", "p4/local_map.jsonl",
                       "p4/perception-result.json")
P9_ARTIFACTS = ("p9/flight.json", "p9/scenario.json", "p9/truth_poses.jsonl", "p9/contacts.jsonl", "p9/truth-closed.json",
                "p9/decision-ledger.jsonl", "p9/subscriptions-control.json", "p9/subscriptions-perception.json",
                "p9/lidar-scans.jsonl", "p9/lidar-closed.json")
EVALUATOR_FILES = ("p9_flight_evaluate.py", "p9_evaluate.py", "p9_truth_observer.py", "p9_lidar_recorder.py")


def finite(value):
    """JSON without NaN or infinity: a clearance to a kind of obstacle the scenario lacks is written as null."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


def evaluator_identity():
    files = {name: digest(P9 / "validation" / name) for name in EVALUATOR_FILES}
    files.update({"p4:" + k: v for k, v in P4E.evaluator_identity().items()})
    return files


def truth_track(run):
    """The vehicle's truth track in the accepted P4 form [(stamp_ns, position)], from the P9 truth ledger."""
    return [(r["stamp_ns"], r["poses"][VEHICLE]["position"]) for r in P9E.jsonl(Path(run) / "p9/truth_poses.jsonl")
            if VEHICLE in r["poses"]]


def safety(run, declaration, item, settings, envelope, f):
    """The truth side: the accepted P4 rules on the P9 track (interval, setpoints, tracking, latency), then H1–H3, H8,
    H9 from `p9_evaluate.flight`."""
    run = Path(run)
    track = truth_track(run)
    out = {"truth_samples": len(track)}
    f.check(len(track) > 10, "safety:truth_poses_missing")
    closed = run / "p9/truth-closed.json"
    f.check(closed.exists() and strict_json(closed).get("error") is None, "safety:truth_observer_error")
    f.check((run / "p9/contacts.jsonl").exists(), "safety:contact_ledger_missing")
    if not track:
        return out
    airborne = [t for t in track if t[1][2] > 0.5]  # as the accepted P4 rule
    out["truth_interval_max_s"] = max(((b[0] - a[0]) / 1e9 for a, b in zip(airborne, airborne[1:])), default=None)
    f.check(out["truth_interval_max_s"] is not None and out["truth_interval_max_s"] <= settings["truth_pose_interval_max_s"],
            "safety:truth_pose_interval")
    record = P9E.flight(run, item, VEHICLE)
    out["record"] = record
    f.check(record["H1_collisions"] <= settings["collisions_allowed"], "safety:collision_contact")
    f.check(record["H2_met"], "safety:truth_clearance")
    f.check(record["H3_imminent_states"] == 0, "p9:h3_imminent_contact")
    f.check(record["H8_subscriptions_ok"], "p9:h8_subscriptions")
    f.check(record["H9_met"], "p9:h9_envelope")
    boxes = declaration["boxes"]
    offset, events = P4E.local_to_world(run, track)
    out["local_to_world_offset_m"] = list(offset)
    inside, tracking = [], []
    for s in (e for e in events if e.get("event") == "setpoint" and e.get("phase") == "TRANSIT"):
        n, e, _ = s["fields"]["position"]
        world = (e + offset[0], n + offset[1])
        if any(P4E.box_clearance(world, b, 0.0) < envelope["r_body_m"] + settings["setpoint_obstacle_margin_m"] for b in boxes):
            inside.append(round(s["ros_sim_s"], 3))
    for s in events:
        if s.get("event") == "p4_decision" and s.get("target_enu") and s.get("vehicle_enu"):
            tracking.append(math.dist(s["target_enu"], s["vehicle_enu"]))
    out["setpoints_inside_inflated_boxes"] = inside[:20]
    out["tracking_max_m"] = max(tracking, default=None)
    f.check(not inside, "safety:setpoint_inside_inflated_obstacle")
    f.check(tracking and out["tracking_max_m"] <= settings["tracking_horizontal_m"], "safety:tracking")
    out["response_latency_sim_s"] = P4E.response_latency(events, settings["response_latency_sim_s"], f)
    out["min_truth_clearance_m"] = min((v for v in record["H2_min_clearance_m"].values() if math.isfinite(v)), default=None)
    return out


def evaluate(run):
    import p3_evaluate
    run = Path(run)
    summary = strict_json(run / "summary.json")
    validation_p3, sensors = p3_evaluate.configs()
    v4 = strict_json(P4 / "configs/p4_validation.yaml")
    config = json.loads((run / "p4_avoidance.yaml").read_text())
    f = Failures()
    p9 = summary.get("p9") or {}
    out = {"contract": CONTRACT, "run_id": run.name, "item": p9.get("item"), "kind": p9.get("kind"),
           "family": p9.get("family"), "frozen_manifest_sha256": summary.get("frozen_manifest_sha256"),
           "p3_baseline": summary.get("p3_baseline"), "evaluator_sha256": evaluator_identity(),
           "runtime_status": summary.get("status"), "runtime_failure": summary.get("failure")}
    f.check(summary.get("status") == "passed", "runtime_status:" + str(summary.get("failure")))
    p3_evaluate.common(run, summary, f, out)
    p3_evaluate.mandatory_artifacts(run, f, INHERITED_ARTIFACTS + P9_ARTIFACTS)
    f.check(summary.get("p3_baseline", {}).get("sha256") == v4["p3_baseline_manifest_sha256"], "p3_baseline_mismatch")
    declaration = strict_json(run / "p9/scenario.json") if (run / "p9/scenario.json").exists() else None
    f.check(declaration is not None and declaration.get("scenario") == p9.get("item"), "p9:scenario_declaration")
    window = summary["sensor_window_sim_s"]
    try:
        stream = evaluate_stream(run, window, validation_p3, sensors, require_association=True)
        out["depth_stream"] = {"status": stream["status"], "failures": stream["failures"],
                               "delivery": stream.get("delivery"), "processing": stream.get("processing")}
        f.items += ["depth:" + x for x in stream["failures"]]
        out["performance"] = P4E.performance(run, window, v4["performance"], f)
        transitions = {t["to"]: t["monotonic_s"] for t in summary["controller_result"]["transitions"]}
        end = transitions.get("COMPLETE") or transitions.get("RECOVERY")
        out["rgb_workload"] = "depth_only_flight"
        out["rgb_absence"] = evaluate_rgb_absence(run, (transitions["PRESTREAM_SAFE_SETPOINTS"], end),
                                                  validation_p3["rgb_absence_monitor"],
                                                  [p["pid"] for p in summary["processes"] if p.get("pid")])
        f.items += ["rgb_absence:" + x for x in out["rgb_absence"]["failures"]]
    except (ValueError, KeyError, FileNotFoundError, StopIteration) as exc:
        f.check(False, "sensor_evaluation_error:" + type(exc).__name__ + ":" + str(exc))
    p2_report = None
    try:
        p2_report, _log, _, _ = P4E.p2_integrity(run, summary, f, True)
        out["p2_integrity"] = {k: v for k, v in p2_report.items() if k != "timing"}
        out["p2_timing_status"] = p2_report["timing"].get("status")
    except (ValueError, KeyError, FileNotFoundError, StopIteration, IndexError) as exc:
        f.check(False, "p2_integrity_error:" + type(exc).__name__ + ":" + str(exc))
    try:
        P4E.native_commands(run, summary, f, out)
    except (ValueError, KeyError, FileNotFoundError) as exc:
        f.check(False, "native_command_evaluation_error:" + str(exc))
    P4E.mc(run, summary, f, out, True, p2_report)
    out["rtf"] = native_rtf(run)
    renderer = summary.get("renderer") or {}
    identity = strict_json(SIM / "configs/p3_d3d12_profile.json")["renderer_identity"]
    f.check(renderer.get("identified") is True and renderer.get("software") is False
            and identity in renderer.get("strings", []), "renderer_not_declared_d3d12")
    f.check(summary.get("controller_publishers_only_from_controller") is True, "competing_flight_publisher")
    result = summary.get("controller_result") or {}
    f.check(result.get("controller") == "p4_control", "controller_not_p4")  # the generated node keeps the P4 name
    command = next((p.get("command") or [] for p in summary.get("processes", []) if p.get("name") == "ros-controller"), [])
    f.check(bool(command) and Path(command[0]).name == "p9_control", "controller_not_p9")
    lidar = run / "p9/lidar-closed.json"
    closed = strict_json(lidar) if lidar.exists() else {}
    out["lidar"] = {k: closed.get(k) for k in ("subscribed", "scans", "info_changed", "error", "profile")}
    f.check(closed.get("error") is None and closed.get("subscribed") is True and closed.get("info_changed") == 0
            and (closed.get("scans") or 0) > 0, "p9:lidar_recorder")
    try:
        if declaration is None:
            raise FileNotFoundError("p9/scenario.json")
        out["safety"] = safety(run, declaration, p9.get("item"), v4["safety"], config["envelope"], f)
    except (ValueError, KeyError, FileNotFoundError, StopIteration) as exc:
        f.check(False, "p9_evaluation_error:" + type(exc).__name__ + ":" + str(exc))
    out["failures"] = f.items
    out["status"] = "passed" if not f.items else "failed"
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path)
    args = parser.parse_args(argv)
    output = args.run / OUTPUT
    if output.exists():
        raise SystemExit("Evaluation already exists; the first evaluation is retained")
    try:
        result = evaluate(args.run)
    except Exception as exc:  # incomplete evidence is recorded as failed, never missing
        summary = {}
        try:
            summary = strict_json(args.run / "summary.json")
        except Exception:
            pass
        result = {"contract": CONTRACT, "run_id": args.run.name, "item": (summary.get("p9") or {}).get("item"),
                  "runtime_status": summary.get("status"), "runtime_failure": summary.get("failure"),
                  "failures": ["runtime_status:" + str(summary.get("failure")),
                               "evaluator_incomplete_evidence:" + type(exc).__name__ + ":" + str(exc)],
                  "status": "failed"}
    atomic_json(output, finite(result), exclusive=True)
    print(result["status"], len(result["failures"]), "failures", flush=True)
    return 0 if result["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
