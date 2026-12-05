"""P9 flight classification (contract `p9-dynamic-fusion-v1` §8: P7-E §8 inherited, FC-6, FC-7 and the FC-9 fact).
Offline only.

**Inputs.** One finalized P9 run after `p9_flight_evaluate.py` wrote `p9-evaluation.json`, the run's summary and
controller result, its ULog (through the accepted P2 reader) and its decision ledger. It trusts no self-report alone.

**Reused from the frozen P7 classifier** (`p7_classify.py` of candidate 0799c37e, loaded from its own file, unchanged):
* **validity:** valid = armed evidence (the ULog shows ARMED, or the controller entered TAKEOFF); a disagreement
  between the two is an integrity event; no armed evidence = infrastructure-invalid;
* **the classes** (`sort_items`): safety events, safety-unverified, mission failures, integrity events. A flight that
  never armed stops only on Policy A or a competing publisher;
* **D15** (`p2_ulog_facts`, `p2_ulog_failures`): when the accepted P2 integrity check raises, its safety facts are
  read from the ULog; if they hold, the error is an integrity event.

**P9 adds:**
* `safety:contact_ledger_missing` is safety-unverified, as P7's `contact_ledger_missing`;
* **FC-6:** every `p9_no_safe_action` and `p9_safety_unverified_stale` event of the decision ledger is a safety event;
* **FC-7:** `p9:h8_subscriptions` (a truth topic, or an unrecorded subscription list) is an integrity event that stops;
* **H3** (`p9:h3_imminent_contact`) is a hard-criterion failure: reported, and it fails H3 in the report, but it is not
  a stop, since neither the inherited stop list nor §8 holds it;
* **the FC-9 fact:** `p9:h9_envelope` and the worst deviation. The assessment (`run_p9_block.assess`) applies FC-9.

**Outcome:** `goal_success` if the goal rule held within the deadline (`p9_evaluate.flight` `success`), the vehicle
landed and disarmed, and the flight has no safety event and is safety-verified.

`p9_classify.py RUN` writes `p9/flight-record.json` with exclusive create. It runs inside `verify_p9_evidence.sh`, the
accepted evaluators' environment with `venv-px4` (`pyulog`).
"""
import importlib.util
import json
from pathlib import Path
import sys

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
P7 = REPO / "simulation/px4_gazebo_p7"
if str(REPO / "simulation/px4_gazebo/validation") not in sys.path:
    sys.path.insert(0, str(REPO / "simulation/px4_gazebo/validation"))
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402

CONTRACT = "p9-flight-record-v1"
CLASSIFIER = P7 / "validation/p7_classify.py"
EVALUATION, RECORD = "p9-evaluation.json", "p9/flight-record.json"
UNVERIFIED_EXTRA = ("safety:contact_ledger_missing",)
HARD_ONLY = ("p9:h3_imminent_contact",)
FC6_EVENTS = {"p9_no_safe_action": "fc6:no_safe_action", "p9_safety_unverified_stale": "fc6:stale_near_obstacle"}
FC7_ITEM, FC7_STOP = "p9:h8_subscriptions", "integrity_event:fc7_truth_subscription"
FC9_ITEM = "p9:h9_envelope"


def frozen_classifier():
    spec = importlib.util.spec_from_file_location("p7_classify_frozen", CLASSIFIER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def ledger_events(run):
    """Counts of FC-6 events in the decision ledger; None if it cannot be read (FC-5 is the assessment's)."""
    path = Path(run) / "p9/decision-ledger.jsonl"
    if not path.exists():
        return None
    counts = dict.fromkeys(FC6_EVENTS, 0)
    try:
        for line in path.read_text().splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("kind") == "decision":
                for event in row["decision"].get("events", []):
                    if event.get("event") in counts:
                        counts[event["event"]] += 1
    except (ValueError, KeyError, TypeError, AttributeError):
        return None
    return counts


def build_record(run, frozen=None, ulog_reader=None, p2_facts_reader=None):
    run = Path(run)
    frozen = frozen or frozen_classifier()
    ulog_reader, p2_facts_reader = ulog_reader or frozen.ulog_armed, p2_facts_reader or frozen.p2_ulog_facts
    summary = strict_json(run / "summary.json")
    result = summary.get("controller_result") or {}
    evaluation = strict_json(run / EVALUATION) if (run / EVALUATION).exists() else None
    takeoff = "TAKEOFF" in [t["to"] for t in result.get("transitions", [])]
    armed_ulog = ulog_reader(summary)
    valid = armed_ulog is True or takeoff
    failures = list((evaluation or {}).get("failures", []))
    classes = frozen.sort_items(failures)
    classes["hard_failures"] = []
    for item in failures:
        if item in UNVERIFIED_EXTRA:
            classes["integrity_events"].remove(item)
            classes["safety_unverified"].append(item)
        elif item in HARD_ONLY:
            classes["integrity_events"].remove(item)
            classes["hard_failures"].append(item)
    if evaluation is None:
        classes["safety_unverified"].append("evaluation_missing")
    if armed_ulog is not None and armed_ulog != takeoff:
        classes["integrity_events"].append("armed_evidence_disagreement")
    safety = (evaluation or {}).get("safety") or {}
    flight = safety.get("record") or {}
    p9 = summary.get("p9") or {}
    record = {"contract": CONTRACT, "run": run.name, "item": p9.get("item"), "kind": p9.get("kind"),
              "family": p9.get("family"), "p9": {k: p9.get(k) for k in ("scope", "block", "slot", "dry_run", "lidar_profile")},
              "evaluation": {"file": EVALUATION, "sha256": digest(run / EVALUATION) if evaluation else None,
                             "status": (evaluation or {}).get("status"), "failures": failures},
              "armed_evidence": {"ulog_armed": armed_ulog, "takeoff_transition": takeoff},
              "validity": "valid" if valid else "infrastructure_invalid",
              "classifier_sha256": digest(Path(__file__)), "frozen_classifier_sha256": digest(CLASSIFIER),
              "fc9": {"envelope_breach": FC9_ITEM in failures, "max_deviation_m": flight.get("H9_max_deviation_m")},
              "inputs": {"summary_sha256": digest(run / "summary.json"),
                         "flight_sha256": digest(run / "p9/flight.json") if (run / "p9/flight.json").exists() else None}}
    if not valid:
        stops = [i for i in classes["safety_events"] if i.startswith(frozen.SAFETY_EVENT_PREFIXES) or i in frozen.NEVER_ARMED_STOPS]
        record.update(outcome=None, classes=classes, fc6=None, goal_conditions=None, metrics=None,
                      stop_reasons=["safety_event:" + i for i in stops])
        return record
    events = ledger_events(run)
    for name, item in FC6_EVENTS.items():
        if events and events[name]:
            classes["safety_events"].append(item)
    if evaluation is not None and "min_truth_clearance_m" not in safety:
        classes["safety_unverified"].append("no_safety_evaluation")
    integrity = (evaluation or {}).get("p2_integrity") or {}
    p2_errors = [i for i in classes["safety_unverified"] if i.startswith(frozen.P2_ERROR_PREFIX)]
    p2_check = None
    if p2_errors:  # D15, as the frozen classifier
        facts = p2_facts_reader(summary)
        policy_checked = "native_commands" in (evaluation or {})
        p2_check = {"facts": facts, "policy_a_checked": policy_checked, "failures": None}
        if facts is not None and policy_checked:
            p2_check["failures"] = frozen.p2_ulog_failures(facts)
            for item in p2_errors:
                classes["safety_unverified"].remove(item)
                classes["integrity_events"].append(item)
            classes["safety_events"] += p2_check["failures"]
            integrity = {"final_landed": facts["final_landed"], "final_disarmed": facts["final_disarmed"]}
    conditions = {"goal_rule_within_deadline": flight.get("success") is True,
                  "landed_and_disarmed": integrity.get("final_landed") is True and integrity.get("final_disarmed") is True,
                  "no_safety_event": not classes["safety_events"], "safety_verified": not classes["safety_unverified"]}
    metrics = {k: flight.get(k) for k in ("H1_collisions", "H2_min_clearance_m", "H3_imminent_states", "H8_forbidden",
                                          "H9_max_deviation_m", "transit_s", "path_m", "time_efficiency", "path_efficiency",
                                          "unnecessary_wait_s", "safety_events")}
    metrics.update(rtf=(evaluation or {}).get("rtf"), tracking_max_m=safety.get("tracking_max_m"),
                   p4_outcome=result.get("p4_outcome"), final_state=result.get("final_state"),
                   abort_reason=(result.get("p4") or {}).get("abort_reason"), p2_failure=result.get("failure"))
    stops = ["safety_event:" + i for i in classes["safety_events"]] + ["safety_unverified:" + i for i in classes["safety_unverified"]]
    if FC7_ITEM in failures:
        stops.append(FC7_STOP)
    record.update(outcome="goal_success" if all(conditions.values()) else "failure", goal_conditions=conditions,
                  classes=classes, fc6=events, metrics=metrics, p2_ulog_check=p2_check, stop_reasons=stops)
    return record


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        raise SystemExit("Usage: p9_classify.py RUN")
    run = Path(argv[0])
    output = run / RECORD
    if output.exists():
        raise SystemExit("A flight record exists; the first classification is retained")
    output.parent.mkdir(exist_ok=True)
    record = build_record(run)
    atomic_json(output, record, exclusive=True)
    print(json.dumps({"validity": record["validity"], "outcome": record["outcome"], "stop_reasons": record["stop_reasons"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
