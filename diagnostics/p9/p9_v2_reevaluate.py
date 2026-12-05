"""Diagnostic re-evaluation of the five recorded V2 flights (V2 candidate `e2d28887…`) with the V2 evaluator's
revision 2 (the V2 design §10: F-V2-1, F-V2-2). Offline and read-only.

**It is not a record.** It credits nothing and replaces nothing:
* the flights' own evaluations (`p9/v2-evaluation.json`, revision 1) stay as written;
* the V2 record r1 (`docs/evidence/v3_sim_p9_v2_record.json`, NOT PASSED) stays as written;
* the V2 record r2 comes only from new V2 flights of a new V2 candidate.

**Why it exists.** It checks the evaluator fixes on real data. V2-0 and V2-3 are expected to be met. V2-5 is expected
not to be, because these flights carried F-HD-1's heading offset (F1 was not yet in force).

**Per flight:**
* revision 2's criteria (`met`) and its key numbers: V2-0's classification, V2-3's beams, V2-5's errors and
  confirmations, V2-7's RTF;
* the heading against truth (descriptive);
* revision 1's `met` from the retained evaluation, for comparison;
* that no file of the run changed (size and mtime, before and after).

The output is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_v2_reevaluate.py [--root SIM_ROOT] [--out PATH]
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

REPO = Path(__file__).resolve().parents[2]
P9 = REPO / "simulation/px4_gazebo_p9"
sys.path[:0] = [str(P9 / "validation"), str(P9 / "scripts")]
import p9_v2_evaluate as V2E  # noqa: E402

CONTRACT = "p9-v2-reevaluation-v1"
V2_MANIFEST = "e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b"
RECORD_R1 = "docs/evidence/v3_sim_p9_v2_record.json"
OUT = "docs/evidence/v3_sim_p9_v2_reevaluation.json"
CRITERIA = ("V2-0", "V2-1", "V2-2", "V2-3", "V2-4", "V2-5", "V2-6", "V2-7")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def snapshot(run):
    """{relative path: (size, mtime_ns)} of every file in the run."""
    out = {}
    for path in sorted(Path(run).rglob("*")):
        if path.is_file():
            st = path.stat()
            out[path.relative_to(run).as_posix()] = (st.st_size, st.st_mtime_ns)
    return out


def key_numbers(doc):
    """The criteria and the numbers worth comparing, from one revision-2 evaluation."""
    if doc.get("error"):
        return {"met": doc.get("met"), "passed": False, "error": doc["error"]}
    v20, v23, v25 = doc["V2-0"], doc["V2-3"], doc["V2-5"]
    return {"met": doc["met"], "passed": doc["passed"],
            "V2-0": {k: v20.get(k) for k in ("validity", "outcome", "stop_reasons", "safety_events", "integrity_events")},
            "V2-3": {"scans": v23["scans"], "scans_without_ranges": v23["scans_without_ranges"],
                     "per_obstacle": {ob: {"beams": v["beams"], "fraction": v["fraction"]}
                                      for ob, v in v23["per_obstacle"].items()}},
            "V2-5": {"all": v25["all"], "confirmations": v25["confirmations"],
                     "confirmation_max_s": v25["confirmation_max_s"], "missed_intervals": v25["missed_intervals"],
                     "samples": v25["samples"]},
            "V2-7": doc["V2-7"],
            "heading_vs_truth": doc["descriptive"]["heading_vs_truth"]}


def reevaluate(result, evaluate=V2E.evaluate):
    flights = {}
    for flight in result.get("flights") or []:
        run = Path(flight["run"])
        before = snapshot(run)
        try:
            doc = V2E.finite(evaluate(run))
        except Exception as exc:  # recorded, never missing
            doc = {"passed": False, "error": type(exc).__name__ + ":" + str(exc)[:400]}
        r1 = run / V2E.OUTPUT
        r1_doc = json.loads(r1.read_text()) if r1.exists() else {}
        flights[flight["layout"]] = {
            "run": run.name, "validity": (flight.get("classification") or {}).get("validity"),
            "revision_2": key_numbers(doc),
            "revision_1": {"file": V2E.OUTPUT, "sha256": digest(r1) if r1.exists() else None,
                           "contract": r1_doc.get("contract"), "met": r1_doc.get("met")},
            "unchanged": snapshot(run) == before}
    met = {c: bool(flights) and all(((f["revision_2"].get("met") or {}).get(c) is True) for f in flights.values())
           for c in CRITERIA}
    return flights, met


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    parser.add_argument("--out", type=Path, default=REPO / OUT)
    args = parser.parse_args(argv)
    if args.out.exists():
        raise SystemExit("The re-evaluation is written once; %s exists" % args.out)
    result_path = args.root / "state" / ("p9-p9-v2-5-%s.result.json" % V2_MANIFEST)
    result = json.loads(result_path.read_text())
    if result.get("manifest_sha256") != V2_MANIFEST:
        raise SystemExit("The V2 result is not of candidate %s" % V2_MANIFEST[:8])
    started = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    flights, met = reevaluate(result)
    doc = {"contract": CONTRACT, "credit": False, "record": False,
           "purpose": "check the V2 evaluator's revision 2 (F-V2-1, F-V2-2) on the five recorded V2 flights; "
                      "not a V2 record (V2 design §10)",
           "started_utc": started, "finished_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
           "tool_sha256": digest(__file__), "evaluator": {"contract": V2E.CONTRACT, "sha256": digest(V2E.__file__)},
           "candidate_manifest_sha256": V2_MANIFEST,
           "v2_result": {"path": str(result_path), "sha256": digest(result_path)},
           "v2_record_r1": {"path": RECORD_R1, "sha256": digest(REPO / RECORD_R1) if (REPO / RECORD_R1).exists() else None},
           "flights": flights,
           "summary": {"criteria_met_revision_2": met,
                       "all_runs_unchanged": all(f["unchanged"] for f in flights.values()),
                       "expected": "V2-0 and V2-3 met; V2-5 not met (F-HD-1 in these flights)"}}
    with args.out.open("x") as stream:
        stream.write(json.dumps(V2E.finite(doc), indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(doc["summary"], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
