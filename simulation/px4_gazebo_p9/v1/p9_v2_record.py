"""P9 V2 record (contract `p9-dynamic-fusion-v1` §6 V2, H11, FC-8; the V2 design `docs/v3_sim_p9_v2_plan.md` §3):
the five V2 flights, hash-bound.

Compiled once, after the V2 flights (M3 step 5), from the frozen V2 candidate and the sequencer's V2 result:
* the candidate is a V2 candidate (`stage: "V2"`), the result is its own, nothing it binds has drifted (FC-8), and its
  package is the current one (a package change invalidates V1 and V2);
* per V2 world, its valid flight (a replacement where the first was infrastructure-invalid, B6 / I-V2-5), evaluated by
  `validation/p9_v2_evaluate.py` (V2-0..V2-7) unless it already has its evaluation (the first is retained);
* it binds the candidate's manifest hash, the package hash, the five world bindings, each flight's run and evaluation
  hashes, and every E-11 event;
* `summary.passed`: the V2 sequence ended without a stop and with the candidate unchanged, every world has a valid
  flight, and each flight met V2-0..V2-7. E-10 (V2-5) or E-11 (V2-6) unmet sets `summary.p9_c9_stop` (P9-C9: stop and
  report).

The P9 manifest requires this record, with a pass, for the development and production candidates (H11).

**Revisions.** Each V2 candidate flown gets its own record, and earlier records stay as they were; each revision names
the one before it.
* r1, `docs/evidence/v3_sim_p9_v2_record.json`: V2 candidate `e2d28887…`; NOT PASSED (E-10, F-V2-3; P9-C9).
* r2, `docs/evidence/v3_sim_p9_v2_record_r2.json`: the next V2 candidate, with F1 (EKF2 given the simulator's
  declination, finding F-HD-1) and the evaluator's revision 2 (F-V2-1, F-V2-2); the V2 design §10. NOT PASSED
  (E-10: F1 did not take effect in PX4 v1.17, finding F-V2-5; P9-C9).
* r3, `docs/evidence/v3_sim_p9_v2_record_r3.json`: the next V2 candidate, with H1 (EKF2 uses the simulator's
  declination for the initial heading only, finding F-V2-5) and the same evaluator; the V2 design §14. NOT PASSED
  (stopped after V2-D1, FC-5: Init mode breaks the P2 reference lock; finding F-V2-6; P9-C9).
* r4, `docs/evidence/v3_sim_p9_v2_record_r4.json`: the next V2 candidate, with F2b (PX4's `sensor_mag_sim` the only
  magnetometer, the gz Magnetometer system left out of the run's server configuration, EKF2 on PX4's defaults;
  findings §10) and the same evaluator; the V2 design §17. NOT PASSED (V2-7: RTF under 0.95 in all five flights, a
  host slowdown, §20; V2-0: V2-D4's Gazebo cleanup kill, a random Gazebo shutdown hang, §21).
* r5, `docs/evidence/v3_sim_p9_v2_record_r5.json`: the next V2 candidate, F2b flown again unchanged on a prepared host
  (K1), with the runner recording a Gazebo shutdown hang (N2); the same evaluator; the V2 design §22. NOT PASSED
  (V2-D1 and V2-D2 ended on the P2 controller's `observation_gap` abort, E-11 unmet; a WSL disk stall, §25; P9-C9).
* r6, `docs/evidence/v3_sim_p9_v2_record_r6.json`: the next V2 candidate, flown again unchanged (W1); the same
  runner and evaluator; the V2 design §25. NOT PASSED (STOPPED after V2-D3 on a safety event: a WSL disk stall ended
  on P2's `stale_state`, P2 sent no LAND and PX4's failsafe landed the vehicle; V2-7 unmet; §27; P9-C9).
* r7, `docs/evidence/v3_sim_p9_v2_record_r7.json`: the next V2 candidate, flown again unchanged after the operator
  ends the host's episode (Y1); the same runner and evaluator; the V2 design §27. NOT PASSED (V2-7: RTF 0.919-0.943,
  F-V2-10, the render wait on a GPU the driver let drop to P8, §32-§35; V2-0: one perception frame over P4's limit,
  F-V2-11; not P9-C9).
* r8, `docs/evidence/v3_sim_p9_v2_record_r8.json`: the next V2 candidate on R3's host baseline (the GPU's clocks locked
  by the operator, checked before the sequence and each flight, and recorded through each flight); the sequencer and
  runner with R3's check and record, the same evaluator; the V2 design §40. Each flight also carries its pre-flight
  check and GPU record, as diagnostics: neither changes a criterion or `summary.passed`. NOT PASSED (V2-0 in all five:
  the r8 runner's GPU recorder ran inside the flight's namespace and P3's RGB-absence check counted it, F-V2-12, §43;
  V2-1..V2-7 met in all five, RTF 0.998; not P9-C9).
* r9, `docs/evidence/v3_sim_p9_v2_record_r9.json`: the next V2 candidate with T1: the runner back to r7's, and the GPU
  recorded by the sequencer outside the flight's namespace, its file beside the result and bound in the flight's
  record; the same evaluator; the V2 design §44. NOT PASSED (V2-D3 ended on P2's `observation_gap` abort before its
  first stop, E-11 unmet; the guest-wide WSL disk stall of F-V2-9, §47; P9-C9; V2-D1, D2, D4, D5 met V2-0..V2-7).
* r10, `docs/evidence/v3_sim_p9_v2_record_r10.json`: the next V2 candidate, flown again unchanged (U1); the same
  sequencer, runner and evaluator; the V2 design §48. NOT PASSED (V2-D3 ended on P2's `observation_gap` abort before its
  first stop, E-11 unmet; the F-V2-9 stall again, §51; P9-C9; V2-D1, D2, D4, D5 met V2-0..V2-7).
* r11, `docs/evidence/v3_sim_p9_v2_record_r11.json`: the next V2 candidate with U2 (the U2 design
  `docs/v3_sim_p9_u2_design.md`, approved; the V2 design §54): each flight's run and home-folder logs in tmpfs, copied
  back, fsynced and verified after `finalize` (the receipt beside the run); C1's clock check and the host-sleep check
  before the sequence and each flight; the I/O record around each flight; contract amendment A-U2 in force (FC-5 on the
  ledger's disk copy, FC-10 `evidence_lost`). The same evaluator. A flight without a verified copy is failed and never
  evaluated. Each flight also carries its copy-back result, pre-flight checks, GPU record and I/O record (with the
  swap deltas), as diagnostics: none changes a criterion or `summary.passed`. NOT PASSED (stopped after V2-D2 on FC-10:
  a slow start, F-V2-14, ran out P3's start-up deadline, and P3's shutdown then crashed before the controller existed,
  F-V2-13, so the copy found files changed after finalize; §59; P9-C9; V2-D1 met V2-0..V2-7).
* r12, `docs/evidence/v3_sim_p9_v2_record_r12.json`: the next V2 candidate with X1 (the V2 design §60): P9's runner
  makes P3's shutdown safe before the controller process exists (F-V2-13), and the sequencer records Windows' disk,
  process, memory and Hyper-V counters around each flight (`typeperf`, F-V2-14). The same evaluator. Each flight also
  carries its Windows record, as a diagnostic: it changes no criterion and not `summary.passed`.

  p9_v2_record.py --manifest FROZEN_V2_MANIFEST --result V2_RESULT [--root SIM_ROOT]
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation")]
import p9_manifest as M  # noqa: E402
import p9_v2_evaluate as V2E  # noqa: E402

CONTRACT = "p9-v2-record-v1"
RESULT_CONTRACT = "p9-v2-result-v1"
RECORD = M.OFFLINE_RECORDS["V2"]
REVISION = "r12"  # X1: F-V2-13's shutdown guard and the Windows record (the V2 design §60)
PREVIOUS = "docs/evidence/v3_sim_p9_v2_record_r11.json"  # r11 (575548e1…): not passed (FC-10 after F-V2-13; P9-C9)
CRITERIA = ("V2-0", "V2-1", "V2-2", "V2-3", "V2-4", "V2-5", "V2-6", "V2-7")
P9_C9 = ("V2-5", "V2-6")  # E-10 and E-11
HOST_BASELINE = ("R3 (the V2 design §40, §44): the GPU's clocks locked by the operator (nvidia-smi --lock-gpu-clocks), "
                 "checked before the sequence and each flight and recorded through each flight by the sequencer (r8-r10 "
                 "had it too). U2 (the U2 design §3, §6; the V2 design §54): the flight's run (4 GiB) and home-folder logs "
                 "(256 MiB each) in tmpfs inside its namespace, copied back, fsynced and verified after finalize; contract "
                 "amendment A-U2 (FC-5 on the ledger's disk copy, FC-10). C1 (§9): systemd-timesyncd masked by the "
                 "operator; the clock check and the host-sleep check before the sequence and each flight; host "
                 "preparation repeated after any host sleep, wake or restart. The I/O record (U3) around each flight. "
                 "X1 (the V2 design §60): Windows' counters recorded around each flight by typeperf (F-V2-14). "
                 "Host conditions that differ from P3-P8 and from V2 records r1-r11; no threshold depends on them.")


def valid_flights(result, items):
    """{world: its first valid flight record or None}."""
    out = {}
    for flight in result.get("flights") or []:
        layout = flight.get("layout")
        if layout in items and layout not in out and (flight.get("classification") or {}).get("validity") == "valid":
            out[layout] = flight
    return {item: out.get(item) for item in items}


def u2_summary(copy):
    """The copy back, as the sequencer checked it (diagnostic here; FC-10 decides through the flight's stop)."""
    if not copy:
        return None
    return {k: copy.get(k) for k in ("expected", "verified", "status_line", "receipt_sha256", "problems", "files", "bytes",
                                     "copy_s", "peaks", "residual_processes")}


def io_summary(record):
    if not record:
        return None
    summary = record.get("summary") or {}
    return {"sha256": record.get("sha256"), "errors": record.get("errors"),
            **{k: summary.get(k) for k in ("samples", "pswpin_delta", "pswpout_delta", "paging", "pgmajfault_delta",
                                           "io_full_total_us", "mem_available_min_kb", "tick_min", "tick_max",
                                           "largest_clock_step_s", "clock_steps_over_limit")}}


def windows_summary(record):
    """X1 (the V2 design §60): the flight's Windows record (F-V2-14), diagnostic only."""
    if not record:
        return None
    return {"sha256": record.get("sha256"), "errors": record.get("errors"), "stop": record.get("stop"),
            "summary": record.get("summary")}


def flight_evaluation(run_dir):
    """The flight's V2 evaluation, made now if it does not exist yet; (document, sha256)."""
    path = Path(run_dir) / V2E.OUTPUT
    if not path.exists():
        V2E.main([str(run_dir)])
    return json.loads(path.read_text()), M.digest(path)


def compile_record(frozen, sha, result, result_sha, evaluate=flight_evaluation, items=None, package=None):
    problems = []
    if frozen.get("stage") != M.V2_STAGE or frozen.get("scope") != M.V2_SCOPE:
        problems.append("not_a_v2_candidate")
    if result.get("contract") != RESULT_CONTRACT or result.get("manifest_sha256") != sha:
        problems.append("result_not_of_this_candidate")
    package = package or M.package_hash()
    if (frozen.get("build") or {}).get("package_hash") != package:
        problems.append("package_changed_since_the_freeze")
    items = items or M.v2_items()
    worlds = (frozen.get("worlds") or {}).get("scenarios") or {}
    flights = {}
    for item, flight in valid_flights(result, items).items():
        if flight is None or not flight.get("run"):
            flights[item] = {"run": None, "passed": False, "met": None, "world": worlds.get(item)}
            continue
        copy = flight.get("u2_copy") or {}
        if copy.get("expected") is not False and copy.get("verified") is not True:  # FC-10: never evaluated
            flights[item] = {"run": Path(flight["run"]).name, "slot": flight.get("slot"), "attempt": flight.get("attempt"),
                             "passed": False, "met": None, "world": worlds.get(item), "evidence_lost": True,
                             "u2_copy": u2_summary(copy), "stop_reasons": (flight.get("classification") or {}).get("stop_reasons"),
                             "windows_record": windows_summary(flight.get("windows_record"))}
            continue
        doc, digest = evaluate(flight["run"])
        flights[item] = {"run": Path(flight["run"]).name, "slot": flight.get("slot"), "attempt": flight.get("attempt"),
                         "summary_sha256": flight.get("summary_sha256"), "assessment_sha256": flight.get("assessment_sha256"),
                         "decision_ledger_sha256": flight.get("decision_ledger_sha256"),
                         "truth_ledger_sha256": flight.get("truth_ledger_sha256"),
                         "evaluation": {"file": V2E.OUTPUT, "sha256": digest}, "met": doc.get("met"),
                         "passed": doc.get("passed") is True, "error": doc.get("error"), "world": worlds.get(item),
                         "e11_events": (doc.get("V2-6") or {}).get("events"),
                         "host_gpu_check_passed": (flight.get("host_gpu_check") or {}).get("passed"),
                         "gpu_record": flight.get("gpu_record"),  # R3 and T1, diagnostic (the V2 design §40, §44)
                         # U2, C1 and U3, diagnostic (the V2 design §54)
                         "clock_check_passed": (flight.get("clock_check") or {}).get("passed"),
                         "host_sleep_check_passed": (flight.get("host_sleep_check") or {}).get("passed"),
                         "u2_copy": u2_summary(copy), "io_record": io_summary(flight.get("io_record")),
                         "windows_record": windows_summary(flight.get("windows_record"))}  # X1 (§60), diagnostic
    met = {c: all((f["met"] or {}).get(c) is True for f in flights.values()) for c in CRITERIA}
    sequence = {"stopped": result.get("stopped"), "stop_reason": result.get("stop_reason"),
                "replacements": result.get("replacements"), "candidate_unchanged_at_end": result.get("candidate_unchanged_at_end"),
                "flown": len(result.get("flights") or []), "not_flown": len(result.get("not_flown") or []),
                "host_gpu_check_passed": (((result.get("host_check") or {}).get("p9_host_gpu")) or {}).get("passed"),
                "clock_check_passed": (((result.get("host_check") or {}).get("clock_check")) or {}).get("passed"),
                "host_sleep_check_passed": (((result.get("host_check") or {}).get("host_sleep_check")) or {}).get("passed")}
    sequence_ok = sequence["stopped"] is False and sequence["candidate_unchanged_at_end"] is True
    passed = not problems and sequence_ok and all(f["passed"] for f in flights.values())
    return {
        "contract": CONTRACT,
        "governed_by": "p9-dynamic-fusion-v1 §6 V2, H11, FC-5, FC-8, FC-10 (A-U2), P9-C9; V2 design (I-V2-1..I-V2-5, F-V2-1, F-V2-2, §17: F2b, §22: N2, §25: W1, §27: Y1, §40: R3, §44: T1, §48: U1, §54: U2, §60: X1); U2 design (revision 2, approved)",
        "revision": REVISION,
        "previous": {"path": PREVIOUS, "sha256": M.digest(REPO / PREVIOUS) if (REPO / PREVIOUS).exists() else None},
        "compiler_sha256": M.digest(Path(__file__)), "evaluator_sha256": M.digest(Path(V2E.__file__)),
        "evaluator_contract": V2E.CONTRACT,
        "candidate": {"manifest_sha256": sha, "stage": frozen.get("stage"), "development": frozen.get("development"),
                      "scope": frozen.get("scope"), "specs_canonical_sha256": (frozen.get("specs") or {}).get("canonical_sha256"),
                      "offline_records": frozen.get("offline_records")},
        "package": {"hash": package},
        "host_baseline": HOST_BASELINE,
        "worlds": {"base_world_sha256": (frozen.get("worlds") or {}).get("base_world_sha256"), "scenarios": worlds},
        "result": {"sha256": result_sha, **sequence},
        "flights": flights,
        "summary": {"passed": passed, "criteria_met": met, "sequence_ok": sequence_ok, "problems": problems,
                    "p9_c9_stop": not all(met[c] for c in P9_C9),
                    "descriptive": ["hold_s2 at the hover point", "RTF margin over V0b C3", "the goal approach's braking",
                                    "R3's pre-flight checks and GPU records",
                                    "U2's copy back, C1's checks and the I/O records (swap deltas)"]}}


def finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    args = parser.parse_args(argv)
    if (REPO / RECORD).exists():
        raise SystemExit("The V2 record is compiled once; %s exists" % RECORD)
    frozen = M.strict_json(args.manifest)
    sha = M.manifest_sha(frozen)
    drift = M.source_drift(frozen, args.root)
    if drift:
        raise SystemExit("FC-8: inputs of the V2 candidate changed: %s" % ", ".join(drift[:8]))
    record = compile_record(frozen, sha, M.strict_json(args.result), M.digest(args.result))
    with (REPO / RECORD).open("x") as stream:
        stream.write(json.dumps(finite(record), indent=1, sort_keys=True, allow_nan=False) + "\n")
    print(json.dumps(record["summary"]))
    return 0 if record["summary"]["passed"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
