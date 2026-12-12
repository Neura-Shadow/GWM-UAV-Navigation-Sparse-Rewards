"""Explicit P9 block sequencer, with the fail-closed rules of contract `p9-dynamic-fusion-v1` §8 (P7-E §8 and P8
FC-1..FC-3 inherited; FC-5..FC-9 added). Nothing runs without --run inputs.

**One invocation, one block:** block 1 (A) or block 2 (B) of scope `p9-validation-32`, 16 flights each in the approved
schedule's order; on a development candidate, a dry run of V3 scenarios; or, on a V2 candidate, the 5 V2 flights of
scope `p9-v2-5` (the V2 design `docs/v3_sim_p9_v2_plan.md` §4: the same rules, B6 replacement included; FC-5 checks
the V2 script, `p9_v2_evaluate.script_check`, in place of H10, since `Supervisor9` does not decide in V2).

**Reused unchanged, by import:**
* from the accepted P7-E sequencer (and through it the frozen P7 one): the sequence loop under FC-1 (`sequence`,
  `Tracker`, `stop_reason`, `unflown`, `accounting`, `ledger_records`), the fsynced `Ledger`, the replacement and
  stop rules (`BlockRules`) and the runtime environment;
* the FC-2 host and process checks (`p7e_host`) and FC-3 (`p7e_assess.assess`).

**P9 changes only:**
* **The replacement cap is 2 per block** (B6), not P7's 10 % (1 of 16): `P9BlockRules`. An infrastructure-invalid
  flight is re-flown once, at the block's end. A third invalid flight, or an invalid re-flight, stops the block (FC-9).
* **Each flight** runs through `run_p9.sh`, is evaluated (`verify_p9_evidence.sh evaluate`), classified
  (`verify_p9_evidence.sh classify`, which reuses the frozen P7 classes), then assessed here:
  1. FC-3, unchanged (`p7e_assess.assess`);
  2. **FC-9:** a valid flight whose truth shows an envelope breach (H9) is infrastructure-invalid;
  3. **FC-5:** H10 (`p9_h10_check`), with the decision ledger closed and fsynced as the controller recorded it; a
     missing or unparseable ledger, or an executed action that does not reproduce S1–S5, stops the batch;
  4. FC-6 and FC-7 arrive as the classification's stop reasons;
  5. the retention profile (§9): FULL_VALIDATION for the reference flights, the dry runs and every flight with a
     safety or integrity event.

  The assessment is written to `p9/flight-assessment.json`, the H10 record to `p9/h10-record.json`.
* **FC-8:** drift of any P9 input, or of the P8, P7-E and P7 inputs P9 imports, stops the block.
* **R3's host baseline, V2 only** (the V2 design §40; `p9_host_gpu`): the pre-flight check (the GPU's lock, no P8,
  mains power, Docker Desktop stopped) joins FC-2's host check before the V2 authorization is consumed; a failure flies
  nothing and consumes nothing. It runs again before each V2 flight: a failure starts no runtime, and its record
  (`not_started`, `host_gpu_check`) stops the sequence. Nothing is retried.
* **T1, V2 only** (the V2 design §44): the sequencer records the GPU around each V2 runtime call, outside the flight's
  namespace, into the state folder beside the result (`*.gpu-<item>-a<attempt>.jsonl`); the flight's record carries
  the file's SHA-256 and summary (`gpu_record`). The runtime's namespace gains no process.

Valid flights are never re-flown, nothing is retried automatically, and the result is written once (exclusive).
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import time

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
P7E = REPO / "simulation/px4_gazebo_p7e"
for _path in (P7E / "scripts", P7E / "validation", P9 / "scripts", P9 / "validation"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import run_p7e_block as p7eb  # noqa: E402  (accepted P7-E code, used unchanged)
import p7e_assess  # noqa: E402
import p7e_host  # noqa: E402
import p9_h10_check  # noqa: E402
import p9_host_gpu  # noqa: E402
import p9_manifest  # noqa: E402
import p9_v2_evaluate  # noqa: E402
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402

RUN_P9 = P9 / "scripts/run_p9.sh"
EVIDENCE = P9 / "scripts/verify_p9_evidence.sh"
EVIDENCE_LINE = re.compile(r"^P9 evidence: (.+)$", re.M)
EVALUATION, RECORD = "p9-evaluation.json", "p9/flight-record.json"
ASSESSMENT, H10_RECORD, V2_SCRIPT_RECORD = "p9/flight-assessment.json", "p9/h10-record.json", "p9/v2-script-check.json"
FC5 = "safety_unverified:fc5_decision_ledger"
FC5_FSYNC = "safety_unverified:fc5_decision_ledger_not_closed"
CONTROLLER = "p9"


class P9BlockRules(p7eb.BlockRules):
    """The frozen rules, with the P9 cap: at most 2 replacements per block (B6); a third invalid flight stops (FC-9)."""

    def __init__(self, planned_flights, replacements_allowed=True):
        super().__init__(planned_flights, replacements_allowed)
        self.cap = p9_manifest.REPLACEMENT_CAP if replacements_allowed else 0


# ---- the plan -------------------------------------------------------------------------------------------------
def plan_flights(sched, block):
    name = p9_manifest.BLOCKS.get(int(block))
    order = sched["blocks"].get(name) if name else None
    if not order:
        raise SystemExit("No block %s in the approved P9 schedule" % block)
    return [{"slot": i + 1, "block": int(block), "block_name": name, "layout": sid, "controller": CONTROLLER,
             "position": 0, "attempt": 1, "plan_index": i} for i, sid in enumerate(order)]


def v2_flights(sched):
    return [{"slot": i + 1, "block": 0, "block_name": p9_manifest.V2_STAGE, "layout": sid, "controller": CONTROLLER,
             "position": 0, "attempt": 1, "plan_index": i} for i, sid in enumerate(p9_manifest.v2_items(sched))]


def dry_flights(approval):
    return [{"slot": 0, "block": 0, "block_name": "DRY", "layout": item, "controller": CONTROLLER, "position": 0,
             "attempt": 1, "plan_index": n} for n, item in enumerate(approval["items"])]


# ---- one flight ------------------------------------------------------------------------------------------------
def evidence(mode, run, runner=subprocess.run):
    return runner(["bash", str(EVIDENCE), mode, str(run)], text=True, capture_output=True)


def classify(run, runner=subprocess.run):
    """The classification in the accepted evaluators' environment; its record, or an error (an unclassified flight)."""
    done = evidence("classify", run, runner)
    path = Path(run) / RECORD
    if done.returncode != 0 or not path.exists():
        raise RuntimeError("classifier_failed:%d:%s" % (done.returncode, (done.stderr or "").strip()[-400:]))
    return strict_json(path)


def ledger_closed(run):
    """FC-5: the controller closed and fsynced the decision ledger, and it holds the records the controller wrote."""
    result_path = Path(run) / "controller-result.json"
    closed = (strict_json(result_path).get("p9") or {}) if result_path.exists() else {}
    path = Path(run) / "p9/decision-ledger.jsonl"
    lines = len([l for l in path.read_text().splitlines() if l.strip()]) if path.exists() else None
    return closed.get("fsynced") is True and lines is not None and closed.get("records") == lines, \
        {"controller_record": closed or None, "ledger_lines": lines}


def retention(record, value, dry):
    """Contract §9: FULL_VALIDATION for the reference flights, the dry runs and every flight with a safety or integrity
    event; SELECTIVE_RETENTION otherwise."""
    classes = record.get("classes") or {}
    events = bool(classes.get("safety_events") or classes.get("safety_unverified") or classes.get("integrity_events")
                  or value["stop_reasons"])
    sched = p9_manifest.schedule()
    reference = record.get("item") in sched["reference_flights_full_validation"] or record.get("item") in sched["v2"]
    return "FULL_VALIDATION" if dry or reference or events else "SELECTIVE_RETENTION"


def assess(run, record=None, h10=None, params=None):
    """FC-3 (unchanged), FC-9, FC-5 (H10, or the V2 script check, and the ledger close), and the retention profile.
    Writes the H10 (or V2 script) record and the P9 assessment."""
    run = Path(run)
    record = record if record is not None else classify(run)
    value = p7e_assess.assess(run, record)  # FC-3; validity and stop reasons of the record pass through
    fc9 = {"applied": False, "max_deviation_m": (record.get("fc9") or {}).get("max_deviation_m")}
    if value["validity"] == "valid" and (record.get("fc9") or {}).get("envelope_breach"):
        value.update(validity="infrastructure_invalid", outcome=None)
        fc9["applied"] = True
    v2 = (record.get("p9") or {}).get("scope") == p9_manifest.V2_SCOPE
    if v2:
        h10, check_record, check_key = h10 or p9_v2_evaluate.script_check(run), V2_SCRIPT_RECORD, "v2_script"
    else:
        params = params or strict_json(P9 / p9_manifest.PARAM_FILES["stack"])
        h10 = h10 or p9_h10_check.check_run(run, strict_json(run / "p4_avoidance.yaml"), params)
        check_record, check_key = H10_RECORD, "h10"
    (run / "p9").mkdir(exist_ok=True)
    atomic_json(run / check_record, h10, exclusive=True)
    stops = list(value["stop_reasons"])
    closed_ok, closed = ledger_closed(run)
    if not h10["ok"]:
        stops.append(FC5)
    if not closed_ok:
        stops.append(FC5_FSYNC)
    dry = (record.get("p9") or {}).get("dry_run") is True
    out = dict(value, contract="p9-flight-assessment-v1", stop_reasons=stops, fc9=fc9,
               flight_record_sha256=digest(run / RECORD) if (run / RECORD).exists() else None,
               ledger_close=dict(closed, ok=closed_ok))
    out[check_key] = {"ok": h10["ok"], "decisions": h10.get("decisions"), "reproduced": h10.get("reproduced"),
                      "violations": h10["violations"][:20], "record_sha256": digest(run / check_record)}
    out["retention_profile"] = retention(record, out, dry)
    atomic_json(run / ASSESSMENT, out, exclusive=True)
    return out


def runtime_command(flight, scope, manifest, authorization):
    command = ["bash", str(RUN_P9), "--run", "--item", flight["layout"], "--scope", scope]
    if scope != p9_manifest.DRY_RUN:
        command += ["--block", str(flight["block"]), "--slot", str(flight["slot"])]
    return command + ["--manifest", str(manifest), "--authorization", str(authorization), "--allow-simulated-flight"]


GPU_COVERS = ("the runtime call: from just before the runtime started to just after it returned, recorded by the "
              "sequencer outside the flight's namespace")


def gpu_start(path, popen=None):
    """T1 (§44): the GPU recorder, started in the sequencer before the runtime; (recorder, start error or None)."""
    recorder = p9_host_gpu.GpuRecorder(path, popen=popen, covers=GPU_COVERS)
    try:
        recorder.start()
        return recorder, None
    except Exception as exc:  # recorded; the flight goes on
        return recorder, "start:" + type(exc).__name__ + ":" + str(exc)[:200]


def gpu_stop(recorder, error=None):
    """Stops the recorder after the runtime returned; never raises."""
    try:
        out = recorder.stop()
    except Exception as exc:
        out = {"contract": p9_host_gpu.RECORD_CONTRACT, "file": str(recorder.path), "sha256": None,
               "errors": ["stop:" + type(exc).__name__ + ":" + str(exc)[:200]]}
    if error:
        out["errors"].insert(0, error)
    return out


def fly_one(flight, scope, manifest, authorization, judge=assess, run=subprocess.run, pre=None, gpu=None, popen=None):
    """One flight, its evaluation and the P9 assessment. After the runtime returns, nothing here raises: every
    failure is recorded, and an unclassified flight stops the block (BlockRules).

    `pre` (V2 only, the V2 design §40): R3's pre-flight check, run first. If it is not met, no runtime starts; the record
    says `not_started` with the check, and its stop reason stops the sequence.

    `gpu` (V2 only, the V2 design §44): the flight's GPU record file. The recorder runs here, in the sequencer, from just
    before the runtime starts to just after it returns, so the runtime's namespace gains no process."""
    check = pre() if pre is not None else None
    if check is not None and not check["passed"]:
        return dict(flight, run=None, not_started=True, host_gpu_check=check, runtime_exit_code=None,
                    classification={"validity": None, "stop_reasons": ["host_gpu_check_failed"]},
                    finished_unix_ns=time.time_ns())
    recorder, error = gpu_start(gpu(flight), popen) if gpu is not None else (None, None)
    try:
        completed = run(runtime_command(flight, scope, manifest, authorization), text=True, capture_output=True,
                        env=p7eb.frozen_block.runtime_env())
    finally:
        gpu_record = gpu_stop(recorder, error) if recorder is not None else None
    found = EVIDENCE_LINE.search(completed.stdout or "")
    path = Path(found.group(1)) if found else None
    record = dict(flight, run=str(path) if path else None, runtime_exit_code=completed.returncode,
                  runtime_stdout_tail=(completed.stdout or "")[-4000:], runtime_stderr_tail=(completed.stderr or "")[-4000:],
                  finished_unix_ns=time.time_ns(), host_gpu_check=check, gpu_record=gpu_record)
    if path is None:
        return record
    try:
        evaluated = evidence("evaluate", path, run)
        evaluation = path / EVALUATION
        record.update(evaluator_exit_code=evaluated.returncode, evaluator_stderr_tail=(evaluated.stderr or "")[-2000:],
                      evaluation_status=strict_json(evaluation).get("status") if evaluation.exists() else None,
                      evaluation_sha256=digest(evaluation) if evaluation.exists() else None)
    except Exception as exc:
        record["evaluator_error"] = type(exc).__name__ + ":" + str(exc)[:400]
    try:
        record["classification"] = judge(path)
    except Exception as exc:
        record["classification"] = {"validity": None, "stop_reasons": [], "error": type(exc).__name__ + ":" + str(exc)[:400]}
    for key, name in (("summary_sha256", "summary.json"), ("flight_record_sha256", RECORD), ("assessment_sha256", ASSESSMENT),
                      ("h10_record_sha256", H10_RECORD), ("v2_script_record_sha256", V2_SCRIPT_RECORD),
                      ("decision_ledger_sha256", "p9/decision-ledger.jsonl"),
                      ("truth_ledger_sha256", "p9/truth_poses.jsonl")):
        record[key] = digest(path / name) if (path / name).exists() else None
    return record


def gpu_path(output):
    """T1 (§44): each V2 flight's GPU record, beside the sequence's result and ledger, by item and attempt."""
    return lambda flight: Path(output).with_name(Path(output).name.replace(
        ".result.json", ".gpu-%s-a%d.jsonl" % (flight["layout"], flight["attempt"])))


def previous_block_ok(root, block, sha, sched=None):
    """FC-1: block 2 needs block 1's result, unstopped, for the approved plan, every planned flight accounted for
    (recomputed), and its ledger intact."""
    if int(block) == 1:
        return True, None
    path = p9_manifest.result_path(root, int(block) - 1, sha)
    if not path.exists():
        return False, "no result for block %d" % (int(block) - 1)
    prev = strict_json(path)
    planned = plan_flights(sched or p9_manifest.schedule(), int(block) - 1)
    if prev.get("manifest_sha256") != sha or prev.get("block") != int(block) - 1 or prev.get("planned") != planned:
        return False, "the result of block %d is not for this manifest and plan" % (int(block) - 1)
    if prev.get("stopped") is not False or prev.get("not_flown") or prev.get("interrupted") is not None:
        return False, "block %d stopped or left flights unflown" % (int(block) - 1)
    check = p7eb.accounting(planned, prev.get("flights") or [], prev.get("not_flown") or [], prev.get("missing_pairs") or [],
                            prev.get("interrupted"), False)
    if not (check["complete"] and check["all_flown_or_missing"]):
        return False, "block %d does not account for every planned flight" % (int(block) - 1)
    ledger = Path(prev["ledger"]["path"])
    if not ledger.exists() or digest(ledger) != prev["ledger"]["sha256"] or len(p7eb.ledger_records(ledger)) != len(prev["flights"]):
        return False, "the ledger of block %d does not match its result" % (int(block) - 1)
    return True, None


def dry_result_path(root, sha):
    return Path(root) / "state" / ("p9-dryrun-%s-%s.result.json" % (sha[:12], time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())))


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scope", choices=(p9_manifest.SCOPE, p9_manifest.DRY_RUN, p9_manifest.V2_SCOPE), required=True)
    parser.add_argument("--block", type=int, default=0)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--authorization", type=Path, required=True)
    args = parser.parse_args(argv)
    missing = [key for key in ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_RUN_GAZEBO_PX4_TESTS", "GWM_ALLOW_PX4_LAUNCH")
               if os.environ.get(key) != "1"]
    if missing:
        raise SystemExit("Missing explicit gates: " + ", ".join(missing))
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    frozen, sha = p9_manifest.verify_current(root, args.manifest)  # P8 fe2a0c6e, P7-E, P7 and P3-P6 inside it
    import mc_trace_runtime
    if mc_trace_runtime.selected_build(root, p7eb.SIM) != frozen["runtime"]["mc_trace_build"]:
        raise SystemExit("GWM_PX4_MC_TRACE=%s must select the frozen MC trace build" % mc_trace_runtime.CONTRACT)
    dry, v2 = args.scope == p9_manifest.DRY_RUN, args.scope == p9_manifest.V2_SCOPE
    if (dry or v2) and args.block:
        raise SystemExit("A dry run and the V2 flights have no block")
    if dry:
        approval = p9_manifest.require_dry_run_approval(args.authorization, sha, frozen)
        flights, operator, output = dry_flights(approval), approval["authorized_by"], dry_result_path(root, sha)
    elif v2:
        authorization = p9_manifest.require_v2_authorization(args.authorization, sha, frozen)
        output = p9_manifest.v2_result_path(root, sha)
        if output.exists():
            raise SystemExit("The V2 flights already have a result; results are never overwritten")
        flights, operator = v2_flights(p9_manifest.schedule()), authorization["authorized_by"]
    else:
        if frozen["development"]:
            raise SystemExit("A development candidate never flies a P9 block")
        authorization = p9_manifest.require_authorization(args.authorization, args.block, sha)
        output = p9_manifest.result_path(root, args.block, sha)
        if output.exists():
            raise SystemExit("This block already has a result; results are never overwritten")
        ok, why = previous_block_ok(root, args.block, sha)
        if not ok:
            raise SystemExit("Block %d cannot start: %s (FC-1)" % (args.block, why))
        flights, operator = plan_flights(p9_manifest.schedule(), args.block), authorization["authorized_by"]
    ledger_path = output.with_name(output.name.replace(".result.json", ".ledger.jsonl"))
    if ledger_path.exists():
        raise SystemExit("Ledger exists; a block never runs twice: %s" % ledger_path)
    if p9_manifest.live_locks(root):
        raise SystemExit("A live P9, P8, P7-E or P7 sequence holds %s" % p9_manifest.live_locks(root))
    host = p7e_host.check(root, len(flights))
    if v2:  # R3's host baseline (the V2 design §40), before anything is consumed
        host["p9_host_gpu"] = p9_host_gpu.check()
        host["passed"] = bool(host["passed"]) and host["p9_host_gpu"]["passed"]
    if not host["passed"]:
        record = output.with_name(output.name.replace(".result.json", ".not-flown-%d.json" % time.time_ns()))
        atomic_json(record, {"contract": "p9-not-flown-v1", "scope": args.scope, "block": args.block, "manifest_sha256": sha,
                             "host_check": host, "authorization_consumed": False}, exclusive=True)
        print("NOT FLOWN (host check failed): %s" % record, flush=True)
        return 1
    marker = None if dry else p9_manifest.consume_v2(root, sha, args.authorization) if v2 else \
        p9_manifest.consume(root, args.block, sha, args.authorization)
    p9_manifest.acquire_live_lock(root, sha)
    try:
        rules = P9BlockRules(len(flights), replacements_allowed=not dry)
        ledger = p7eb.Ledger(ledger_path)
        result = {"contract": "p9-dry-run-result-v1" if dry else "p9-v2-result-v1" if v2 else "p9-block-result-v1",
                  "scope": args.scope, "block": args.block, "manifest_sha256": sha,
                  "block_name": p9_manifest.V2_STAGE if v2 else p9_manifest.BLOCKS.get(args.block, "DRY"),
                  "p8_manifest_sha256": p9_manifest.P8_SHA256, "development": frozen["development"],
                  "baselines": frozen["baselines"], "specs_canonical_sha256": frozen["specs"]["canonical_sha256"],
                  "authorization": {"path": str(args.authorization), "sha256": digest(args.authorization), "authorized_by": operator},
                  "consumption_marker": str(marker) if marker else None, "host_check": host, "started_unix_ns": time.time_ns(),
                  "planned": flights, "replacement_cap": rules.cap, "automatic_retry": False, "dry_run": dry,
                  "engineering_credit": not (dry or v2), "stage": frozen.get("stage"),
                  "fail_closed_rules": ["FC-1", "FC-2", "FC-3", "FC-4", "FC-5", "FC-6", "FC-7", "FC-8", "FC-9"]}
        try:
            pre = p9_host_gpu.check if v2 else None  # R3 before each V2 flight (the V2 design §40)
            gpu = gpu_path(output) if v2 else None  # T1: the GPU recorded here, outside the namespace (§44)
            p7eb.sequence(result, flights, rules,
                          lambda f: fly_one(f, args.scope, args.manifest, args.authorization, pre=pre, gpu=gpu),
                          lambda: p9_manifest.source_drift(frozen, root), p7e_host.residual, ledger)
        finally:
            try:
                drift_end = p9_manifest.source_drift(frozen, root)
            except Exception as exc:
                drift_end = ["drift_check_failed:" + type(exc).__name__]
            for key in ("flights", "not_flown"):
                result.setdefault(key, [])
            result.setdefault("interrupted", None)
            result.update(replacements=rules.replacements, missing_pairs=rules.missing, stopped=rules.stop is not None,
                          stop_reason=rules.stop, completed_unix_ns=time.time_ns(), candidate_unchanged_at_end=not drift_end,
                          drift_at_end=drift_end[:8],
                          ledger={"path": str(ledger.path), "sha256": digest(ledger.path) if ledger.path.exists() else None})
            result["accounting"] = p7eb.accounting(flights, result["flights"], result["not_flown"], rules.missing,
                                                   result["interrupted"], result["stopped"])
            atomic_json(output, result, exclusive=True)
    finally:
        p9_manifest.release_live_lock(root, sha)
    print("%s P9 %s block %s: %s" % ("STOPPED" if rules.stop else "COMPLETED", args.scope, args.block, output), flush=True)
    return 1 if rules.stop else 0


if __name__ == "__main__":
    raise SystemExit(main())
