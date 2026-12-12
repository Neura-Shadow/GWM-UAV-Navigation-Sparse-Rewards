"""Explicit P9 block sequencer, with the fail-closed rules of contract `p9-dynamic-fusion-v1` §8 (P7-E §8 and P8
FC-1..FC-3 inherited; FC-5..FC-9 added). Nothing runs without --run inputs.

**One invocation, one block:** block 1 (A) or block 2 (B) of scope `p9-validation-32`, 16 flights each in the approved
schedule's order; on a development candidate, a dry run of V3 scenarios; or, on a V2 candidate, the 5 V2 flights of
scope `p9-v2-5` (the V2 design `docs/v3_sim_p9_v2_plan.md` §4: the same rules, B6 replacement included; FC-5 checks
the V2 script, `p9_v2_evaluate.script_check`, in place of H10, since `Supervisor9` does not decide in V2); or, on a V2
candidate, U2's diagnostic, scope `p9-u2-diag` (the U2 design `docs/v3_sim_p9_u2_design.md` §10): DG-0, then DG-1
and DG-2 only if DG-0 records a sentinel stall; no replacement, no credit, never counted toward V2, V3 or V4.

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
* **The host baseline, in every scope** (R3, the V2 design §40; C1 and the host-sleep rule, the U2 design §9, §11;
  `p9_host_gpu`, `p9_host_io`): R3's check (the GPU's lock, no P8, mains power, Docker Desktop stopped), the clock check
  (`systemd-timesyncd` not active, `tick` 10000 ± 10, no wall-clock step over 5 ms in 10 s) and the host-sleep check
  (the latest host-preparation record still holds: same guest boot, no Windows sleep, wake or restart since) join
  FC-2's host check before the authorization is consumed; a failure flies nothing and consumes nothing. They run again
  before each flight: a failure starts no runtime, and its record (`not_started`, with the check) stops the sequence.
  These are host preparation, not acceptance thresholds. Nothing is retried.
* **T1 and the I/O record, in every scope** (the V2 design §44; the U2 design §5, §10): the sequencer records the GPU
  and the guest's I/O (swap and paging counters, memory, pressure, disks, `tick`, the clock's offset; every 50 ms)
  around each runtime call, outside the flight's namespace, into `/dev/shm`, then copies each into the state folder
  beside the result (`*.gpu-<item>-a<attempt>.jsonl`, `*.io-<item>-a<attempt>.jsonl`); the flight's record carries each
  file's SHA-256 and summary (`gpu_record`, `io_record`). Diagnostics: neither changes a criterion. The runtime's
  namespace gains no process.
* **The Windows record, in every scope** (F-V2-14, the V2 design §60; `p9_host_io.WindowsRecorder`): around each
  runtime call the sequencer also starts `typeperf` on Windows through WSL's interop (Windows' disks, processes, memory
  and Hyper-V counters, every second, `configs/p9_windows_counters.txt`), its CSV under Windows' TEMP, then stops it
  and copies the CSV beside the result (`*.win-<item>-a<attempt>.csv`); the flight's record carries its SHA-256 and
  summary (`windows_record`). Descriptive only: a failure is recorded and the flight goes on.
* **U2's copy back and FC-10** (contract §8, amendment A-U2; the U2 design §6): a flight whose run was in memory must
  print `P9_U2_COPY verified <receipt>`, and the receipt beside the run must say `verified`, name the run, and hold the
  disk hashes of `summary.json` and the decision ledger as they are on disk. Otherwise the flight is **failed,
  `evidence_lost`**: it is not evaluated, it is never infrastructure-invalid, never replaced or excluded, and its stop
  reason stops the sequence. The receipt's SHA-256 is bound in the flight's record (`u2_copy`). **FC-5 (A-U2):** the
  decision ledger's disk copy must be in the verified receipt, fsynced, with the hash of the file the controller closed.

Valid flights are never re-flown, nothing is retried automatically, and the result is written once (exclusive).
"""
import argparse
import json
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
import p9_host_io  # noqa: E402
import p9_manifest  # noqa: E402
import p9_memory_run  # noqa: E402  (the receipt's path and status; nothing of it runs here)
import p9_v2_evaluate  # noqa: E402
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402

RUN_P9 = P9 / "scripts/run_p9.sh"
EVIDENCE = P9 / "scripts/verify_p9_evidence.sh"
EVIDENCE_LINE = re.compile(r"^P9 evidence: (.+)$", re.M)
EVALUATION, RECORD = "p9-evaluation.json", "p9/flight-record.json"
ASSESSMENT, H10_RECORD, V2_SCRIPT_RECORD = "p9/flight-assessment.json", "p9/h10-record.json", "p9/v2-script-check.json"
FC5 = "safety_unverified:fc5_decision_ledger"
FC5_FSYNC = "safety_unverified:fc5_decision_ledger_not_closed"
FC5_DISK = "safety_unverified:fc5_decision_ledger_disk_copy"  # A-U2
FC10 = "evidence_lost"  # A-U2
CONTROLLER = "p9"
LEDGER, TRACE = "p9/decision-ledger.jsonl", "timing-trace.jsonl"
U2_LINE = re.compile(r"^" + re.escape(p9_memory_run.STATUS_PREFIX) + r"(\S+) (.+)$", re.M)
HOST_IO = P9 / "scripts/p9_host_io.py"
PRE_FLIGHT = ("host_gpu_check", "clock_check", "host_sleep_check")  # in this order; the first not met stops
FAIL_CLOSED = ["FC-1", "FC-2", "FC-3", "FC-4", "FC-5", "FC-6", "FC-7", "FC-8", "FC-9", "FC-10"]
HOST_BASELINE = ("R3 (GPU lock, checked), U2 (the run and the home-folder logs in tmpfs, copied back and verified), C1 "
                 "(systemd-timesyncd masked; the clock and host-sleep checks), the host-sleep rule and the I/O record; "
                 "the U2 design §11")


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


def diag_flights():
    """DG-1 (slot 1, with U2) and DG-2 (slot 2, the run on disk), each on world V2-D3."""
    return [{"slot": slot, "block": 0, "block_name": "U2-diag", "layout": p9_manifest.DIAG_ITEM, "controller": CONTROLLER,
             "position": 0, "attempt": 1, "plan_index": slot - 1, "diag_run": run}
            for slot, run in sorted(p9_manifest.DIAG_SLOTS.items())]


def memory_run_expected(scope, flight):
    """U2 in every scope, except the diagnostic's DG-2 (the control on disk)."""
    return not (scope == p9_manifest.DIAG_SCOPE and not p9_manifest.diag_slot(flight["slot"])["memory_run"])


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


def receipt_run_files(receipt):
    return next(((m.get("files") or {}) for m in receipt.get("mounts") or [] if m.get("kind") == "run"), {})


def u2_copy_check(stdout, run):
    """FC-10 (A-U2): the runtime's status line and the receipt beside the run. Verified only if both say so, the receipt
    names this run, and `summary.json` and the decision ledger on disk have the receipt's hashes (a file on disk the
    receipt lacks, or the reverse, is a problem)."""
    run = Path(run)
    path = p9_memory_run.receipt_path(run)
    lines = U2_LINE.findall(stdout or "")
    out, problems = {"status_line": lines[-1][0] if lines else None, "receipt": str(path), "receipt_sha256": None}, []
    if not lines:
        problems.append("no_status_line")
    elif lines[-1][0] != p9_memory_run.VERIFIED:
        problems.append("status_line:" + lines[-1][0])
    elif lines[-1][1].strip() != str(path):
        problems.append("status_line_names_another_receipt")
    if not path.exists():
        problems.append("no_receipt")
    else:
        try:
            receipt = strict_json(path)
            out["receipt_sha256"] = digest(path)
            if receipt.get("status") != p9_memory_run.VERIFIED:
                problems.append("receipt_status:" + str(receipt.get("status")))
            if receipt.get("run") != str(run):
                problems.append("receipt_names_another_run")
            files = receipt_run_files(receipt)
            for rel in ("summary.json", LEDGER):
                entry, on_disk = files.get(rel), (run / rel).exists()
                if rel == "summary.json" and entry is None:
                    problems.append("receipt_lacks:" + rel)
                elif (entry is not None) != on_disk:
                    problems.append("receipt_and_disk_differ:" + rel)
                elif entry is not None and not (entry.get("disk_sha256") == entry.get("memory_sha256") == digest(run / rel)):
                    problems.append("hash_differs:" + rel)
            run_mount = next((m for m in receipt.get("mounts") or [] if m.get("kind") == "run"), {})
            out.update(files=len(files), bytes=run_mount.get("bytes"), copy_s=receipt.get("copy_s"),
                       peaks=receipt.get("peaks"), page_cache_dropped=run_mount.get("page_cache_dropped"),
                       residual_processes=len(((receipt.get("residual_processes") or {}).get("found")) or []),
                       home_problems=[p for m in receipt.get("mounts") or [] if m.get("kind") == "home"
                                      for p in m.get("problems") or []][:20])
        except Exception as exc:
            problems.append("receipt_unreadable:" + type(exc).__name__)
    out.update(verified=not problems, problems=problems)
    return out


def ledger_disk_copy(run):
    """FC-5 under A-U2: when the run was in memory (U2), the decision ledger is durable only as its disk copy, fsynced
    and verified by the copy back, with the hash of the file the controller closed."""
    run = Path(run)
    summary = strict_json(run / "summary.json") if (run / "summary.json").exists() else {}
    if (((summary.get("p9") or {}).get("memory_run")) or {}).get("enabled") is not True:
        return True, {"applies": False}
    path = p9_memory_run.receipt_path(run)
    try:
        receipt = strict_json(path)
        entry = receipt_run_files(receipt).get(LEDGER)
        on_disk = digest(run / LEDGER) if (run / LEDGER).exists() else None
        ok = (receipt.get("status") == p9_memory_run.VERIFIED and entry is not None and on_disk is not None
              and entry.get("fsynced") is True and entry.get("disk_sha256") == entry.get("memory_sha256") == on_disk)
        return ok, {"applies": True, "receipt_sha256": digest(path), "ledger_sha256": on_disk, "receipt_entry": entry}
    except Exception as exc:
        return False, {"applies": True, "error": type(exc).__name__ + ":" + str(exc)[:200]}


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
    v2 = (record.get("p9") or {}).get("scope") in (p9_manifest.V2_SCOPE, p9_manifest.DIAG_SCOPE)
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
    disk_ok, disk = ledger_disk_copy(run)
    if not disk_ok:
        stops.append(FC5_DISK)
    dry = (record.get("p9") or {}).get("dry_run") is True
    out = dict(value, contract="p9-flight-assessment-v1", stop_reasons=stops, fc9=fc9,
               flight_record_sha256=digest(run / RECORD) if (run / RECORD).exists() else None,
               ledger_close=dict(closed, ok=closed_ok), ledger_disk_copy=dict(disk, ok=disk_ok))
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


def staged_path(final, staging=None):
    """A record's file in `/dev/shm` during the runtime call (the U2 design §10), named uniquely."""
    return Path(staging or p9_host_io.STAGING) / ("p9-%d-%s" % (time.time_ns(), Path(final).name))


def gpu_start(path, popen=None, staging=None):
    """T1 (§44): the GPU recorder, started in the sequencer before the runtime, into `/dev/shm`; (recorder, start
    error or None)."""
    recorder = p9_host_gpu.GpuRecorder(staged_path(path, staging), popen=popen, covers=GPU_COVERS)
    recorder.final = Path(path)
    try:
        recorder.start()
        return recorder, None
    except Exception as exc:  # recorded; the flight goes on
        return recorder, "start:" + type(exc).__name__ + ":" + str(exc)[:200]


def gpu_stop(recorder, error=None):
    """Stops the recorder after the runtime returned, then copies its file into the state folder; never raises."""
    try:
        out = recorder.stop()
    except Exception as exc:
        out = {"contract": p9_host_gpu.RECORD_CONTRACT, "file": str(recorder.path), "sha256": None,
               "errors": ["stop:" + type(exc).__name__ + ":" + str(exc)[:200]]}
    final = getattr(recorder, "final", None)
    if final is not None:
        out.update(staged=str(recorder.path), staged_sha256=out.get("sha256"), file=str(final), sha256=None)
        try:
            if Path(recorder.path).exists():
                out["sha256"] = p9_host_io.stage_and_copy(recorder.path, final)
                if out["staged_sha256"] and out["sha256"] != out["staged_sha256"]:
                    out["errors"].append("copy_differs")
        except Exception as exc:
            out["errors"].append("copy:" + type(exc).__name__ + ":" + str(exc)[:200])
    if error:
        out["errors"].insert(0, error)
    return out


def io_start(path, staging=None):
    """The I/O record (U3), started in the sequencer before the runtime, into `/dev/shm`; never raises."""
    recorder = p9_host_io.IoRecorder(path, covers=GPU_COVERS)
    recorder.staged = staged_path(path, staging)
    try:
        recorder.start()
        return recorder, None
    except Exception as exc:
        return recorder, "start:" + type(exc).__name__ + ":" + str(exc)[:200]


def win_start(path):
    """The Windows record (F-V2-14), started before the runtime; never raises."""
    recorder = p9_host_io.WindowsRecorder(path, covers=GPU_COVERS)
    try:
        recorder.start()
        return recorder, None
    except Exception as exc:  # recorded; the flight goes on
        return recorder, "start:" + type(exc).__name__ + ":" + str(exc)[:200]


def win_stop(recorder, error=None):
    """Stops the Windows record and copies its CSV beside the result; never raises."""
    try:
        out = recorder.stop()
    except Exception as exc:
        out = {"contract": p9_host_io.WIN_CONTRACT, "file": str(recorder.path), "sha256": None,
               "errors": ["stop:" + type(exc).__name__ + ":" + str(exc)[:200]]}
    if error:
        out["errors"].insert(0, error)
    return out


def io_stop(recorder, error=None):
    """Stops the I/O record and copies it into the state folder; never raises."""
    try:
        out = recorder.stop()
    except Exception as exc:
        out = {"contract": p9_host_io.IO_CONTRACT, "file": str(recorder.path), "sha256": None,
               "errors": ["stop:" + type(exc).__name__ + ":" + str(exc)[:200]]}
    if error:
        out["errors"].insert(0, error)
    return out


class DiagLoad:
    """U2's diagnostic load (the U2 design §10, U2-k): the pressure (W1, W2) and the sentinel, each its own process
    started here, outside the flight's namespace; the sentinel's record goes to `/dev/shm`, then beside the result."""

    def __init__(self, name, root, record_path, seconds, popen=subprocess.Popen, staging=None):
        self.name, self.dir = name, p9_manifest.diag_dir(root, name)
        self.record_path, self.seconds, self.popen = Path(record_path), float(seconds), popen
        self.staged = staged_path(record_path, staging)
        self.procs, self.errors, self.started_unix_ns = {}, [], None

    def command(self, *args):
        return [sys.executable, "-s", str(HOST_IO)] + [str(a) for a in args]

    def start(self):
        self.dir.mkdir(parents=True)  # new; a second run of the same name refuses
        self.started_unix_ns = time.time_ns()
        self.procs["sentinel"] = self.popen(self.command("sentinel", "--file", self.dir / "sentinel.jsonl", "--record",
                                                         self.staged, "--seconds", self.seconds),
                                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.procs["pressure"] = self.popen(self.command("pressure", "--dir", self.dir, "--seconds", self.seconds),
                                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def wait(self, timeout):
        for proc in self.procs.values():
            try:
                proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                pass

    def stop(self):
        """Ends both processes (SIGTERM, then SIGKILL after 60 s) and copies the sentinel's record; never raises."""
        out = {"name": self.name, "dir": str(self.dir), "seconds_cap": self.seconds, "started_unix_ns": self.started_unix_ns}
        for key in ("pressure", "sentinel"):
            proc = self.procs.get(key)
            if proc is None:
                continue
            try:
                if proc.poll() is None:
                    proc.terminate()
                stdout, stderr = proc.communicate(timeout=60)
            except subprocess.TimeoutExpired:
                proc.kill()
                stdout, stderr = proc.communicate()
                self.errors.append(key + ":killed")
            except Exception as exc:
                stdout, stderr = "", ""
                self.errors.append(key + ":" + type(exc).__name__)
            lines = [line for line in (stdout or "").splitlines() if line.strip()]
            try:
                out[key] = json.loads(lines[-1]) if lines else None
            except ValueError:
                out[key] = None
            out[key + "_exit_code"] = proc.returncode
            if (stderr or "").strip():
                out[key + "_stderr_tail"] = stderr[-400:]
        out["stopped_unix_ns"] = time.time_ns()
        out["sentinel_record"] = {"file": str(self.record_path), "staged": str(self.staged), "sha256": None}
        try:
            if self.staged.exists():
                out["sentinel_record"]["sha256"] = p9_host_io.stage_and_copy(self.staged, self.record_path)
        except Exception as exc:
            self.errors.append("sentinel_copy:" + type(exc).__name__ + ":" + str(exc)[:160])
        out["errors"] = list(self.errors)
        return out


def diag_reading(name, load, run):
    """The reading rules (U2-g) on the sentinel's record and the controller's trace on disk; never raises."""
    try:
        rows = p9_host_io.read_sentinel(load["sentinel_record"]["file"])
        if name == "DG-0":
            return p9_host_io.dg0_reading(rows)
        return p9_host_io.dg_reading(name, rows, p9_host_io.read_trace(Path(run) / TRACE))
    except Exception as exc:
        return {"contract": p9_host_io.DIAG_CONTRACT, "dg": name, "result": "unreadable",
                "error": type(exc).__name__ + ":" + str(exc)[:200]}


def fly_one(flight, scope, manifest, authorization, judge=assess, run=subprocess.run, pre=None, gpu=None, popen=None,
            clock=None, sleep=None, io=None, staging=None, load=None, win=None):
    """One flight, its evaluation and the P9 assessment. After the runtime returns, nothing here raises: every
    failure is recorded, and an unclassified flight stops the block (BlockRules).

    `pre`, `clock`, `sleep` (the host baseline: R3, the V2 design §40; C1 and the host-sleep rule, the U2 design §9): the
    pre-flight checks, run first, in that order. If one is not met, no runtime starts; the record says `not_started`
    with the checks, and its stop reason stops the sequence.

    `gpu`, `io` (the V2 design §44; the U2 design §10): the flight's GPU and I/O record files. The recorders run here, in
    the sequencer, from just before the runtime starts to just after it returns, into `staging` (`/dev/shm`), then are
    copied beside the result, so the runtime's namespace gains no process.

    `load` (scope `p9-u2-diag` only): the diagnostic's pressure and sentinel around the runtime call, and the reading.

    U2 (FC-10, A-U2): a flight whose run was in memory needs a verified copy back; otherwise it is failed
    (`evidence_lost`), not evaluated, and stops the sequence."""
    checks = {key: None for key in PRE_FLIGHT}
    for key, fn in zip(PRE_FLIGHT, (pre, clock, sleep)):
        checks[key] = fn() if fn is not None else None
        if checks[key] is not None and not checks[key]["passed"]:
            return dict(flight, run=None, not_started=True, runtime_exit_code=None, **checks,
                        classification={"validity": None, "stop_reasons": [key + "_failed"]},
                        finished_unix_ns=time.time_ns())
    recorder, error = gpu_start(gpu(flight), popen, staging) if gpu is not None else (None, None)
    io_recorder, io_error = io_start(io(flight), staging) if io is not None else (None, None)
    win_recorder, win_error = win_start(win(flight)) if win is not None else (None, None)
    diag = load(flight) if load is not None else None
    try:
        if diag is not None:
            diag.start()
        completed = run(runtime_command(flight, scope, manifest, authorization), text=True, capture_output=True,
                        env=p7eb.frozen_block.runtime_env())
    finally:
        diag_record = diag.stop() if diag is not None else None
        io_record = io_stop(io_recorder, io_error) if io_recorder is not None else None
        windows_record = win_stop(win_recorder, win_error) if win_recorder is not None else None
        gpu_record = gpu_stop(recorder, error) if recorder is not None else None
    found = EVIDENCE_LINE.search(completed.stdout or "")
    path = Path(found.group(1)) if found else None
    record = dict(flight, run=str(path) if path else None, runtime_exit_code=completed.returncode,
                  runtime_stdout_tail=(completed.stdout or "")[-4000:], runtime_stderr_tail=(completed.stderr or "")[-4000:],
                  finished_unix_ns=time.time_ns(), gpu_record=gpu_record, io_record=io_record,
                  windows_record=windows_record, **checks)
    if diag_record is not None:
        diag_record["reading"] = diag_reading(diag.name, diag_record, path) if path else None
        try:
            diag_record["changed_outside"] = p9_host_io.changed_outside(diag_record["started_unix_ns"])
        except Exception as exc:
            diag_record["changed_outside"] = {"error": type(exc).__name__}
        record["diag"] = diag_record
    if path is None:
        return record
    expected = memory_run_expected(scope, flight)
    record["u2_copy"] = dict(u2_copy_check(completed.stdout, path), expected=True) if expected else {"expected": False}
    if expected and not record["u2_copy"]["verified"]:
        record["classification"] = {"validity": "valid", "outcome": "failed", "fc10": True,
                                    "stop_reasons": [FC10 + ":" + record["u2_copy"]["problems"][0]]}
        for key, name in (("summary_sha256", "summary.json"), ("decision_ledger_sha256", LEDGER)):
            record[key] = digest(path / name) if (path / name).exists() else None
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


def beside(output, kind):
    """A per-flight record beside the sequence's result and ledger, by item (or diagnostic run) and attempt."""
    return lambda flight: Path(output).with_name(Path(output).name.replace(
        ".result.json", ".%s-%s-a%d.jsonl" % (kind, flight.get("diag_run") or flight["layout"], flight["attempt"])))


def gpu_path(output):
    """T1 (§44): each flight's GPU record."""
    return beside(output, "gpu")


def io_path(output):
    """U3 (the U2 design §10): each flight's I/O record."""
    return beside(output, "io")


def win_path(output):
    """F-V2-14 (the V2 design §60): each flight's Windows record (typeperf's CSV)."""
    return lambda flight: Path(str(beside(output, "win")(flight))[:-len(".jsonl")] + ".csv")


def sentinel_path(output, name):
    return Path(output).with_name(Path(output).name.replace(".result.json", ".sentinel-%s.txt" % name))


def host_baseline_check(root, gpu=None, clock=None, sleep=None):
    """R3's check, the clock check and the host-sleep check, before anything is consumed."""
    out = {"p9_host_gpu": (gpu or p9_host_gpu.check)(), "clock_check": (clock or p9_host_io.clock_check)(),
           "host_sleep_check": (sleep or (lambda: p9_host_io.host_sleep_check(root)))()}
    return out, all(v.get("passed") is True for v in out.values())


def run_dg0(output, root, staging=None, popen=subprocess.Popen, wait=None):
    """DG-0 (U2-j): the pressure and the sentinel alone for 300 s, no simulator; with the I/O record."""
    io_recorder, io_error = io_start(Path(output).with_name(Path(output).name.replace(".result.json", ".io-DG-0.jsonl")),
                                     staging)
    load = DiagLoad("DG-0", root, sentinel_path(output, "DG-0"), p9_host_io.DG0_S, popen=popen, staging=staging)
    try:
        load.start()
        (wait or load.wait)(p9_host_io.DG0_S + 30)
    finally:
        record = load.stop()
        record["io_record"] = io_stop(io_recorder, io_error)
    record["reading"] = diag_reading("DG-0", record, None)
    return record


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
    parser.add_argument("--scope", choices=(p9_manifest.SCOPE, p9_manifest.DRY_RUN, p9_manifest.V2_SCOPE,
                                            p9_manifest.DIAG_SCOPE), required=True)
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
    diag = args.scope == p9_manifest.DIAG_SCOPE
    if (dry or v2 or diag) and args.block:
        raise SystemExit("A dry run, the V2 flights and U2's diagnostic have no block")
    if diag:
        authorization = p9_manifest.require_diag_authorization(args.authorization, sha, frozen)
        output = p9_manifest.diag_result_path(root, sha)
        if output.exists():
            raise SystemExit("U2's diagnostic already has a result; results are never overwritten")
        flights, operator = diag_flights(), authorization["authorized_by"]
    elif dry:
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
    baseline, baseline_ok = host_baseline_check(root)  # R3, C1 and the host-sleep rule, before anything is consumed
    host.update(baseline)
    host["passed"] = bool(host["passed"]) and baseline_ok
    if not host["passed"]:
        record = output.with_name(output.name.replace(".result.json", ".not-flown-%d.json" % time.time_ns()))
        atomic_json(record, {"contract": "p9-not-flown-v1", "scope": args.scope, "block": args.block, "manifest_sha256": sha,
                             "host_check": host, "authorization_consumed": False}, exclusive=True)
        print("NOT FLOWN (host check failed): %s" % record, flush=True)
        return 1
    marker = None if dry else p9_manifest.consume_diag(root, sha, args.authorization) if diag else \
        p9_manifest.consume_v2(root, sha, args.authorization) if v2 else \
        p9_manifest.consume(root, args.block, sha, args.authorization)
    p9_manifest.acquire_live_lock(root, sha)
    try:
        rules = P9BlockRules(len(flights), replacements_allowed=not (dry or diag))
        ledger = p7eb.Ledger(ledger_path)
        result = {"contract": "p9-dry-run-result-v1" if dry else "p9-v2-result-v1" if v2 else
                  "p9-u2-diag-result-v1" if diag else "p9-block-result-v1",
                  "scope": args.scope, "block": args.block, "manifest_sha256": sha,
                  "block_name": p9_manifest.V2_STAGE if v2 else "U2-diag" if diag else
                  p9_manifest.BLOCKS.get(args.block, "DRY"),
                  "p8_manifest_sha256": p9_manifest.P8_SHA256, "development": frozen["development"],
                  "baselines": frozen["baselines"], "specs_canonical_sha256": frozen["specs"]["canonical_sha256"],
                  "authorization": {"path": str(args.authorization), "sha256": digest(args.authorization), "authorized_by": operator},
                  "consumption_marker": str(marker) if marker else None, "host_check": host, "started_unix_ns": time.time_ns(),
                  "planned": flights, "replacement_cap": rules.cap, "automatic_retry": False, "dry_run": dry,
                  "engineering_credit": not (dry or v2 or diag), "stage": frozen.get("stage"),
                  "host_baseline": HOST_BASELINE, "fail_closed_rules": list(FAIL_CLOSED)}
        try:
            pre = p9_host_gpu.check  # R3 before each flight (the V2 design §40; every scope, the U2 design §11)
            clock, sleep = p9_host_io.clock_check, lambda: p9_host_io.host_sleep_check(root)  # C1, host sleep (§9)
            gpu, io = gpu_path(output), io_path(output)  # T1 and U3: recorded here, outside the namespace
            win = win_path(output)  # F-V2-14: Windows' counters, recorded on Windows (the V2 design §60)
            load = (lambda f: DiagLoad(f["diag_run"], root, sentinel_path(output, f["diag_run"]),
                                       p9_host_io.DG_CAP_S)) if diag else None

            def fly(f):
                return fly_one(f, args.scope, args.manifest, args.authorization, pre=pre, gpu=gpu, clock=clock,
                               sleep=sleep, io=io, load=load, win=win)
            if diag:
                try:
                    result["dg0"] = run_dg0(output, root)
                except Exception as exc:  # recorded as a stop; nothing is flown
                    rules.stop = "dg0_failed:" + type(exc).__name__ + ":" + str(exc)[:200]
                    result["dg0"] = {"reading": {"result": "failed"}}
                if result["dg0"]["reading"].get("result") != "stall_found":
                    flights = []  # DG-1 and DG-2 are not flown (U2-j); the operator decides
                    result["dg_flights_not_flown"] = "dg0_" + str(result["dg0"]["reading"].get("result"))
            p7eb.sequence(result, flights, rules, fly, lambda: p9_manifest.source_drift(frozen, root),
                          p7e_host.residual, ledger)
            if diag:
                readings = {f.get("diag_run"): ((f.get("diag") or {}).get("reading") or {}).get("result")
                            for f in result.get("flights") or []}
                result["diagnostic_reading"] = {
                    "DG-0": result["dg0"]["reading"].get("result"), "DG-1": readings.get("DG-1"),
                    "DG-2": readings.get("DG-2"),
                    "overall": p9_host_io.overall(readings.get("DG-1"), readings.get("DG-2"))}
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
