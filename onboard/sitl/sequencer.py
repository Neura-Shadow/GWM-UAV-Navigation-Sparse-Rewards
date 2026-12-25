"""Fly the authorized M4A rehearsals or flights, one after the other, and judge each (P10-M4A steps 2 and 4).

  sequencer.py --candidate FILE --authorization FILE

Before each: P9's checks of the host. After each: the run's files are safe on disk, and `evaluate.py` has judged them. The first
flight that does not pass ends the sequence. Nothing is repeated: the authorization for a flight is used up when it starts.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), *(str(HERE.parents[1] / "simulation" / p) for p in ("px4_gazebo_p9/scripts", "px4_gazebo/validation"))]
import candidate  # noqa: E402
import mc_trace_runtime  # noqa: E402
import run_p9_block as p9  # noqa: E402  (P9's sequencer: its host checks and records, unchanged)
from p3_provenance import atomic_json, digest  # noqa: E402

p9_manifest = p9.p9_manifest
GATES = ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_RUN_GAZEBO_PX4_TESTS", "GWM_ALLOW_PX4_LAUNCH")  # the operator sets them
REHEARSAL_NEEDS = ("no_simulator_process", "workspace_lock_free", "disk_floor")  # the rest is the operator's preparation (step 4)
RECORDERS = (("gpu", p9.gpu_start, p9.gpu_stop, "jsonl"), ("io", p9.io_start, p9.io_stop, "jsonl"), ("windows", p9.win_start, p9.win_stop, "csv"))


def host_check(root, count, rehearsal):
    """Every check is made and recorded. A rehearsal only needs the ones that the operator does not have to prepare."""
    out = p9.p7e_host.check(root, count)
    baseline, ok = p9.host_baseline_check(root)
    out.update(baseline)
    needed = REHEARSAL_NEEDS if rehearsal else [k for k, v in out.items() if isinstance(v, dict)]
    out["missed"] = [k for k in needed if not out.get(k, {}).get("passed")]
    out["passed"] = not out["missed"]
    return out


def evaluate(run, root):
    out = run / "m4a-evaluation.json"
    done = subprocess.run([str(root / "venv-px4/bin/python"), "-B", str(HERE / "evaluate.py"), str(run), "--out", str(out)],
                          capture_output=True, text=True)
    return json.loads(out.read_text()) if out.exists() else {"passed": False, "failures": ["evaluator:" + done.stderr[-400:]]}


def fly(name, args, root, sha, rehearsal, output):
    """One flight and its verdict."""
    record = {"flight": name, "host": host_check(root, 1, rehearsal), "run": None, "passed": False, "failures": []}
    if not record["host"]["passed"]:
        return {**record, "failures": ["host:" + k for k in record["host"]["missed"]]}
    candidate.consume(root, sha, args.authorization, name)
    command = ["bash", str(HERE / "run.sh"), "--run", "--flight", name, "--manifest", str(args.candidate), "--authorization",
               str(args.authorization), "--allow-simulated-flight"]
    env = {**os.environ, "GWM_PX4_MC_TRACE": mc_trace_runtime.CONTRACT, "GWM_ALLOW_SITL_COMMANDS": "0" if rehearsal else "1"}
    started = [(key, stop, start(output.with_name("%s-%s-%s.%s" % (output.stem, name, key, kind)))) for key, start, stop, kind in RECORDERS]
    try:
        done = subprocess.run(command, capture_output=True, text=True, env=env)
    finally:
        for key, stop, handle in reversed(started):
            record[key + "_record"] = stop(*handle)
    found = p9.EVIDENCE_LINE.search(done.stdout)
    record.update(exit_code=done.returncode, output_tail=done.stdout[-3000:], error_tail=done.stderr[-3000:])
    if not found:
        return {**record, "failures": ["nothing_was_started"]}
    run = Path(found.group(1))
    record.update(run=str(run), copy=p9.u2_copy_check(done.stdout, run))
    if not record["copy"]["verified"]:
        return {**record, "failures": ["records_lost:" + p for p in record["copy"]["problems"]]}
    verdict = evaluate(run, root)
    return {**record, "passed": verdict["passed"], "failures": verdict["failures"]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--candidate", required=True, type=Path)
    parser.add_argument("--authorization", required=True, type=Path)
    args = parser.parse_args(argv)
    missing = [gate for gate in GATES if os.environ.get(gate) != "1"]
    if missing:
        raise SystemExit("Missing explicit gates: " + ", ".join(missing))
    root = candidate.workspace()
    doc, sha = candidate.verify_current(root, args.candidate)
    names = candidate.require_authorization(args.authorization, sha, doc)["flights"]
    used = [n for n in names if candidate.marker(root, sha, args.authorization, n).exists()]
    if used:
        raise SystemExit("already flown under this authorization: " + ", ".join(used))
    output = root / "state" / ("p10-m4a-%s-%s.json" % (sha[:12], digest(args.authorization)[:12]))
    p9_manifest.acquire_live_lock(root, sha)
    records = []
    try:
        for name in names:
            records.append(fly(name, args, root, sha, doc["development"], output))
            print("%s: %s %s" % (name, "passed" if records[-1]["passed"] else "NOT PASSED", records[-1]["failures"]), flush=True)
            if not records[-1]["passed"]:
                break
        residual = p9.p7e_host.residual()
    finally:
        p9_manifest.release_live_lock(root, sha)
        atomic_json(output.with_name("%s-%d.json" % (output.stem, time.time_ns())),
                    {"contract": "p10-m4a-result-v1", "candidate_sha256": sha, "development": doc["development"], "planned": names,
                     "flights": records, "not_flown": names[len(records):]}, exclusive=True)
    print("left running: %s" % (residual or "nothing"))
    return 0 if len(records) == len(names) and all(r["passed"] for r in records) and not residual else 1


if __name__ == "__main__":
    raise SystemExit(main())
