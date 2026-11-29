"""P9 V0 sequence (plan `configs/p9_v0_plan.json`, or another V0-family plan such as `configs/p9_v0b_plan.json`):
prepare the authorization, then execute the plan's ground runs.

  prepare [--plan PLAN]                                    write the authorization and print its phrase
  execute --authorization A --confirm PHRASE --operator NAME

`execute`, from WSL, outside any namespace, with GWM_ALLOW_OPTIONAL_RUNTIME=1 and GWM_ALLOW_P9_V0=1:
1. the authorization must match the plan and every harness file on disk (SHA-256), and the phrase must match;
2. S-1: the pre-sequence host check (the P7 host-check functions with the plan's host section). If it fails, nothing
   runs and the authorization is not consumed;
3. the authorization is consumed: `state/p9-v0-<plan>.consumed.json`, created exclusively, so a second execute fails;
4. per run, in plan order: the S-2 pre-check, one namespace run (`run_p9_v0.sh`), the evaluator's run record. The
   sequence stops on a failed pre-check, the first invalid run (S-3..S-5), disk below the floor (S-6) or the
   operator's stop file (S-7). One ledger row per run;
5. the result and the V0 report, whether the sequence completed or stopped.
Nothing is retried.
"""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import uuid

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(REPO / "simulation/px4_gazebo_p7/scripts"),
                str(REPO / "simulation/px4_gazebo/validation")]
from p3_provenance import digest, strict_json  # noqa: E402
import p7_host  # noqa: E402  (frozen P7, read-only)
from p9_v0_runner import (HARNESS, PLAN, STOP_FILE, gates, harness, harness_digests,  # noqa: E402,F401
                          mem_available_bytes, plan_path)

GATES = ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_ALLOW_P9_V0")  # plus the plan's own runtime_gate (V0b)
WRAPPER = P9 / "scripts/run_p9_v0.sh"
EVALUATOR = P9 / "validation/p9_v0_evaluate.py"


def root():
    return Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))


def phrase(plan_sha, runs, label="p9 v0"):
    return "authorize %s %s running %d ground runs" % (label, plan_sha, runs)


def label(plan):
    return plan.get("phrase_label", "p9 v0")


def paths(base, plan_sha):
    state = base / "state"
    return {"authorization": state / ("p9-v0-authorization-%s.json" % plan_sha[:12]),
            "consumed": state / ("p9-v0-%s.consumed.json" % plan_sha),
            "ledger": state / ("p9-v0-%s.ledger.jsonl" % plan_sha),
            "result": state / ("p9-v0-%s.result.json" % plan_sha),
            "report": state / ("p9-v0-%s.report.json" % plan_sha)}


def host_config(plan):
    wsl = dict(plan["host"]["wsl"], planned_bytes_per_flight=plan["host"]["wsl"]["planned_bytes_per_run"])
    return {"windows": plan["host"]["windows"], "wsl": wsl}


def host_check(plan, base, runs, windows=None, processes=None, free_bytes=None, mem_bytes=None):
    """S-1 (with the Windows part) or S-2 (`windows=False`: WSL part only). Supplied values are for tests."""
    c = host_config(plan)
    out = {"contract": "p9-v0-host-check-record-v1"}
    if windows is not False:
        try:
            out.update(p7_host.windows_checks(windows if windows is not None else p7_host.windows_state(c), c))
        except Exception as exc:
            out["windows"] = {"passed": False, "error": type(exc).__name__ + ":" + str(exc)}
    found = processes if processes is not None else p7_host.simulator_processes(c["wsl"]["simulator_process_pattern"])
    out["no_simulator_process"] = {"passed": not found, "found": found[:10]}
    out["workspace_lock_free"] = {"passed": p7_host.lock_free(base / c["wsl"]["workspace_lock"])}
    out["disk_floor"] = p7_host.disk_check(free_bytes if free_bytes is not None else shutil.disk_usage(base).free, runs, c)
    mem = mem_bytes if mem_bytes is not None else mem_available_bytes()
    out["mem_available"] = {"passed": mem >= c["wsl"]["mem_available_start_min_bytes"], "bytes": mem,
                            "min_bytes": c["wsl"]["mem_available_start_min_bytes"]}
    out["no_stop_file"] = {"passed": not (base / STOP_FILE).exists()}
    out["passed"] = all(v.get("passed") for v in out.values() if isinstance(v, dict))
    return out


def prepare(base, plan_file=None):
    plan_file = plan_path(plan_file)
    plan = strict_json(plan_file)
    plan_sha = digest(plan_file)
    p = paths(base, plan_sha)
    t = plan["timing"]
    data = {"contract": "p9-v0-authorization-v1", "plan": str(plan_file.relative_to(REPO)), "plan_sha256": plan_sha,
            "harness_sha256": harness_digests(plan_file),
            "runs": [{"index": i, "configuration": c} for i, c in enumerate(plan["order"])],
            "run_count": len(plan["order"]), "run_wall_deadline_s": t["run_wall_deadline_s"],
            "max_wall_s": len(plan["order"]) * (t["run_wall_deadline_s"] + 8 * t["graceful_stop_wall_s"]),
            "gates": list(gates(plan)), "phrase": phrase(plan_sha, len(plan["order"]), label(plan)),
            "prepared_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "scope": plan["scope"]}
    with p["authorization"].open("x") as stream:
        stream.write(json.dumps(data, indent=1, sort_keys=True) + "\n")
    return p["authorization"], data


def verify(authorization, confirm):
    data = strict_json(authorization)
    if data.get("contract") != "p9-v0-authorization-v1" or not data.get("plan"):
        raise PermissionError("the authorization does not name a V0-family plan")
    plan_file = plan_path(REPO / data["plan"])
    plan_sha = digest(plan_file)
    if data.get("plan_sha256") != plan_sha:
        raise PermissionError("the authorization does not name this plan")
    if data.get("harness_sha256") != harness_digests(plan_file) or set(data["harness_sha256"]) != set(harness(plan_file)):
        raise PermissionError("a harness file differs from the authorization")
    plan = strict_json(plan_file)
    if confirm != data["phrase"] or confirm != phrase(plan_sha, len(plan["order"]), label(plan)):
        raise PermissionError("the confirmation phrase does not match")
    return data, plan_sha, plan_file


def run_one(base, plan, index, config, marker, env):
    """One namespace run. The plan file comes from the consumed marker, the authority for every run."""
    plan_file = REPO / strict_json(marker)["plan"]
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_id = "%s-%s-%s-%02d-%s" % (stamp, plan.get("run_label", "p9v0"), config, index, uuid.uuid4().hex[:8])
    timeout = plan["timing"]["run_wall_deadline_s"] + 8 * plan["timing"]["graceful_stop_wall_s"]
    try:
        done = subprocess.run(["bash", str(WRAPPER), "--run", "--plan", str(plan_file), "--config", config, "--index",
                               str(index), "--run-id", run_id, "--consumed", str(marker)],
                              env=env, timeout=timeout, capture_output=True, text=True)
        code, tail = done.returncode, (done.stdout + done.stderr)[-2000:]
    except subprocess.TimeoutExpired as exc:
        code, tail = "timeout", str(exc)[-2000:]
    run = base / "runs" / run_id
    record = None
    if (run / "summary.json").exists():
        ev = subprocess.run(["/usr/bin/python3", "-s", "-P", str(EVALUATOR), "run", str(run)], capture_output=True, text=True)
        if ev.returncode == 0:
            record = run / "p9v0/run-record.json"
        tail += ev.stderr[-1000:]
    return run, code, record, tail


def execute(base, authorization, confirm, operator, env=None, run=run_one, host=host_check):
    data, plan_sha, plan_file = verify(authorization, confirm)
    plan = strict_json(plan_file)
    missing = [g for g in gates(plan) if os.environ.get(g) != "1"]
    if missing:
        raise PermissionError("Missing explicit gates: " + ", ".join(missing))
    p = paths(base, plan_sha)
    check = host(plan, base, len(plan["order"]))
    if not check["passed"]:
        return {"status": "not_run", "stop": "S-1", "host_check": check}
    with p["consumed"].open("x") as stream:
        stream.write(json.dumps({"contract": "p9-v0-consumed-v1", "plan": data["plan"], "plan_sha256": plan_sha,
                                 "harness_sha256": data["harness_sha256"], "authorization_sha256": digest(authorization),
                                 "operator": operator, "host_check": check,
                                 "consumed_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")},
                                indent=1, sort_keys=True) + "\n")
    env = dict(os.environ if env is None else env)
    rows, records, stop = [], [], None
    with p["ledger"].open("x", buffering=1) as ledger:
        for index, config in enumerate(plan["order"]):
            pre = host(plan, base, len(plan["order"]) - index, windows=False)
            if not pre["passed"]:
                stop = "S-7" if not pre["no_stop_file"]["passed"] else ("S-6" if not pre["disk_floor"]["passed"] else "S-2")
                rows.append({"index": index, "configuration": config, "pre_check": pre, "executed": False})
                ledger.write(json.dumps(rows[-1], sort_keys=True) + "\n")
                break
            run_dir, code, record, tail = run(base, plan, index, config, p["consumed"], env)
            valid = bool(record) and json.loads(Path(record).read_text())["valid"]
            rows.append({"index": index, "configuration": config, "run": run_dir.name, "exit_code": code,
                         "record": str(record) if record else None,
                         "record_sha256": hashlib.sha256(Path(record).read_bytes()).hexdigest() if record else None,
                         "valid": valid, "executed": True, "tail": None if valid else tail})
            ledger.write(json.dumps(rows[-1], sort_keys=True) + "\n")
            if record:
                records.append(Path(record))
            if not valid:
                stop = "S-3"
                break
    result = {"contract": "p9-v0-result-v1", "plan_sha256": plan_sha, "status": "completed" if stop is None else "stopped",
              "stop": stop, "runs": rows, "operator": operator}
    if records:
        ev = subprocess.run(["/usr/bin/python3", "-s", "-P", str(EVALUATOR), "report", "--plan", str(plan_file), "--records",
                             *map(str, records), "--out", str(p["report"])], capture_output=True, text=True)
        result["report"] = str(p["report"]) if ev.returncode == 0 else None
        result["report_stdout"] = ev.stdout.strip()[-500:]
    with p["result"].open("x") as stream:
        stream.write(json.dumps(result, indent=1, sort_keys=True) + "\n")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    pre = sub.add_parser("prepare")
    pre.add_argument("--plan", type=Path, default=None)
    ex = sub.add_parser("execute")
    ex.add_argument("--authorization", type=Path, required=True)
    ex.add_argument("--confirm", required=True)
    ex.add_argument("--operator", required=True)
    args = parser.parse_args(argv)
    base = root()
    if args.cmd == "prepare":
        path, data = prepare(base, args.plan)
        print(json.dumps({"authorization": str(path), "sha256": digest(path), "phrase": data["phrase"],
                          "runs": data["run_count"], "max_wall_s": data["max_wall_s"]}, indent=1))
        return 0
    result = execute(base, args.authorization, args.confirm, args.operator)
    print(json.dumps({k: result.get(k) for k in ("status", "stop", "report", "report_stdout")}, indent=1))
    return 0 if result["status"] == "completed" else 3


if __name__ == "__main__":
    raise SystemExit(main())
