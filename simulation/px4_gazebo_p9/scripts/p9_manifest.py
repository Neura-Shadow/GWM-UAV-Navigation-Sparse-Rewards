"""P9 candidate identity, bindings, operator authorization and block bookkeeping (contract `p9-dynamic-fusion-v1` §2
B1, B5, B6, §8, §13). Nothing here starts runtime.

**What the P9 candidate binds (contract §2 "Binding"):**
* **The accepted P8 candidate `fe2a0c6e…`,** verified through the accepted `p8_manifest.verify_current`. That
  re-verifies P7-E `e9561f05`, the frozen P7 candidate and P3–P6 inside it, so every frozen file P9 imports is bound
  (B1).
* **The approved P9 specs** (B5): the bundle `configs/p9_specs.json` must carry the approved canonical SHA-256
  `83037c29…`, reproduce it from its own body, and every file and code hash it lists must match the files on disk
  (scenarios, schedule, admissibility and oracle, stack parameters, report plan, braking and hold-error records, the
  generator code).
* **The scenario worlds** (B5): for every V3 and V4 scenario, the SHA-256 of the generated world, of the obstacle
  trajectory file and of the scenario record, computed from the pinned PX4 base world. The vehicle model (V0b C3) and
  the lidar bridge, by file SHA-256, with the V0b asset pins checked against the PX4 tree PX4 runs from.
* **The V1 and V2 records** (H11), which must exist and record a pass.
* **The P9 tree** (configs, gz, owner, scripts, specs, validation, v1 and the ROS package), file by file. The tests
  live in `validation/`.
* **The P9 build receipt:** the built package must equal the package source.
* **The runtime identity,** with a Policy A approval that names P9. An earlier phase's approval never transfers.
* **The namespace-owner copy,** byte-identical to the P3 owner.
* **The host check** is the runner's (`p3_manifest.wsl_host`) and the sequencer's (`p7e_host`).

**Candidates.** A development candidate flies the V3 dry run only (the schedule's V3 scenarios). A real candidate flies
the 2 V4 blocks of scope `p9-validation-32` (A, then B), each under its own authorization (`max_attempts` 1, a
permanent marker). The live lock refuses a freeze or a second sequence while a P9, P8, P7-E or P7 sequence runs.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
SIM, P8 = REPO / "simulation/px4_gazebo", REPO / "simulation/px4_gazebo_p8"
for _path in (SIM / "scripts", SIM / "validation", P8 / "scripts", P9 / "scripts"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import p8_manifest  # noqa: E402  (accepted P8 code, used unchanged; it puts the P7-E and P7 scripts on the path)
import p7_manifest  # noqa: E402  (frozen P7 code, used unchanged)
import p9_flight_assets as FA  # noqa: E402
import p9_worlds  # noqa: E402
from p3_provenance import atomic_json, canonical_sha256, digest, strict_json  # noqa: E402

CONTRACT = "p9-candidate-manifest-v1"
SOURCE_FOLDERS = ("configs", "gz", "owner", "scripts", "specs", "validation", "v1", "ros2_ws/src/gwm_dynamic_navigation")
P8_MANIFEST = "state/p8-candidate-2a0ae57.json"
P8_SHA256 = "fe2a0c6e9052e69a8eb5be6fa2a15b55c13d034f9a9c9d213a3dd3bc73dfdc6a"
SPECS_FILE = "configs/p9_specs.json"
APPROVED_SPECS = "83037c29a4c2e142c7da983536d531598cbf29efc48802cc110ebd2839e8e6e1"
SPEC_PATHS = {"files_sha256": {"scenarios": P9 / "configs/p9_scenarios.json", "schedule": P9 / "configs/p9_schedule.json",
                               "admissibility": REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json"},
              "bound_sha256": {"stack_params": P9 / "configs/p9_stack_params.json",
                               "report_plan": P9 / "configs/p9_report_plan.json",
                               "braking_record": REPO / "docs/evidence/v3_sim_p9_m1_braking_a1.json",
                               "braking_record_original": REPO / "docs/evidence/v3_sim_p9_m1_braking.json",
                               "hold_error_record_a2": REPO / "docs/evidence/v3_sim_p9_a2_hold_error.json"}}
PARAM_FILES = {"stack": "configs/p9_stack_params.json", "impl": "configs/p9_impl_params.json"}
OFFLINE_RECORDS = {"V1": "docs/evidence/v3_sim_p9_v1_record.json", "V2": "docs/evidence/v3_sim_p9_v2_record.json"}
SCOPE = "p9-validation-32"
BLOCKS = {1: "A", 2: "B"}
DRY_RUN = "DRY"
AUTHORIZATION_CONTRACT = "p9-runtime-authorization-v1"
DRY_RUN_CONTRACT = "p9-dry-run-approval-v1"
REPLACEMENT_CAP = 2  # B6: an infrastructure-invalid flight is replaced once, at most 2 per block; FC-9: a third stops
OWNER = P9 / "owner/p9_namespace_owner.py"
P3_OWNER = SIM / "scripts/p3_namespace_owner.py"
LIVE_LOCK = "state/p9-live-run.lock"
BUILD_RECEIPT = "state/p9-built.json"
PX4_RECEIPT = "state/px4-mc-trace-built.json"
PACKAGE = P9 / "ros2_ws/src/gwm_dynamic_navigation"


# ---- identity -----------------------------------------------------------------------------------------------
def p9_source_files():
    files = {}
    for folder in SOURCE_FOLDERS:
        for path in sorted((P9 / folder).rglob("*")) if (P9 / folder).exists() else ():
            if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc":
                files[path.relative_to(REPO).as_posix()] = digest(path)
    return files


def specs_identity():
    """B5: the approved bundle, its own hash reproduced, and every file and code hash it lists matching the disk."""
    bundle = strict_json(P9 / SPECS_FILE)
    if bundle.get("canonical_sha256") != APPROVED_SPECS:
        raise ValueError("The P9 specs bundle is not the approved one (%s)" % bundle.get("canonical_sha256"))
    if canonical_sha256({k: v for k, v in bundle.items() if k != "canonical_sha256"}) != APPROVED_SPECS:
        raise ValueError("The P9 specs bundle does not reproduce its canonical SHA-256")
    differing = [key + ":" + name for key, paths in SPEC_PATHS.items() for name, path in paths.items()
                 if bundle[key].get(name) != digest(path)]
    differing += ["code:" + rel for rel, sha in bundle["code_sha256"].items() if digest(REPO / rel) != sha]
    if set(bundle["files_sha256"]) != set(SPEC_PATHS["files_sha256"]) or set(bundle["bound_sha256"]) != set(SPEC_PATHS["bound_sha256"]):
        differing.append("bundle_keys")
    if differing:
        raise ValueError("P9 specs files differ from the approved bundle: " + ", ".join(sorted(differing)))
    return {"bundle": SPECS_FILE, "canonical_sha256": APPROVED_SPECS, "bundle_file_sha256": digest(P9 / SPECS_FILE)}


def params_identity():
    """The two parameter files the stack checks by file SHA-256 (`--p9-*-params-sha256`)."""
    return {name: {"path": rel, "sha256": digest(P9 / rel)} for name, rel in PARAM_FILES.items()}


def offline_records():
    """H11: the V1 and V2 records, which must exist and record a pass."""
    out = {}
    for stage, path in OFFLINE_RECORDS.items():
        if not (REPO / path).exists():
            raise ValueError("The %s record (%s) does not exist" % (stage, path))
        value = strict_json(REPO / path)
        if (value.get("summary") or {}).get("passed") is not True:
            raise ValueError("The %s record does not record a pass" % stage)
        out[stage] = {"path": path, "sha256": digest(REPO / path)}
    return out


def owner_identity():
    if digest(OWNER) != digest(P3_OWNER):
        raise ValueError("The P9 namespace owner is not byte-identical to the P3 owner the QGC build pins")
    return {"path": OWNER.relative_to(REPO).as_posix(), "sha256": digest(OWNER)}


def package_manifest():
    return {p.relative_to(PACKAGE).as_posix(): digest(p) for p in sorted(PACKAGE.rglob("*"))
            if p.is_file() and "__pycache__" not in p.parts and p.suffix != ".pyc"}


def package_hash(manifest=None):
    return hashlib.sha256(json.dumps(manifest or package_manifest(), sort_keys=True).encode()).hexdigest()


def build_identity(root):
    path = Path(root) / BUILD_RECEIPT
    if not path.exists():
        raise ValueError("The P9 package is not built (%s missing)" % BUILD_RECEIPT)
    receipt = strict_json(path)
    if receipt.get("package_hash") != package_hash():
        raise ValueError("The P9 build differs from the package source")
    return {"receipt": BUILD_RECEIPT, "receipt_sha256": digest(path), "package_hash": receipt["package_hash"],
            "install": receipt["install"]}


def p8_binding(root):
    frozen, sha = p8_manifest.verify_current(root, Path(root) / P8_MANIFEST)  # P7-E, P7 and P3-P6 inside it
    if sha != P8_SHA256:
        raise ValueError("The accepted P8 candidate does not verify to " + P8_SHA256)
    return frozen, sha


def check_policy_approval(path, development):
    approval = strict_json(path)
    if not str(approval.get("candidate_phase", "")).startswith("P9"):
        raise PermissionError("The Policy A approval does not name a P9 candidate")
    if bool(approval.get("development_only")) != bool(development):
        raise PermissionError("A development-only Policy A approval binds development candidates only, and vice versa")
    return approval


# ---- the PX4 tree PX4 runs from, and the worlds (B5) --------------------------------------------------------------
def gz_env_value(text, name):
    hits = [line.split("=", 1)[1] for line in text.splitlines() if line.startswith("export %s=" % name)]
    if len(hits) != 1:
        raise ValueError("gz_env.sh: %s is not a unique line" % name)
    return hits[0]


def px4_gz_dirs(root):
    """(worlds folder, models folder, PX4 tree) that the selected MC-trace build's own gz_env.sh names."""
    receipt = strict_json(Path(root) / PX4_RECEIPT)
    text = (Path(receipt["build"]) / "rootfs/gz_env.sh").read_text()
    worlds, models = Path(gz_env_value(text, "PX4_GZ_WORLDS")), Path(gz_env_value(text, "PX4_GZ_MODELS"))
    return worlds, models, models.parents[3]  # <tree>/Tools/simulation/gz/models


def asset_differences(px4_tree, pins=None):
    """V0b's asset pins (the composed C3 model's includes, the base world, server.config) that differ in `px4_tree`."""
    pins = pins or strict_json(FA.V0B_PLAN)["pinned_assets_sha256"]
    return sorted(rel for rel, sha in pins.items()
                  if not (Path(px4_tree) / rel).is_file() or digest(Path(px4_tree) / rel) != sha)


def flown_scenarios(doc=None):
    """The scenarios this runner flies: V3 (dry run) and V4 (the blocks). V2 needs the passive-hover mode (M3)."""
    return [s for s in (doc or FA.scenarios())["scenarios"] if s["kind"] in ("v3", "v4")]


def world_bindings(base_world_text, doc=None):
    """{scenario id: world, trajectory and scenario SHA-256}, a pure function of the specs and the pinned base world."""
    doc = doc or FA.scenarios()
    out = {}
    for s in flown_scenarios(doc):
        text, _ = FA.world(s, base_world_text, doc["envelope"])
        out[s["id"]] = {"world_sha256": hashlib.sha256(text.encode()).hexdigest(), "scenario_sha256": s["sha256"],
                        "trajectories_sha256": hashlib.sha256(p9_worlds.trajectories(s["obstacles"]).encode()).hexdigest()
                        if s["obstacles"] else None}
    return out


def vehicle_identity(impl=None):
    impl = impl or strict_json(P9 / PARAM_FILES["impl"])
    return {"model_files_sha256": {rel: hashlib.sha256(text.encode()).hexdigest() for rel, text in FA.vehicle_model().items()},
            "bridge_sha256": hashlib.sha256(FA.bridge(impl).encode()).hexdigest(), "v0b_configuration": FA.V0B_CONFIG,
            "obstacle_system_sha256": digest(P9 / "gz/p9_obstacle_system.py")}


def worlds_identity(root):
    worlds, _models, tree = px4_gz_dirs(root)
    bad = asset_differences(tree)
    if bad:
        raise ValueError("PX4 assets differ from the V0b pins: " + ", ".join(bad))
    return {"px4_tree": str(tree), "base_world_sha256": digest(worlds / "default.sdf"),
            "scenarios": world_bindings((worlds / "default.sdf").read_text()), "vehicle": vehicle_identity()}


# ---- the candidate --------------------------------------------------------------------------------------------
def candidate(root, policy_approval, development=False):
    import p3_manifest
    check_policy_approval(policy_approval, development)
    p8_frozen, p8_sha = p8_binding(root)
    return {"contract": CONTRACT, "p9_contract": "p9-dynamic-fusion-v1", "development": bool(development),
            "engineering_credit_possible": not development,
            "baselines": dict(p8_frozen["baselines"], p8_sha256=p8_sha),
            "p8": {"manifest": P8_MANIFEST, "sha256": p8_sha,
                   "source_files_canonical_sha256": canonical_sha256(p8_frozen["p8_source_files"])},
            "p4": p8_frozen["p4"],
            "p9_source_files": p9_source_files(), "specs": specs_identity(), "params": params_identity(),
            "worlds": worlds_identity(root), "offline_records": offline_records(), "build": build_identity(root),
            "namespace_owner": owner_identity(),
            "runtime": p3_manifest.runtime_identity(root, policy_name="A", policy_approval=policy_approval,
                                                    mc_benchmark_run=p8_frozen["p5"]["mc_benchmark_run"]),
            "scope": SCOPE, "blocks": {str(k): v for k, v in BLOCKS.items()}, "replacement_cap": REPLACEMENT_CAP,
            "execution_allowed_without_authorization": False}


def manifest_sha(value):
    return canonical_sha256({k: v for k, v in value.items() if k != "frozen_unix_ns"})


def freeze(root, output, policy_approval, development=False):
    if live_locks(root):
        raise SystemExit("A live sequence holds %s; no candidate may be frozen" % live_locks(root))
    value = candidate(root, policy_approval, development)
    value["frozen_unix_ns"] = time.time_ns()
    value["frozen_git_head"] = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
    atomic_json(output, value, exclusive=True)
    return manifest_sha(value)


def verify_current(root, manifest_path):
    frozen = strict_json(manifest_path)
    if frozen.get("contract") != CONTRACT:
        raise ValueError("Not a P9 candidate manifest")
    current = candidate(root, frozen["runtime"]["native_command_policy"]["approval_path"], frozen["development"])
    current["frozen_unix_ns"] = frozen.get("frozen_unix_ns")
    current["frozen_git_head"] = frozen.get("frozen_git_head")
    if current != frozen:
        differing = sorted(k for k in set(current) | set(frozen) if current.get(k) != frozen.get(k))
        raise ValueError("Current inputs differ from the frozen P9 candidate: " + ",".join(differing))
    return frozen, manifest_sha(frozen)


def source_drift(frozen, root=None):
    """FC-8: hash-bound P9 inputs, and the P8, P7-E and P7 inputs P9 imports, that differ now."""
    root = Path(root or os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    bound, current = frozen["p9_source_files"], p9_source_files()
    drift = sorted(k for k in set(bound) | set(current) if bound.get(k) != current.get(k))
    for name, check in (("specs", specs_identity), ("params", params_identity), ("offline_records", offline_records)):
        try:
            if check() != frozen[name]:
                drift.append(name)
        except ValueError:
            drift.append(name)
    try:
        if worlds_identity(root) != frozen["worlds"]:
            drift.append("worlds")
    except (ValueError, OSError, KeyError):
        drift.append("worlds")
    if frozen["namespace_owner"]["sha256"] != digest(OWNER):
        drift.append(frozen["namespace_owner"]["path"])
    p8_frozen = strict_json(root / P8_MANIFEST)
    drift += ["p8:" + d for d in p8_manifest.source_drift(p8_frozen, root)]
    return drift


def runner_view(frozen):
    """What the accepted P4 runner and the inherited evaluator read: the P3 baseline as P4 binds it, and P9's runtime."""
    return p7_manifest.runner_view(frozen, "p4")


def world_record(frozen, item):
    return frozen["worlds"]["scenarios"][item]


# ---- live locks (P9, P8, P7-E and P7 exclude each other) ---------------------------------------------------------
def live_lock(root):
    return Path(root) / LIVE_LOCK


def live_locks(root):
    return [str(live_lock(root))] * live_lock(root).exists() + p8_manifest.live_locks(root)


def acquire_live_lock(root, sha):
    if p8_manifest.live_locks(root):
        raise SystemExit("A live P8, P7-E or P7 sequence holds %s" % p8_manifest.live_locks(root))
    try:
        atomic_json(live_lock(root), {"manifest_sha256": sha, "pid": os.getpid(), "started_unix_ns": time.time_ns()},
                    exclusive=True)
    except FileExistsError:
        raise SystemExit("Another live P9 sequence holds %s" % live_lock(root))


def release_live_lock(root, sha):
    lock = live_lock(root)
    if lock.exists() and strict_json(lock).get("manifest_sha256") == sha and strict_json(lock).get("pid") == os.getpid():
        lock.unlink()


# ---- the schedule ------------------------------------------------------------------------------------------------
def schedule():
    return strict_json(P9 / "configs/p9_schedule.json")


def schedule_sha256():
    return digest(P9 / "configs/p9_schedule.json")


def schedule_slot(block, slot, doc=None):
    """The scenario of slot `slot` (1-based) of block `block` (1 = A, 2 = B), or a refusal."""
    order = (doc or schedule())["blocks"].get(BLOCKS.get(int(block), ""), [])
    if not 1 <= int(slot) <= len(order):
        raise PermissionError("No slot %s in P9 block %s of the approved schedule" % (slot, block))
    return {"block": int(block), "block_name": BLOCKS[int(block)], "slot": int(slot), "scenario": order[int(slot) - 1]}


# ---- block authorizations ---------------------------------------------------------------------------------------
def authorization_template(block, sha, operator):
    if int(block) not in BLOCKS:
        raise ValueError("No block %s of scope %s" % (block, SCOPE))
    return {"contract": AUTHORIZATION_CONTRACT, "scope": SCOPE, "block": int(block), "block_name": BLOCKS[int(block)],
            "manifest_sha256": sha, "schedule_sha256": schedule_sha256(), "max_attempts": 1,
            "authorized": True, "authorized_by": operator, "simulated_flight_only": True,
            "statement": "I explicitly authorize exactly one execution of P9 %s block %d (%s) of manifest %s, in "
                         "simulated flight only (SITL, never real hardware)." % (SCOPE, int(block), BLOCKS[int(block)], sha)}


def require_authorization(path, block, sha):
    value = strict_json(path)
    expected = {"contract": AUTHORIZATION_CONTRACT, "scope": SCOPE, "block": int(block), "block_name": BLOCKS.get(int(block)),
                "manifest_sha256": sha, "schedule_sha256": schedule_sha256(), "max_attempts": 1,
                "simulated_flight_only": True}
    for key, item in expected.items():
        if value.get(key) != item:
            raise PermissionError("Authorization does not bind " + key)
    if value.get("authorized") is not True or not value.get("authorized_by"):
        raise PermissionError("Authorization is not an explicit operator approval for this block")
    return value


def marker_path(root, block, sha):
    return Path(root) / "state" / ("p9-%s-block-%02d-%s.consumed.json" % (SCOPE, int(block), sha))


def consume(root, block, sha, authorization_path):
    marker = marker_path(root, block, sha)
    atomic_json(marker, {"scope": SCOPE, "block": int(block), "manifest_sha256": sha,
                         "authorization_sha256": digest(authorization_path), "consumed_unix_ns": time.time_ns()}, exclusive=True)
    return marker


def result_path(root, block, sha):
    return Path(root) / "state" / ("p9-%s-block-%02d-%s.result.json" % (SCOPE, int(block), sha))


# ---- dry runs (development candidates; the V3 scenarios only) ------------------------------------------------------
def dry_run_template(sha, operator, statement, items, live_runs_max):
    return {"contract": DRY_RUN_CONTRACT, "manifest_sha256": sha, "authorized": True, "authorized_by": operator,
            "operator_statement": statement, "items": list(items), "live_runs_max": int(live_runs_max),
            "flight": True, "simulated_flight_only": True, "vehicle_armed": True, "acceptance_credit": False,
            "statement": "Dry run of P9 flights %s on development candidate %s: simulated flight only (SITL, never real "
                         "hardware), no block result, no engineering credit." % (", ".join(items), sha)}


def require_dry_run_approval(path, sha, frozen):
    value = strict_json(path)
    if value.get("contract") != DRY_RUN_CONTRACT or value.get("manifest_sha256") != sha:
        raise PermissionError("Dry-run approval does not bind this development candidate")
    if value.get("authorized") is not True or not value.get("authorized_by"):
        raise PermissionError("Dry-run approval is not an explicit operator approval")
    if value.get("acceptance_credit") is not False:
        raise PermissionError("A dry run never earns credit")
    if value.get("flight") is not True or value.get("simulated_flight_only") is not True:
        raise PermissionError("A P9 dry run needs an approval that names simulated flight explicitly")
    allowed = schedule()["v3"]
    if not value.get("items") or any(i not in allowed for i in value["items"]):
        raise PermissionError("A P9 dry run flies the schedule's V3 scenarios only (%s)" % ", ".join(allowed))
    if frozen.get("development") is not True:
        raise PermissionError("Dry runs use a development candidate only")
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description="Identify, freeze, verify or authorize the P9 candidate; never starts runtime.")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("sources")
    f = sub.add_parser("freeze")
    f.add_argument("--output", type=Path, required=True)
    f.add_argument("--policy-approval", type=Path, required=True)
    f.add_argument("--development", action="store_true")
    v = sub.add_parser("verify")
    v.add_argument("manifest", type=Path)
    a = sub.add_parser("authorize")
    a.add_argument("manifest", type=Path)
    a.add_argument("--block", type=int, required=True)
    a.add_argument("--operator", required=True)
    a.add_argument("--confirm", required=True, help='Exactly: "authorize P9 p9-validation-32 block <n> <manifest-sha>"')
    a.add_argument("--output", type=Path, required=True)
    d = sub.add_parser("approve-dry-run")
    d.add_argument("manifest", type=Path)
    d.add_argument("--operator", required=True)
    d.add_argument("--statement", required=True)
    d.add_argument("--item", action="append", required=True, help="a V3 scenario id; repeat for each flight")
    d.add_argument("--live-runs-max", type=int, required=True)
    d.add_argument("--confirm", required=True, help='Exactly: "dry run P9 on <manifest-sha> in simulated flight"')
    d.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    if args.command == "sources":
        print(json.dumps({"files": p9_source_files(), "specs": specs_identity(), "params": params_identity()}, indent=2))
    elif args.command == "freeze":
        print(freeze(root, args.output, args.policy_approval, args.development))
    elif args.command == "verify":
        print(verify_current(root, args.manifest)[1])
    elif args.command == "authorize":
        frozen, sha = verify_current(root, args.manifest)
        if frozen["development"]:
            raise SystemExit("A development candidate is never authorized for a block")
        phrase = "authorize P9 %s block %d %s" % (SCOPE, args.block, sha)
        if args.confirm != phrase:
            raise SystemExit("Confirmation phrase must be exactly: " + phrase)
        atomic_json(args.output, authorization_template(args.block, sha, args.operator), exclusive=True)
        print(args.output)
    else:
        frozen, sha = verify_current(root, args.manifest)
        if not frozen["development"]:
            raise SystemExit("Dry runs use a development candidate only")
        phrase = "dry run P9 on %s in simulated flight" % sha
        if args.confirm != phrase:
            raise SystemExit("Confirmation phrase must be exactly: " + phrase)
        atomic_json(args.output, dry_run_template(sha, args.operator, args.statement, args.item, args.live_runs_max),
                    exclusive=True)
        print(args.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
