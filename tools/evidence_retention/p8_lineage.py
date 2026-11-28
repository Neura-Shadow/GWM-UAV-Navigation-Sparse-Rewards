"""Evidence Retention Manager lineage: the raw depth of the accepted P8 batch (`p8-validation-60` on `fe2a0c6e…`).

**The rule** (operator request "Post-P8 Engineering Maintenance and Storage Optimization", M2; R-2 of the retention
design). After the P8 report's acceptance, a P8 flight's raw depth is removable unless a trigger protects it:
* the §3.4 triggers (`triggers.flight_reasons`): every failure, safety incident, mission failure, integrity event
  and stop rule;
* P8's own triggers: the R4 guard firing, any refused recovery action (FC-4), the development dry run, a run named
  by repository docs, tests, code or state outside the batch's own records;
* decision D1 (operator, "Implement P8 lineage"): every recovery-assisted success, and the V5 slot 21 pair as the
  regression reference.

**Not protecting:**
* `policy:ledger:decision_mismatch`, which the D-M3-1 reconciliation explains exactly on every flight;
* the batch's own records: the block results, ledgers and markers, the dry-run result, the report and the H9
  addendum. They name every flight by design. As in C-1 (R-E10), they do not protect raw depth.
* The after-check proves the point: on removed flights, the frozen classifier, FC-3 (rule C of the addendum) and
  H10 still reproduce the stored records.

**Fail-closed:**
* An inventory that does not reconcile (an unknown P8 directory) makes every flight REVIEW.
* A flight whose records differ from the block result's hashes is REVIEW.
* An unreadable source protects everything.

**The set file** (`docs/evidence/v3_sim_retention_p8_cleanup_set.json`) is written by `build-set` (exclusive). It
lists every eligible file with its bytes, SHA-256 and frame check. Its hash binds the authorization.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import tempfile

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import triggers  # noqa: E402
from p7e_v3_lineage import MANIFESTS, PreconditionFailed, preconditions, verify_manifests  # noqa: E402,F401

NAME = "p8-retention-v1"
RECORD_PREFIX = "p8-cleanup"
ROOT = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
REPO = HERE.parents[1]
SET_FILE = REPO / "docs/evidence/v3_sim_retention_p8_cleanup_set.json"
SET_CONTRACT = "evidence-retention-candidate-set-v1"
SETS = {"p8-depth": {"category": "p8_raw_depth"}}
P8_SHA = "fe2a0c6e9052e69a8eb5be6fa2a15b55c13d034f9a9c9d213a3dd3bc73dfdc6a"
EXPLAINED = ("policy:ledger:decision_mismatch",)
REFERENCE = {"20261128T105108Z-p8-p8_p4r-p7c-4000351-4e029132": "V5 slot 21 P8-P4R",
             "20261128T105416Z-p8-p8_p5r-p7c-4000351-a011dcc6": "V5 slot 21 P8-P5R"}
DECISIONS = ["M2 rule: P8 raw depth eligible after the report's acceptance unless a trigger protects it (R-2)",
             "D1: recovery-assisted successes and the V5 slot 21 pair protected (operator, 'Implement P8 lineage')",
             "decision_mismatch does not protect (D-M3-1 reconciles it exactly)",
             "the batch's own records do not protect (as C-1, R-E10); the after-check re-derives the records"]
OWN_STATE = ("p8-cleanup-", "p7e-cleanup-")
OWN_EVIDENCE = ("v3_sim_retention_", "v3_sim_p7e_cleanup_")
BATCH_EVIDENCE = ("v3_sim_p8_engineering_report.json", "v3_sim_p8_h9_addendum.json")
BATCH_STATE = re.compile(r"^(p8-p8-validation-60-block-0[1-3]-[0-9a-f]{64}\.(result\.json|ledger\.jsonl|consumed\.json)"
                         r"|p8-dryrun-[0-9a-f]{12}-\d{8}T\d{6}Z\.(result\.json|ledger\.jsonl)"
                         r"|p8-engineering-report-[0-9a-f]{12}\.json|p8-h9-addendum-[0-9a-f]{12}\.json)$")
P8_DIR = re.compile(r"^\d{8}T\d{6}Z-p8(dry)?-")
NON_FLIGHT = re.compile(r"^\d{8}T\d{6}Z-p8-build-[A-Za-z0-9]+$")
RECORD_KEYS = (("summary_sha256", "summary.json"), ("flight_record_sha256", "p7/flight-record.json"),
               ("assessment_sha256", "p8/flight-assessment.json"), ("h10_record_sha256", "p8/h10-record.json"),
               ("recovery_ledger_sha256", "p8/recovery-ledger.jsonl"))
SOURCE_ROOTS = ("docs", "tests", "diagnostics", "tools", "simulation", "configs", "README.md", "CLAUDE.md")
_cache = {}


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read_json(path):
    return json.loads(Path(path).read_text())


# ---- the batch ----------------------------------------------------------------------------------------------------
def flights(root=None):
    """{run name: entry} for every flight of the 3 block results and the dry run, with its source."""
    root = Path(root or ROOT)
    out = {}
    for b in (1, 2, 3):
        res = read_json(root / "state" / ("p8-p8-validation-60-block-%02d-%s.result.json" % (b, P8_SHA)))
        for f in res["flights"]:
            out[Path(f["run"]).name] = dict(f, source="block %d" % b)
    for p in sorted((root / "state").glob("p8-dryrun-*.result.json")):
        for f in read_json(p)["flights"]:
            out[Path(f["run"]).name] = dict(f, source="dry run", stage="DRY")
    return out


def sources(repo=None, root=None):
    """Every file that may name a P8 run, without the cleanup's own records and the batch's own records."""
    repo, root = Path(repo or REPO), Path(root or ROOT)
    files = [p for p in triggers.text_files([repo / r for r in SOURCE_ROOTS])
             if not p.name.startswith(OWN_EVIDENCE) and p.name not in BATCH_EVIDENCE]
    files += [p for p in sorted((root / "state").iterdir()) if p.is_file() and p.suffix in (".json", ".jsonl")
              and not p.name.startswith(OWN_STATE) and not BATCH_STATE.match(p.name)]
    return files


def named(repo=None, root=None, names=()):
    key = (str(repo or REPO), str(root or ROOT), tuple(sorted(names)))
    if key not in _cache:
        _cache[key] = triggers.named_runs(sources(repo, root), names)
    return _cache[key]


def reconciled(runs_root, known):
    entries = [p for p in Path(runs_root).iterdir() if P8_DIR.match(p.name)]
    return all(p.name in known or (NON_FLIGHT.match(p.name) and p.is_dir() and not p.is_symlink()) for p in entries)


def ledger(run):
    path = Path(run) / "p8/recovery-ledger.jsonl"
    return [json.loads(l) for l in path.read_text().splitlines() if l.strip()]


def classify(run, entry, names_found):
    """(classification, reasons) of one flight; deterministic."""
    record = read_json(run / "p7/flight-record.json")
    assessment = read_json(run / "p8/flight-assessment.json")
    led = ledger(run)
    kinds = sorted({r["kind"] for r in led})
    actions = sum(1 for r in led if r["kind"] == "action")
    reasons = triggers.flight_reasons(record, assessment, EXPLAINED)
    if any(k.startswith("r4") for k in kinds):
        reasons.append("R4 guard fired")
    if "refused" in kinds:
        reasons.append("FC-4 refused recovery action")
    if record.get("outcome") == "goal_success" and actions:
        reasons.append("recovery-assisted success (D1 reference)")
    if entry.get("stage") == "DRY":
        reasons.append("dry run of the development candidate")
    if names_found:
        reasons.append("named by %s" % ", ".join(names_found))
    if run.name in REFERENCE:
        reasons.append("regression reference (D1): %s" % REFERENCE[run.name])
    return reasons


def derive(runs_root, names):
    """{run: {classification, category, reasons, dependencies}} re-derived now from the records."""
    runs_root = Path(runs_root)
    known = flights()
    ok_inventory = reconciled(runs_root, known)
    found = named(names=tuple(known))
    rel = lambda p: str(Path(p).relative_to(REPO)) if str(p).startswith(str(REPO)) else str(p)  # noqa: E731
    out = {}
    for name in names:
        run = runs_root / name
        if run.is_symlink() or not run.is_dir():
            out[name] = {"classification": "MISSING", "category": None, "reasons": ["no run directory"], "dependencies": []}
            continue
        entry = known.get(name)
        if entry is None:
            out[name] = {"classification": "REVIEW", "category": None, "reasons": ["not a flight of the accepted P8 batch"],
                         "dependencies": []}
            continue
        deps = sorted(rel(p) for p in found.get(name, []))
        mismatched = [f for key, f in RECORD_KEYS if entry.get(key) and (not (run / f).exists() or sha(run / f) != entry[key])]
        reasons = classify(run, entry, deps)
        if mismatched:
            cls, reasons = "REVIEW", reasons + ["records differ from the block result: " + ",".join(mismatched)]
        else:
            cls = "PROTECTED" if reasons else "ELIGIBLE"
        if cls == "ELIGIBLE" and not ok_inventory:
            cls, reasons = "REVIEW", reasons + ["P8 inventory not reconciled"]
        out[name] = {"classification": cls, "category": "p8_raw_depth" if cls == "ELIGIBLE" else None,
                     "reasons": reasons, "dependencies": deps}
    return out


# ---- the set file and the plan ------------------------------------------------------------------------------------
def build_set(runs_root, output):
    """Write the candidate set (exclusive): every flight's class, and each eligible file with its checks."""
    import retention  # noqa: E402  (the tested executor's read-only verifier)
    known = flights()
    derived = derive(runs_root, sorted(known))
    items = []
    for name, d in sorted(derived.items()):
        if d["classification"] != "ELIGIBLE":
            continue
        run = Path(runs_root) / name
        rels = ["sensors/depth.bin"]
        if (run / "tmp").is_dir() and not (run / "tmp").is_symlink():
            rels += sorted(p.relative_to(run).as_posix() for p in (run / "tmp").rglob("*") if p.is_file() and not p.is_symlink())
        for r in rels:
            _p, (_st, check) = retention.check_file(runs_root, {"run": name, "path": r})
            if r == "sensors/depth.bin" and not check.get("frames_sha_verified"):
                raise RuntimeError("frame check failed: %s" % name)
            items.append(dict({"run": name, "path": r}, **check))
    counts = {c: sum(1 for d in derived.values() if d["classification"] == c) for c in ("ELIGIBLE", "PROTECTED", "REVIEW", "MISSING")}
    value = {"contract": SET_CONTRACT, "lineage": NAME, "set": "p8-depth", "manifest_sha256": P8_SHA, "decisions": DECISIONS,
             "explained_items": list(EXPLAINED), "classifier": classifier_identity(), "runs_root": str(runs_root),
             "flights": derived, "counts": counts, "eligible_items": items,
             "totals": {"runs": len({i["run"] for i in items}), "files": len(items), "bytes": sum(i["bytes"] for i in items)},
             "removes_nothing": True}
    with open(output, "x", encoding="utf-8") as stream:
        stream.write(json.dumps(value, indent=1, sort_keys=True) + "\n")
    return value


def set_value():
    if "set" not in _cache:
        value = read_json(SET_FILE)
        if value.get("contract") != SET_CONTRACT or value.get("lineage") != NAME:
            raise RuntimeError("the P8 set file is not of lineage %s" % NAME)
        _cache["set"] = value
    return _cache["set"]


def plan(set_name, only=None):
    """Every removable item of the set, as recorded in the set file."""
    if set_name not in SETS:
        raise RuntimeError("unknown set %s" % set_name)
    value = set_value()
    items = value["eligible_items"]
    if only is not None:
        missing = set(only) - {i["run"] for i in items}
        if missing:
            raise RuntimeError("not in the set %s: %s" % (set_name, sorted(missing)))
        items = [i for i in items if i["run"] in set(only)]
    keys = ("run", "path", "bytes", "sha256")
    return [dict({k: i[k] for k in keys}, **({"frames": i["frames"]} if i["path"] == "sensors/depth.bin" else {})) for i in items]


def manifest_identity():
    return {"path": str(SET_FILE.relative_to(REPO)), "sha256": sha(SET_FILE), "contract": SET_CONTRACT}


def classifier_identity():
    return {"tools/evidence_retention/triggers.py": sha(HERE / "triggers.py"),
            "tools/evidence_retention/p8_lineage.py": sha(HERE / "p8_lineage.py")}


# ---- the after-check --------------------------------------------------------------------------------------------
def reproduce(run, entry):
    """On a view of the run without raw depth and tmp/: the frozen classifier (its own wrapper), FC-3 under the
    addendum's rule C, and H10 must reproduce the stored records."""
    sys.path.insert(0, str(REPO / "diagnostics/p8"))
    import p8_h9_addendum as add  # noqa: E402  (imports the bound report code unchanged)
    import subprocess
    rep, rep7, p7e_assess = add.rep, add.rep7, add.p7e_assess
    f = rep.load_flight(int(entry.get("block") or 0), dict(entry, run=str(run)))
    params = read_json(REPO / "simulation/px4_gazebo_p8/configs/p8_recovery.json")
    with tempfile.TemporaryDirectory(prefix="p8-retention-") as work:
        view = rep7.make_view(run, work)  # symlinks to the run's entries, without the P7 record
        if (view / "sensors").is_symlink():  # the view's sensors/ without depth.bin
            (view / "sensors").unlink()
            (view / "sensors").mkdir()
            for e in sorted((run / "sensors").iterdir()):
                if e.name != "depth.bin":
                    (view / "sensors" / e.name).symlink_to(e)
        if (view / "tmp").is_symlink():  # and without tmp/
            (view / "tmp").unlink()
        done = subprocess.run(["bash", str(rep7.CLASSIFY_WRAPPER), str(view)], text=True, capture_output=True)
        out = view / p7e_assess.RECORD
        record = read_json(out) if out.exists() else None
        again = p7e_assess.assess(view, f["record"], f["summary"])
        holds, problems = add.rule_c(again, f["assessment"], f["h10"], sha(run / "p8/h10-record.json"))
        h10 = rep.p8_h10_check.check_run(view, read_json(run / "p4_avoidance.yaml"), params)
    return {"run": run.name, "classifier_exit": done.returncode, "flight_record_reproduced": record == f["record"],
            "fc3_rule_c_holds": holds, "rule_c_problems": problems, "h10_reproduced": h10 == f["h10"]}


def after_check(runs_root, removed_runs, reproduce_fn=None):
    reproduce_fn = reproduce_fn or reproduce
    known = flights()
    removed = [r for r in removed_runs if r in known]
    if not removed:
        return {"passed": True, "not_applicable": "no P8 flight among the removed runs"}
    sample = removed if len(removed) <= 3 else [removed[0], removed[len(removed) // 2], removed[-1]]
    rows = [reproduce_fn(Path(runs_root) / name, known[name]) for name in sample]
    ok = all(r["flight_record_reproduced"] and r["fc3_rule_c_holds"] and r["h10_reproduced"] and r["classifier_exit"] == 0
             for r in rows)
    return {"passed": ok, "sample": rows, "of": len(removed)}


def main(argv=None):
    parser = argparse.ArgumentParser(description="P8 retention lineage: build the candidate set (removes nothing).")
    sub = parser.add_subparsers(dest="command", required=True)
    b = sub.add_parser("build-set")
    b.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    value = build_set(ROOT / "runs", args.output)
    print(json.dumps({"output": str(args.output), "sha256": sha(args.output), "counts": value["counts"], "totals": value["totals"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
