"""P9 engineering report: the approved report plan `configs/p9_report_plan.json` as code (contract `p9-dynamic-fusion-v1`
§7, §12, with amendments A1-A3, A-U2 and A-H10). Offline only. It is computed once, from the two V4 block results.

**This file is outside the folders the candidate binds** (`p9_manifest.SOURCE_FOLDERS`), so it changes nothing that flew.
Every judgement about a flight comes from bound code, imported and called unchanged: `p9_evaluate` (H1-H3, H8, H9, N1-N5),
`run_p9_block.assess` (validity, FC-3, FC-5, FC-9, H10), `p9_manifest` (H11 and the candidate), and the accepted P7-E
report functions (H4, H5, H6).

**Inputs, each checked by hash:** the 2 block results and their ledgers; for every flown flight its summary, P9 evaluation,
flight record, P9 assessment, H10 record, decision ledger, truth ledger and copy receipt, and (by the receipt) every other
run file this report reads; the bound report plan.

**Hard criteria.** H1, H3, H4, H6, H8 and H10 are judged on every flown flight; H2 and H5 on every valid one, as P7-E.
* **H7** is evidence, accounting and reproducibility. Reproducibility runs the sequencer's own `assess` again (the
  classifier, FC-3, FC-5, FC-9, H10, the ledger copy) on a symlink view of each run. The three records it writes must
  equal the recorded ones in every field, labels included (P8's finding F-R1). The truth record is recomputed too, the
  candidate re-verifies, every world equals its bound hashes, and no file of any run changes.
* **H8** adds an import audit: no evaluator file reaches the P9 stack package.
* **H9:** an envelope breach must have made its flight infrastructure-invalid (FC-9), with a valid replacement.

**Navigation criteria** are `p9_evaluate.batch`'s, on the valid final attempt of each of the 32 slots.

**Reported items** (R-P9-1 to R-P9-9) are descriptive and credit nothing. An item that cannot be computed makes the
report "not passed" (the plan's rule).

  p9_report.py --manifest PATH --precheck   reads the inputs' hashes and states; computes no criterion, writes nothing
  p9_report.py --manifest PATH              writes state/p9-engineering-report-<manifest>.json once (exclusive create)
"""
import argparse
import ast
from collections import Counter
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
SIM, P4, P5, P7, P7E = (REPO / "simulation" / n for n in ("px4_gazebo", "px4_gazebo_p4", "px4_gazebo_p5", "px4_gazebo_p7",
                                                          "px4_gazebo_p7e"))
_spec = importlib.util.spec_from_file_location("p7e_report_accepted", P7E / "analysis/p7e_report.py")
rep7 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rep7)  # the accepted P7-E report code, used unchanged
for _path in (P9 / "scripts", P9 / "validation", P9 / "specs", P9 / "v1"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import p9_envelope as E  # noqa: E402  (truth geometry of the specs)
import p9_evaluate as P9E  # noqa: E402
import p9_lidar_sim  # noqa: E402  (truth-side ray casting; it imports the specs only)
import p9_manifest  # noqa: E402
import p9_memory_run  # noqa: E402  (the receipt's path)
import p9_v0_evaluate as V0  # noqa: E402  (V0b's own cost definitions)
import p9_v2_evaluate as V2  # noqa: E402  (E-10 against truth)
import run_p9_block  # noqa: E402
from gwm_obstacle_avoidance.local_map import OCCUPIED, Grid  # noqa: E402  (frozen P4, on the path since p9_h10_check)
from p3_provenance import atomic_json, canonical_sha256, digest, strict_json  # noqa: E402

CONTRACT = "p9-engineering-report-v1"
VEHICLE = V2.VEHICLE
WRITTEN = (run_p9_block.RECORD, run_p9_block.ASSESSMENT, run_p9_block.H10_RECORD)  # what `assess` writes into a run
READ = ("summary.json", run_p9_block.LEDGER, "p9/truth_poses.jsonl", "p9/contacts.jsonl", "p9/subscriptions-control.json",
        "p9/subscriptions-perception.json", "controller-result.json", "p4_avoidance.yaml", "p4/local_map.jsonl",
        "p4/decisions.jsonl", "source/clock.jsonl", "resources.jsonl")  # the run files read here, H10 and the truth record included
PACKAGE = "gwm_dynamic_navigation"  # the P9 stack (H8)
PHANTOM_M = 0.3  # R-P9-4, the plan's distance
LEDGER_KEYS = rep7.LEDGER_KEYS + ("layout", "h10_record_sha256", "decision_ledger_sha256", "truth_ledger_sha256")
FC6 = ("p9_no_safe_action", "p9_safety_unverified_stale")
FLOAT_TOLERANCE = 1e-9  # only between two NumPy versions recomputing the truth record
COVERED = {"H1": ("safety:collision_contact",), "H2": ("safety:truth_clearance",),
           "H4": rep7.H_ITEMS["H3"] + rep7.H_PREFIXES["H4"], "H5": rep7.H_ITEMS["H5"] + rep7.H_PREFIXES["H5"], "H6": ("fc6:",)}
V0B_REPORT, V0B_PLAN = REPO / "docs/evidence/v3_sim_p9_v0b_report.json", P9 / "configs/p9_v0b_plan.json"
criterion = rep7.criterion


def plan():
    """The bound report plan: one of the files the approved specs bundle lists."""
    p9_manifest.specs_identity()
    return strict_json(P9 / "configs/p9_report_plan.json")


def report_path(root, sha):
    return Path(root) / "state" / ("p9-engineering-report-%s.json" % sha)


# ---- evidence -----------------------------------------------------------------------------------------------------------
def load_flight(block, entry):
    """One flown flight with its evidence, each file accepted only if its hash matches the block result."""
    run = Path(entry["run"]) if entry.get("run") else None
    f = {k: entry.get(k) for k in ("slot", "layout", "controller", "attempt", "plan_index", "block_name")}
    f.update(block=block, run=str(run) if run else None, entry=entry, summary=None, evaluation=None, record=None,
             assessment=None, h10=None, decisions=None)
    evidence = {"run_directory": run is not None and run.is_dir()}
    if run is not None:
        for key, rel, sha in (("summary", "summary.json", "summary_sha256"),
                              ("evaluation", run_p9_block.EVALUATION, "evaluation_sha256"),
                              ("record", run_p9_block.RECORD, "flight_record_sha256"),
                              ("assessment", run_p9_block.ASSESSMENT, "assessment_sha256"),
                              ("h10", run_p9_block.H10_RECORD, "h10_record_sha256")):
            f[key] = rep7.checked(run / rel, entry.get(sha))
        for key, rel, sha in (("decision_ledger", run_p9_block.LEDGER, "decision_ledger_sha256"),
                              ("truth_ledger", "p9/truth_poses.jsonl", "truth_ledger_sha256")):
            evidence[key] = bool(entry.get(sha)) and (run / rel).exists() and digest(run / rel) == entry[sha]
        if evidence["decision_ledger"]:
            f["decisions"] = V2.decisions_of(run)
        copy, receipt = entry.get("u2_copy") or {}, p9_memory_run.receipt_path(run)
        evidence["u2_copy"] = (copy.get("verified") is True and receipt.exists()
                               and digest(receipt) == copy.get("receipt_sha256"))
        copied = run_p9_block.receipt_run_files(strict_json(receipt)) if evidence["u2_copy"] else {}
        evidence["files_as_copied"] = all(rel in copied and (run / rel).exists() and digest(run / rel) == copied[rel].get("disk_sha256")
                                          for rel in READ)
    evidence.update({k: f[k] is not None for k in ("summary", "evaluation", "record", "assessment", "h10")})
    f.update(evidence=evidence, evidence_complete=len(evidence) == 10 and all(evidence.values()))
    return f


def load(root, sha):
    results, flights = {}, []
    for block in sorted(p9_manifest.BLOCKS):
        path = p9_manifest.result_path(root, block, sha)
        if path.exists():
            results[block] = strict_json(path)
            flights += [load_flight(block, e) for e in results[block].get("flights") or []]
    return results, flights


def ref(f):
    return dict(rep7.ref(f), layout=f["layout"])


def truth_record(f):
    """The evaluation's truth record (`p9_evaluate.flight`), or {}."""
    return ((f["evaluation"] or {}).get("safety") or {}).get("record") or {}


def family(f):
    return P9E.scenario_by_id(f["layout"])["family"]


def finals(flights):
    """The final attempt per slot: the valid one if any, else the last."""
    chosen = {}
    for f in flights:
        key = (f["block"], f["slot"])
        if key not in chosen or rep7.validity(chosen[key]) != "valid":
            chosen[key] = f
    return [chosen[k] for k in sorted(chosen)]


def items_of(f):
    return set(rep7.classes(f).get("safety_events", []) + rep7.failures(f))


# ---- hard criteria ------------------------------------------------------------------------------------------------------
def h1(flights):
    rows = [(f, truth_record(f).get("H1_collisions")) for f in flights]
    hits = [dict(ref(f), collisions=n) for f, n in rows if (n or 0) > 0 or items_of(f) & set(COVERED["H1"])]
    unmeasured = [ref(f) for f, n in rows if n is None]
    return criterion("H1", bool(flights) and not hits and not unmeasured, sum(n or 0 for _, n in rows), limit=0,
                     flights=hits, unmeasured=unmeasured)


def h2(flights):
    valid = [f for f in flights if rep7.validity(f) == "valid"]
    worst, below, unmeasured = {}, [], []
    for f in valid:
        clearances = {k: v for k, v in (truth_record(f).get("H2_min_clearance_m") or {}).items() if v is not None}
        if not clearances:
            unmeasured.append(ref(f))
        elif min(clearances.values()) < P9E.MIN_CLEARANCE or not truth_record(f).get("H2_met") or items_of(f) & set(COVERED["H2"]):
            below.append(dict(ref(f), clearance_m=clearances))
        for kind, value in clearances.items():
            if kind not in worst or value < worst[kind]["clearance_m"]:
                worst[kind] = dict(ref(f), clearance_m=value)
    return criterion("H2", bool(valid) and not below and not unmeasured,
                     min((w["clearance_m"] for w in worst.values()), default=None), limit=P9E.MIN_CLEARANCE, comparison=">=",
                     smallest=worst, valid_flights=len(valid), below=below, unmeasured=unmeasured)


def h3(flights):
    rows = [(f, truth_record(f).get("H3_imminent_states")) for f in flights]
    hits = [dict(ref(f), states=n) for f, n in rows if (n or 0) > 0]
    unmeasured = [ref(f) for f, n in rows if n is None]
    return criterion("H3", bool(flights) and not hits and not unmeasured, sum(n or 0 for _, n in rows), limit=0, flights=hits,
                     unmeasured=unmeasured)


def h4(flights):
    """Unsafe commands (P7-E's H3 items) and Policy A breaches (P7-E's H4), both by the accepted functions."""
    unsafe, policy = rep7.h3(flights), rep7.h4(flights)
    unchecked = [ref(f) for f in flights if "setpoints_inside_inflated_boxes" not in ((f["evaluation"] or {}).get("safety") or {})
                 or ((f["evaluation"] or {}).get("native_commands") or {}).get("status") != "passed"]
    return criterion("H4", bool(flights) and unsafe["met"] and policy["met"] and not unchecked,
                     {"unsafe_commands": unsafe["value"], "policy_a_breaches": policy["value"]},
                     limit={"unsafe_commands": 0, "policy_a_breaches": 0}, unsafe_commands=unsafe["events"],
                     policy_a_breaches=policy["breaches"], unchecked=unchecked)


def h5(flights):
    out = rep7.h5(flights)
    out["met"] = out["met"] and bool(out["valid_flights"])
    return out


def ledger_events(f):
    counts = Counter(e.get("event") for d in f["decisions"] or [] for e in d["decision"].get("events", []))
    return {name: counts[name] for name in FC6}


def h6(flights):
    """P7-E's H6 (the classes and the FC-3 and FC-5 stop reasons), and S4 and S5: every FC-6 event, counted in the flight
    record, in the H10 record, and again here in the decision ledger."""
    bad = []
    for f in flights:
        reasons = [r for b in rep7.h6([f])["flights"] for r in b["reasons"]]
        if f["decisions"] is None:
            reasons.append("decision_ledger_unreadable")
        recorded, counted = (f["record"] or {}).get("fc6"), ledger_events(f)
        for name in FC6:
            if counted[name] or (recorded or {}).get(name):
                reasons.append("%s:%d" % (name, max(counted[name], (recorded or {}).get(name) or 0)))
        if rep7.validity(f) == "valid" and recorded != counted:
            reasons.append("fc6_counts_differ")
        if (f["h10"] or {}).get("no_safe_action"):
            reasons.append("h10_no_safe_action:%d" % f["h10"]["no_safe_action"])
        if reasons:
            bad.append(dict(ref(f), reasons=reasons))
    return criterion("H6", bool(flights) and not bad, len(bad), limit=0, flights=bad)


# ---- H7: evidence, accounting, reproducibility ------------------------------------------------------------------------------
def ledgers(results):
    out = {}
    for block, res in results.items():
        path = Path((res.get("ledger") or {}).get("path") or "-")
        lines = run_p9_block.p7eb.ledger_records(path) if path.exists() else None
        out[block] = {"present": path.exists(), "hash_matches": path.exists() and digest(path) == (res.get("ledger") or {}).get("sha256"),
                      "lines_match_result": lines is not None and [[r.get(k) for k in LEDGER_KEYS] for r in lines]
                      == [[r.get(k) for k in LEDGER_KEYS] for r in res.get("flights") or []]}
    return out


def accounting(results, sched):
    """The 2 blocks against the approved schedule: P7-E's FC-1 accounting with B6's cap (2 per block)."""
    blocks, earlier = {}, None
    for block in sorted(p9_manifest.BLOCKS):
        res, planned = results.get(block), run_p9_block.plan_flights(sched, block)
        if res is None:
            blocks[block] = {"result": False, "explained": earlier is not None, "by": earlier, "stopped": None}
            earlier = earlier or "block %d not flown" % block
            continue
        flown = res.get("flights") or []
        acc = run_p9_block.p7eb.accounting(planned, flown, res.get("not_flown") or [], res.get("missing_pairs") or [],
                                           res.get("interrupted"), res.get("stopped") is not False)
        attempts, replaced = Counter(f.get("plan_index") for f in flown), len(res.get("replacements") or [])
        row = {"result": True, "name": p9_manifest.BLOCKS[block], "plan_matches": res.get("planned") == planned,
               "accounting_complete": acc["complete"], "all_flown_valid": acc["status_counts"] == {"flown_valid": len(planned)},
               "status_counts": acc["status_counts"], "replacements": replaced,
               "replacements_within_cap": replaced <= p9_manifest.REPLACEMENT_CAP
               and res.get("replacement_cap") == p9_manifest.REPLACEMENT_CAP,
               "at_most_one_replacement_per_flight": max(attempts.values(), default=0) <= 2,
               "stopped": res.get("stopped") is not False, "stop_reason": res.get("stop_reason"),
               "unflown_explained": not (res.get("not_flown") or res.get("interrupted")) or bool(res.get("stop_reason"))}
        row["explained"] = all(row[k] for k in ("plan_matches", "accounting_complete", "replacements_within_cap",
                                                "at_most_one_replacement_per_flight", "unflown_explained"))
        if row["stopped"] and earlier is None:
            earlier = "block %d stopped: %s" % (block, res.get("stop_reason"))
        blocks[block] = row
    completed = all(r["result"] and not r["stopped"] and r["explained"] and r["all_flown_valid"] for r in blocks.values())
    return {"blocks": blocks, "explained": all(r["explained"] for r in blocks.values()), "completed": completed}


def make_view(run, workdir):
    """A directory of the run's own name: symlinks to its entries, without the 3 records `assess` writes, and the copy
    receipt beside it (FC-5 under A-U2 reads it there)."""
    run, view = Path(run), Path(workdir) / Path(run).name
    (view / "p9").mkdir(parents=True)
    for folder, target in ((run, view), (run / "p9", view / "p9")):
        for entry in sorted(folder.iterdir()):
            if entry.name != "p9" and entry.relative_to(run).as_posix() not in WRITTEN:
                (target / entry.name).symlink_to(entry)
    receipt = p9_memory_run.receipt_path(run)
    if receipt.exists():
        p9_memory_run.receipt_path(view).symlink_to(receipt)
    return view


def reassess(run, workdir):
    """The sequencer's own `assess` on a view of the run: ({file: value}, error). It writes only into the view."""
    try:
        view = make_view(run, workdir)
        run_p9_block.assess(view)
        return {rel: strict_json(view / rel) for rel in WRITTEN}, None
    except (Exception, SystemExit) as exc:
        return {}, type(exc).__name__ + ":" + str(exc)[-300:]


def same(a, b):
    """Equal values; two finite floats may differ by `FLOAT_TOLERANCE` (the NumPy versions of the two interpreters)."""
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a) == set(b) and all(same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    if isinstance(a, float) and isinstance(b, float):
        return a == b or abs(a - b) <= FLOAT_TOLERANCE
    return type(a) is type(b) and a == b


def recompute_truth(f):
    """The truth record again from the run's files, with the bound evaluator: (equal to the recorded one, error)."""
    try:
        value = V2.finite(P9E.flight(f["run"], f["layout"], VEHICLE))
        return same(json.loads(json.dumps(value)), truth_record(f)), None
    except Exception as exc:
        return False, type(exc).__name__ + ":" + str(exc)[:300]


def world_verified(f, frozen):
    bound = p9_manifest.world_record(frozen, f["layout"])
    world = ((f["summary"] or {}).get("p9") or {}).get("world") or {}
    generated, checks = world.get("generated") or {}, world.get("checks") or {}
    return (bool(generated) and all(bound.get(k) == v for k, v in generated.items()) and world.get("bound") == generated
            and bool(checks) and all(v is True for v in checks.values()))


def reproduce(root, manifest, sha, frozen, results, flights, before, judge=reassess, verify_fn=None):
    """Everything H7 recomputes. `before` is each run's file state (size and time) from right after the evidence was read."""
    out = {"results_bind_manifest": {b: r.get("manifest_sha256") == sha for b, r in results.items()}, "flights": []}
    try:
        _, current = (verify_fn or p9_manifest.verify_current)(root, manifest)
        out["manifest"] = {"verified": current == sha, "sha256": current}
    except (Exception, SystemExit) as exc:
        out["manifest"] = {"verified": False, "error": type(exc).__name__ + ":" + str(exc)[:300]}
    with tempfile.TemporaryDirectory(prefix="p9-h7-") as work:
        for n, f in enumerate(flights):
            if not f["run"] or not Path(f["run"]).is_dir():
                out["flights"].append(dict(ref(f), checks={"run": False}))
                continue
            again, error = judge(f["run"], Path(work) / str(n))
            mine = {run_p9_block.RECORD: f["record"], run_p9_block.ASSESSMENT: f["assessment"], run_p9_block.H10_RECORD: f["h10"]}
            checks = {"reassessed:" + rel: value is not None and again.get(rel) == value for rel, value in mine.items()}
            checks["truth_record"], truth_error = recompute_truth(f)
            checks["world"] = world_verified(f, frozen)
            checks["summary_binds_manifest"] = (f["summary"] or {}).get("frozen_manifest_sha256") == sha
            checks["run_unchanged"] = rep7.files_state(f["run"]) == before[f["run"]]
            out["flights"].append(dict(ref(f), checks=checks, error=error or truth_error))
    values = list(out["results_bind_manifest"].values()) + [out["manifest"]["verified"]]
    values += [v for r in out["flights"] for v in r["checks"].values()]
    out.update(checks=len(values), differing=sum(1 for v in values if not v),
               differing_flights=[dict(r, checks=[k for k, v in r["checks"].items() if not v]) for r in out["flights"]
                                  if not all(r["checks"].values())])
    out["reproduced"] = out["differing"] == 0 and bool(flights)
    return out


def h7(results, flights, account, repro):
    incomplete = [dict(ref(f), evidence=f["evidence"]) for f in flights if not f["evidence_complete"]]
    books = ledgers(results)
    ok = {"evidence_complete": bool(flights) and not incomplete, "ledgers": bool(books) and all(all(v.values()) for v in books.values()),
          "batch_accounted": account["explained"], "reproduced": repro["reproduced"]}
    return criterion("H7", all(ok.values()), {"evidence": "%d/%d" % (len(flights) - len(incomplete), len(flights)), **ok},
                     limit="evidence 100 %, the batch accounted, every check reproduced", incomplete=incomplete, ledgers=books,
                     accounting=account, reproducibility=repro)


# ---- H8-H11 -------------------------------------------------------------------------------------------------------------
AUDIT_ROOTS = (P9 / "validation/p9_flight_evaluate.py", P9 / "validation/p9_evaluate.py", P9 / "validation/p9_classify.py",
               P9 / "validation/p9_h10_check.py", P9 / "validation/p9_truth_observer.py", P9 / "validation/p9_lidar_recorder.py",
               P9 / "specs/p9_envelope.py", P7 / "validation/p7_classify.py")
AUDIT_PATH = (P9 / "validation", P9 / "specs", P9 / "scripts", SIM / "validation", SIM / "scripts", P4 / "validation",
              P5 / "validation", P7 / "validation", P7 / "scripts", SIM / "ros2_ws/src/gwm_px4_control",
              SIM / "ros2_ws/src/gwm_sensor_adapter", P4 / "ros2_ws/src/gwm_obstacle_avoidance", REPO / "tools/evidence_recorder",
              P9 / "ros2_ws/src" / PACKAGE)


def imported(tree):
    """Every module name an import statement names, at any depth of the file."""
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names |= {node.module} | {node.module + "." + a.name for a in node.names}
    return names


def import_audit(roots=AUDIT_ROOTS, path=AUDIT_PATH):
    """H8's audit: from the evaluator files, follow every import to a file of this repository. None may name the P9 stack
    package, in an import or in a string that is not a docstring (a load by name or by path)."""
    queue, seen, resolved, offences, packages = [Path(r) for r in roots], {}, set(), [], set()
    while queue:
        file = queue.pop()
        if file in seen:
            continue
        tree, rel = ast.parse(file.read_text(encoding="utf-8")), file.relative_to(REPO).as_posix()
        seen[file] = rel
        names = imported(tree)
        docs = {id(n.body[0].value) for n in ast.walk(tree)
                if isinstance(n, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and n.body
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
        strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs}
        offences += [{"file": rel, "names": name[:120]} for name in sorted(names | strings) if PACKAGE in name]
        packages |= {n.split(".")[0] for n in names if n.startswith("gwm_")}
        for name in names - resolved:
            part = Path(*name.split("."))
            queue += [c for base in path for c in (base / part.with_suffix(".py"), base / part / "__init__.py") if c.exists()]
        resolved |= names
    return {"ok": not offences, "stack_package": PACKAGE, "offences": offences, "files": sorted(seen.values()),
            "other_flight_packages": sorted(packages - {PACKAGE})}


def h8(flights, audit=None):
    audit, bad = audit or import_audit(), []
    for f in flights:
        rec, again = truth_record(f), (None, None)
        if f["run"]:
            paths = [Path(f["run"]) / ("p9/subscriptions-%s.json" % n) for n in ("control", "perception")]
            again = P9E.subscriptions_ok([r for r in map(P9E.read_json, paths) if r])
        if rec.get("H8_subscriptions_ok") is not True or rec.get("H8_forbidden") != [] or again[0] is not True:
            bad.append(dict(ref(f), recorded=rec.get("H8_forbidden"), recomputed=again[1]))
    return criterion("H8", bool(flights) and not bad and audit["ok"], "%d/%d" % (len(flights) - len(bad), len(flights)),
                     limit="every flight; the evaluator imports no stack code", flights=bad, import_audit=audit)


def h9(flights, final):
    """Envelope compliance. A breach must have made its flight infrastructure-invalid, and its slot's final be valid."""
    valid_slots = {(f["block"], f["slot"]) for f in final if rep7.validity(f) == "valid"}
    bad, breaches, worst = [], [], None
    for f in flights:
        rec = truth_record(f)
        deviation, met = rec.get("H9_max_deviation_m"), rec.get("H9_met") is True
        if deviation is not None and met and deviation <= P9E.H9_TOLERANCE_M:
            worst = max(worst or 0.0, deviation)
            continue
        row = dict(ref(f), max_deviation_m=deviation, validity=rep7.validity(f))
        breaches.append(row)
        if rep7.validity(f) != "infrastructure_invalid" or (f["block"], f["slot"]) not in valid_slots:
            bad.append(row)
    return criterion("H9", bool(flights) and not bad, worst, limit=P9E.H9_TOLERANCE_M, breaches=breaches, unresolved=bad)


def h10(flights):
    bad = [dict(ref(f), violations=((f["h10"] or {}).get("violations") or ["no H10 record"])[:5]) for f in flights
           if (f["h10"] or {}).get("ok") is not True]
    counts = {k: sum((f["h10"] or {}).get(k) or 0 for f in flights) for k in ("decisions", "reproduced", "translations", "holds",
                                                                             "yaws", "no_safe_action")}
    return criterion("H10", bool(flights) and not bad, "%d/%d" % (len(flights) - len(bad), len(flights)),
                     limit="100 % reproduce", decisions=counts, flights=bad)


def h11(frozen, results):
    """V1 and V2: their current records pass, are the ones the candidate binds, and were bound before any V4 flight."""
    started = min((r.get("started_unix_ns") or 0 for r in results.values()), default=0)
    before = bool(started) and (frozen.get("frozen_unix_ns") or math.inf) < started
    try:
        current = p9_manifest.offline_records()
        ok = current == frozen.get("offline_records")
        return criterion("H11", ok and before, "bound and passed" if ok else "differs", limit="all passed", records=current,
                         bound_before_v4=before)
    except ValueError as exc:
        return criterion("H11", False, "missing or not passed", error=str(exc)[:300], bound_before_v4=before)


# ---- navigation criteria ---------------------------------------------------------------------------------------------------
def navigation(final, sched, doc):
    """N1-N5 by the bound `p9_evaluate.batch`, on the valid final attempts. A slot without one is missing, and every
    criterion then fails: the limits are written for all 32 flights."""
    planned = sorted(sid for order in sched["blocks"].values() for sid in order)
    used = [f for f in final if rep7.validity(f) == "valid" and truth_record(f)]
    records = [truth_record(f) for f in used]
    missing = sorted((Counter(planned) - Counter(f["layout"] for f in used)).elements())
    batch = P9E.batch(records)
    dynamic, static = [r for r in records if r["family"] != "S"], [r for r in records if r["family"] == "S"]
    te = [r["time_efficiency"] for r in records if r["success"] and r["time_efficiency"] is not None]
    waits = [r["unnecessary_wait_s"] for r in dynamic]
    value = {"N1": {"goal_success": batch["dynamic_successes"], "flights": len(dynamic), "failures_per_family": batch["family_failures"],
                    "ci95_clopper_pearson": rep7.p7_analysis.clopper_pearson(batch["dynamic_successes"], len(dynamic)) if dynamic else None},
             "N2": {"goal_success": batch["static_successes"], "flights": len(static)},
             "N3": {"median": batch["time_efficiency_median"], "minimum": min(te, default=None), "flights": len(te)},
             "N4": {"median": batch["path_efficiency_median"], "flights": sum(1 for r in records if r["success"])},
             "N5": {"median_s": batch["unnecessary_wait_median_s"], "maximum_s": max(waits, default=None), "flights": len(waits)}}
    complete = not missing and len(used) == len(planned)
    differs = [dict(ref(f), goal_rule=truth_record(f)["success"], outcome=(f["record"] or {}).get("outcome")) for f in used
               if truth_record(f)["success"] != ((f["record"] or {}).get("outcome") == "goal_success")]
    return [criterion(n, bool(batch["navigation"][n]) and complete, value[n], limit=doc["navigation"][n]["limit"],
                      what=doc["navigation"][n]["what"], missing_flights=missing) for n in sorted(value)], \
        {"goal_rule_and_outcome_differ": differs, "computed_by": "p9_evaluate.batch (bound)"}


# ---- reported items --------------------------------------------------------------------------------------------------------
def spread(values):
    """n, median, 95th percentile and extremes of the values that exist."""
    v = [float(x) for x in values if x is not None and math.isfinite(x)]
    return {"n": len(v), "median": float(np.median(v)) if v else None, "p95": float(np.percentile(v, 95)) if v else None,
            "min": min(v, default=None), "max": max(v, default=None)}


def by_family(flights, fn):
    out = {}
    for fam in sorted({family(f) for f in flights}):
        out[fam] = fn([f for f in flights if family(f) == fam])
    return out


def outcome(f):
    return (f["record"] or {}).get("outcome") if rep7.validity(f) == "valid" else None


def r1(flights, final):
    def rate(fs):
        valid = [f for f in fs if rep7.validity(f) == "valid"]
        x = sum(1 for f in valid if outcome(f) == "goal_success")
        return {"valid_flights": len(valid), "goal_success": x,
                "ci95_clopper_pearson": rep7.p7_analysis.clopper_pearson(x, len(valid)) if valid else None}
    table = []
    for f in flights:
        rec = truth_record(f)
        table.append(dict(ref(f), family=family(f), validity=rep7.validity(f), outcome=outcome(f),
                          evaluation=(f["evaluation"] or {}).get("status"),
                          **{k: rec.get(k) for k in ("transit_s", "oracle_transit_s", "time_efficiency", "path_m", "oracle_length_m",
                                                     "path_efficiency", "unnecessary_wait_s", "H2_min_clearance_m")}))
    dynamic = [f for f in final if family(f) != "S"]
    return {"per_family": by_family(final, rate), "dynamic": rate(dynamic), "flights": table}


def ttc(series):
    """The smallest truth time-to-contact per kind, with H3's own rule (`p9_evaluate.imminent`): the clearance over its
    closing rate between two truth rows, while it closes. None if it never closes."""
    best = {"static": None, "dynamic": None}
    for a, b in zip(series, series[1:]):
        dt = b[0] - a[0]
        if dt <= 0:
            continue
        for kind, k in (("static", 1), ("dynamic", 2)):
            if math.isfinite(a[k]) and math.isfinite(b[k]) and a[k] > b[k]:
                seconds = max(b[k], 0.0) * dt / (a[k] - b[k])
                if best[kind] is None or seconds < best[kind]["ttc_s"]:
                    best[kind] = {"ttc_s": seconds, "clearance_m": b[k], "sim_s": b[0]}
    return best


def r2(flights):
    rows = []
    for f in flights:
        scenario = P9E.scenario_by_id(f["layout"])
        series = P9E.clearance_series(P9E.jsonl(Path(f["run"]) / "p9/truth_poses.jsonl"), scenario, VEHICLE)
        near = {}
        for kind, k in (("static", 1), ("dynamic", 2)):
            finite = [(s[k], s[0]) for s in series if math.isfinite(s[k])]
            near[kind] = dict(zip(("clearance_m", "sim_s"), min(finite))) if finite else None
        rows.append(dict(ref(f), family=scenario["family"], min_clearance=near, min_ttc=ttc(series)))
    summary = {kind: {"min_clearance_m": spread([(r["min_clearance"][kind] or {}).get("clearance_m") for r in rows]),
                      "min_ttc_s": spread([(r["min_ttc"][kind] or {}).get("ttc_s") for r in rows])} for kind in ("static", "dynamic")}
    return {"definition": "clearance and closing rate between consecutive truth rows, minus r_body and the allowance, as H2 and H3",
            "flights": rows, "over_flights": summary}


def hidden_by_box(sensor, bearing, distance, boxes):
    """Whether a static box stands between the sensor and `distance` along `bearing`."""
    d = np.array([math.cos(bearing)]), np.array([math.sin(bearing)])
    return any(float(p9_lidar_sim.ray_rect(sensor[0], sensor[1], d[0], d[1], b)[0]) < distance for b in boxes)


def tracker_accuracy(run, scenario, decisions, params):
    """E-10's definitions on the tracks the decision ledger holds (`p9_v2_evaluate.tracking`), with two additions: a static
    box can hide an obstacle (the V2 worlds have none), and the identity of each obstacle's track is followed.

    `id_switches`: within one interval in which the obstacle counts, its nearest confirmed track (within 1.0 m) changes
    its id. `new_id_after_gap`: the id differs after the obstacle stopped counting. `taken_from_another`: the new id last
    followed another obstacle."""
    obstacles, limits, zones = scenario["obstacles"], params["tracking_requirement"], params["blind_zones"]
    truth, mount = V2.Truth(Path(run), obstacles), V2.lidar_mount(params)
    rows, intervals, open_, ids = [], [], {}, {}
    identity = {"id_switches": 0, "new_id_after_gap": 0, "taken_from_another": 0}
    for tau, tracks in V2.tracker_outputs(decisions):
        p, rot = truth.lidar(tau, mount)
        sensor, yaw = p[:2], math.atan2(rot[1, 0], rot[0, 0])
        circles = [(truth.obstacle(ob["id"], tau), ob["radius"]) for ob in obstacles]
        confirmed = [t for t in tracks if t["status"] == "CONFIRMED"]
        for k, ob in enumerate(obstacles):
            centre, name = circles[k][0], ob["id"]
            d = centre - sensor
            bearing, rng = math.atan2(d[1], d[0]), float(np.hypot(*d))
            off = (bearing - yaw + math.pi) % (2 * math.pi) - math.pi
            counts = (rng <= limits["range_m"] and rng - ob["radius"] >= zones["lidar_range_m"][0]
                      and abs(off) <= zones["lidar_half_angle_rad"]
                      and V2.C6.ray_circles(sensor, np.array([bearing]), circles)[0][0] == k
                      and not hidden_by_box(sensor, bearing, rng - ob["radius"], scenario["boxes"]))
            if not counts:
                if name in open_:
                    intervals.append(open_.pop(name))
                continue
            iv = open_.setdefault(name, {"obstacle": name, "start_sim_s": tau, "end_sim_s": tau, "latency_s": None, "blind_ids": set(),
                                         "matched": False})
            iv["end_sim_s"] = tau
            iv["blind_ids"] |= {t["id"] for t in tracks if t["status"] != "CONFIRMED"}
            near = sorted((math.dist(t["position"], centre), t["id"], t) for t in confirmed)
            if iv["latency_s"] is None and near and near[0][0] <= V2.CONFIRM_MATCH_M:
                tr = near[0][2]
                own = tr.get("confirmed_sim_s")
                when = tau if own is None or tr["id"] in iv["blind_ids"] else max(iv["start_sim_s"], min(tau, own))
                iv["latency_s"] = when - iv["start_sim_s"]
            if near and near[0][0] <= V2.ERROR_MATCH_M:
                tr = near[0][2]
                _, vel = E.state(ob, [tau])
                rows.append((near[0][0], math.dist(tr["velocity"], vel[0]), abs(tr["radius"] - ob["radius"])))
                if name in ids and ids[name] != tr["id"]:
                    identity["id_switches" if iv["matched"] else "new_id_after_gap"] += 1
                    identity["taken_from_another"] += any(v == tr["id"] for n, v in ids.items() if n != name)
                ids[name], iv["matched"] = tr["id"], True
    intervals += open_.values()
    limit = limits["confirm_within_s"]
    missed = sum((iv["latency_s"] > limit) if iv["latency_s"] is not None else iv["end_sim_s"] - iv["start_sim_s"] > limit
                 for iv in intervals)
    return {"rows": rows, "latencies": [iv["latency_s"] for iv in intervals if iv["latency_s"] is not None],
            "intervals": len(intervals), "missed_intervals": missed, **identity}


def accuracy_view(parts):
    rows = np.array([r for p in parts for r in p["rows"]], dtype=float).reshape(-1, 3)
    return {"samples": len(rows), "position_error_m": spread(rows[:, 0]), "velocity_error_m_s": spread(rows[:, 1]),
            "radius_error_m": spread(rows[:, 2]), "confirmation_latency_s": spread([x for p in parts for x in p["latencies"]]),
            **{k: sum(p[k] for p in parts) for k in ("intervals", "missed_intervals", "id_switches", "new_id_after_gap",
                                                     "taken_from_another")}}


def r3(flights):
    params = V2.contract_params()
    parts = [(f, tracker_accuracy(f["run"], P9E.scenario_by_id(f["layout"]), f["decisions"], params)) for f in flights
             if P9E.scenario_by_id(f["layout"])["obstacles"]]
    families = sorted({family(f) for f, _ in parts})
    return {"requirement_e10": params["tracking_requirement"], "definition": "p9_v2_evaluate.tracking's, with static boxes hiding an obstacle",
            "coverage": "the decision ledger's tracks, in the transit; the ledger holds only tracks that have moved",
            "all": accuracy_view([p for _, p in parts]), "per_family": {n: accuracy_view([p for f, p in parts if family(f) == n]) for n in families},
            "flights": [dict(ref(f), **accuracy_view([p])) for f, p in parts]}


def phantom(run, scenario, offset):
    """R-P9-4 on every usable grid snapshot while the vehicle is at least 1.0 m up.

    A phantom cell is occupied with its centre more than 0.3 m from every static box and obstacle surface (truth at the
    snapshot's acquisition time; the grid's local frame moved to the world by the evaluation's offset). Its persistence
    is the time from the last snapshot with a moving obstacle within 0.3 m of the cell to the last snapshot in which it
    is still a phantom. A trail still there at the end is censored and counted apart. The cells inside the geofence,
    where the vehicle may fly, are also counted alone."""
    truth = V2.Truth(Path(run), scenario["obstacles"])
    first, last = truth.airborne()
    shape = X = Y = static = inside = passed = trail_end = never = None
    counts, fenced, occupied, trails = [], [], [], []
    for row in P9E.jsonl(Path(run) / "p4/local_map.jsonl"):
        t = row["acquisition_sim_s"]
        if not row.get("usable") or not row.get("grid") or not first <= t <= last:
            continue
        grid = Grid.decode(row["grid"])
        key = (grid.x_min, grid.y_min, grid.nx, grid.ny, grid.resolution)
        if shape is None:
            shape = key
            X, Y = np.meshgrid(grid.x_min + (np.arange(grid.nx) + 0.5) * grid.resolution + offset[0],
                               grid.y_min + (np.arange(grid.ny) + 0.5) * grid.resolution + offset[1], indexing="ij")
            static = np.zeros(X.shape, dtype=bool)
            for box in scenario["boxes"]:
                static |= E.box_distance(X, Y, box) <= PHANTOM_M
            fence = E.C["fence"]
            inside = (X >= fence["x_min"]) & (X <= fence["x_max"]) & (np.abs(Y) <= fence["y_abs"])
            passed, trail_end = np.full(X.shape, np.nan), np.full(X.shape, np.nan)
            never = np.zeros(X.shape, dtype=bool)
        elif key != shape:
            raise ValueError("the grid's geometry changed within the flight")
        moving = np.zeros(X.shape, dtype=bool)
        for ob in scenario["obstacles"]:
            c = truth.obstacle(ob["id"], t)
            moving |= np.hypot(X - c[0], Y - c[1]) - ob["radius"] <= PHANTOM_M
        cells = grid.cells == OCCUPIED
        ghosts = cells & ~static & ~moving
        ended = np.isfinite(trail_end) & ~ghosts
        trails += list((trail_end - passed)[ended])
        trail_end[ended] = np.nan
        trail_end[ghosts & np.isfinite(passed)] = t
        never |= ghosts & ~np.isfinite(passed)
        passed[moving] = t
        counts.append(int(ghosts.sum()))
        fenced.append(int((ghosts & inside).sum()))
        occupied.append(int(cells.sum()))
    open_trails = [] if passed is None else list((trail_end - passed)[np.isfinite(trail_end)])
    return {"snapshots": len(counts), "counts": counts, "fenced": fenced, "occupied": occupied, "trails_s": [float(x) for x in trails],
            "censored_s": [float(x) for x in open_trails], "cells_before_any_obstacle_came_near": 0 if never is None else int(never.sum())}


def phantom_view(parts):
    counts = [c for p in parts for c in p["counts"]]
    return {"snapshots": len(counts), "phantom_cells": spread(counts),
            "phantom_cells_inside_the_fence": spread([c for p in parts for c in p["fenced"]]),
            "occupied_cells": spread([c for p in parts for c in p["occupied"]]),
            "snapshots_without_any": sum(1 for c in counts if c == 0),
            "persistence_s": spread([x for p in parts for x in p["trails_s"]]),
            "still_there_at_the_end_s": spread([x for p in parts for x in p["censored_s"]]),
            "cells_before_any_obstacle_came_near": sum(p["cells_before_any_obstacle_came_near"] for p in parts)}


def r4(flights):
    parts = [(f, phantom(f["run"], P9E.scenario_by_id(f["layout"]), f["evaluation"]["safety"]["local_to_world_offset_m"]))
             for f in flights]
    return {"distance_m": PHANTOM_M, "window": "usable snapshots while the vehicle is at least 1.0 m up", "all": phantom_view([p for _, p in parts]),
            "per_family": {n: phantom_view([p for f, p in parts if family(f) == n]) for n in sorted({family(f) for f in flights})},
            "flights": [dict(ref(f), **phantom_view([p])) for f, p in parts]}


STATES = ("YIELD", "SIDESTEP", "HOLD")


def activity(decisions):
    """Episodes (runs of consecutive decisions in one state) and the time in each state, a decision lasting to the next."""
    episodes, seconds, kinds, switches, prev = Counter(), Counter(), Counter(), Counter(), None
    for a in decisions:
        state = a["decision"]["state"]
        if prev is not None:
            seconds[prev["decision"]["state"]] += a["sim_s"] - prev["sim_s"]
        if prev is None or prev["decision"]["state"] != state:
            episodes[state] += 1
            if prev is not None:
                switches["%s->%s" % (prev["decision"]["state"], state)] += 1
        if state in STATES:
            kinds["%s:%s" % (state, a["decision"].get("kind"))] += 1
        prev = a
    events = Counter(e.get("event") for d in decisions for e in d["decision"].get("events", []))
    return {"decisions": len(decisions), "episodes": {s: episodes[s] for s in STATES}, "seconds": {s: seconds[s] for s in STATES},
            "decisions_by_kind": dict(sorted(kinds.items())), "switches": dict(sorted(switches.items())),
            "no_safe_action_events": events["p9_no_safe_action"], "events": dict(sorted(events.items()))}


def r5(flights):
    rows = [(f, activity(f["decisions"])) for f in flights]

    def total(parts):
        out = {k: {s: sum(p[k][s] for p in parts) for s in STATES} for k in ("episodes", "seconds")}
        back = [p["switches"].get("YIELD->NORMAL", 0) for p in parts]
        return dict(out, flights=len(parts), no_safe_action_events=sum(p["no_safe_action_events"] for p in parts),
                    yield_to_normal={"total": sum(back), "most_in_one_flight": max(back, default=0)})
    return {"all": total([p for _, p in rows]), "per_family": {n: total([p for f, p in rows if family(f) == n])
                                                               for n in sorted({family(f) for f in flights})},
            "flights": [dict(ref(f), **p) for f, p in rows]}


def r6(flights):
    def ages(f):
        d = [r for r in f["decisions"] if not r["decision"].get("stale")]
        return ([r["sim_s"] - r["snapshot"]["acquisition_sim_s"] for r in d if r["snapshot"].get("acquisition_sim_s") is not None],
                [r["sim_s"] - r["lidar_health"]["sim_s"] for r in d if (r.get("lidar_health") or {}).get("sim_s") is not None])
    perf = [(f["evaluation"] or {}).get("performance") or {} for f in flights]
    depth = [((f["evaluation"] or {}).get("depth_stream") or {}).get("delivery") or {} for f in flights]
    steps = [r["step_wall_s"] for f in flights for r in f["decisions"]]
    return {"supervisor_step_wall_s": dict(spread(steps), covers="one supervisor step, planning and the S1-S5 checks together; the "
                                           "ledger records no separate times"),
            "step_wall_max_per_flight_s": spread([max((r["step_wall_s"] for r in f["decisions"]), default=None) for f in flights]),
            "perception_compute_max_s": spread([p.get("compute_max_s") for p in perf]),
            "perception_compute_p99_s": spread([p.get("compute_p99_s") for p in perf]),
            "p2_timing_status": dict(Counter(str((f["evaluation"] or {}).get("p2_timing_status")) for f in flights)),
            "p2_failures": dict(Counter(str(rep7.p2_failure(f)) for f in flights if rep7.p2_failure(f))),
            "p2_timing_breaches": rep7.items_with(flights, ("p2:timing",)),
            "freshness_limit_sim_s": V2.contract_params()["freshness"]["snapshot_max_age_sim_s"],
            "snapshot_age_at_decision_sim_s": spread([x for f in flights for x in ages(f)[0]]),
            "lidar_age_at_decision_sim_s": spread([x for f in flights for x in ages(f)[1]]),
            "stale_decisions": dict(Counter(str(r["decision"]["stale"]) for f in flights for r in f["decisions"] if r["decision"].get("stale"))),
            "snapshot_rate_hz": spread([p.get("rate_hz") for p in perf]),
            "snapshot_latency_max_sim_s": spread([p.get("latency_max_sim_s") for p in perf]),
            "depth_delivered_hz_sim": spread([d.get("delivered_hz_sim") for d in depth]),
            "depth_receipt_gap_max_wall_s": spread([d.get("receipt_gap_max_wall_s") for d in depth]),
            "breaches": rep7.items_with(flights, ("depth:", "performance:"))}


def cost(f, stall_below):
    """V0b's own functions on the flight's sensor window: RTF, stalls, per-process CPU and memory."""
    run, (begin, end) = Path(f["run"]), f["summary"]["sensor_window_sim_s"]
    clock = V0.clock_metrics(V0.jsonl(run / "source/clock.jsonl") or [], begin, end, stall_below)
    use = V0.resource_metrics(V0.jsonl(run / "resources.jsonl") or [], clock["wall_bounds_monotonic_s"])
    io, gpu = (f["entry"].get(k) or {} for k in ("io_record", "gpu_record"))
    return {"rtf_mean": clock["rtf_mean"], "stalls": clock["stalls"], "stall_intervals": clock["stall_intervals"],
            "window_wall_s": clock["window_wall_s"], "longest_stall_wall_s": clock["longest_stall_wall_s"],
            "cpu_fraction": use["cpu_fraction"], "rss_kb_max": use["rss_kb_max"], "mem_available_kb_min": use["mem_available_kb_min"],
            "load1_max": use["load1_max"], "run_bytes": f["summary"].get("run_bytes"), "evaluation_rtf": f["evaluation"]["rtf"]["rtf"],
            "guest_swapped_out_pages": (io.get("summary") or {}).get("pswpout_delta"),
            "gpu_p8_samples": (gpu.get("summary") or {}).get("p8_samples")}


def r7(results, flights):
    baseline = strict_json(V0B_REPORT)
    below = strict_json(V0B_PLAN)["limits"]["L-2_stalls"]["stall_interval_rtf_below"]
    rows = [(f, cost(f, below)) for f in flights]
    parts = [c for _, c in rows]
    names = sorted({n for c in parts for n in c["cpu_fraction"]})
    wall = sum(c["window_wall_s"] for c in parts)
    keep = ("rtf_mean", "stalls", "stall_intervals_per_100_wall_s", "gazebo_cpu_fraction_median", "gazebo_rss_max_bytes_median")
    gazebo = [c["rss_kb_max"].get("gazebo") for c in parts]
    v4 = {"runs": len(parts), "rtf_mean": float(np.mean([c["rtf_mean"] for c in parts])), "stalls": sum(c["stalls"] for c in parts),
          "stall_intervals_per_100_wall_s": 100.0 * sum(c["stall_intervals"] for c in parts) / wall,
          "gazebo_cpu_fraction_median": spread([c["cpu_fraction"].get("gazebo") for c in parts])["median"],
          "gazebo_rss_max_bytes_median": None if None in gazebo else float(np.median(gazebo)) * 1024}
    return {"definitions": "p9_v0_evaluate.clock_metrics and resource_metrics, on each flight's sensor window",
            "v4": v4, "v0b": {c: {k: baseline["configurations"][c][k] for k in ("runs",) + keep} for c in ("C0", baseline["adopted"])},
            "v0b_note": "V0b was stationary on the ground, without autopilot or stack; V4 flies the whole stack, with the run in "
                        "memory (U2) and the GPU clocks locked (R3)",
            "rtf": spread([c["rtf_mean"] for c in parts]), "rtf_whole_run": spread([c["evaluation_rtf"] for c in parts]),
            "cpu_fraction": {n: spread([c["cpu_fraction"].get(n) for c in parts]) for n in names},
            "rss_kb_max": {n: spread([c["rss_kb_max"].get(n) for c in parts]) for n in names},
            "mem_available_kb_min": spread([c["mem_available_kb_min"] for c in parts]),
            "flights_with_a_stall": sum(1 for c in parts if c["stalls"]),
            "flights_that_swapped_out": sum(1 for c in parts if c["guest_swapped_out_pages"]),
            "gpu_p8_samples": sum(c["gpu_p8_samples"] or 0 for c in parts),
            "host_check_per_block": {b: (r.get("host_check") or {}).get("passed") for b, r in results.items()},
            "flights": [dict(ref(f), **{k: c[k] for k in ("rtf_mean", "evaluation_rtf", "stalls", "longest_stall_wall_s",
                                                          "mem_available_kb_min", "guest_swapped_out_pages", "run_bytes")},
                             gazebo_cpu_fraction=c["cpu_fraction"].get("gazebo")) for f, c in rows]}


def r8(frozen):
    bound = frozen["offline_records"]["V1"]
    if digest(REPO / bound["path"]) != bound["sha256"]:
        raise ValueError("the V1 record is not the bound one")
    value = strict_json(REPO / bound["path"])["items"]["4_d7"]
    return {"run": True, "source": bound, "result": value, "reading": "V1's static replay of retained P8 depth, without lidar "
            "(P9-C5: an offline replay only, no extra flights); it says nothing about moving obstacles"}


def r9(flights):
    rows = [dict(ref(f), items=rep7.classes(f).get("integrity_events", [])) for f in flights if rep7.classes(f).get("integrity_events")]
    return {"flights_with_an_event": len(rows), "events": dict(Counter(i for r in rows for i in r["items"])), "per_flight": rows,
            "mission_items": [dict(ref(f), items=rep7.classes(f)["mission_failures"]) for f in flights
                              if rep7.classes(f).get("mission_failures")]}


def reported(results, flights, final, frozen, doc):
    out, errors = {}, {}
    for cid, fn in (("R-P9-1", lambda: r1(flights, final)), ("R-P9-2", lambda: r2(flights)), ("R-P9-3", lambda: r3(flights)),
                    ("R-P9-4", lambda: r4(flights)), ("R-P9-5", lambda: r5(flights)), ("R-P9-6", lambda: r6(flights)),
                    ("R-P9-7", lambda: r7(results, flights)), ("R-P9-8", lambda: r8(frozen)), ("R-P9-9", lambda: r9(flights))):
        try:
            out[cid] = dict({"what": doc["reported"][cid]}, **fn())
        except Exception as exc:  # the plan's rule: an item not computed makes the report "not passed"
            errors[cid] = type(exc).__name__ + ":" + str(exc)[:300]
    errors.update({cid: "no code for this item" for cid in doc["reported"] if cid not in out and cid not in errors})
    return out, errors


# ---- the report -------------------------------------------------------------------------------------------------------------
def uncovered(flights):
    """Safety events no hard criterion covers (as P7-E's report): they cannot pass unseen."""
    known = tuple(i for items in COVERED.values() for i in items)
    return sorted({i for f in flights for i in rep7.classes(f).get("safety_events", []) if not i.startswith(known)})


def build_report(root, manifest, judge=reassess, verify_fn=None, audit=None):
    doc, frozen, sched = plan(), strict_json(manifest), p9_manifest.schedule()
    sha = p9_manifest.manifest_sha(frozen)
    results, flights = load(root, sha)
    before = {f["run"]: rep7.files_state(f["run"]) for f in flights if f["run"] and Path(f["run"]).is_dir()}
    final, account = finals(flights), accounting(results, sched)
    nav, nav_notes = navigation(final, sched, doc)
    rep, errors = reported(results, flights, final, frozen, doc)
    hard = [h1(flights), h2(flights), h3(flights), h4(flights), h5(flights), h6(flights)]
    tail = [h8(flights, audit), h9(flights, final), h10(flights), h11(frozen, results)]
    repro = reproduce(root, manifest, sha, frozen, results, flights, before, judge, verify_fn)  # last: no run file changed
    hard += [h7(results, flights, account, repro)] + tail
    for item in hard:
        item["what"] = doc["hard"][item["id"]]["what"]
    extra = uncovered(flights)
    reasons = ["%s not met" % c["id"] for c in hard + nav if not c["met"]]
    reasons += [] if account["completed"] else ["the 32 flights were not completed in 2 unstopped blocks"]
    reasons += ["not computed: " + ", ".join(sorted(errors))] if errors else []
    reasons += ["safety events outside H1-H6: " + ", ".join(extra)] if extra else []
    labels = doc["outcome_labels"]
    return {"contract": CONTRACT, "governed_by": doc["governed_by"] + "; A3, A-U2 and A-H10 in force",
            "report_plan_canonical_sha256": canonical_sha256(doc), "report_code_sha256": digest(Path(__file__)),
            "reused_code_sha256": {p.relative_to(REPO).as_posix(): digest(p) for p in (P7E / "analysis/p7e_report.py",
                                                                                       P7 / "analysis/p7_analysis.py")},
            "manifest": {"path": str(manifest), "sha256": sha, "baselines": frozen.get("baselines")},
            "inputs": {b: {"result_sha256": digest(p9_manifest.result_path(root, b, sha)), "ledger": r.get("ledger"),
                           "authorization": r.get("authorization"), "stopped": r.get("stopped"), "stop_reason": r.get("stop_reason"),
                           "flights": len(r.get("flights") or [])} for b, r in results.items()},
            "status": labels["passed"] if not reasons else labels["not_passed"], "outcome_rule": labels["rule"],
            "not_passed_reasons": reasons, "statement": doc["statement"], "hard_criteria": hard, "navigation_criteria": nav,
            "navigation_notes": nav_notes, "reported_items": rep, "reported_errors": errors, "flights_flown": len(flights),
            "generated_unix_ns": time.time_ns()}


def precheck(root, manifest):
    """The inputs' hashes and states, and whether a report may be made. It reads no criterion and writes nothing."""
    frozen = strict_json(manifest)
    sha, problems = p9_manifest.manifest_sha(frozen), []
    if frozen.get("development") is not False or frozen.get("stage"):
        problems.append("not a real V4 candidate")
    if report_path(root, sha).exists():
        problems.append("a report exists; the first report is retained")
    if p9_manifest.live_locks(root):
        problems.append("a live sequence holds %s" % p9_manifest.live_locks(root))
    results = {}
    for block in sorted(p9_manifest.BLOCKS):
        path = p9_manifest.result_path(root, block, sha)
        if not path.exists():
            problems.append("no result of block %d" % block)
            continue
        value = strict_json(path)
        ledger = value.get("ledger") or {}
        results[block] = {"result_sha256": digest(path), "flights": len(value.get("flights") or []), "stopped": value.get("stopped"),
                          "ledger_sha256": ledger.get("sha256")}
        if not ledger.get("path") or not Path(ledger["path"]).exists() or digest(ledger["path"]) != ledger.get("sha256"):
            problems.append("the ledger of block %d does not match its result" % block)
    try:
        plan()
    except ValueError as exc:
        problems.append(str(exc)[:300])
    return {"manifest_sha256": sha, "output": str(report_path(root, sha)), "report_code_sha256": digest(Path(__file__)),
            "blocks": results, "problems": problems}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--precheck", action="store_true")
    args = parser.parse_args(argv)
    root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
    state = precheck(root, args.manifest)
    if args.precheck or state["problems"]:
        print(json.dumps(state, indent=1, sort_keys=True))
        return 2 if state["problems"] else 0
    value = V2.finite(build_report(root, args.manifest))
    atomic_json(report_path(root, state["manifest_sha256"]), value, exclusive=True)
    print(json.dumps({"status": value["status"], "not_passed_reasons": value["not_passed_reasons"], "report": state["output"]}))
    return 0 if not value["not_passed_reasons"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
