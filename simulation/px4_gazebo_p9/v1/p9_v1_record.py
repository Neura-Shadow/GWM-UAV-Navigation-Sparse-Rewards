"""P9 V1 record (contract `p9-dynamic-fusion-v1` §6 V1, H11, FC-8): the five V1 items on the current code, hash-bound.

The P9 manifest binds this record and requires `summary.passed`. It is compiled on the package code that is to be
frozen (FC-8: a package change invalidates it), so each package gets its own revision: `r2` for the M3 package, at
`docs/evidence/v3_sim_p9_v1_record_r2.json` (not passed on E-10); `r3` for the same package after the E-10 coverage fix
(`docs/v3_sim_p9_e10_coverage_fix_draft.md`, adopted), at `docs/evidence/v3_sim_p9_v1_record_r3.json`, with a fresh
seed. Earlier records stay as they were; each revision names the one before it. It names
the package hash, the two parameter files and the approved specs, and the manifest's drift check (FC-8) stops a batch
when any of them changes after the freeze.

| Item (M2 plan §3) | Source | Gate |
|---|---|---|
| 1 Unit and property tests | the P9 tests (`validation/`, `diagnostics/p9/`), run here | none fails |
| 2 E-10 | `p9_tracking_accuracy` on a held-out set sampled here (`p9_dev_scenarios`) with a seed never used before | every family and all: confirmation (max) within the limit; p95 position, velocity and radius errors (all samples) within the limits |
| 3 Static replay | `v3_sim_p9_v1_static_replay.json` | `passed`, 0 erased, and every source it names unchanged |
| 4 D7 | the depth-only part of the same record | descriptive |
| 5 Kinematic closed loop | `p9_closed_loop` on the 32 V4 scenarios, the bound terms, pose seed 11 | descriptive; credits nothing |

The held-out set is run once: the record refuses a seed of the M2 and amendment studies, and refuses to run when any of
its outputs exists. The tests and the static replay are checked first, so a failure there consumes no seed.

  p9_v1_record.py --seed N [--jobs J]
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "v1"), str(P9 / "scripts")]
import p9_closed_loop as CL  # noqa: E402
import p9_dev_scenarios as DS  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_tracking_accuracy as TA  # noqa: E402

CONTRACT = "p9-v1-record-v1"
USED_SEEDS = (7731, 7732, 7741, 7751, 7761, 9021, 9022, 7771, 7781)  # M2, A2 and A3 sets; 7771: r1; 7781: r2
HELDOUT_PREFIX, HELDOUT_STATIC_FROM = "V1", 9
POSE_SEED = 11
TEST_PATHS = ("simulation/px4_gazebo_p9/validation", "diagnostics/p9")
REVISION = "r3"  # the M3 package, with the E-10 coverage fix
RECORD = M.OFFLINE_RECORDS["V1"]
PREVIOUS = "docs/evidence/v3_sim_p9_v1_record_r2.json"  # r2 (not passed on E-10); r1 is the M2 record
STATIC_REPLAY = "docs/evidence/v3_sim_p9_v1_static_replay.json"
TRACKING_OUT = "docs/evidence/v3_sim_p9_v1_tracking_%s.json" % REVISION
CLOSED_LOOP_OUT = "docs/evidence/v3_sim_p9_v1_closed_loop_%s.json" % REVISION
REPLAY_SOURCES = {"fusion.py": M.PACKAGE / "gwm_dynamic_navigation/fusion.py",
                  "perception9.py": M.PACKAGE / "gwm_dynamic_navigation/perception9.py",
                  "p9_impl_params.json": P9 / M.PARAM_FILES["impl"], "p9_stack_params.json": P9 / M.PARAM_FILES["stack"],
                  "p9_static_replay.py": P9 / "v1/p9_static_replay.py"}
LIMITS = (("position_p95_m", "position_p95_m"), ("velocity_p95_m_s", "velocity_p95_m_s"), ("radius_p95_m", "radius_p95_m"))


def run_tests(paths=TEST_PATHS):
    """Item 1: the P9 tests in a fresh interpreter, as they are run for every checkpoint."""
    command = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", *paths]
    proc = subprocess.run(command, cwd=REPO, env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"), capture_output=True, text=True)
    lines = proc.stdout.strip().splitlines()
    tail = lines[-1] if lines else ""
    counts = {kind.rstrip("s"): int(n) for n, kind in re.findall(r"(\d+) (passed|failed|errors?|skipped)", tail)}
    files = {p.relative_to(REPO).as_posix(): M.digest(p) for d in paths for p in sorted((REPO / d).glob("test_*.py"))}
    return {"command": " ".join(["python3"] + command[1:]), "returncode": proc.returncode, "summary_line": tail,
            "counts": counts, "test_files_sha256": files}


def tests_gate(result):
    counts = result["counts"]
    return result["returncode"] == 0 and counts.get("passed", 0) > 0 and not counts.get("failed") and not counts.get("error")


def replay_check(doc, sources=REPLAY_SOURCES):
    """Items 3 and 4: the static replay passed, and the code and parameters it ran on are the current ones."""
    named = doc.get("source_sha256") or {}
    differing = sorted(n for n, path in sources.items() if named.get(n) != M.digest(path))
    unknown = sorted(set(named) - set(sources))
    gate = doc.get("passed") is True and doc.get("erased") == 0 and not differing and not unknown
    return {"gate": gate, "differing_sources": differing, "unknown_sources": unknown}


def e10_gate(tracking):
    """Item 2: E-10 in every family and over all (`ALL`), against the limits the bound parameters carry."""
    limits, failures = tracking["limits"], []
    if "ALL" not in tracking["by_family"]:
        failures.append("ALL:missing")
    for family, s in sorted(tracking["by_family"].items()):
        if not s["samples"] or not s["confirmations"]:
            failures.append(family + ":no_samples")
            continue
        if s["confirmation_max_s"] > limits["confirm_within_s"]:
            failures.append(family + ":confirmation")
        failures += [family + ":" + key for key, limit in LIMITS
                     if s["all"][key] is None or s["all"][key] > limits[limit]]
    return {"gate": not failures, "failures": failures}


def check_seed(seed):
    if seed in USED_SEEDS:
        raise SystemExit("Seed %d was used by an M2 or amendment study; the held-out set needs a fresh seed" % seed)


def finite(value):
    """JSON without infinities (a family with no moving obstacle has an infinite dynamic clearance)."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


def heldout_set(seed, jobs):
    check_seed(seed)
    doc = DS.build(seed, HELDOUT_PREFIX, HELDOUT_STATIC_FROM, jobs)
    text = json.dumps(doc, indent=1, sort_keys=True) + "\n"
    return doc, text


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--jobs", type=int, default=12)
    args = parser.parse_args(argv)
    existing = [p for p in (RECORD, TRACKING_OUT, CLOSED_LOOP_OUT) if (REPO / p).exists()]
    if existing:
        raise SystemExit("The V1 record runs once; these exist: " + ", ".join(existing))
    check_seed(args.seed)
    identity = {"specs": M.specs_identity(), "params": M.params_identity()}
    manifest = M.package_manifest()
    replay = json.loads((REPO / STATIC_REPLAY).read_text())
    replay_result = replay_check(replay)
    tests = run_tests()
    print("item 1:", tests["summary_line"], flush=True)
    if not tests_gate(tests) or not replay_result["gate"]:
        raise SystemExit("V1 stopped before the held-out set: tests %s, static replay %s" % (tests["summary_line"], replay_result))

    doc, text = heldout_set(args.seed, args.jobs)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "heldout.json"
        path.write_text(text)
        TA.main(["--scenarios", str(path), "--jobs", str(args.jobs), "--out", str(REPO / TRACKING_OUT)])
    tracking = json.loads((REPO / TRACKING_OUT).read_text())
    e10 = e10_gate(tracking)
    CL.main(["--jobs", str(args.jobs), "--pose-seed", str(POSE_SEED), "--out", str(REPO / CLOSED_LOOP_OUT)])
    closed = json.loads((REPO / CLOSED_LOOP_OUT).read_text())

    if manifest != M.package_manifest():
        raise SystemExit("The package changed while V1 ran")
    gates = {"1_tests": tests_gate(tests), "2_e10": e10["gate"], "3_static_replay": replay_result["gate"]}
    record = {
        "contract": CONTRACT, "governed_by": "p9-dynamic-fusion-v1 §6 V1, H11, FC-8 (A1-A3); P9-M2 plan §3",
        "compiler_sha256": M.digest(Path(__file__)), **identity, "revision": REVISION,
        "previous": {"path": PREVIOUS, "sha256": M.digest(REPO / PREVIOUS) if (REPO / PREVIOUS).exists() else None},
        "package": {"hash": M.package_hash(manifest), "files_sha256": manifest},
        "items": {
            "1_tests": tests,
            "2_e10": {"file": TRACKING_OUT, "sha256": M.digest(REPO / TRACKING_OUT), "limits": tracking["limits"],
                      "measurement": "simulation/px4_gazebo_p9/v1/p9_tracking_accuracy.py",
                      "measurement_sha256": M.digest(Path(TA.__file__)),
                      "all": tracking["by_family"]["ALL"], **e10,
                      "heldout": {"generator": "simulation/px4_gazebo_p9/v1/p9_dev_scenarios.py",
                                  "generator_sha256": M.digest(Path(DS.__file__)), "seed": args.seed,
                                  "prefix": HELDOUT_PREFIX, "static_from": HELDOUT_STATIC_FROM, "stats": doc["stats"],
                                  "scenarios": len(doc["scenarios"]),
                                  "measured": len([s for s in doc["scenarios"] if s["obstacles"] and "turn" not in s["id"]]),
                                  "sha256": hashlib.sha256(text.encode()).hexdigest()}},
            "3_static_replay": {"file": STATIC_REPLAY, "sha256": M.digest(REPO / STATIC_REPLAY), "flights": replay["flights"],
                                "frames": replay["frames"], "held_returns": replay["held_returns"],
                                "erased": replay["erased"], **replay_result},
            "4_d7": {"file": STATIC_REPLAY, "descriptive": True, **replay["d7_depth_only"]},
            "5_closed_loop": {"file": CLOSED_LOOP_OUT, "sha256": M.digest(REPO / CLOSED_LOOP_OUT), "descriptive": True,
                              "pose_seed": POSE_SEED, "scenarios": "the 32 V4 scenarios", "summary": closed["summary"]}},
        "summary": {"passed": all(gates.values()), "gates": gates, "descriptive": ["4_d7", "5_closed_loop"]}}
    body = json.dumps(finite(record), indent=1, sort_keys=True, allow_nan=False) + "\n"
    with (REPO / RECORD).open("x") as stream:
        stream.write(body)
    print(json.dumps(record["summary"]))
    return 0 if record["summary"]["passed"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
