"""P9-M1 specs generator (contract `p9-dynamic-fusion-v1` §13 item 2, amendments A1 to A3).

It builds, deterministically, and writes:
* `configs/p9_scenarios.json`: the 32 V4 scenarios, the 2 V3 dry-run scenarios and the 5 V2 worlds, each with its
  canonical SHA-256;
* `configs/p9_schedule.json`: the 2 V4 blocks of 16, the V2 and V3 lists, and the reference flights;
* `docs/evidence/v3_sim_p9_m1_admissibility.json`: E-1..E-9 for every scenario, with the oracle's T*, L* and path;
* `configs/p9_specs.json`: the bundle, binding the above, the stack parameters, the report plan, the A1 braking
  record and the generator code by SHA-256, with its own canonical hash.

  p9_specs.py write      (re)generate every file
  p9_specs.py check      regenerate in memory and compare with the files on disk (exit 1 on any difference)
"""
import argparse
import hashlib
import json
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p9_envelope as E  # noqa: E402
import p9_oracle as O  # noqa: E402
import p9_scenarios as S  # noqa: E402

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
OUT = {"scenarios": P9 / "configs/p9_scenarios.json", "schedule": P9 / "configs/p9_schedule.json",
       "admissibility": REPO / "docs/evidence/v3_sim_p9_m1_admissibility.json", "specs": P9 / "configs/p9_specs.json"}
BOUND = {"stack_params": P9 / "configs/p9_stack_params.json", "report_plan": P9 / "configs/p9_report_plan.json",
         "braking_record": REPO / "docs/evidence/v3_sim_p9_m1_braking_a1.json",
         "braking_record_original": REPO / "docs/evidence/v3_sim_p9_m1_braking.json",
         "hold_error_record_a2": REPO / "docs/evidence/v3_sim_p9_a2_hold_error.json"}
CODE = ["simulation/px4_gazebo_p9/specs/p9_envelope.py", "simulation/px4_gazebo_p9/specs/p9_oracle.py",
        "simulation/px4_gazebo_p9/specs/p9_scenarios.py", "simulation/px4_gazebo_p9/specs/p9_specs.py",
        "simulation/px4_gazebo_p9/specs/p9_braking.py", "simulation/px4_gazebo_p8/configs/p8_layouts.json"]
# Pre-registered block split: each block has half of every family, balanced in the family's varied factors.
BLOCKS = {"A": ["D1-1", "D1-4", "D1-6", "D1-7", "D2-1", "D2-5", "D2-3", "D3-1", "D3-4", "D4-1", "D4-4", "D5-1", "D5-3",
                "S-1", "S-3", "S-5"],
          "B": ["D1-2", "D1-3", "D1-5", "D1-8", "D2-4", "D2-2", "D2-6", "D3-2", "D3-3", "D4-2", "D4-3", "D5-2", "D5-4",
                "S-2", "S-4", "S-6"]}
REFERENCE = ["D1-1", "D2-1", "D3-1", "D4-1", "D5-1"]  # the first of each dynamic family (P9-C8)


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False)


def sha(obj):
    return hashlib.sha256(canonical(obj).encode()).hexdigest()


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pretty(obj):
    return json.dumps(obj, indent=1, sort_keys=True, allow_nan=False) + "\n"


def build():
    scen = S.v4() + S.v3() + S.v2()
    for s in scen:
        s["sha256"] = sha({k: v for k, v in s.items() if k != "sha256"})
    scenarios = {"contract": "p9-scenarios-v1", "governed_by": "p9-dynamic-fusion-v1 §3, §6, amendments A1 to A3",
                 "transit_start_s": S.T_TS, "envelope": E.C, "scenarios": scen}
    records, summary = [], []
    for s in scen:
        oracle = O.plan(s) if s["kind"] in ("v4", "v3") else None
        checks = E.check(s, oracle)
        if oracle is not None:
            checks["E-9-margin"] = O.margin_check(s)
        passed = all(v["passed"] for v in checks.values())
        records.append({"id": s["id"], "sha256": s["sha256"], "checks": checks, "oracle": oracle, "admissible": passed})
        summary.append({"id": s["id"], "admissible": passed,
                        "oracle_transit_s": oracle and oracle.get("transit_s"), "oracle_length_m": oracle and oracle.get("length_m")})
    admissibility = {"contract": "p9-m1-admissibility-v1", "governed_by": "p9-dynamic-fusion-v1 E-1..E-9, amendments A1 to A3",
                     "interpretations": ["I-1 (E-7)", "I-4 (E-9)"], "records": records, "summary": summary,
                     "all_admissible": all(r["admissible"] for r in records)}
    v4 = [s["id"] for s in scen if s["kind"] == "v4"]
    assert sorted(BLOCKS["A"] + BLOCKS["B"]) == sorted(v4) and len(set(BLOCKS["A"] + BLOCKS["B"])) == 32
    seed_basis = sha({"scenarios": [s["sha256"] for s in scen], "stack_params": file_sha(BOUND["stack_params"]),
                      "report_plan": file_sha(BOUND["report_plan"])})
    blocks = {}
    for name in ("A", "B"):
        order = list(BLOCKS[name])
        random.Random(int(seed_basis[:16], 16) + (0 if name == "A" else 1)).shuffle(order)
        blocks[name] = order
    schedule = {"contract": "p9-schedule-v1", "governed_by": "p9-dynamic-fusion-v1 §6, B6",
                "seed_basis_sha256": seed_basis, "blocks": blocks, "reference_flights_full_validation": REFERENCE,
                "v2": [s["id"] for s in scen if s["kind"] == "v2"], "v3": [s["id"] for s in scen if s["kind"] == "v3"],
                "replacement": "an infrastructure-invalid flight is replaced once, at its block's end, at most 2 per block (B6); a third stops the block (FC-9)"}
    files = {"scenarios": pretty(scenarios), "schedule": pretty(schedule), "admissibility": pretty(admissibility)}
    bound = {k: file_sha(p) for k, p in BOUND.items()}
    specs = {"contract": "p9-specs-v1", "governed_by": "p9-dynamic-fusion-v1 §13 item 2, amendments A1 to A3",
             "files_sha256": {k: hashlib.sha256(v.encode()).hexdigest() for k, v in files.items()},
             "bound_sha256": bound, "code_sha256": {c: file_sha(REPO / c) for c in CODE},
             "counts": {"v4": len(v4), "v3": len(schedule["v3"]), "v2": len(schedule["v2"])},
             "all_admissible": admissibility["all_admissible"],
             "braking_e11_met": json.loads(BOUND["braking_record"].read_text())["e11_met"]}
    specs["canonical_sha256"] = sha(specs)
    files["specs"] = pretty(specs)
    return files, specs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("mode", choices=("write", "check"))
    args = parser.parse_args(argv)
    files, specs = build()
    if args.mode == "write":
        for k, text in files.items():
            OUT[k].write_text(text)
        print(json.dumps({"canonical_sha256": specs["canonical_sha256"], "all_admissible": specs["all_admissible"],
                          "files": {k: file_sha(OUT[k]) for k in files}}, indent=1))
        return 0
    diff = [k for k, text in files.items() if not OUT[k].exists() or OUT[k].read_text() != text]
    print(json.dumps({"canonical_sha256": specs["canonical_sha256"], "differs": diff}))
    return 1 if diff else 0


if __name__ == "__main__":
    raise SystemExit(main())
