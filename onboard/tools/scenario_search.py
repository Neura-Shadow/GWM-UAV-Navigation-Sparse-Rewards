"""Search new scenarios for SIDESTEP and `no_safe_action`, offline (P10-M3A, scope amendment §3).

  scenario_search.py --out DIR [--permitted 2000] [--seed 12190001] [--stress] [--jobs 20]

It runs two accepted P9 tools as they are, one seed after another: the scenario generator (`p9_dev_scenarios.py`) and the
offline closed loop (`p9_closed_loop.py`, the accepted navigation with a simple vehicle and simulated sensors). No Gazebo,
no PX4. It only counts what they report.

* A scenario is **permitted** when it lies inside P9's envelope. Family D3-turn does not (P9's amendment A2-5), so it is
  counted apart.
* `--stress` searches outside the envelope, where a safe way out does not always exist.
* The search ends when enough permitted scenarios have run. It ends early when one of them comes closer than 0.20 m to
  anything: that is a safety finding, and the operator decides.
* A seed whose result exists is not run again.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys

V1 = Path(__file__).resolve().parents[2] / "simulation/px4_gazebo_p9/v1"
OUTSIDE = "D3-turn"
USED_SEEDS = (7731, 7732, 7771, 7781, 7791, 9021)  # P9's development and validation


def family(row):
    return "-".join(row["id"].split("-")[1:-1])


def keep(row):
    """One flight of the closed loop, without its event list."""
    keys = ("id", "success", "abort", "transit_s", "oracle_transit_s", "min_static_clearance_m", "min_dynamic_clearance_m",
            "sidesteps", "no_safe_action", "time_by_state", "n5_wait_s", "h3_steps", "clearance_below_0_20")
    out = {k: row[k] for k in keys}
    out["sidestep_reasons"] = [t["reason"] for t in row["transitions"] if t["to"] == "SIDESTEP"]
    out["returns_to_normal"] = sum(t["from"] == "YIELD" and t["to"] == "NORMAL" for t in row["transitions"])
    return out


def summary(rows):
    by = {}
    for r in rows:
        s = by.setdefault(family(r), Counter())
        s["scenarios"] += 1
        s["goal"] += r["success"]
        s["with_sidestep"] += r["sidesteps"] > 0
        s["with_no_safe_action"] += r["no_safe_action"] > 0
        s["closer_than_0_20_m"] += r["clearance_below_0_20"]
        s["aborts"] += r["abort"] is not None
    return {"scenarios": len(rows), "by_family": by,
            "with_sidestep": [r["id"] for r in rows if r["sidesteps"]],
            "with_no_safe_action": [r["id"] for r in rows if r["no_safe_action"]],
            "closer_than_0_20_m": [r["id"] for r in rows if r["clearance_below_0_20"]],
            "smallest_clearance_m": min((min(r["min_static_clearance_m"], r["min_dynamic_clearance_m"]) for r in rows), default=None),
            "aborts": Counter(r["abort"] for r in rows if r["abort"]),
            "returns_to_normal_max": max((r["returns_to_normal"] for r in rows), default=None)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--permitted", type=int, default=2000, help="how many scenarios (with --stress: of any kind)")
    parser.add_argument("--seed", type=int, default=12190001, help="the first seed; the next ones follow")
    parser.add_argument("--scale", type=int, default=10)
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--jobs", type=int, default=20)
    args = parser.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    counted, outside, seed = [], [], args.seed
    while len(counted) < args.permitted and not any(r["clearance_below_0_20"] and not args.stress for r in counted):
        assert seed not in USED_SEEDS
        scenarios, result = args.out / ("scenarios-%d.json" % seed), args.out / ("flights-%d.json" % seed)
        if not result.exists():
            raw = args.out / "closed-loop.tmp.json"
            run = lambda tool, *a: subprocess.run([sys.executable, "-B", str(V1 / tool), *map(str, a)], check=True,
                                                  stdout=subprocess.DEVNULL)
            run("p9_dev_scenarios.py", "--seed", seed, "--prefix", "M%d" % seed, "--static-from", 10, "--scale", args.scale,
                "--jobs", args.jobs, "--out", scenarios, *(["--stress"] if args.stress else []))
            run("p9_closed_loop.py", "--scenarios", scenarios, "--jobs", args.jobs, "--out", raw)
            result.write_text(json.dumps([keep(r) for r in json.loads(raw.read_text())["rows"]]) + "\n")
            raw.unlink()
        rows = json.loads(result.read_text())
        counted += [r for r in rows if args.stress or family(r) != OUTSIDE]
        outside += [r for r in rows if not args.stress and family(r) == OUTSIDE]
        report = {"stress": args.stress, "seeds": [args.seed, seed], "stress_scenarios" if args.stress else "permitted": summary(counted),
                  **({} if args.stress else {"outside_the_envelope": summary(outside)})}
        (args.out / "summary.json").write_text(json.dumps(report, indent=1) + "\n")
        s = summary(counted)
        print("seed %d: %d scenarios so far, %d with SIDESTEP, %d with no_safe_action, smallest clearance %.2f m" % (
            seed, s["scenarios"], len(s["with_sidestep"]), len(s["with_no_safe_action"]), s["smallest_clearance_m"]), flush=True)
        seed += 1


if __name__ == "__main__":
    main()
