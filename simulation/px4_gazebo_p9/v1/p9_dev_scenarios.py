"""P9-M2 development scenarios: admissible encounters that are not V4 scenarios.

The 32 V4 scenarios must not be used to tune the stack. This module samples each dynamic family's parameters from a
seeded generator, builds the obstacles with the approved builders of `specs/p9_scenarios.py`, and keeps the first
samples that pass the approved envelope check (E-1..E-9, with the oracle). One seed gives the development set, on
which the stack and an amendment's terms may be tuned; another seed gives the held-out set, which is run once, after
every term is fixed.

A sample must also be an encounter: except in family D4, an obstacle must come within r_o + 1.5 m of the nominal
vehicle (0.2 m/s along y = 0 from the transit start). Two obstacles must also stay 0.5 m apart, surface to surface, and
0.2 m from every box. The static layouts are P8 V5 layouts outside block S and V3.

`--stress` keeps the opposite: encounters that meet E-1..E-6 and E-8 but fail E-9 (or E-7), so that a safe escape does
not always exist. They are outside the envelope and serve only to look for hazards that S2 does not report.

  p9_dev_scenarios.py --seed N --prefix DEV --static-from K --out PATH [--scale K] [--stress] [--pre-a3]
                      [--jobs J]
"""
import argparse
import hashlib
import json
import math
from multiprocessing import Pool
from pathlib import Path
import random
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "specs"))
import p9_envelope as E  # noqa: E402
import p9_oracle as O  # noqa: E402
import p9_scenarios as S  # noqa: E402

QUOTA = {"D1": 6, "D2": 6, "D3": 4, "D3-turn": 4, "D4": 4, "D5-gate": 3, "D5-double": 3}
MAX_DRAWS = 2400


def stop_and_turn(ob_id, radius, x_c, from_left, speed, t_stop, hold, back_speed, turn_deg, y0=10.0):
    """D3: crossing that stops on y = 0, waits, and leaves turned by `turn_deg` (≤ 90°, E-5) toward the vehicle."""
    s = 1.0 if from_left else -1.0
    t_r, d_r = speed / S.A, speed * speed / (2 * S.A)
    cruise = (y0 - 2 * d_r) / speed
    th = math.radians(turn_deg)
    ux, uy, t_b = -math.sin(th), -s * math.cos(th), back_speed / S.A
    if t_stop - 2 * t_r - cruise < 0:
        raise ValueError(ob_id + " starts too late")
    legs = E.chain(((x_c, s * y0), (0.0, 0.0)), [
        ((0.0, 0.0), t_stop - 2 * t_r - cruise), ((0.0, -s * S.A), t_r), ((0.0, 0.0), cruise), ((0.0, s * S.A), t_r),
        ((0.0, 0.0), hold), ((S.A * ux, S.A * uy), t_b), ((0.0, 0.0), 1.0)])
    return {"id": ob_id, "radius": radius, "height": E.C["height"], "legs": legs, "rear_approach": False}


def sample(family, rng):
    """(obstacles, boxes, parameters) for one random draw."""
    r = lambda: rng.choice((0.2, 0.4))  # noqa: E731
    u = lambda lo, hi, step: round(lo + step * rng.randrange(int(round((hi - lo) / step)) + 1), 4)  # noqa: E731
    left = rng.random() < 0.5
    if family == "D1":
        p = {"radius": r(), "x_c": u(2.5, 4.6, 0.1), "left": left, "speed": u(0.15, 0.4, 0.05), "dt": u(-8, 8, 1.0)}
        return [S.crossing("o1", p["radius"], p["x_c"], left, p["speed"], S.nominal_time_at(p["x_c"]) + p["dt"])], [], p
    if family == "D2":
        p = {"radius": r(), "x_p": u(2.0, 4.0, 0.1), "left": left, "speed": u(0.15, 0.4, 0.05), "dt": u(-4, 8, 1.0),
             "angle_deg": u(45, 70, 5)}
        return [S.oncoming("o1", p["radius"], p["x_p"], left, p["speed"], S.nominal_time_at(p["x_p"]) + p["dt"],
                           angle_deg=p["angle_deg"])], [], p
    if family == "D3":
        if rng.random() < 0.5:
            p = {"kind": "turn_off", "radius": r(), "x0": u(3.3, 4.0, 0.1), "left": left, "cruise": u(0.08, 0.15, 0.01),
                 "exit_speed": u(0.2, 0.35, 0.05), "x_turn": u(4.2, 4.5, 0.1)}
            return [S.turn_off("o1", p["radius"], p["x0"], left, p["cruise"], p["exit_speed"], p["x_turn"])], [], p
        p = {"kind": "stop_and_go", "radius": r(), "x_c": u(3.0, 4.5, 0.1), "left": left, "speed": u(0.2, 0.4, 0.05),
             "dt": u(-8, 4, 1.0), "hold": u(8, 18, 1.0)}
        return [S.stop_and_go("o1", p["radius"], p["x_c"], left, p["speed"], S.nominal_time_at(p["x_c"]) + p["dt"],
                              hold=p["hold"])], [], p
    if family == "D3-turn":
        p = {"kind": "stop_and_turn", "radius": r(), "x_c": u(3.0, 4.5, 0.1), "left": left, "speed": u(0.2, 0.4, 0.05),
             "dt": u(-8, 4, 1.0), "hold": u(4, 14, 1.0), "back_speed": u(0.15, 0.4, 0.05), "turn_deg": u(30, 90, 15)}
        return [stop_and_turn("o1", p["radius"], p["x_c"], left, p["speed"], S.nominal_time_at(p["x_c"]) + p["dt"], p["hold"],
                              p["back_speed"], p["turn_deg"])], [], p
    if family == "D4":
        p = {"radius": r(), "left": left, "speed": u(0.25, 0.4, 0.05), "x_pass": u(2.5, 6.0, 0.5), "dt": u(-2, 3, 0.5),
             "slope": u(0.16, 0.22, 0.02)}
        return [S.overtaking("o1", p["radius"], left, p["speed"], p["x_pass"], S.nominal_time_at(p["x_pass"]) + p["dt"],
                             slope=p["slope"])], [], p
    if family == "D5-gate":
        p = {"kind": "gate", "radius": r(), "gate_x": u(1.2, 1.8, 0.1), "x_c": u(3.8, 4.6, 0.1), "left": left,
             "speed": u(0.2, 0.4, 0.05), "dt": u(-5, 5, 1.0)}
        boxes = [S.box("p9_box_0", (p["gate_x"], 2.4), (0.4, 2.0)), S.box("p9_box_1", (p["gate_x"], -2.4), (0.4, 2.0))]
        return [S.crossing("o1", p["radius"], p["x_c"], left, p["speed"], S.nominal_time_at(p["x_c"]) + p["dt"])], boxes, p
    p = {"kind": "double", "r1": r(), "r2": r(), "left": left, "x_p": u(3.0, 4.2, 0.1), "x_c": u(1.5, 4.5, 0.1),
         "v1": u(0.2, 0.4, 0.05), "v2": u(0.2, 0.4, 0.05), "dt1": u(0, 10, 1.0), "dt2": u(0, 10, 1.0),
         "angle_deg": u(50, 70, 5)}
    return [S.oncoming("o1", p["r1"], p["x_p"], left, p["v1"], S.nominal_time_at(p["x_p"]) + p["dt1"], angle_deg=p["angle_deg"]),
            S.crossing("o2", p["r2"], p["x_c"], not left, p["v2"], S.nominal_time_at(p["x_c"]) + p["dt2"])], [], p


def is_encounter(obstacles):
    t = np.arange(S.T_TS, S.T_TS + 40.0, 0.1)
    veh = np.stack([E.C["v_v"] * (t - S.T_TS), np.zeros_like(t)], axis=1)
    return all(np.hypot(*(E.state(ob, t)[0] - veh).T).min() - ob["radius"] <= 1.5 for ob in obstacles)


def solid(obstacles, boxes):
    """No obstacle passes through another one or through a box."""
    t = np.arange(0.0, S.T_TS + E.C["deadline"], 0.1)
    p = [E.state(ob, t)[0] for ob in obstacles]
    return all(np.hypot(*(p[i] - p[j]).T).min() >= obstacles[i]["radius"] + obstacles[j]["radius"] + 0.5
               for i in range(len(p)) for j in range(i)) and \
        all(E.box_distance(q[:, 0], q[:, 1], b).min() >= ob["radius"] + 0.2 for ob, q in zip(obstacles, p) for b in boxes)


def draw(args):
    family, seed, k, stress, a3 = args
    rng = random.Random("%d/%s/%d" % (seed, family, k))
    try:
        obstacles, boxes, p = sample(family, rng)
    except ValueError:
        return family, k, None
    if not solid(obstacles, boxes) or (family != "D4" and not is_encounter(obstacles)):
        return family, k, None
    s = S.scenario("x", family[:2], obstacles, boxes=boxes, kind="dev", note=json.dumps(p, sort_keys=True))
    oracle = O.plan(s)
    if not oracle.get("reached"):
        return family, k, None
    checks = E.check(s, oracle)
    failed = {name for name, v in checks.items() if not v["passed"]}
    if family == "D3-turn":  # outside the envelope since A2-5, kept to look for hazards
        failed -= {"E-5"}
    if (not failed or failed - {"E-7", "E-9"}) if stress else failed:
        return family, k, None
    if a3 and not stress and not O.margin_check(s)["passed"]:
        return family, k, None
    s["oracle"] = {"transit_s": oracle["transit_s"], "length_m": oracle["length_m"]}
    return family, k, s


def build(seed, prefix, static_from, jobs, scale=1, stress=False, a3=True):
    out, stats = [], {}
    with Pool(jobs) as pool:
        for family, quota in ((f, q * scale) for f, q in QUOTA.items()):
            kept, k = [], 0
            while len(kept) < quota and k < MAX_DRAWS:  # batches in index order: the result does not depend on `jobs`
                batch = pool.map(draw, [(family, seed, i, stress, a3) for i in range(k, k + 48)], chunksize=1)
                kept += [s for _, _, s in batch if s is not None]
                k += 48
            stats[family] = {"drawn": k, "kept": min(len(kept), quota)}
            for n, s in enumerate(kept[:quota]):
                s["id"] = "%s-%s-%d" % (prefix, family, n + 1)
                out.append(s)
    layouts = json.loads(S.P8_LAYOUTS.read_text())["stages"]["V5"]["layouts"][static_from:static_from + (0 if stress else 2)]
    for n, lay in enumerate(layouts):
        s = S.scenario("%s-S-%d" % (prefix, n + 1), "S", [], kind="dev", note="P8 V5 layout %s" % lay["id"],
                       boxes=[S.box(b["name"], b["center"], b["size"]) for b in lay["boxes"]])
        oracle = O.plan(s)
        s["oracle"] = {"transit_s": oracle["transit_s"], "length_m": oracle["length_m"]}
        out.append(s)
    for s in out:
        s["sha256"] = hashlib.sha256(json.dumps({k: v for k, v in s.items() if k != "sha256"}, sort_keys=True,
                                                separators=(",", ":")).encode()).hexdigest()
    return {"contract": "p9-m2-dev-scenarios-v1", "seed": seed, "stress": stress, "prefix": prefix, "stats": stats, "scenarios": out}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--prefix", required=True)
    parser.add_argument("--static-from", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--scale", type=int, default=1, help="multiplies every family's quota")
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--pre-a3", action="store_true", help="without the A3-1 margin: reproduces the sets of 2026-12-05 and before")
    parser.add_argument("--jobs", type=int, default=20)
    args = parser.parse_args(argv)
    res = build(args.seed, args.prefix, args.static_from, args.jobs, args.scale, args.stress, not args.pre_a3)
    args.out.write_text(json.dumps(res, indent=1, sort_keys=True) + "\n")
    print(json.dumps({"stats": res["stats"], "count": len(res["scenarios"])}))
    for s in res["scenarios"]:
        print(s["id"], s["note"][:150], "T*=%.1f" % s["oracle"]["transit_s"])


if __name__ == "__main__":
    raise SystemExit(main())
