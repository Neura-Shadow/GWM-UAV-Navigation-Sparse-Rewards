"""P9-M1 scenario definitions (contract `p9-dynamic-fusion-v1` §6 matrix, amendments A1 to A3).

A pure function of this file, the P8 layouts file (read-only, for block S) and the envelope constants: the same inputs
always give the same scenarios. Every dynamic obstacle starts at rest, accelerates at the E-3 limit outside Z_c
(except family D3, which tests acceleration inside it), and keeps constant velocity inside Z_c.

**Timing.** The transit starts at T_TS = 75.0 s simulation time. The 60 accepted P8 flights' first translation came
at 73.4–76.2 s, after takeoff and the 360° scan. The vehicle's nominal schedule is x(t) = 0.2 (t − T_TS) along y = 0,
which places each encounter. The stack is never given any of this (B4).

**Specs interpretations** (stated for the operator's approval with the specs):
* I-2, D2 "head-on" is oblique. A head-on path along y = 0 would pass through the protected goal zone (E-6), and
  turning inside Z_c is not allowed (E-4). D2 obstacles therefore approach from the front sector at 50° to the
  vehicle's heading, crossing y = 0 at x = 3.0 m: the goal stays 3.83 m from the path, against the 3.4 m needed. A
  vehicle that holds near the crossing point stays in the path, so HOLD is unsafe.
* I-3: D4 overtaking paths diverge by 0.16 m per metre, from y = ±2.0 m at x = −2 m to ±3.6 m at the goal's x, so
  that they keep the goal zone free (E-6) and the 2.0 m offset (E-8).
"""
import json
import math
from pathlib import Path

import p9_envelope as E

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
P8_LAYOUTS = REPO / "simulation/px4_gazebo_p8/configs/p8_layouts.json"
T_TS = 75.0
A = E.C["a_max"]


def nominal_time_at(x):
    return T_TS + x / E.C["v_v"]


def straight(ob_id, radius, start, direction, speed, through, t_through, rear=False):
    """At rest at `start` until it accelerates at a_max along `direction`, then constant `speed`; its centre passes
    `through` at `t_through`."""
    ux, uy = direction
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    dist = math.hypot(through[0] - start[0], through[1] - start[1])
    t_r, d_r = speed / A, speed * speed / (2 * A)
    t_go = t_through - t_r - (dist - d_r) / speed
    if t_go < 0:
        raise ValueError("%s starts too late" % ob_id)
    legs = E.chain((start, (0.0, 0.0)), [((0.0, 0.0), t_go), ((A * ux, A * uy), t_r), ((0.0, 0.0), 1.0)])
    return {"id": ob_id, "radius": radius, "height": E.C["height"], "legs": legs, "rear_approach": rear}


def crossing(ob_id, radius, x_c, from_left, speed, t_c, y0=10.0):
    s = 1.0 if from_left else -1.0
    return straight(ob_id, radius, (x_c, s * y0), (0.0, -s), speed, (x_c, 0.0), t_c)


def oncoming(ob_id, radius, x_p, from_left, speed, t_p, angle_deg=50.0, d0=7.0):
    s = 1.0 if from_left else -1.0
    th = math.radians(angle_deg)
    start = (x_p + d0 * math.cos(th), s * d0 * math.sin(th))
    return straight(ob_id, radius, start, (-math.cos(th), -s * math.sin(th)), speed, (x_p, 0.0), t_p)


def overtaking(ob_id, radius, left, speed, x_pass, t_pass, slope=0.16):
    s = 1.0 if left else -1.0
    start_x = -6.0
    y_at = lambda x: s * (2.0 + slope * (x + 2.0))  # noqa: E731
    return straight(ob_id, radius, (start_x, y_at(start_x)), (1.0, s * slope), speed, (x_pass, y_at(x_pass)), t_pass,
                    rear=True)


def turn_off(ob_id, radius, x0, left, cruise=0.1, exit_speed=0.3, x_turn=4.2):
    """D3: at rest ahead at (x0, 0); from T_TS it moves +x at `cruise`, then turns off the corridor to ±y."""
    s = 1.0 if left else -1.0
    t_r = cruise / A
    d_cruise = (x_turn - x0) - cruise * cruise / (2 * A)
    dvx, dvy = -cruise, s * exit_speed
    t_turn = math.hypot(dvx, dvy) / A
    legs = E.chain(((x0, 0.0), (0.0, 0.0)), [
        ((0.0, 0.0), T_TS), ((A, 0.0), t_r), ((0.0, 0.0), d_cruise / cruise),
        ((dvx / t_turn, dvy / t_turn), t_turn), ((0.0, 0.0), 1.0)])
    return {"id": ob_id, "radius": radius, "height": E.C["height"], "legs": legs, "rear_approach": False}


def stop_and_go(ob_id, radius, x_c, from_left, speed, t_stop, hold=15.0, y0=10.0):
    """D3: crossing that decelerates to rest on y = 0, waits `hold` s, and resumes in the same direction."""
    s = 1.0 if from_left else -1.0
    t_r, d_r = speed / A, speed * speed / (2 * A)
    cruise = (y0 - 2 * d_r) / speed  # rest at y0 -> rest at 0
    t_go = t_stop - 2 * t_r - cruise
    if t_go < 0:
        raise ValueError(ob_id + " starts too late")
    legs = E.chain(((x_c, s * y0), (0.0, 0.0)), [
        ((0.0, 0.0), t_go), ((0.0, -s * A), t_r), ((0.0, 0.0), cruise), ((0.0, s * A), t_r),
        ((0.0, 0.0), hold), ((0.0, -s * A), t_r), ((0.0, 0.0), 1.0)])
    return {"id": ob_id, "radius": radius, "height": E.C["height"], "legs": legs, "rear_approach": False}


def box(name, center, size):
    return {"name": name, "center": [float(center[0]), float(center[1])], "size": [float(size[0]), float(size[1])]}


def scenario(sid, family, obstacles, boxes=(), kind="v4", note="", requirements=()):
    return {"id": sid, "family": family, "kind": kind, "transit_start_s": T_TS, "obstacles": list(obstacles),
            "boxes": list(boxes), "requirements": list(requirements), "note": note,
            "mission": {"start": list(E.C["start"]), "goal": list(E.C["goal"]), "height_m": 2.0}}


def v4():
    out = []
    # D1 crossing: side x speed x phase; r_o alternates 0.2 / 0.4
    k = 0
    for from_left in (True, False):
        for speed in (0.2, 0.4):
            for phase, dt in (("early", -6.0), ("late", 6.0)):
                r = (0.2, 0.4)[k % 2]
                t_c = nominal_time_at(4.0) + dt
                out.append(scenario("D1-%d" % (k + 1), "D1", [crossing("o1", r, 4.0, from_left, speed, t_c)],
                                    note="crossing from %s at %.1f m/s, %s (centre on y = 0 at %.1f s)" % (
                                        "left" if from_left else "right", speed, phase, t_c),
                                    requirements=["side approach", "speed", "wait-or-go timing"]))
                k += 1
    # D2 oncoming (I-2): speed x {from left, from right, from left with the back-left escape narrowed}, crossing y = 0
    # at x = 3.0 m: 60 deg at 0.2 m/s on the nominal schedule, 50 deg at 0.4 m/s and 2 s later. All three variants are
    # admissible for each
    k = 0
    for speed, angle, dt in ((0.2, 60.0, 0.0), (0.4, 50.0, 2.0)):
        for variant in ("left", "right", "left_narrowed"):
            boxes = [box("p9_box_0", (1.2, 1.9), (0.4, 0.4))] if variant == "left_narrowed" else []
            t_p = nominal_time_at(3.0) + dt
            out.append(scenario("D2-%d" % (k + 1), "D2",
                                [oncoming("o1", 0.2, 3.0, variant != "right", speed, t_p, angle_deg=angle)],
                                boxes=boxes, note="oncoming at %.0f deg from the %s at %.1f m/s, crossing y = 0 at 3.0 m at %.1f s%s" % (
                                    angle, "right" if variant == "right" else "left", speed, t_p,
                                    "; a pillar narrows the back-left escape" if variant == "left_narrowed" else ""),
                                requirements=["HOLD unsafe", "sidestep or retreat", "escape space"]))
            k += 1
    # D3 following / stop-and-go
    out.append(scenario("D3-1", "D3", [turn_off("o1", 0.4, 3.5, True)],
                        note="slower obstacle ahead at 0.1 m/s that turns off to the left at x = 4.2 m",
                        requirements=["acceleration inside Z_c", "following"]))
    out.append(scenario("D3-2", "D3", [turn_off("o1", 0.2, 3.5, False)],
                        note="slower obstacle ahead at 0.1 m/s that turns off to the right at x = 4.2 m",
                        requirements=["acceleration inside Z_c", "following"]))
    out.append(scenario("D3-3", "D3", [stop_and_go("o1", 0.4, 3.5, True, 0.3, nominal_time_at(3.5) - 4.0)],
                        note="crossing from the left at 0.3 m/s that stops on y = 0 at x = 3.5 m for 15 s and resumes",
                        requirements=["stop-and-go", "reachable-set prediction"]))
    out.append(scenario("D3-4", "D3", [stop_and_go("o1", 0.2, 4.5, False, 0.3, nominal_time_at(4.5) - 4.0)],
                        note="crossing from the right at 0.3 m/s that stops on y = 0 at x = 4.5 m for 15 s and resumes",
                        requirements=["stop-and-go", "reachable-set prediction"]))
    # D4 overtaking (I-3): rear-left / rear-right x 0.3 / 0.4
    k = 0
    for left in (True, False):
        for speed, x_pass, t_pass in ((0.4, 3.0, nominal_time_at(3.0) + 1.0), (0.3, 5.5, nominal_time_at(5.5) + 0.5)):
            out.append(scenario("D4-%d" % (k + 1), "D4", [overtaking("o1", (0.4, 0.2)[k % 2], left, speed, x_pass, t_pass)],
                                note="overtaking from the rear-%s at %.1f m/s, abreast of the nominal vehicle at x = %.1f m" % (
                                    "left" if left else "right", speed, x_pass),
                                requirements=["blind-zone emergence", "rear approach"]))
            k += 1
    # D5 mixed
    gate = [box("p9_box_0", (1.5, 2.4), (0.4, 2.0)), box("p9_box_1", (1.5, -2.4), (0.4, 2.0))]
    out.append(scenario("D5-1", "D5", [crossing("o1", 0.4, 4.5, True, 0.4, nominal_time_at(4.5) - 2.5)], boxes=gate,
                        note="0.8 m free gate at x = 1.5 m, then a crossing from the left at 0.4 m/s at x = 4.5 m",
                        requirements=["static and dynamic interaction", "narrow passage"]))
    out.append(scenario("D5-2", "D5", [crossing("o1", 0.2, 4.5, False, 0.2, nominal_time_at(4.5) - 2.5)], boxes=gate,
                        note="0.8 m free gate at x = 1.5 m, then a crossing from the right at 0.2 m/s at x = 4.5 m",
                        requirements=["static and dynamic interaction", "narrow passage"]))
    # two at once: of the admissible candidates of a bounded search (oncoming 60/70 deg, x_p in {2.5..4.0}, crossing
    # x_c in {1.5, 4.0, 4.6}, timing offsets), the one where both footprints reach the nominal vehicle position;
    # D5-4 is its mirror image in y. A2-6 moved the crossing from x = 1.5 to 1.6 m: at 1.5 m a vehicle held at the start
    # kept only 0.10 m beyond r_o + r_infl, less than any error term of S2. A3-2 made the crossing obstacle 0.2 m, because
    # localisation drift still used up the 0.20 m that were left
    for sid, left in (("D5-3", False), ("D5-4", True)):
        out.append(scenario(sid, "D5", [oncoming("o1", 0.2, 4.0, left, 0.3, nominal_time_at(4.0) + 8.0, angle_deg=60.0),
                                        crossing("o2", 0.2, 1.6, not left, 0.3, nominal_time_at(1.6) + 8.0)],
                            note="two obstacles: an oncoming one at 60 deg from the %s crossing y = 0 at x = 4.0 m, and a "
                                 "crossing from the %s at x = 1.6 m, both 8 s after the nominal vehicle" % (
                                     "left" if left else "right", "right" if left else "left"),
                            requirements=["multiple tracks", "HOLD unsafe"]))
    # S static regression: the first 6 P8 V5 layouts, in slot order
    layouts = json.loads(P8_LAYOUTS.read_text())["stages"]["V5"]["layouts"][:6]
    for k, lay in enumerate(layouts):
        out.append(scenario("S-%d" % (k + 1), "S", [], boxes=[box(b["name"], b["center"], b["size"]) for b in lay["boxes"]],
                            note="P8 V5 layout %s (P7-E slot %d, family %s, world %s)" % (
                                lay["id"], lay["p7e_slot"], lay["family"], lay["world_sha256"][:12]),
                            requirements=["static regression"]))
    return out


def v3():
    """The development dry run (contract §6 V3, 2 flights): scenarios outside the V4 set, so that no V4 scenario is
    flown before its block."""
    lay = json.loads(P8_LAYOUTS.read_text())["stages"]["V5"]["layouts"][6]
    return [
        scenario("V3-1", "D1", [crossing("o1", 0.2, 3.0, False, 0.3, nominal_time_at(3.0) - 4.0)], kind="v3",
                 note="development: crossing from the right at 0.3 m/s at x = 3.0 m", requirements=["dry run"]),
        scenario("V3-2", "S", [], boxes=[box(b["name"], b["center"], b["size"]) for b in lay["boxes"]], kind="v3",
                 note="development: P8 V5 layout %s (P7-E slot %d), outside block S" % (lay["id"], lay["p7e_slot"]),
                 requirements=["dry run"]),
    ]


def v2():
    """Passive-hover worlds (contract §6 V2): every footprint stays >= R + 1.0 m from the hover point (the start)."""
    return [
        scenario("V2-D1", "D1", [crossing("o1", 0.4, 5.0, True, 0.4, 100.0)], kind="v2",
                 note="crossing from the left at 0.4 m/s at x = 5.0 m (inside the depth view)"),
        scenario("V2-D2", "D2", [oncoming("o1", 0.2, 5.0, True, 0.3, 105.0)], kind="v2",
                 note="oncoming at 50 deg from the left at 0.3 m/s, crossing y = 0 at x = 5.0 m"),
        scenario("V2-D3", "D3", [stop_and_go("o1", 0.4, 5.0, False, 0.3, 100.0)], kind="v2",
                 note="crossing from the right at 0.3 m/s that stops on y = 0 at x = 5.0 m for 15 s"),
        scenario("V2-D4", "D4", [straight("o1", 0.4, (-8.0, 3.8), (1.0, 0.0), 0.4, (0.0, 3.8), 100.0, rear=True)],
                 kind="v2", note="overtaking from the rear-left at 0.4 m/s along y = 3.8 m"),
        scenario("V2-D5", "D5", [crossing("o1", 0.4, 6.0, True, 0.4, 95.0), crossing("o2", 0.2, 4.5, False, 0.3, 110.0)],
                 kind="v2", note="two crossings, from the left at x = 6.0 m and from the right at x = 4.5 m"),
    ]
