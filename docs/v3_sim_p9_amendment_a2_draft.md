# v3-SIM P9 contract amendment A2

**Status: ADOPTED by the operator (2026-12-04, "Adopt all six"), as drafted.** The contract carries the text.
* The specs changed by A2-6 are regenerated and approved by hash (`0c555c8d…`, 2026-12-04).
* Sections 1 to 6 are the draft as decided. "The contract" in them means the text before A2.
* Nothing ran in a simulator. All closed-loop evidence is the kinematic V1 study.
* No acceptance limit (H1–H11, N1–N5), envelope value (E-1..E-13) or bound parameter changes.

## 1. The problem

With S2 and S3 as written, the stack raises `no_safe_action` in most dynamic flights, and FC-6 then stops the batch.
* **The events are false alarms.** On ordinary scenarios (development, held-out and V4), all 5,479 such decisions came
  while holding in place was safe for the next 18 s by truth.
* **The cause:** S2 lets uncertainty grow over the full 18 s as if the stack never looked again. One footprint then
  becomes wider than the 4 m usable band. The admissibility check E-9 has no such growth.
* **S4's last resort makes a real threat worse.** When no action passes S2, S4 orders a hold, and the vehicle waits to
  be hit (§4).

## 2. Proposed text

| Item | Clause | Now | Proposed |
|---|---|---|---|
| **A2-1** | S2, growth | `e_v`·t and the reachable set grow over the whole horizon | Both grow for the time since the track was last observed, plus at most **4.0 s for an action that moves** (t_react + t_brake) or **1.5 s for one that holds** (t_react). The constant-velocity check still covers all of T_h = 18 s. |
| **A2-2** | S2, holding | `e_p` is always added | `e_p` is not added for a holding action once the target has been still for t_brake = 2.5 s |
| **A2-3** | S3 | a track lost in a blind zone is kept for T_h as a reachable set | It is kept for T_h on its last line of motion, ahead of where it was last seen, at any speed from 0 to 0.40 m/s, with the growth of A2-1. A track **hidden behind a nearer object** is treated the same way. |
| **A2-4** | S4, last resort | records `no_safe_action` and holds | Records `no_safe_action` and takes the S1-valid action with the **largest S2 margin**, holding included. It stays a safety event: the flight is safety-unverified and the batch stops (FC-6 unchanged). |
| **A2-5** | E-5 (scope) | no reversal inside Z_c | Adds: after an obstacle changes its velocity inside Z_c, it has no velocity component toward the start (−x). All 39 scenarios already comply. |
| **A2-6** | specs, D5-3 and D5-4 | the second obstacle crosses at x = 1.5 m | It crosses at **x = 1.6 m**. This needs new specs, approved by hash. |

H10 re-checks the amended text.

## 3. Derivations

* **A2-1.** After t_react (plus t_brake when moving), the stack acts on newer observations. It can then correct at
  0.2 m/s, faster than the velocity error (0.10 m/s) can grow, so the error never exceeds its value at that time.
* **A2-2.** `r_infl` contains 0.30 m for the tracking error of a vehicle **in transit** (P4 plan §4). A settled vehicle
  stays much closer to its target: **at most 0.123 m** in 20,423 samples from 33 of the 60 accepted P8 flights
  (`v1/p9_hold_error.py`). With 0.15 m allowed, the difference covers `e_p`.
* **A2-3.** E-4 and E-5 allow constant velocity, or stopping and resuming, without reversal. They do not allow an unseen
  obstacle to turn anywhere, which is what the reachable set assumed.
* **A2-4.** The operator's rule: "HOLD must not automatically be considered safe in dynamic environments".
* **A2-6.** In D5-3 and D5-4, a vehicle held at the start keeps only 0.10 m more than `r_o` + `r_infl` while the second
  obstacle passes. The fence leaves no room to back off. Any S2 that adds more than 0.10 m of error fails there, and
  the contract's adds at least 0.15 m. At x = 1.6 m the vehicle keeps 0.20 m, and the scenarios still pass E-1..E-9.
  This change was found after the V4 run below.

**Worst-case clearance when every error is at its limit at once** (body 0.39, obstacle position 0.15, radius 0.10):

| | Margin kept | Tracking error | Clearance left |
|---|---:|---:|---:|
| contract S2, any action | 1.15 m | 0.30 m | **0.21 m** |
| A2, an action that moves | 1.15 m | 0.30 m | **0.21 m** |
| A2, a settled hold | 1.00 m | 0.15 m | **0.21 m** |

Velocity error is covered separately, by the `e_v` term. A2 does not lower this budget.

## 4. Evidence

**Method.** The terms were tuned only on 32 sampled development scenarios. They and the code were then frozen, and the
held-out, V4 and no-escape sets ran once each. The V4 set is a regression check only, because earlier tracker tuning had
used it.

**Ordinary scenarios:**

| | Held-out, contract | Held-out, A2 | V4, contract | V4, A2 |
|---|---:|---:|---:|---:|
| goals reached | 53 / 53 | 53 / 53 | 31 / 32 | 32 / 32 |
| flights with `no_safe_action` | **37** | **0** | **18** | **2** (D5-3, D5-4) |
| flights below the 0.20 m limit | 0 | 0 | 0 | 0 |
| minimum clearance, moving / static | 0.90 / 0.62 m | 0.79 / 0.62 m | 0.71 / 0.57 m | 0.71 / 0.57 m |
| T*/T median (minimum); limits 0.60 (0.35) | 0.89 (0.64) | 0.87 (0.62) | 0.92 (0.67) | 0.91 (0.67) |

With A2-6, D5-3 and D5-4 also finish without an event. (Later finding: only with exact vehicle positions. See
[amendment A3](v3_sim_p9_amendment_a3_draft.md).)

**Each term is needed.** Removing one from A2, on the development set (28 ordinary and 4 turning scenarios):

| Removed | Effect |
|---|---|
| A2-1, the growth limits | 17 of 28 flights have events again |
| A2-1, the shorter limit for holding (4.0 s instead of 1.5 s) | 3 of 28 flights have events |
| A2-2 | 2 of 28 flights have events |
| A2-3 | 3 of 28 flights have events |
| A2-4 | all 4 turning flights fall below 0.20 m (minimum 0.08 m) |

**Scenarios with no guaranteed escape** (12, outside the envelope, A2 only): 12 of 12 reached the goal, the minimum
clearance was 0.76 m, and 1 flight raised an event. In 4 more with a turning obstacle (§5), all reached the goal with an
event, and the minimum clearance was 0.46 m.

## 5. What A2 does not protect against

**An obstacle that stops in the corridor and then drives at the vehicle.** E-1..E-9 allow it today: E-5 forbids only a
reversal, not a 90° turn. The vehicle, at 0.2 m/s, cannot always get out of the way:

| 8 held-out turning scenarios | Contract | A2 |
|---|---:|---:|
| flights below the 0.20 m limit | **1** (0.10 m) | **1** (0.10 m) |
| flights with a safety event | 8 | 5 |

The contract's S2 does not protect against it either. A2-5 therefore puts this behaviour outside the envelope, and the
report would list it under "not claimed". The alternative is to keep it in the envelope and raise the vehicle speed (D6).

**Limits of the evidence:**
* The closed loop is kinematic, with exact vehicle pose, a 10 Hz tracker and ideal lidar noise. V2 measures the real
  tracking error against truth before any V4 flight.
* **F-M2-7, open:** the tracker confirms a new moving obstacle within 1.16 s (p95), against 1.0 s in E-10. Slow starts
  take up to 4.0 s. It must be fixed within M2. A2 does not change E-10.

## 6. Decision

| Choice | Consequence |
|---|---|
| **Adopt A2-1 to A2-6 (recommended)** | The contract text changes as in §2. I prepare the new specs for approval by hash, then continue M2. |
| Adopt A2-1 to A2-5 only | D5-3 and D5-4 stay as they are. In the V1 study each raises an event, and each V4 block contains one of them, so both blocks would be expected to stop. |
| Adopt without A2-5 | Driving at the vehicle stays in the envelope, although neither text protects against it. |
| Reject A2 | S2 as written stays. In the V1 study, 18 of the 32 V4 flights raise an event, so V4 cannot be expected to complete. |

**Records:**
* `docs/evidence/v3_sim_p9_a2_study.json`: every run above, per flight, with source and scenario hashes;
* `docs/evidence/v3_sim_p9_a2_hold_error.json`: the A2-2 measurement;
* `docs/evidence/v3_sim_p9_m2_tracking_accuracy.json`: the E-10 measurement.

**Reproduce:** `v1/p9_dev_scenarios.py` (seeds 9021 development, 7731 held-out, 7732 stress), then
`v1/p9_closed_loop.py`. `--pre-a2` gives the text before A2.
