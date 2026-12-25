# v3-SIM P9-M1: the specifications (contract `p9-dynamic-fusion-v1` §13 item 2, amendments A1 to A3)

**Status: APPROVED BY HASH (operator, 2026-12-05, "Approve the specs"), as regenerated under amendment A3.**
* The specs bundle is `simulation/px4_gazebo_p9/configs/p9_specs.json`, canonical SHA-256
  **`83037c29a4c2e142c7da983536d531598cbf29efc48802cc110ebd2839e8e6e1`**.
* It replaces `0c555c8d…`, approved on 2026-12-04, and before it `3a166c5c…`, approved on 2026-11-29 with
  interpretations I-1 to I-4.

**What changes from `0c555c8d…` (A3):**

| Item | Change |
|---|---|
| D5-3 and D5-4 | the second obstacle has a radius of 0.2 m instead of 0.4 m. The other 37 scenarios are identical. |
| Envelope check | new: the oracle also reaches the goal when every obstacle radius is 0.30 m larger. All 34 scenarios to be flown pass. |
| Schedule | each block keeps its 16 flights, in a new seeded order |
| Stack parameters, report plan, bound records | unchanged |

**What `0c555c8d…` had changed from `3a166c5c…` (A2):**

| Item | Change |
|---|---|
| D5-3 and D5-4 (A2-6) | the second obstacle crosses at x = 1.6 m instead of 1.5 m. The other 37 scenarios are identical, byte for byte. |
| Envelope check (A2-5) | E-5 also refuses motion toward the start after a velocity change inside Z_c. Every scenario passes. |
| Stack parameters (A2-1 to A2-4) | five new contract values; no existing value changed |
| Schedule | each block keeps its 16 flights. The order is new, because it is seeded by the scenario and parameter hashes. |
| New bound record | `v3_sim_p9_a2_hold_error.json`, the measurement behind A2-2 |
| I-2 | the text is corrected (below); its scenarios are unchanged |
| Report plan | only the reference to the amendments |

* `p9_specs.py check` regenerates every file byte-identically.
* The work stopped once, at the E-11 braking measurement; amendment A1 resolved it (contract §13 item 2).
* Approving the specs authorizes nothing to run. M2 (code and V1, offline) is already authorized.

## 1. What is approved by hash

| File | SHA-256 | Content |
|---|---|---|
| `configs/p9_scenarios.json` | `3790b899…` | 32 V4 scenarios, 2 V3 dry-run scenarios, 5 V2 worlds, each with its own canonical hash; the envelope constants |
| `configs/p9_schedule.json` | `62f1fba7…` | the 2 V4 blocks of 16, the V2 and V3 lists, the reference flights, the replacement rule |
| `docs/evidence/v3_sim_p9_m1_admissibility.json` | `1db9888f…` | E-1..E-9 for every scenario, with the oracle's T*, L* and path |
| `configs/p9_stack_params.json` | `9ce88ae7…` | the contract-derived parameters (frozen), and the initial implementation values (frozen at M3) |
| `configs/p9_report_plan.json` | `f6ff5811…` | H1–H11, N1–N5, R-P9-1..9, the outcome labels and the statement |
| `docs/evidence/v3_sim_p9_m1_braking_a1.json` | `e17e33ee…` | E-11 under A1 (met), next to the original record `a8f58cb5…` (not met) |
| `docs/evidence/v3_sim_p9_a2_hold_error.json` | `d1e902ed…` | the hold-position error behind A2-2 (max 0.123 m) |
| generator code | bound | `specs/p9_envelope.py`, `p9_oracle.py`, `p9_scenarios.py`, `p9_specs.py`, `p9_braking.py`, and the read-only P8 layouts file |

## 2. Specs interpretations (for approval with the specs)

| ID | Contract item | Interpretation | Why |
|---|---|---|---|
| I-1 | E-7 passability | Blocked periods of a cell separated by less than 24 s are merged. Every merged period lasts at most 60 − 24 = 36 s. | Read literally ("a 24 s free run in every 60 s window"), any block longer than 12 s would fail. That contradicts the contract's own D3 (a 15 s stop in the corridor) and its 0.2 m/s crossings (a 14 s block). I-1 keeps the stated purpose: a corridor crossing (24 s) is always possible within 60 s. |
| I-2 | D2 "head-on" | Oncoming paths are oblique: 60° at 0.2 m/s and 50° at 0.4 m/s, crossing y = 0 at x = 3.0 m. All three variants are admissible at each. The first version called the angle "the shallowest from 50° in 5° steps". That was too strong: at 0.2 m/s, 50° was tried only with a 2 s timing offset. | A head-on path along y = 0 would cross the protected goal zone (E-6), and turning inside Z_c is not allowed (E-4). A vehicle holding near the crossing point stays in the path, so HOLD is still unsafe. |
| I-3 | D4 overtaking | The paths diverge by 0.16 m per metre: \|y\| = 2.0 m at x = −2 m, 3.6 m at the goal's x | The goal zone stays free (E-6) and the 2.0 m offset holds (E-8). |
| I-4 | E-9 escape | The reach is the octile geodesic (8-connected, 0.1 m cells) through cells free at t | The octile length is never shorter than the Euclidean one, so the check is at least as strict as the contract's. |

Design notes that follow the rules:
* the D5 gate is at x = 1.5 m, because a gate at 2.5 m left a trapped pocket before the crossing (E-9 failed);
* the D5 two-obstacle pair was chosen from a bounded search as the admissible pair whose footprints both reach the
  nominal vehicle position;
* V3 uses two scenarios outside V4 (a crossing at x = 3.0 m, and P8 V5 layout 11), so that no V4 scenario is flown
  early.

## 3. Scenarios (all 39 admissible)

The transit starts at 75.0 s sim (the P8 flights' first translation came at 73.4–76.2 s). T* and L* are the oracle's
transit time and path length (an empty world gives 40.0 s and 8.00 m). "Unavailable" is E-7's longest merged blocked
period (limit 36 s).

| ID | Block | Scenario | T* (s) | L* (m) | Unavailable (s) |
|---|---|---|---:|---:|---:|
| D1-1 | A | crossing from the left, 0.2 m/s, early (on y = 0 at 89 s) | 41.50 | 8.24 | 11.5 |
| D1-2 | B | from the left, 0.2 m/s, late (101 s) | 43.90 | 8.61 | 13.5 |
| D1-3 | B | from the left, 0.4 m/s, early | 40.90 | 8.14 | 6.0 |
| D1-4 | A | from the left, 0.4 m/s, late | 52.35 | 9.19 | 7.0 |
| D1-5 | B | from the right, 0.2 m/s, early | 41.50 | 8.24 | 11.5 |
| D1-6 | A | from the right, 0.2 m/s, late | 43.90 | 8.61 | 13.5 |
| D1-7 | A | from the right, 0.4 m/s, early | 40.90 | 8.14 | 6.0 |
| D1-8 | B | from the right, 0.4 m/s, late | 52.35 | 9.19 | 7.0 |
| D2-1 | A | oncoming 60° from the left, 0.2 m/s | 43.95 | 8.58 | 12.0 |
| D2-2 | B | oncoming 60° from the right, 0.2 m/s | 43.95 | 8.58 | 12.0 |
| D2-3 | A | oncoming 60° from the left, 0.2 m/s, back-left escape narrowed by a pillar | 45.00 | 8.57 | 12.0 |
| D2-4 | B | oncoming 50° from the left, 0.4 m/s | 44.80 | 8.76 | 6.0 |
| D2-5 | A | oncoming 50° from the right, 0.4 m/s | 44.80 | 8.76 | 6.0 |
| D2-6 | B | oncoming 50° from the left, 0.4 m/s, escape narrowed | 44.90 | 8.77 | 6.0 |
| D3-1 | A | slower obstacle ahead (0.1 m/s) that turns off left at x = 4.2 m | 40.00 | 8.00 | 17.0 |
| D3-2 | B | the same, turning off right | 40.00 | 8.00 | 15.5 |
| D3-3 | B | crossing from the left (0.3 m/s), stops on y = 0 at x = 3.5 m for 15 s, resumes | 44.20 | 8.66 | 25.5 |
| D3-4 | A | crossing from the right, stops at x = 4.5 m for 15 s, resumes | 43.60 | 8.57 | 24.5 |
| D4-1 | A | overtaking from the rear-left, 0.4 m/s, abreast at x = 3.0 m | 40.00 | 8.00 | 7.0 |
| D4-2 | B | rear-left, 0.3 m/s, abreast at x = 5.5 m | 40.00 | 8.00 | 8.0 |
| D4-3 | B | rear-right, 0.4 m/s | 40.00 | 8.00 | 7.0 |
| D4-4 | A | rear-right, 0.3 m/s | 40.00 | 8.00 | 8.0 |
| D5-1 | A | 0.8 m gate at x = 1.5 m, then a crossing from the left, 0.4 m/s, at x = 4.5 m | 44.65 | 8.67 | 7.0 |
| D5-2 | B | the gate, then a crossing from the right, 0.2 m/s | 43.00 | 8.47 | 11.5 |
| D5-3 | A | two obstacles: oncoming 60° from the right (x = 4.0 m) plus a crossing from the left (x = 1.6 m) | 41.50 | 8.24 | 35.0 |
| D5-4 | B | the mirror image | 41.50 | 8.24 | 35.0 |
| S-1..S-6 | A, B, A, B, A, B | P8 V5 layouts of P7-E slots 1, 2, 4, 5, 8, 10 (static) | 40.0–42.7 | 8.00–8.42 | 0 |
| V3-1, V3-2 | V3 | development crossing at x = 3.0 m; P8 V5 layout of slot 11 | 42.40; 40.00 | 8.38; 8.00 | 8.0; 0 |
| V2-D1..D5 | V2 | passive-hover worlds, one per family; every footprint ≥ 2.4 m from the hover point | — | — | — |

* **D4's oracle runs straight (40 s).** The overtaking paths never cut the nominal line. D4 tests perception and
  prediction of an obstacle emerging from the blind sector, not avoidance.
* **D5-3/4 sit 1.0 s below E-7's 36 s limit.**

## 4. Schedule

* **Block A:** S-3, D2-5, D1-7, D1-4, D3-4, D5-1, D3-1, S-1, D5-3, D2-1, S-5, D4-1, D1-1, D2-3, D1-6, D4-4.
* **Block B:** D1-5, S-2, D2-4, D5-2, D5-4, S-4, D3-3, S-6, D3-2, D2-6, D4-2, D1-3, D1-8, D1-2, D2-2, D4-3.
* **Split:** each block holds half of every family (13 dynamic, 3 static), and is balanced in each family's varied
  factors. For D1 that is 2 per side, speed and phase.
* **Order:** seeded by the hash of the scenarios, stack parameters and report plan.
* **Reference flights (FULL_VALIDATION):** D1-1, D2-1, D3-1, D4-1 and D5-1.
* **Replacement:** B6 and FC-9.

## 5. Stack parameters

* **Contract-derived** (frozen now):
  * `r_body` 0.39 and `r_infl` 1.0; 0.2 m/s; the P4 geofence and mission; freshness 0.25 s;
  * the assumed envelope: 0.40 m/s and 0.25 m/s²;
  * prediction: 18 s at 0.1 s, `e_p` 0.15 m, `e_v` 0.10 m/s, the reachable set for tracks at rest or changed in the
    last 2 s;
  * A2: uncertainty grows for 4.0 s (moving) or 1.5 s (holding); a hold settles in 2.5 s; a lost track stays on its
    line; the last resort is the action with the largest margin;
  * the E-10 tracking requirement; the blind zones (lidar ±134.5°, depth ±36.5°), with lost tracks kept 18 s;
  * the lidar as D3 decided.
* **Initial implementation values:**
  * the grid's log-odds and decay;
  * the tracker's clustering, gate and filter noise, and its 5-hit confirmation;
  * the P4 lattice;
  * the supervisor's YIELD timeout (60 s) and sidestep budget.

  These may change only in M2, against V1 evidence, and are frozen with the candidate before V2. No change may relax
  a contract limit.

## 6. Verification

* **16 specs tests pass** (114 with the V0, V0b and Recorder V2 suites). They cover:
  * the matrix counts and determinism;
  * every scenario admissible, re-checked live on three;
  * the oracle's bounds and its empty-world reference;
  * a violation of each of E-2 to E-9 caught on a synthetic scenario: a fast obstacle, hard acceleration,
    acceleration inside Z_c outside D3, a reversal, goal and start intrusion, a rear approach outside D4, an
    undeclared blind-sector approach and a too-close overtaking, the trapped gate pocket, a 40 s park;
  * the block balance;
  * the stack parameters against the envelope;
  * the braking records before and after A1;
  * no stack import in the specs code;
  * the bundle hashes against the files.
* **Line endings:** every bound file is LF. `docs/evidence/.gitattributes` keeps the P9 records LF on checkout.

## 7. Decision

* **Approved by the canonical hash `83037c29a4c2e142c7da983536d531598cbf29efc48802cc110ebd2839e8e6e1`,** with interpretations
  I-1 to I-4 (operator, 2026-12-05, "Approve the specs").
* Approved before it: `0c555c8d…` on 2026-12-04 and `3a166c5c…` on 2026-11-29.
* The bound files must not change. Regenerating with `p9_specs.py check` must report no difference.
* M2, the offline code and V1, is authorized and in progress.
