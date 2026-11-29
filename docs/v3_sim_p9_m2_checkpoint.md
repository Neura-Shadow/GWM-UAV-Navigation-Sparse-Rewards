# v3-SIM P9-M2: checkpoint 1 (offline core and the first closed-loop study)

**Status: M2 IN PROGRESS (2026-11-29, "Authorize P9-M2").** This checkpoint records the code and the findings so
far.
* It accepts nothing, and nothing has run in a simulator.
* The P9-C6 prototype is not prepared yet.
* The approved specs (`3a166c5c…`) and the bound `p9_stack_params.json` are unchanged.

## 1. What exists

| Area | Files | State |
|---|---|---|
| Package `gwm_dynamic_navigation` | `params`, `fusion`, `tracker`, `safety`, `planner9`, `supervisor9` | offline core; frozen P2–P4 code reached only by import |
| M2 implementation parameters | `configs/p9_impl_params.json` | fields the bound file does not name; no override of its values |
| Truth and evaluation | `validation/p9_truth_observer.py`, `validation/p9_evaluate.py` | independent of the stack (B4): no stack import; truth from one pose message per row |
| V1 tools | `v1/p9_lidar_sim.py` (the C3 lidar and a depth fan, ray-cast against the specs' truth), `v1/p9_closed_loop.py` (kinematic closed loop) | descriptive tools |
| Tests | `test_p9_stack_core.py` (14), `test_p9_evaluate.py` (4) | all pass, next to the 53 V0/V0b/specs tests |
| Not yet written | `mission9`, the perception and control nodes, the runner and manifest, the C6 prototype, the static replay (V1 item 3) | |

## 2. The closed-loop study (V1 item 5, descriptive)

* **Setup:** the real fusion grid, tracker and supervisor ran on all 32 V4 scenarios with simulated perception and
  the P4 tracking lag. Each ran in three S2 modes:
  * as the contract writes it;
  * the reachable growth capped at 4 s (t_react + t_brake);
  * capped, plus a forward half-disc from E-5 ("no reversal inside Z_c").
* The record is `docs/evidence/v3_sim_p9_m2_closed_loop_study.json`.

| | Contract S2 | Capped 4 s | Directional 4 s |
|---|---:|---:|---:|
| goal success | 29 / 32 | 29 / 32 | 29 / 32 |
| flights with any `no_safe_action` | 21 | 19 | 17 |
| minimum truth clearance, dynamic / static | 0.71 / 0.57 m | 0.71 / 0.57 m | 0.71 / 0.57 m |
| time efficiency T*/T, median (minimum) | 0.91 (0.63) | 0.92 (0.71) | 0.94 (0.74) |

**No truth conflict occurred:** every clearance stayed above 0.20 m, and there was no collision. But
`no_safe_action`, which the contract makes a safety event that stops the batch, occurred in most dynamic flights and
in two static ones. **The stack is not ready for SITL.**

## 3. Findings

| # | Finding | Kind | Evidence |
|---|---|---|---|
| F-M2-1 | A wall end or box corner can fit a circle and appear to "move" while its fitted centre jumps as the visible part changes. It then becomes a permanent reachable track at rest, so every plan fails S2 (S-3, S-5: 1,300–1,500 decisions). | implementation | S-3 at 75 s: track at (2.66, 0.34), r 0.29, at rest, reachable |
| F-M2-2 | **BLIND tracks grow as a reachable set** (contract S3: kept as a reachable set for T_h). An obstacle that is behind the vehicle, legitimately, as in D4, makes HOLD and every evasion fail S2 (D4: about 42 decisions each, in every mode). | contract (S3) and design | D4-1 at 75 s: BLIND track behind-left, reachable |
| F-M2-3 | Velocity uncertainty grows as `e_v`·τ (0.10 m/s × 18 s = 1.8 m). Near the horizon, a footprint is wider than half the 4 m usable band (the fence less `r_infl`), so an oncoming path through the band leaves no S2-clear plan. | contract (S2 with E-10 and E-12) | D2-4..6: 22–48 decisions in every mode |
| F-M2-4 | **A stopped obstacle** (D3-3/4) is reachable at rest. With growth over 18 s it covers about 7 m; capped or directional growth reduces this, but the vehicle already near it still has no clear plan. | contract (S2) | D3-3/4: 150–180 decisions |
| F-M2-5 | Two simultaneous obstacles (D5-3/4) come within 0.71 m of the vehicle (truth), with about 190 decisions without a safe action. | design | D5-3/4 |
| F-M2-6 | Fixed in this checkpoint: static boxes tracked as moving; duplicate tracks after the map scan; velocity-noise "changes"; partial-arc centres. | implementation (fixed) | the closed-loop runs before and after |

## 4. Direction (for the operator)

* **Recommended next step: continue M2 engineering before any contract change.** Fix F-M2-1 and F-M2-5, then rerun
  the study with S2 exactly as the contract writes it. Then only the `no_safe_action` events that the contract
  itself causes remain.
* **The contract items that look infeasible as written:**
  * the reachable growth over the whole 18 s (S2);
  * BLIND tracks as reachable sets for 18 s (S3);
  * `e_v`·τ over 18 s against a 4 m band (S2, E-10, E-12).

  An amendment A2 would be proposed only with that evidence, and only by the operator's decision. No threshold is
  relaxed here, and the stack's default is the contract's S2.

## 5. Checkpoint 2 (F-M2-1 fixed; the contract-caused events isolated)

* **F-M2-1 fixed:**
  * A track now needs a circle fit with one of the envelope's declared radii (E-1: 0.20 or 0.40 m, within 0.08 m).
  * It counts as moved only if at least 70 % of its recent updates were such fits.
  * The static layouts S-3 and S-5 now finish without any `no_safe_action`, at T ≈ T*.
* **F-M2-5 is contract-caused, like F-M2-3.** In D5-3 at the transit start, the track matches truth, but holding,
  every progress plan and every evasion fail S2. The `e_v`·τ term gives a 3.1 m footprint at τ = 15.5 s, while the
  start sits at the fence margin (x ≥ 0) and the band is 4 m wide. By truth, an escape exists: E-9 passed.
* **The rerun** is `docs/evidence/v3_sim_p9_m2_closed_loop_study_2.json`. It compares S2 as the contract writes it
  (the only flight mode) with the study candidate "a2": reachable growth to 4 s and directional (E-5), `e_v` growth
  to 11 s.

| | Contract S2 | A2 candidate |
|---|---:|---:|
| goal success | 31 / 32 (D2-3 hover timeout) | 32 / 32 |
| flights with `no_safe_action` | 19 (1,527 decisions) | 12 (930) |
| by family (flights with events) | D1 2, D2 5, D3 4, D4 4, D5 4, S 0 | D1 0, D2 3, D3 2, D4 4, D5 3, S 0 |
| minimum truth clearance, dynamic / static | 0.71 / 0.57 m | 0.71 / 0.57 m |
| T*/T median (minimum); L*/L median | 0.92 (0.63); 1.00 | 0.94 (0.74); 1.00 |

**What remains under the A2 candidate:**
* **D4, BLIND growth (S3).** The candidate caps growth after the lag but not the lag itself. A track behind the
  vehicle grows for as long as it stays unseen.
* **D3-3/4, a stopped obstacle near the vehicle.** The reachable set at rest stays isotropic, because the half-disc
  needs a direction of motion and the stop erases it from the smoothed velocity.
* **D2-4..6, D5-1, D5-3/4: fast or double oncoming encounters.** The `e_v` growth to 11 s (1.1 m) still exceeds the
  room the 4 m band leaves.

**Reading:** with S2 and S3 as written, the 0.2 m/s vehicle in the 4 m band cannot avoid `no_safe_action` in most
dynamic families, although truth never comes closer than 0.71 m. Implementation can still remove some events (the
BLIND lag, the lost direction at a stop). The rest needs a contract decision: S2/S3 terms, the vehicle speed (D6) or
the band (the inherited P4 fence margin). That decision is the operator's.
