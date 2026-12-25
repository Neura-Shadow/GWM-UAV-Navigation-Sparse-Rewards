# v3-SIM P9: the engineering report

**Status: P9 ACCEPTED by the operator on 2026-12-19 ("驗收 P9", "accept P9"), on this report. P9 is COMPLETE (§5).**

The report was run once on 2026-12-19 (operator: "執行報告", "run the report"). It records "engineering validation
passed": all of H1-H11 and N1-N5 are met, and every reported item was computed.

| | |
|---|---|
| Report | `state/p9-engineering-report-d84db424….json`, SHA-256 `307de508246322ec836ce7c99c03e70761dc0dfa46d30e7133952617f9d84001` |
| Copy, byte for byte | [evidence/v3_sim_p9_engineering_report.json](evidence/v3_sim_p9_engineering_report.json) |
| Candidate | `state/p9-candidate-d1e6247.json`, manifest `d84db4246fcde3980f66548a691a3e948e5c420af2c49ce6587c410f0fb0d7bc` |
| Report code | `simulation/px4_gazebo_p9/analysis/p9_report.py` `705395ff…` at `1176bd1` ([H10 fix design](v3_sim_p9_h10_fix_design.md) §21, with the interpretations I-R1 to I-R9) |
| Report plan | `configs/p9_report_plan.json`, canonical `5074e385…`, bound by the specs `83037c29…` |
| Inputs | block A `d2a8f8d8…` and block B `9590bb42…`, 16 flights each, neither stopped (there, §16 and §20) |
| Run | 07:24:44-07:27:49Z, exit 0, log `logs/p9-engineering-report-d84db4246fcd.log`; `--precheck` found no problem just before |

The run was offline: no simulator, no flight, no change to a bound file or a run file.

**The plan's statement, verbatim:** P9 is an engineering validation, in simulation, of a dynamic-aware depth-and-lidar
stack inside a declared avoidability envelope. Its 32 requirement-driven flights cover the declared scenario families
once each; they do not establish a rate, and they say nothing about obstacles outside the envelope.

## 1. Hard criteria

| | Criterion | Limit | Result |
|---|---|---|---|
| H1 | Collisions | 0 | **0** |
| H2 | Truth clearance | ≥ 0.20 m | **0.567 m** (static box, S-2); 0.967 m to a moving obstacle (D5-3) |
| H3 | Imminent-contact states | 0 | **0** |
| H4 | Unsafe commands; Policy A breaches | 0; 0 | **0; 0** |
| H5 | Landed and disarmed with 176/400/21 | every flight | **32 of 32** |
| H6 | Safety-unverified flights | 0 | **0** |
| H7 | Evidence, accounting, reproducibility | complete | **32 of 32 complete; 227 checks, 0 differ** |
| H8 | Truth independence | every flight | **32 of 32**; import audit of 41 files, no offence |
| H9 | Envelope compliance | ≤ 0.05 m deviation | **5.9e-7 m** at most; no breach |
| H10 | S1-S5 re-checked offline (A-H10) | 100 % | **32,381 of 32,381 decisions** |
| H11 | V1 and V2 passed and bound before V4 | all | **V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`** |

## 2. Navigation criteria

| | Criterion | Limit | Result |
|---|---|---|---|
| N1 | Goal success, 26 dynamic flights | ≥ 24, at most 1 failure per family | **26 of 26** (95 % Clopper-Pearson lower bound 0.868) |
| N2 | Goal success, 6 static flights | 6 of 6 | **6 of 6** |
| N3 | Time efficiency T*/T | median ≥ 0.60, minimum ≥ 0.35 | **0.900; 0.657** (D3-4) |
| N4 | Path efficiency L*/L | median ≥ 0.75 | **0.992** |
| N5 | Unnecessary waiting | median ≤ 10 s, maximum ≤ 30 s | **0 s; 9.05 s** (D1-4) |

## 3. Reported items (descriptive; they credit nothing)

* **R-P9-1, per family:** D1 8/8, D2 6/6, D3 4/4, D4 4/4, D5 4/4, S 6/6. With 4 flights, the 95 % lower bound is only
  0.398, so no family result is a rate.
* **R-P9-2, time to contact from truth:** the smallest is 4.22 s to a moving obstacle (D2-5) and 5.99 s to a static box
  (D2-6).
* **R-P9-3, the tracker** (13,901 samples): 95th percentiles 0.073 m, 0.016 m/s and 0.008 m (position, velocity, radius).
  * The longest confirmation took 0.196 s. No obstacle was missed, and there was no ID switch.
  * **Low speed (D3-1, D3-2):** the velocity p95 is 0.100 m/s there. The obstacle creeps at 0.1 m/s from 75.0 s, and the
    tracker reported 0 m/s until 79.0 s and 79.2 s. Position error stayed small (p95 0.086 and 0.074 m).
* **R-P9-4, phantom cells:** 88 % of the 35,566 snapshots had none.
  * The most in one snapshot was 119 (D5-3), and 21 inside the geofence (D5-4).
  * The longest trail lasted 25.6 s (D2-6). In D2-1 and D2-2, 21 cells were still there at the end, for up to 16.8 s.
  * This fits the bound grid parameters: a cell at the upper clamp (3.5) that no ray crosses needs 26.5 s at 0.1 per
    second to fall below the occupied threshold (0.85). The cause was not measured cell by cell.
* **R-P9-5, the supervisor:** 97 YIELD episodes (235 s), 1 HOLD (S-2, 2.82 s, O-H5-1), no SIDESTEP, no `no_safe_action`.
  * **O-V3-1 is carried here:** YIELD returned to NORMAL up to 11 times in one flight (D1-3). Counted in both
    directions, that is 22 switches.
  * So SIDESTEP and the `no_safe_action` path were never exercised in these 32 flights.
* **R-P9-6, timing:** a supervisor step took 5.4 ms (median), 7.3 ms (p95) and 20.1 ms at most. P2 timing passed in all
  32 flights. No decision was stale. Lidar age at a decision was at most 0.208 s (limit 0.25 s).
* **R-P9-7, the host:** RTF 0.9991 on average over the sensor windows (0.991-0.998 over whole runs). No stall, no GPU P8
  sample. 14 flights had guest swap-out (O-H4-1), with at least 12.2 million kB available.
  * Gazebo used 1.11 processors (median), against 0.97 in V0b's C3. V0b had no autopilot or stack.
* **R-P9-8, V1's static replay:** median agreement with P4's grid 0.991. It says nothing about moving obstacles.
* **R-P9-9, integrity events:** one, D4-4's `cleanup:gazebo:forced_kill_after_grace` (O-H4-2).

## 4. What was stated before the acceptance

* **`d84db424` is the third real candidate.** The flights of the two before it are kept and are not part of this report.
  * `2c11ca36` stopped after 2 flights; the third could not start. **One of the 2 (D2-5) was a valid `failure`:** the
    controller aborted on a stale action in the climb, before the transit, while other work saturated the host's CPU
    (F-V4-1, F-V4-3). It flew the same P9 stack.
  * `ce8c9124` stopped after 9 valid `goal_success` flights, because the H10 checker did not reproduce 4 decisions of
    D5-3 (F-V4-4). The stack itself reproduced them. Amendment A-H10 then changed the checker, before `d84db424` flew.
* **Which scenarios had been flown before** (added on 2026-12-19, after the acceptance, with the release note). The blocks
  record and the H10 fix design (§8, §14) require this statement, and the first version of this document lacked it.
  * 9 of the 32 scenarios had already been flown on a retired real candidate. 23 were first flown on `d84db424`.

  | Scenario | On `2c11ca36` | On `ce8c9124` | On `d84db424` (this report) |
  |---|---|---|---|
  | S-3 | `goal_success` | `goal_success` | `goal_success` |
  | D2-5 | **`failure`** | `goal_success` | `goal_success` |
  | D1-7, D1-4, D3-4, D5-1, D3-1, S-1, D5-3 | not flown | `goal_success` | `goal_success` |

  * All of these flights are valid. The stack's code and parameters were the same in all three candidates.
* **The report code was written after the flights.** Their per-flight values were known by then (§16 and §20 of the H10
  fix design). The criteria and limits come from the plan, which was bound before any V4 flight.
* **The host conditions were controlled:** GPU clocks locked (R3), run files in memory during the flight (U2), and a
  quiet host checked before each block. The result holds for these conditions.

## 5. What the acceptance means (2026-12-19, "驗收 P9")

**What was accepted:** P9 under contract `p9-dynamic-fusion-v1` (with A1-A3, A-U2 and A-H10), on the report `307de508…`
for candidate `d84db424…`. Just before this was recorded, the candidate verified again (P9 tree 89 files, `ef489d1a…`),
and the report, its copy and both block results matched their hashes.

**How it is to be read:**
* The plan's statement applies: 32 flights, one per scenario, in simulation and inside the declared envelope. They do
  not establish a rate.
* §4 stays part of the record: the two stopped candidates, the valid failure of D2-5 and the amendment A-H10.
* SIDESTEP and the `no_safe_action` path were not exercised in the 32 flights.
* O-V3-1, the low-speed velocity reading and the phantom trails (§3) stay open observations. Nothing is changed for them.
* The risk register (contract §10) is unchanged.

**It authorizes nothing else:**
* No push, tag or merge (contract §13 item 7).
* No cleanup or deletion. Contract §11 protected the V0 and V0b runs and the P8 inputs that V1 replays until P9's
  acceptance, so that period ends now. Nothing becomes deletable by it: that needs a separate decision and a separately
  approved cleanup.
* No change to the P9 bound files, the runs or the records, nor to P2-P8. The report is never rerun.
