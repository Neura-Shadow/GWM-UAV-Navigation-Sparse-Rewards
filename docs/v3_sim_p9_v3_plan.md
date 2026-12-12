# v3-SIM P9-M3 step 6: the development candidate and its dry run (V3)

**Status: DRAFT for approval (2026-12-12).** Nothing was frozen, launched or flown for it. The only execution was one
read-only readiness check (§3). It is governed by contract `p9-dynamic-fusion-v1` §6 (V3), H11, FC-1..FC-10 (with
amendment A-U2), the M2 interpretations I-3, I-4 and I-7 ([M2 report](v3_sim_p9_m2_code.md)), and the M3 order of the
[V2 design](v3_sim_p9_v2_plan.md) §8.

## 1. Where M3 stands

* **Step 5 is done.** The 5 V2 flights were flown as r12, and V2 record r12 PASSED (`1ba728d6…`, V2 design §63). The
  V1 record r3 passed earlier (`ee8d6f40…`). Both were compiled on package `60761030…`, so the candidate bindings
  that H11 requires are in place.
* **Step 6 is next:** the development candidate and its dry run (V3).
  * The contract's §6 gives V3 as a development dry run on a development candidate, 2 flights.
  * I-3: the dry run flies only V3-1 and V3-2, so the V4 scenarios stay unflown before V4.
  * I-4: dry runs replace nothing.
  * I-7: dry runs keep FULL_VALIDATION.
* **Step 7 follows:** the production Policy A and the real freeze. The two V4 blocks come after that (the contract's
  milestone item 5).

## 2. What is flown

| Item | Family | Scenario (approved specs `83037c29…`) | World |
|---|---|---|---|
| V3-1 | D1 crossing | one obstacle (r 0.2 m) crosses from the right at 0.3 m/s at x = 3.0 m; no boxes; start (0, 0) → goal (8, 0) at 2 m | `bd0ca84f…` |
| V3-2 | S static | P8 V5 layout `p7c-4000357` (P7-E slot 11): two boxes at x = 5.225 m, outside block S; no moving obstacle | `b1eb4288…` |

* **Mode.** Both flights run the P9 stack in transit mode (`--p9-mode transit`). The transit starts at 75 s, under the
  inherited goal rule.
* **First of their kind.** These are the first P9-runner flights in which the full stack navigates to a goal on the
  M3 package. V2 flew a passive hover with the V2 script.
* **Length.** Each flight takes at most about 5 minutes of simulated time.

## 3. Code: nothing changes

The development candidate and the dry run were written in M2 and are tested.

* **The manifest.**
  * `freeze --development` without a stage binds V1 and V2 and the V3 and V4 worlds.
  * `approve-dry-run` writes approval contract `p9-dry-run-approval-v1`. It needs the exact phrase
    `dry run P9 on <manifest-sha> in simulated flight`, the items, and `live_runs_max`.
* **The runner, for each dry flight:**
  * it checks the approval and that the approval names the item;
  * it enforces the cap: `live_runs_max`, counted over runs that carry the approval's hash;
  * it writes a dry-run marker in the run, and names the run `-p9dry-`.
* **The sequencer (scope `DRY`):**
  * flies V3-1, then V3-2, with no replacement;
  * writes the result `state/p9-dryrun-<sha12>-<UTC>.result.json` (contract `p9-dry-run-result-v1`), with no credit;
  * consumes no block marker.
* **The host baseline applies in every scope:**
  * R3 (the GPU lock is checked);
  * C1's clock check and the host-sleep check, before the sequence and before each flight;
  * U2's copy back with FC-10;
  * X1's guard;
  * the GPU, I/O and Windows records.

**Readiness, checked read-only on 2026-12-12:**
* A development candidate's records are V1 r3 (`ee8d6f40…`) and V2 r12 (`1ba728d6…`), both passed on the current
  package.
* The 34 V3 and V4 worlds generate from base world `457a363a22c4` (server config `dbb151d3`).
* The build receipt is `6b62c0dc…`, and 528 GiB of disk is free.
* No P9 dry run has flown.

## 4. Steps (each separately authorized)

1. **This plan,** with the decisions of §6.
2. **The development candidate.**
   * A development-only Policy A approval (`bf1ef9b1…`, the same native-command content as P3-P8) that covers this
     candidate's dry run only.
   * Then `freeze --development` (no stage).
   * It binds P8 `fe2a0c6e`, specs `83037c29`, V1 r3, V2 r12, the package, the build, the 34 worlds and the vehicle.
     It is verified from `/tmp`.
3. **Host preparation,** as in V2 design §62: `wsl --shutdown`, the keep-alive, the pre-check, the 3-minute
   quiet-host check, and the host-preparation record.
4. **The dry run.**
   * The operator's dry-run approval: the exact phrase, items V3-1 and V3-2, and `live_runs_max` per D6-1.
   * Then one sequence of the 2 flights.
5. **The dry-run report,** written into this document. The operator decides on step 7.

## 5. What the dry run reports

No new threshold is added. Nothing is credited, and nothing counts toward V4.

* **Per flight:**
  * validity and classification (FC-3), and the stop reasons (FC-1..FC-10);
  * the per-flight evaluation `p9-evaluation.json`:
    * H1: contact or truth clearance ≤ 0;
    * H2: truth clearance below 0.20 m;
    * H3: imminent-contact states;
    * H4: unsafe commands and Policy A;
    * H5: 176/400/21;
    * H7: evidence;
    * H8: subscriptions;
    * H9: envelope;
  * H10, the ledger re-check;
  * the goal outcome and the flight time.
* **Descriptive, per flight,** from the evaluator's flight record (`p9_evaluate.flight`) and RTF:
  * the minimum truth clearance, static and dynamic;
  * the transit time and path length against the oracle's T* and L* (N3's and N4's per-flight measures);
  * the unnecessary waiting (N5's per-flight measure);
  * the stack's safety events;
  * RTF.

  N1-N5 themselves are batch criteria over V4's 32 flights. They are not applied to the dry run.
* **The host records,** as in V2: copy back, I/O, GPU and Windows.

## 6. Decisions for the operator

* **D6-1: the dry-run approval's `live_runs_max`.**
  * **2 (recommended):** one flight per scenario. Any re-fly needs a new approval and its own decision.
  * **4:** allows one more sequence under the same approval.
* **D6-2: how the dry run is read.** This is a process rule, not an acceptance threshold.
  * **Clean / not clean (recommended).** The dry run is *clean* when all of these hold:
    * both flights are valid;
    * no stop reason;
    * no failed safety item (H1–H4, H8, H9, H10);
    * both reach the goal.

    If it is clean, step 7 can be proposed. Anything else is reported with its findings, and the operator decides,
    as in V2.
  * **Report only:** no reading at all.

## 7. Risks

* **New behaviour.** These are the first transit flights of the full stack through the P9 runner, so the planner,
  YIELD, SIDESTEP and the goal rule may behave in ways not yet seen. A safety event stops the dry run, P2 lands the
  vehicle, and the operator decides.
* **Known host faults.**
  * The guest disk stall (F-V2-9) has U2 in place.
  * The slow start (F-V2-14) is recorded on Windows.
  * The shutdown crash before the controller starts (F-V2-13) is guarded.
* **Disk.** About 2 GB per flight (FULL_VALIDATION).

**Unchanged:** the P2 package and P3's runner, the frozen P2-P8 code and records, the specs, the evaluator, every
threshold, the GPU lock (1500,3105, the operator's) and the host procedure. Nothing is pushed.
