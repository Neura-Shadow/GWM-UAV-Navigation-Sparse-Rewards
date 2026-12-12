# v3-SIM P9-M3 step 6: the development candidate and its dry run (V3)

**Status: APPROVED by the operator on 2026-12-12 ("Approve as recommended"), with D6-1 = 2 and D6-2 = the clean /
not-clean reading (§6).** Approving the plan authorizes nothing else. Steps 2-5 of §4 each need their own
authorization. **Step 2 is done: the development candidate `26d96cd4…` is frozen (§8).** **Step 3 is
done: the host is prepared on boot `4407cd8c` (§9).** **Steps 4 and 5 are done: the dry run flew both flights and is
CLEAN (§10).** Nothing was frozen, launched or flown for it. The only execution was one read-only readiness check
(§3). It is governed by contract `p9-dynamic-fusion-v1` §6 (V3), H11, FC-1..FC-10 (with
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

**Decided on 2026-12-12 ("Approve as recommended"):** D6-1 = 2, and D6-2 = the clean / not-clean reading.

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

## 8. Step 2: the development candidate frozen (2026-12-12), `26d96cd4…`

The operator answered "Freeze the candidate" to "Freeze the development candidate next?". Nothing was launched or
flown, and no host or guest setting was changed.

* **The approval.** `state/p9-policy-A-approval-dev-v3.json` (`d07a9af5…`) is a development-only approval of Policy A
  (`bf1ef9b1…`, the same native-command content as P3-P8).
  * It covers the 88 P9 files with canonical digest `f98bd9cc…` at commit `6f56809`. These are the same files as the
    r12 V2 candidate `e21fab04`, because only documents changed since `51fae2b`.
  * It allows only this candidate's V3 dry run: scope `DRY`, V3-1 and V3-2, at most 2 live runs, no replacement,
    simulated flight only, no credit. It still needs the operator's own dry-run approval.
  * Against r12's approval, only the approval channel, the time, the commit, the phase and the scope differ.
* **The candidate.** `state/p9-candidate-dev-6f56809.json` (`05127e5e…`) has manifest
  **`26d96cd4682faf75023767cd435690e0cfdcc60b86b91434aa0c3948a39e72ba`**, frozen at 14:52:04Z. Verified from `/tmp`, its
  drift is `[]`.
  * Development, no stage, no credit. Its `scope` field is `p9-validation-32`, but a development candidate is never
    authorized for a block: the manifest refuses it, and its dry runs use scope `DRY`.
  * It binds P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40` and V2 r12 `1ba728d6`.
  * It also binds package `60761030` and build receipt `6b62c0dc`.
  * It binds the 34 V3 and V4 worlds (V3-1 `bd0ca84f`, V3-2 `b1eb4288`), base world `457a363a22c4`, server config
    `dbb151d3` and the same vehicle.
* **Against the r12 V2 candidate `e21fab04`.** The P9 files and the vehicle are the same. These differ, as a
  development candidate should:
  * the stage, scope and blocks;
  * the worlds (the 34 V3 and V4 worlds instead of the 5 V2 worlds);
  * the offline records (V2 r12 added);
  * the approval;
  * the frozen commit and time.
* **No dry-run approval, result or run of it exists.**
* **Next,** each step separately authorized:
  1. host preparation, as in V2 design §62 (WSL ran for the freeze, so it starts with `wsl --shutdown`);
  2. the dry-run approval (`live_runs_max` 2) and the 2 flights.

## 9. Step 3: host preparation for the dry run (2026-12-12), record `8bc0eca3…` on boot `4407cd8c`

The operator answered "Host ready" to "Start host preparation for the dry run?". This is the procedure of V2 design
§62. Nothing was launched or flown, and no host or guest setting was changed.

* **Shutdown and keep-alive.**
  * At 14:54:06Z every WSL distribution was already Stopped, and Docker Desktop was not running.
  * `wsl --shutdown` ran at about 14:54:06Z. The non-WSL `vmmem` (PID 8244) stayed, as before (V2 design §62).
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 451) holds boot
    **`4407cd8c-4872-4bff-be8f-e516011de6c6`** until the sequence starts.
* **Pre-check (14:54:26-14:55:34Z): passed.**
  * timesyncd is masked and did not run this boot.
  * The candidate verified from `/tmp` as `26d96cd4…` with drift `[]`, and the MC-trace build is the frozen one.
  * There is no live lock, and no dry-run run or result.
  * The P7 host check passed.
  * R3: 94 samples, all at P5, at 1,500 MHz; mains power; Docker Desktop stopped.
  * The clock check passed: largest step 41 µs, tick 10000.
  * The last Windows power event was at 02:50:18Z.
* **The 3-minute quiet-host check (14:55:40-14:58:40Z): quiet, with one note.**

  | Reading | now | r12 prep (V2 §62) | r11 prep (V2 §57) |
  |---|---|---|---|
  | guest io_full, ms in 180 s | 323 | 240 | 172 |
  | largest io_full in a 50 ms sample, ms | 41.4 | 44.2 | 35.4 |
  | D: write latency mean / worst second, ms | 1.5 / 29.1 | 1.5 / 29.4 | 1.6 / 29.3 |
  | D: seconds over 20 / 50 ms | 4 / 0 | 6 / 0 | 6 / 0 |
  | CPU busy mean / max, % | 2.8 / 36.0 | 1.1 / 4.1 | 1.3 / 5.1 |
  | Defender CPU mean / max, % | 11.4 / 250 | 0.87 / 12.2 | 0.88 / 13.7 |
  | CPU temperature mean / max, °C | 60.5 / 91.9 | 48.9 / 69.9 | 41.7 / 66.9 |
  | guest samples / largest gap, s | 3,584 / 0.052 | 3,582 / 0.053 | 3,581 / 0.068 |

  * **The note: one burst of Defender activity.** From 14:56:53Z to 14:57:24Z (about 30 s), Defender (`MsMpEng`)
    used up to 2.5 cores, and the total CPU rose to 36 %. Before and after the burst, Defender averaged under 7 %. The
    CPU passive limit stayed at 100 % throughout (no thermal throttling).
  * **Why the host counts as quiet.** The guest-side readings that the flights depend on (the guest's I/O stall, D:'s
    latency, the clock) are in the range of the earlier quiet checks; r10's preparation had 286 ms of io_full. There
    was no swapping, and the clock had no step over 5 ms (largest 0.15 ms).
  * **What is not assumed.** I do not take Defender to be a cause of anything, and no Defender or Windows setting was
    touched. X1's per-flight Windows record will show any Defender activity during the flights.
* **The host-preparation record.** `state/p9-host-prep-20261212T145937Z.json` (`8bc0eca3…`) binds boot `4407cd8c`, the
  clock check (met: largest step 40 µs) and the last power event (02:50:18Z). The host-sleep check against it passed.
* **What must hold until the dry run.** The keep-alive stays up. A host sleep, wake or restart, or a stop of the VM,
  needs host preparation again.
* **Next:** the operator's dry-run approval (exact phrase, V3-1 and V3-2, `live_runs_max` 2) and the 2 flights,
  under their own authorization.

## 10. Steps 4 and 5: the dry run (2026-12-12) and its report: clean

The operator answered "Approve the dry run" to "Approve the dry run (V3-1, V3-2, at most 2 live runs)?". No code,
threshold, host or guest setting changed.

* **The dry-run approval.** `state/p9-dry-run-approval-26d96cd4682f.json` (`8ebd3afd…`, contract
  `p9-dry-run-approval-v1`) was written with the exact phrase. It names items V3-1 and V3-2 and sets `live_runs_max`
  to 2 (D6-1).
* **The sequence.**
  * Launched at 15:06:46Z on boot `4407cd8c`, held by the keep-alive.
  * Every pre-sequence check passed: the P7 host check, R3, the clock check, and the host-sleep check against
    `8bc0eca3`.
  * It ran 15:07:41-15:15:19Z (7.6 min) and COMPLETED. It was not stopped, made no replacement, consumed no marker and
    earned no credit. The candidate was unchanged at the end (drift `[]`).
  * Result `state/p9-dryrun-26d96cd4682f-20261212T150710Z.result.json` (`06cdae45…`), contract
    `p9-dry-run-result-v1`.
  * Both live runs of the approval are used, so its cap is reached.
* **Per flight.**

  | Item | V3-1 (D1 crossing) | V3-2 (static, P8 V5 layout) |
  |---|---|---|
  | run | `20261212T150828Z-p9dry-V3-1-fcbe56ce` | `20261212T151223Z-p9dry-V3-2-bf46588f` |
  | validity / outcome / stop reasons | valid / `goal_success` / none | valid / `goal_success` / none |
  | `p9-evaluation.json` | passed, no failures (`aa7c645e…`) | passed, no failures (`88971f11…`) |
  | H1 contacts | 0 | 0 |
  | H2 minimum truth clearance | 1.439 m (dynamic) | 0.769 m (static) |
  | H3 imminent-contact states | 0 | 0 |
  | H8 subscriptions / H9 largest deviation | ok / 0.0000002 m | ok / 0 m |
  | H10 ledger re-check | 980 of 980 decisions reproduced, no violation | 828 of 828, no violation |
  | transit time vs T* | 48.92 s vs 42.40 s (0.867) | 41.33 s vs 40.00 s (0.968) |
  | path length vs L* | 8.366 m vs 8.378 m (1.001) | 8.017 m vs 8.000 m (0.998) |
  | unnecessary waiting | 0.0 s | 0.0 s |
  | stack safety events | 0 | 0 |
  | largest tracking error | 0.257 m | 0.256 m |
  | RTF | 0.9969 | 0.9968 |
  | controller | final state COMPLETE; started before shutdown; no shutdown errors | the same |

  Each evaluation's failure list is empty. It also covers H4 (native commands under Policy A), H5 (P2's timing) and
  H7 (evidence).
* **What the stack did** (from the decision ledgers; descriptive).
  * **V3-1:** 980 decisions, sim 74.66-123.58 s.
    * At 80.06 s, at x ≈ 0.8 m, it entered YIELD (HOLD, reason `dynamic_conflict`) for the crossing obstacle.
    * Between 81.42 and 81.86 s it switched between YIELD and NORMAL four times, one decision each. This was at the
      edge of S2's margin; the smallest margin was 0.00016 m.
    * It then held until 85.66 s (109 YIELD decisions, about 5.6 s in all). After that it translated to the goal with
      no further yield, and reported at_goal at 122.23 s at x 7.77 m.
    * There was no SIDESTEP and no event. The evaluator counts no unnecessary waiting.
  * **V3-2:** 828 decisions, all NORMAL, and no track. It flew straight past the two boxes and reported at_goal at
    114.86 s.
  * In both flights the lidar stayed fresh, and a decision step took at most 11.5 ms of wall time.
  * **Observation O-V3-1** (no threshold applies): the brief YIELD/NORMAL alternation at S2's boundary. Nothing
    acted on it. It is noted for the V4 report, where N5 counts waiting.
* **Host records.**
  * Each flight's pre-flight checks passed: R3 (93 and 94 samples, all P5), the clock check and the host-sleep check.
  * U2's copy was verified in both: 313 files (1.25 GB, 4.7 s) and 309 files (1.33 GB, 4.2 s). No process was left.
  * I/O record:
    * no paging or swap; tick 10000; the largest clock step 0.17 ms;
    * guest io_full 2.71 s in 189 s and 1.32 s in 185 s, the largest 50 ms sample 46.4 and 50.4 ms.
  * GPU record: no P8 sample and nothing below the lock's minimum (P0 for 45 % and 41 % of samples, P5 otherwise).
  * Windows record: STOPPED in both.
    * D: write latency mean 1.75 and 1.20 ms; worst second 28.7 and 28.9 ms; no second over 50 ms.
    * Defender CPU mean 4.3 % (at most 63 %) and 0.7 % (at most 9 %).
* **The reading (D6-2): CLEAN.** It meets every condition:
  * both flights are valid;
  * there is no stop reason;
  * no safety item failed (H1–H4, H8, H9, H10);
  * both reached the goal.

  As §6 provides, step 7 can now be proposed: the production Policy A and the real freeze, under their own plan and
  authorization. The dry run credits nothing and replaces nothing (I-4).
* **Keep-alive.** Stopped after the result was read. A later live step needs host preparation again.
