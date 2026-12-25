# v3-SIM P9 V4: H10's reproduction of the S2 margin (F-V4-4), study and design

**Status: APPROVED (2026-12-13, "Approve as recommended").** The operator chose:
* D-H10-1 = (a), F3;
* D-H10-2 = (a), a V3 dry run on a development candidate before the real freeze;
* D-H10-3 = (a), amendment A-H10 as worded in §6.

**The code step H-1 is done** (2026-12-13, "Write the code step"; §10):
* A-H10 is in force in the contract (§4 S2, §7 H10, §8 FC-5).
* `p9_h10_check.py` applies F3, with new tests. The P9 suite passed 306 of 306.
* All 63 P9 flights were re-checked: every logged margin reproduces.

Each later step needs its own answer (§8), starting with H-2.

The draft was prepared after "Study the H10 fix" (validation blocks §6, F-V4-4) and committed as `cd449ea`.

**During the study:**
* no program, parameter, record, candidate or setting was changed;
* nothing was flown or launched.

**The only executed checks were offline and read-only:**
* reads of the bound P9 files and of every P9 flight with a decision ledger in `runs/` (63 flights);
* a recomputation of every logged S2 margin with the bound checker and with a prototype of the fix. The prototype is a
  scratchpad copy of the checker, outside the repository (§5).

**What stays as written:**
* H10's limit (100 % reproduce), FC-5 (the batch stops) and every other threshold;
* the stack, including its S2 check (`safety.py`, 48 directions);
* the package `60761030`, V1 r3 `ee8d6f40`, V2 r12 `1ba728d6` and the specs `83037c29`;
* the evidence of both stopped block A attempts.

`ce8c9124` stays as it is. No bound file changes before the operator approves a design and its code step.

## 1. Summary

* **What failed.** In block A on `ce8c9124`, flight D5-3 stopped the block (FC-5): H10 did not reproduce 4 of its 1,258
  decisions.
  * The stack's logged S2 margins are correct: they reproduce exactly with the bound stack code.
  * The 4 actions pass S2.
  * H10 compares the logged margin with the **exact** margin, within a fixed tolerance of 0.05 m (`POLYGON_SLACK`).
    The stack logs a **bound**: the distance to each set's support-function polygon in 48 directions. That bound can
    fall further below the exact margin than 0.05 m. Here the gap was 0.156 m, on a BLIND track's line of motion (§2).
* **The study (§3):**
  * The gap is geometry, not chance. For a line set of length L, the 48-direction polygon can reach
    L·tan(π/48)/2 beside the line, about 0.033·L. With L up to 0.40 m/s × (18 s + lag), that is 0.24 m or more.
  * It shows only when a plan's closest point lies beside the line, not near its ends.
  * **It has happened before.** V2 flights use their own check, not H10. A V2-D4 flight of 2026-12-12 (V2 r8) had
    229 records whose gap exceeded 0.05 m (at most 0.126 m). H10 would have stopped it.
  * **A bound recomputed from the contract reproduces every logged margin.** Over all 63 P9 flights, 89,485 logged
    margins equal the 48-direction bound within 3.6e-15 m. The bound never exceeds the exact margin.
* **The fix (recommended, option F3, §4):** H10 reproduces the stack's specified bound **exactly**, instead of the
  exact margin within a tolerance.
  * S2 itself is still judged on the exact margin, as now.
  * The checker computes both margins, from the contract's text and with no stack code (H8):
    * the exact margin must be ≥ 0, unless the action is `no_safe_action`;
    * the logged margin must equal the bound within 1e-6 m;
    * the bound must never exceed the exact margin.
  * The tolerance falls from 0.05 m to 1e-6 m. Nothing is relaxed: H10 stays 100 %, and FC-5 still stops the batch.
* **The prototype** gives the same result as the bound checker on all 12 V3 and V4 flights with decisions, except
  D5-3, where it reproduces all 1,258 decisions (§5).
* **It needs:**
  * a contract amendment A-H10 (§6) that writes S2's bound and H10's reproduction rule into the contract;
  * a code step that changes only `validation/p9_h10_check.py` and adds tests (§7);
  * then a new candidate, because the P9 tree's digest changes (§8).
* **Decisions** for the operator are in §9.

## 2. The finding (F-V4-4)

Validation blocks §6 has the full record. In short:
* D5-3's records 396-399 (sim 93.948-94.096 s) are `TRANSLATE` decisions. Their worst track is obstacle 1, BLIND since
  92.864 s, with its line of motion known.
* A2-3's set applies: the obstacle may be anywhere on a segment ahead of where it was last seen, from 0 to 0.40 m/s.
  At the worst τ (15.4-15.6 s), the segment is 6.65-6.67 m long.

| Record | Logged (stack) | Stack recomputed | 48-direction bound (prototype) | Exact (checker) | Exact − logged |
|---|---|---|---|---|---|
| 396 | 0.1066 | 0.1066 | 0.1066 | 0.2625 | 0.1559 |
| 397 | 0.0914 | 0.0914 | 0.0914 | 0.2473 | 0.1559 |
| 398 | 0.0765 | 0.0765 | 0.0765 | 0.2324 | 0.1559 |
| 399 | 0.0613 | 0.0613 | 0.0613 | 0.2172 | 0.1559 |

* The bound checker accepts `exact − logged` only within [−1e-6, 0.05] m. So it reported "does not reproduce", and
  the sequencer stopped the block (FC-5).
* The 0.05 m tolerance is an error of the checker as written in M2/M3. It was sized for the reachable sets, and it does
  not cover A2-3's line set.

## 3. Study

### 3.1 How loose the stack's bound can be

The stack (`safety.py`) bounds each reachable or line set by its support function in 48 equally spaced directions. It
then measures the distance to that polygon, which contains the set. So the polygon distance is never more than the
true distance, and S2 can only be judged too strictly, never too loosely.

* **A line set** (A2-3, a BLIND track on its line), a segment of length L:
  * The polygon is the intersection of half-planes whose lines pass through one end of the segment or the other.
  * Beside the segment, two such lines meet at most L·tan(π/48)/2 = 0.0327·L from it.
  * L = 0.40 m/s × (τ + lag). Over the 18 s horizon, L reaches 7.2 m plus 0.4 m per second of lag, so the bound can be
    0.24 m or more below the exact distance.
  * Near the segment's ends, the gap is small. It is large only when the plan's closest point is beside the segment.
* **A reachable set** (E-2/E-3: a track at rest, whose velocity changed, or BLIND without a line) is smooth.
  * The bound checker's "exact" margin is itself its support polygon in 192 directions, which include the 48.
  * In the flights, `exact − logged` stayed at most 0.045 m, whatever the set, in every flight except the V2 r8
    V2-D4 flight and D5-3. Both of those had BLIND-line records.
* **A track moving at constant velocity** is a disc. Bound and exact are the same formula.

### 3.2 Every P9 flight with a decision ledger

All 63 run folders in `runs/` with `p9/decision-ledger.jsonl` were read. Every one ran with the bound stack parameters
(`p9_stack_params.json` equal to the repository's). For each executed, non-stale decision with a logged margin, three
values were computed: the exact margin, the 48-direction bound and the logged margin.

| Flights | Folders | Logged margins | With a BLIND line | Exact − logged, max | Over 0.05 m | Bound vs logged, max abs | Bound − exact, max |
|---|---:|---:|---:|---:|---:|---:|---:|
| V2 (r1-r12, hover; V2 uses its own check) | 50 | 80,971 | 4,902 | 0.1263 | 229 (one flight) | 3.6e-15 | 0 |
| V3 dry run | 2 | 980 | 0 | 0.0000 | 0 | 1.8e-15 | 0 |
| V4 block A on `2c11ca36` and `ce8c9124` | 11 | 7,534 | 55 | 0.1559 | 4 (D5-3) | 2.7e-15 | 0 |
| **All** | **63** | **89,485** | **4,957** | **0.1559** | **233** | **3.6e-15** | **0** |

* **The V2 flight:** `20261212T044607Z-p9v2-V2-D4-47df9785` (V2 r8, 2026-12-12). It had 229 records over 0.05 m, at
  most 0.1263 m. Every other V2 flight stayed at most 0.0449 m. The accepted V2 r12 flights stayed at most 0.0278 m.
* **The bound reproduces every logged margin** to floating-point precision, in all 63 flights. This also shows that
  the stack chose each track's set (disc, reachable or line) exactly as the contract's conditions say.
* **The bound never exceeds the exact margin.** So the stack never judged a plan clearer than the contract's set.
* The study read 119,733 + 1,808 + 10,216 records in 31 s.

### 3.3 Options

| Option | What | Assessment |
|---|---|---|
| F1 | Widen `POLYGON_SLACK` (for example to 0.30 m) | **Rejected.** The gap grows with L and the lag, so no fixed value is safe. A wider tolerance also hides real stack errors of that size. |
| F2 | A tolerance per record, from the geometry (L·tan(π/48)/2 for a line set) | Works, but it is still a tolerance, and it needs its own derivation for every set type. |
| **F3** | **Reproduce the stack's specified bound exactly** (48 directions, from the contract's text). Judge S2 on the exact margin, and require the bound ≤ the exact margin. | **Recommended.** There is no tolerance to size. It checks the ledger exactly (1e-6), and safety on the exact set. All 63 flights already satisfy it (§3.2). |
| F4 | Change the stack (more directions, or the exact segment distance) | **Rejected.** It changes the flight code and the package `60761030`, so V1 and V2 would have to be redone. The stack is correct as it is. |

## 4. The fix (F3)

For every executed action, H10 computes two margins from the decision ledger. It uses the contract's text and no stack
code (H8):
* **exact:** the distance to each track's set as S2 and S3 define it (the disc; the E-2/E-3 reachable set; the A2-3
  line). This is the computation H10 already does.
* **bound:** the same, with each reachable or line set replaced by its support-function polygon in 48 equally spaced
  directions (A-H10).

The rule for each executed action:
1. **S2:** exact ≥ −1e-6, unless the action is `no_safe_action` (S4). Unchanged.
2. **Reproduction:** |bound − logged| ≤ 1e-6. This replaces `0 ≤ exact − logged ≤ 0.05`.
3. **Lower bound:** bound ≤ exact + 1e-6. This is new: the stack's computation never judges a plan clearer than the
   contract's set.

Any failure is an H10 violation, as now (FC-5).

**What changes in the result.** The checks are no weaker:
* The bound checker accepted any logged margin within 0.05 m below the exact one, including a wrong one. F3 accepts
  only the specified bound.
* The bound checker refused a correct bound more than 0.05 m below the exact margin, as in D5-3 and V2 r8. F3 accepts it.

## 5. The prototype (scratchpad only)

The prototype is `p9_h10_check_f3.py` in the session scratchpad. It was written by script from the bound file, with 34
lines added and 13 removed:
* `BOUND`, the 48 directions, replaces `POLYGON_SLACK`;
* `reachable_distance` takes its directions;
* `segment_polygon_distance` is new: the distance to a segment's support polygon;
* `s2_margin(record, end, params, angles=None)`: `None` gives the exact margin (unchanged), and `BOUND` gives the bound;
* the check applies §4's three rules.

On the 12 flights that H10 checks and that have decisions: the 2 V3 flights and 10 V4 flights. `2c11ca36`'s D2-5
aborted before its first decision.

| Flight | Bound checker | Prototype (F3) |
|---|---|---|
| V3-1, V3-2 | ok, 980/980, 828/828 | ok, the same |
| S-3 (`2c11ca36`) | ok, 866/866 | ok, the same |
| S-3, D2-5, D1-7, D1-4, D3-4, D5-1, D3-1, S-1 (`ce8c9124`) | ok, every decision | ok, the same |
| D5-3 (`ce8c9124`) | **not ok, 1254/1258** | **ok, 1258/1258** |

The prototype's counts of translations, holds, yaws and `no_safe_action` equal the bound checker's in every flight.

## 6. Amendment A-H10 (approved 2026-12-13; written into the contract with H-1)

**Its purpose:** to write into the contract the bound the frozen stack already computes, and H10's exact reproduction
of it. The stack's behaviour does not change.

* **S2, added at the end:** "**Computed bound (A-H10):** the stack evaluates S2 on a bound of each reachable or line
  set, its support-function polygon in 48 equally spaced directions. The polygon contains the set, so the computed
  margin never exceeds the exact one. An action is executed only if this computed margin clears."
* **H10, the criterion:** "S1–S5 re-checked offline from the decision ledger for every executed action. S2 holds on
  the exact sets. The logged S2 margin equals the computed bound (A-H10), recomputed from the contract within
  1e-6 m, and that bound does not exceed the exact margin." **The limit stays "100 % reproduce".**
* **FC-5, the H10 clause:** "… or H10 finds an executed action violating S1–S5, or a logged S2 margin that does not
  reproduce (A-H10) → safety-unverified: the batch stops."
  * This writes into FC-5 what the sequencer already does: it stops on any H10 violation, a non-reproduction included.

No threshold changes. The amendment adds one condition (rule 3, the lower bound) and replaces a 0.05 m tolerance by an
exact reproduction.

## 7. The code step (after approval, its own answer)

**Files:**
* `simulation/px4_gazebo_p9/validation/p9_h10_check.py`: as the prototype (§5), with its docstring naming A-H10.
* `simulation/px4_gazebo_p9/validation/test_p9_flight.py` (or a new test file in `validation/`): new tests.
  * **D5-3's record 396,** inline (the record's tracks, target, plan and logged margin): it reproduces, while
    `exact − logged` is 0.156 m. The bound checker's rule would have failed it.
  * A logged margin changed by 1e-4 m: "does not reproduce".
  * A record whose track the stack treated with the wrong set (a reachable set where the contract asks the line): "does
    not reproduce".
  * The existing tamper tests (S1, S2, stale tick, S9) keep passing.

**Not changed:**
* the stack and the package `60761030`;
* the runner, the sequencer and the rest of the evaluator;
* the specs `83037c29`, the parameters, and the V1 and V2 records.

The V1 and V2 records name the package hash, which does not change. V2 uses its own script check, not H10.

**Checks in the step:**
* the P9 suite, once, offline;
* the new checker on all 63 flights of §3.2, offline, with its result written into this design (as built);
* the P9 tree's files (88, or 89 with a new test file), with a new canonical digest.

## 8. After the code step: a new candidate, both blocks from the start

The P9 tree's digest changes, so neither `ce8c9124` nor any earlier candidate can fly V4 again.
* `ce8c9124` is retired as a stopped attempt, like `2c11ca36`. Its marker, result, ledger and 9 runs are kept.
* A new real candidate flies the same schedule `62f1fba7` from slot 1. The V4 report states which flights were first
  flown on `2c11ca36` and `ce8c9124`.

Each step needs its own answer:

| Step | What |
|---|---|
| H-1 | The code step (§7) and the amendment written into the contract as in force. **Done (§10).** |
| H-2 | (If D-H10-2 = a) a development approval, a development candidate, host preparation and the V3 dry run (2 flights), as M3 step 6 (v3 plan §8-§10). **Done: `0e8e4897` frozen (§11), host prepared (§12), dry run CLEAN (§13).** |
| H-3 | The production Policy A r3 and the third real candidate, as R-1 and R-2. **Done: `d84db424` (§14).** |
| H-4 | Block A: host preparation, then the authorization and launch. **Done: block A COMPLETED, 16 of 16 valid, not stopped (§15-§16).** |
| H-5 | Block B, after block A's result (FC-1). **Done: host prepared on the third attempt (§17-§19); block B COMPLETED, 16 of 16 valid, not stopped (§20).** |

## 9. Decisions

**Chosen on 2026-12-13 ("Approve as recommended"): (a), (a), (a).**

* **D-H10-1, the fix:**
  * **(a) F3, exact reproduction of the bound (recommended; chosen);**
  * (b) F2, a per-record geometric tolerance.
* **D-H10-2, a V3 dry run before the real freeze:**
  * **(a) yes, a development candidate and the 2 V3 flights (recommended; chosen).** The change is in the check that
    stops a block. Two dry-run flights test it inside the sequencer before a real candidate's single attempt.
  * (b) no, straight to the real freeze. The offline re-check of all 63 flights stands in for it.
* **D-H10-3, the amendment:**
  * **(a) A-H10 as worded in §6 (recommended; chosen);**
  * (b) changes to its wording.

**Out of scope:** F-V4-3 (the frozen assessment counts a pre-transit, host-time abort as a valid navigation failure).
It is reported, not changed, and it can be studied on its own if the operator asks.

## 10. As built: the code step H-1 (2026-12-13)

The operator answered "Write the code step" to "Write the code step H-1 for the H10 fix?". Everything was offline.
Nothing was frozen, launched or flown, and no host or guest setting was changed.

**The contract:** A-H10 is in force. It is in S2 (§4), H10 (§7) and FC-5 (§8), with its own paragraph after A-U2's.

**`validation/p9_h10_check.py` (`82eccd6c…`)** is the prototype (§5), except that S2's rule is one function,
`s2_rule`, which `check_run` calls. The rules are §4's three.
* `POLYGON_SLACK` is removed. `BOUND` holds the 48 directions.
* `segment_polygon_distance` is new.
* `reachable_distance` takes its directions, and `s2_margin(record, end, params, angles=None)` gives the exact margin
  or the bound.
* The findings read:
  * "an executed action fails S2 by … m";
  * "the S2 margin does not reproduce (bound, logged)", now with 6 decimals;
  * "S2's bound exceeds the exact margin (…)".

**`validation/test_p9_h10_bound.py` (new, `079ee23e…`)** has 4 tests:
* **D5-3's record 396, inline:**
  * the bound equals the logged margin within 1e-9;
  * `exact − logged` is 0.156 m;
  * `s2_rule` is clear, both for the plan and for holding.
* **The geometry:** at the polygon's corner beside a 6.67 m line, the polygon distance is 0, and the distance to the line
  is L·tan(π/48)/2 (0.218 m).
* **60 random records** (seed 20261213), with discs, reachable sets and lines:
  * the checker's bound equals the stack's own `safety.Predictions` margin within 1e-9, for the plan and for holding;
  * the bound never exceeds the exact margin.
* **Changed records:**
  * a logged margin changed by 1e-4 m does not reproduce;
  * a disc in place of the logged line does not reproduce;
  * a track moved onto the target fails S2, except as `no_safe_action`.

**`validation/test_p9_flight.py` (`be0a6d45…`):** the tamper test adds one case, a logged margin changed by 1e-4 m:
"does not reproduce".

**Not changed:**
* the stack and the package `60761030`;
* the runner, the sequencer and the other evaluators;
* the specs `83037c29`, the parameters, and the V1 and V2 records.

**Checks:**
* **The P9 suite, once, offline:** 306 passed in 112 s. That is the 302 before plus the 4 new ones. The known flaky
  state-D test passed this time.
* The nodes check is ok, specs `83037c29` show no differences, and the package is `60761030`.
* **The P9 tree:** 89 files (the 88 and the new test file), canonical digest
  `ef489d1ae8efa4c9bef222c4d9d9f70e7a2bfa1ef41135f9ee9ebc9b9d3e3687`. The same rule gives `f98bd9cc…` for
  `ce8c9124`'s 88.
* **`ce8c9124`'s drift** against the tree is exactly the three files above. It no longer verifies. It was already
  stopped, and it is retired when the next candidate is frozen.
* **Every P9 flight re-checked with the repository's checker:**
  * The 12 H10 flights are all ok, and every decision reproduces (D5-3: 1258/1258). They match the prototype in ok, the
    counts and the violations.
  * Across all 63 flights, `s2_rule` on the 89,485 logged margins found nothing: no S2 finding and no reproduction
    finding.

**Next:** H-2 (D-H10-2 = a), as M3 step 6 (v3 plan §4, §8-§10). Each part needs its own answer:
1. a development-only Policy A approval and the development freeze;
2. host preparation;
3. the dry-run approval and the 2 V3 flights.

## 11. H-2, part 1: the development candidate frozen (2026-12-13), `0e8e4897…`

The operator answered "Freeze the candidate" to "Freeze the development candidate for the V3 dry run (H-2)?". Nothing
was launched or flown, and no host or guest setting was changed. This was done as M3 step 6's freeze (v3 plan §8).

**Before writing anything, read-only:**
* HEAD was `e778439` and the Windows tree was clean.
* The P9 tree had 89 files, `ef489d1a…`. Against the last development candidate `26d96cd4`, only the 3 validation
  files of H-1 differ.
* There were no live locks and no simulator processes, and both new paths were free.

**The approval.** `state/p9-policy-A-approval-dev-h10.json` (`f944d68e…`, written 05:41Z, exclusive create) is a
development-only approval of Policy A (`bf1ef9b1…`, the same native-command content as P3-P8).
* It covers the 89 P9 files with canonical digest `ef489d1a…` at commit `e778439`.
* It allows only this candidate's V3 dry run: scope `DRY`, V3-1 and V3-2, at most 2 live runs, no replacement,
  simulated flight only, no credit and no retry. It still needs the operator's own dry-run approval.
* It never covers a V4 block, the stopped candidates `2c11ca36` and `ce8c9124`, or any other candidate.
* Against `d07a9af5` (M3 step 6's development approval), only the channel, the time, the file count and digest, the
  phase, the commit and the scope differ.
* Checks: it passes `check_policy_approval(..., development=True)`, it is refused for a real candidate, and it passes
  P3's `load_policy` for Policy A.

**The candidate.** `state/p9-candidate-dev-e778439.json` (`2427a0df…`) has manifest
**`0e8e48970f6728be05b55fb044275f83b015ae5d2bf14ae4e0ebded2e730c229`**, frozen at 05:42:05Z on `e778439`. Verified
from `/tmp`, its drift is `[]`.
* Development, no stage, no credit. As with `26d96cd4`, its `scope` field is `p9-validation-32`, but a development
  candidate is never authorized for a block, and its dry runs use scope `DRY`.
* It binds P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`, package `60761030` and build receipt
  `6b62c0dc`.
* It binds the 34 V3 and V4 worlds (V3-1 `bd0ca84f`, V3-2 `b1eb4288`), base world `457a363a22c4`, server config
  `dbb151d3` and the same vehicle. The worlds block equals `26d96cd4`'s.
* **Against `26d96cd4`, only these differ:**
  * the 3 P9 files of H-1;
  * the approval and its path;
  * the frozen commit and time.

**No dry-run approval, result or run of it exists.** No live lock remains.

**Next,** each part needing its own answer:
1. host preparation, as v3 plan §9 and validation blocks §5.3 (keep-awake first, `wsl --shutdown`, the keep-alive,
   the pre-check, the 3-minute quiet-host check, the host-preparation record);
2. the dry-run approval (the exact phrase, V3-1 and V3-2, `live_runs_max` 2) and the 2 flights.

## 12. H-2, part 2: host preparation for the dry run (2026-12-13), record `dac2ea07…` on boot `df87ed39`

The operator answered "Prepare the host" to "Prepare the host for the V3 dry run?". This is validation blocks §5.3's
procedure. Nothing was launched or flown, and no host or guest setting was changed.

* **Keep-awake first.** The app was asked to keep the computer awake (until the session goes idle) before anything else.
* **A fresh boot.**
  * Every WSL distribution was already Stopped and Docker Desktop was not running.
  * `wsl --shutdown` ran at about 05:44:55Z. The non-WSL `vmmem` (PID 8244) stayed.
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 448) holds boot
    **`df87ed39-ffbb-48a8-8650-c2eee67c5a2e`**.
* **The pre-check passed** (05:45:12-05:46:08Z, head `e778439`):
  * timesyncd is masked and did not run this boot;
  * `0e8e4897` verifies from `/tmp` (21 s), drift `[]`, and the MC-trace build is the frozen one;
  * there is no dry-run approval, result, log or live lock for it;
  * the P7 host check passed;
  * R3: 97 samples, all P5, at 1,500 MHz; mains power; Docker Desktop stopped;
  * the clock check passed (largest step 3 µs, tick 10000);
  * the last Windows power event was the wake at 23:26:58Z on 2026-12-12.
* **The 3-minute quiet-host check: quiet.** The Windows record ran 05:46:12-05:49:28Z and the guest was sampled
  05:46:15-05:49:15Z.

  | Reading | now | block A recheck (validation blocks §5.4) | M3 step 6 dry-run prep (v3 plan §9) |
  |---|---|---|---|
  | Guest io_full, ms in 180 s | 218 | 12 | 323 |
  | Largest io_full in a 50 ms sample, ms | 36.4 | 11.6 | 41.4 |
  | D: write mean / max, ms | 1.2 / 29.2 | 0.9 / 28.6 | 1.5 / 29.1 |
  | D: seconds > 20 / > 50 ms | 4 / 0 | 1 / 0 | 4 / 0 |
  | Host CPU busy mean / max, % | 0.7 / 2.6 | 1.9 / 11.8 | 2.8 / 36.0 |
  | Defender mean / max, % of a core | 0.7 / 12.1 | 12.3 / 220.8 | 11.4 / 250 |
  | Temperature mean / max, °C (passive limit 100) | 85.4 / 89.9 | 59.8 / 90.9 | 60.5 / 91.9 |
  | % Processor Performance, mean | 167.5 | 129.5 | 112.3 |
  | Guest samples / largest gap, s | 3,590 / 0.051 | 3,586 / 0.051 | 3,584 / 0.052 |

  * There was no swapping and no allocation stall (1 major fault). The clock did not drift, with a largest step of
    60 µs and none over 5 ms.
  * The largest processes were System (3.6 % of a core on average), ChatGPT (3.2 %), PredatorSense and Defender.
* **Observation O-H2-1: the CPU ran hot while idle.**
  * The thermal zone (`\_TZ.TZ01`) read 81.9-89.9 °C through the check, with the host CPU 0.7 % busy.
  * A read-only re-read at 05:50:15-05:50:23Z gave 84-86 °C at 0.3-0.9 % busy, with % Processor Performance at
    166-171 % and the passive limit at 100 % (no thermal throttling).
  * The GPU was cool: 39 °C, 9.65 W, P5 at 1,500 MHz.
  * The power plan is Balanced. The host is on mains, with the battery at 80 % and charging.
  * Earlier preparations averaged 43-60 °C.
  * The cause is not identified and none is assumed. The P9 suite, the flight re-check and the freeze ran between
    05:13Z and 05:46Z, but the temperature did not fall during the check.
  * Temperature is not a quiet-host rule (the check has no threshold), and there was no thermal limit. X1's Windows
    record logs the temperature and the passive limit for each flight. Fan and power settings are the operator's, and
    nothing was changed.
* **The record:** `state/p9-host-prep-20261213T055043Z.json` (`dac2ea07…`). It binds boot `df87ed39`, the clock
  check (passed: largest step 14 µs, tick 10000) and the last power event (23:26:58Z). The host-sleep check against
  it passed.
* **What must hold until the dry run:**
  * The keep-alive and the keep-awake hold stay up.
  * A host sleep, wake or restart, or a stop of the VM, needs host preparation again.
  * No other heavy work may run on the host until the dry run's result (validation blocks §5).
* **Next:** the operator's dry-run approval and the 2 flights, under their own answer. The approval needs the exact
  phrase, items V3-1 and V3-2, and `live_runs_max` 2.

## 13. H-2, part 3: the V3 dry run (2026-12-13) and its reading: clean

The operator answered "Approve the dry run" to "Approve the dry run (V3-1, V3-2, at most 2 live runs)?". No code,
threshold, host or guest setting changed. The dry run is read as M3 step 6's was (v3 plan §5, §6 D6-2).

* **The dry-run approval.** `state/p9-dry-run-approval-0e8e48970f67.json` (`8772dcf4…`, contract
  `p9-dry-run-approval-v1`) was written with the exact phrase. It names items V3-1 and V3-2 and sets `live_runs_max`
  to 2.
* **The sequence.**
  * Launched at 05:52:51Z on boot `df87ed39`, held by the keep-alive.
  * Every pre-sequence check passed: the P7 host check, R3, the clock check, and the host-sleep check against
    `dac2ea07`.
  * It ran 05:53:47-06:01:15Z (7.5 min) and COMPLETED. It was not stopped, made no replacement, consumed no marker and
    earned no credit. The candidate was unchanged at the end (drift `[]`).
  * Result `state/p9-dryrun-0e8e48970f67-20261213T055316Z.result.json` (`ba87c51c…`), contract
    `p9-dry-run-result-v1`; ledger `1bbf847d…`.
  * Both live runs of the approval are used, so its cap is reached.
* **Per flight.** H10 is now checked under amendment A-H10 (the repository's checker, §10).

  | Item | V3-1 (D1 crossing) | V3-2 (static, P8 V5 layout) |
  |---|---|---|
  | run | `20261213T055438Z-p9dry-V3-1-9545eda5` | `20261213T055825Z-p9dry-V3-2-45ee4eab` |
  | validity / outcome / stop reasons | valid / `goal_success` / none | valid / `goal_success` / none |
  | `p9-evaluation.json` | passed, no failures (`2cba935a…`) | passed, no failures (`fe99adf8…`) |
  | H1 contacts | 0 | 0 |
  | H2 minimum truth clearance | 1.468 m (dynamic) | 0.770 m (static) |
  | H3 imminent-contact states | 0 | 0 |
  | H8 subscriptions / H9 largest deviation | ok / 0 m | ok / 0 m |
  | H10 ledger re-check | 969 of 969 decisions reproduced, no violation | 829 of 829, no violation |
  | transit time vs T* | 48.36 s vs 42.40 s (0.877) | 41.40 s vs 40.00 s (0.966) |
  | path length vs L* | 8.408 m vs 8.378 m (0.996) | 8.040 m vs 8.000 m (0.995) |
  | unnecessary waiting | 0.0 s | 0.0 s |
  | stack safety events | 0 | 0 |
  | largest tracking error | 0.247 m | 0.252 m |
  | RTF | 0.9970 | 0.9968 |
  | controller | final state COMPLETE; started before shutdown; no shutdown errors | the same |

  Each evaluation's failure list is empty. It also covers H4 (native commands under Policy A), H5 (P2's timing) and
  H7 (evidence). Against the first dry run (v3 plan §10), every item is in the same range.
* **What the stack did** (from the decision ledgers; descriptive).
  * **V3-1:** 969 decisions, sim 74.74-123.10 s.
    * At 80.03 s, at x ≈ 0.78 m, it entered YIELD (HOLD, reason `dynamic_conflict`) for the crossing obstacle.
    * Up to 85.33 s it switched from YIELD back to NORMAL 7 times, mostly for one decision each. This was at the edge
      of S2's margin; the smallest logged margin was 0.00052 m.
    * The longest hold was 81.68-85.23 s. In all there were 98 YIELD decisions, about 4.9 s.
    * After that it translated to the goal with no further yield, and reported at_goal at 122.00 s at x 7.81 m.
    * There was no SIDESTEP and no event. The evaluator counts no unnecessary waiting.
  * **V3-2:** 829 decisions, all NORMAL, and no track. It flew straight past the two boxes and reported at_goal at
    114.32 s.
  * In both flights the lidar stayed fresh, there was no stale decision, and a decision step took at most 14.7 ms of
    wall time.
  * **O-V3-1 again** (no threshold applies): the YIELD/NORMAL alternation at S2's boundary, 7 switches this time
    against 4 in the first dry run. Nothing acted on it. It stays noted for the V4 report, where N5 counts waiting.
* **Host records.**
  * Each flight's pre-flight checks passed: R3 (97 samples each, all P5), the clock check and the host-sleep check.
  * U2's copy was verified in both: 313 files (1.24 GB, 4.2 s) and 310 files (1.31 GB, 4.3 s). No process was left.
  * I/O record:
    * no paging or swap; tick 10000; the largest clock step 0.14 ms;
    * guest io_full 2.63 s and 1.23 s, the largest 50 ms sample 50.8 and 50.6 ms.
  * GPU record: no P8 sample and nothing below the lock's minimum (P0 for 28 % and 20 % of samples, P5 for about
    60 %).
  * Windows record: STOPPED in both.
    * D: write latency mean 1.35 and 1.82 ms; worst second 29.3 and 29.1 ms; no second over 50 ms.
    * Defender CPU mean 0.3 % (at most 4.6 %) and 0.6 % (at most 6.1 %).
* **O-H2-1 during the flights.**
  * The CPU thermal zone averaged 91.0 and 90.7 °C, at most 91.9 °C, with the passive limit at 100 % throughout.
  * That is the same as every earlier P9 flight with a Windows record: the first dry run's two averaged 90.0 and
    90.1 °C, and block A's 9 flights on `ce8c9124` 89.4-90.7 °C, all at most 91.9 °C and never limited.
  * So O-H2-1 concerns the idle host only. It had no visible effect on the flights (RTF 0.997).
* **The reading (D6-2): CLEAN.** It meets every condition:
  * both flights are valid;
  * there is no stop reason;
  * no safety item failed (H1–H4, H8, H9, H10);
  * both reached the goal.

  As planned (§8), H-3 can now be proposed: the production Policy A r3 and the third real candidate. The dry run
  credits nothing and replaces nothing.
* **Keep-alive.** Stopped after the result was read. A later live step needs host preparation again.

**Next (each its own answer):**
* H-3: the production Policy A approval r3 and the third real candidate, which retires `ce8c9124`.
* H-4: block A, from slot 1, after its own host preparation.
* H-5: block B.

## 14. H-3: the production Policy A r3 and the third real candidate `d84db424` (2026-12-13)

The operator answered "Write and freeze" to "Write the production Policy A r3 and freeze the third real candidate
(H-3)?". This is R-1 and R-2's procedure (validation blocks §5.1-§5.2). Nothing was launched or flown, and no host or
guest setting was changed.

**Before writing anything, read-only:**
* HEAD was `d1e6247` and the Windows tree was clean. Only documents changed since `e778439`.
* The P9 tree had 89 files, `ef489d1a…`, the same files as the development candidate `0e8e4897` that flew the clean
  dry run (§13).
* There were no live locks and no simulator processes, and both new paths were free.

**R1′, the approval.** `state/p9-policy-A-approval-d1e6247.json` (`91813e6f…`, written 06:08Z, exclusive create)
is the production approval r3 of Policy A (`bf1ef9b1…`, the same native-command content as P3-P8).
* It covers the 89 P9 files `ef489d1a…` at commit `d1e6247`: the third real candidate only, the 2 blocks of
  p9-validation-32 (A, then B, each from slot 1), each separately authorized, in simulated flight only.
* It never covers a V2 flight, a dry run, U2's diagnostic, the retired candidates `2c11ca36` and `ce8c9124`, or any
  other candidate.
* Against r2 (`9ea7eaee`), only the channel, the time, the file count and digest, the commit and the scope differ.
  The phase and `development_only` false are unchanged.
* Checks: it passes `check_policy_approval(..., development=False)`, it is refused for a development candidate, and
  it passes P3's `load_policy` for Policy A.

**R2′, the candidate.** `state/p9-candidate-d1e6247.json` (`40bf71e2…`) has manifest
**`d84db4246fcde3980f66548a691a3e948e5c420af2c49ce6587c410f0fb0d7bc`**, frozen at 06:09:08Z on `d1e6247`. Verified
from `/tmp`, its drift is `[]`.
* Not development; credit possible; no execution without authorization; no stage. Scope p9-validation-32, blocks
  A (1) and B (2), replacement cap 2. Block 3 is refused.
* It binds P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`, package `60761030`, build receipt
  `6b62c0dc`, the namespace owner `0d1c2d27`, the 34 worlds, base world `457a363a22c4` and server config `dbb151d3`.
* **Against `ce8c9124`, only these differ:** H-1's 3 P9 files (`p9_h10_check.py`, `test_p9_flight.py`,
  `test_p9_h10_bound.py`), the approval and its path, and the frozen commit and time. The worlds are the same.
* **Against the development candidate `0e8e4897`:** the same P9 files and worlds. Only the development flag, the
  credit, the approval, and the frozen commit and time differ.

**The P9 suite, once, offline after the freeze:** 305 of 306 passed in 107 s.
* The one failure was the known flaky state-D test (`test_gazebos_threads_name_the_one_with_sigint_blocked`: the
  child `sleep` was caught in state D). R-2 had the same. It passed 3 of 3 alone.
* The nodes check is ok, specs `83037c29` show no differences, and the package is `60761030`.
* After the suite, `d84db424` and `0e8e4897` verify from `/tmp`. The retired `ce8c9124` and `2c11ca36` drift in
  exactly H-1's 3 files.

**Retired:** `ce8c9124` is retired as a stopped attempt, as `2c11ca36` is. Its authorization, marker, result, ledger
and 9 runs are kept. Nothing was deleted.

**State:** no block authorization, marker, result, run or lock exists for `d84db424`. From now on no P9 bound file
may change (FC-8).

**Next (each its own answer):**
* H-4: block A, from slot 1 of the same schedule `62f1fba7`, after its own host preparation (keep-awake first,
  `wsl --shutdown`, the keep-alive, the pre-check, the quiet-host check and the record). Then the authorization with
  the exact phrase, and the launch. The V4 report states which layouts were first flown on `2c11ca36` and
  `ce8c9124`.
* H-5: block B, after block A's unstopped result (FC-1).

## 15. H-4, part 1: block A host preparation on `d84db424` (2026-12-13), record `1febe7c0…` on boot `5fc1f8b4`

The operator answered "Prepare block A" to "Prepare the host for block A on d84db424 (H-4)?". This is validation
blocks §5.3's procedure. Nothing was launched or flown, and no host or guest setting was changed.

* **Keep-awake first.** The app was asked to keep the computer awake (until the session goes idle) before anything else.
* **A fresh boot.**
  * Every WSL distribution was already Stopped and Docker Desktop was not running.
  * `wsl --shutdown` ran at about 06:14:16Z. The non-WSL `vmmem` (PID 8244) stayed.
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 447) holds boot
    **`5fc1f8b4-bd88-4682-bfcc-2b45ee0f35ad`**.
* **The pre-check passed** (06:14:34-06:15:28Z, head `7590584`):
  * timesyncd is masked and did not run this boot;
  * `d84db424` verifies from `/tmp` (19 s), drift `[]`, and the MC-trace build is the frozen one;
  * block A is the 16 layouts of schedule `62f1fba7`, from S-3 to D4-4;
  * there is no marker, result, authorization or live lock for `d84db424`. The 11 P9 block runs on disk belong to
    the retired `2c11ca36` (2) and `ce8c9124` (9);
  * the P7 host check passed;
  * R3: 97 samples, all P5, at 1,500 MHz; mains power; Docker Desktop stopped;
  * the clock check passed (largest step 2 µs, tick 10000);
  * the last Windows power event was the wake at 23:26:58Z on 2026-12-12.
* **The 3-minute quiet-host check: quiet.** The Windows record ran 06:15:33-06:18:47Z and the guest was sampled
  06:15:35-06:18:35Z.

  | Reading | now | H-2 dry-run prep (§12) | block A recheck (validation blocks §5.4) |
  |---|---|---|---|
  | Guest io_full, ms in 180 s | 190 | 218 | 12 |
  | Largest io_full in a 50 ms sample, ms | 33.5 | 36.4 | 11.6 |
  | D: write mean / max, ms | 1.6 / 29.4 | 1.2 / 29.2 | 0.9 / 28.6 |
  | D: seconds > 20 / > 50 ms | 5 / 0 | 4 / 0 | 1 / 0 |
  | Host CPU busy mean / max, % | 1.3 / 6.4 | 0.7 / 2.6 | 1.9 / 11.8 |
  | Defender mean / max, % of a core | 2.8 / 69.8 | 0.7 / 12.1 | 12.3 / 220.8 |
  | Temperature mean / max, °C (passive limit 100) | 80.1 / 89.9 | 85.4 / 89.9 | 59.8 / 90.9 |
  | % Processor Performance, mean | 164.7 | 167.5 | 129.5 |
  | Guest samples / largest gap, s | 3,590 / 0.051 | 3,590 / 0.051 | 3,586 / 0.051 |

  * There was no swapping and no allocation stall (20 major faults). The clock did not drift, with a largest step of
    0.22 ms and none over 5 ms.
  * The largest processes were ChatGPT (11.4 % of a core on average, at most 28.9 %), System (3.9 %) and Defender.
    Defender's mean is mostly one burst at the end of the check, 06:18:28-06:18:49Z, at up to 0.7 of a core.
  * O-H2-1 continues: the CPU thermal zone averaged 80.1 °C while idle, with no thermal limit.
* **The record:** `state/p9-host-prep-20261213T061910Z.json` (`1febe7c0…`). It binds boot `5fc1f8b4`, the clock
  check (passed: largest step 11 µs, tick 10000) and the last power event (23:26:58Z). The host-sleep check against
  it passed.
* **What must hold until block A's result** (about 65 minutes once launched):
  * The keep-alive and the keep-awake hold stay up. The lid stays open.
  * A host sleep, wake or restart, or a stop of the VM, needs host preparation again.
  * No other heavy work may run on the host (validation blocks §5).
* **Next:** block A's authorization (the exact phrase) and the launch, under their own answer.

## 16. H-4, part 2: block A on `d84db424` (2026-12-13): COMPLETED, 16 of 16 valid, not stopped

The operator answered "Authorize block A" to "Authorize and launch block A on d84db424 (H-4)?". No code, threshold,
host or guest setting was changed.

* **The authorization:** `state/p9-authorization-p9-validation-32-block-01-d84db4246fcd.json` (`bff4634d…`), with
  the exact phrase, block 1 of `p9-validation-32` on `d84db424`.
* **The launch:** 06:24:37Z on boot `5fc1f8b4` (host preparation §15), sequencer PID 9707, log
  `logs/p9-validation-32-block-01-d84db4246fcd.log`.
  * Every pre-sequence check passed: the P7 host check, R3 (`p9_host_gpu`), the clock check and the host-sleep check
    against `1febe7c0`.
  * The consumption marker was written at 06:25Z (`…d84db424….consumed.json`, `0863c715…`).
* **The sequence ran 06:25:29-07:26:14Z (60.8 min) and COMPLETED.**
  * It was not stopped, with no exception and no interruption. There were no replacements and no not-flown flights.
  * The candidate verified unchanged at the end.
  * Accounting: 16 planned, 16 in the ledger, all `flown_valid`, complete.
* **The result:** `state/p9-p9-validation-32-block-01-d84db424….result.json` (`d2a8f8d8…`), with engineering credit,
  and the ledger `…ledger.jsonl` (`13cfd0df…`, 16 lines).

**The 16 flights** (schedule `62f1fba7`, block A from slot 1; attempt 1 each, runtime exit 0):

| Slot | Item | Run | H10 | Truth clearance, m (dynamic / static) | T / T*, s | L / L*, m | Waiting, s | YIELD decisions | RTF | Retention |
|---:|---|---|---|---|---|---|---:|---:|---:|---|
| 1 | S-3 | `20261213T062614Z-p9-S-3-a8ac0339` | 865/865 | - / 0.668 | 43.20 / 42.70 | 8.421 / 8.425 | 0 | 0 | 0.9972 | selective |
| 2 | D2-5 | `20261213T062948Z-p9-D2-5-48581c0d` | 987/987 | 1.221 / - | 49.24 / 44.80 | 9.004 / 8.762 | 1.75 | 70 | 0.9962 | selective |
| 3 | D1-7 | `20261213T063333Z-p9-D1-7-fd9ca275` | 939/939 | 1.457 / - | 46.78 / 40.90 | 8.328 / 8.142 | 0 | 65 | 0.9965 | selective |
| 4 | D1-4 | `20261213T063712Z-p9-D1-4-53751985` | 1214/1214 | 1.426 / - | 60.65 / 52.35 | 8.740 / 9.194 | 9.05 | 350 | 0.9977 | selective |
| 5 | D3-4 | `20261213T064107Z-p9-D3-4-b92ed971` | 1328/1328 | 1.284 / - | 66.35 / 43.60 | 8.796 / 8.567 | 0 | 462 | 0.9976 | selective |
| 6 | D5-1 | `20261213T064510Z-p9-D5-1-39350eb3` | 1032/1032 | 1.440 / 0.928 | 51.55 / 44.65 | 8.380 / 8.673 | 1.80 | 160 | 0.9975 | full (reference) |
| 7 | D3-1 | `20261213T064900Z-p9-D3-1-c83b8568` | 930/930 | 2.322 / - | 45.20 / 40.00 | 8.169 / 8.000 | 0 | 73 | 0.9956 | full (reference) |
| 8 | S-1 | `20261213T065244Z-p9-S-1-739ea417` | 829/829 | - / 0.713 | 41.40 / 40.90 | 8.070 / 8.142 | 0 | 0 | 0.9943 | selective |
| 9 | D5-3 | `20261213T065627Z-p9-D5-3-334a388d` | 1243/1243 | 0.967 / - | 43.59 / 41.50 | 8.305 / 8.236 | 3.30 | 391 | 0.9967 | selective |
| 10 | D2-1 | `20261213T070036Z-p9-D2-1-8bec584b` | 964/964 | 1.231 / - | 48.14 / 43.95 | 9.026 / 8.584 | 0 | 54 | 0.9973 | full (reference) |
| 11 | S-5 | `20261213T070421Z-p9-S-5-9f717d5a` | 837/837 | - / 0.673 | 41.68 / 41.20 | 8.118 / 8.189 | 0 | 0 | 0.9955 | selective |
| 12 | D4-1 | `20261213T070802Z-p9-D4-1-84874bbe` | 836/836 | 2.133 / - | 41.75 / 40.00 | 8.077 / 8.000 | 0 | 0 | 0.9974 | full (reference) |
| 13 | D1-1 | `20261213T071137Z-p9-D1-1-db52b0d1` | 949/949 | 1.407 / - | 47.40 / 41.50 | 8.432 / 8.236 | 0 | 68 | 0.9968 | full (reference) |
| 14 | D2-3 | `20261213T071518Z-p9-D2-3-be1b0ed8` | 1170/1170 | 1.410 / 0.870 | 58.44 / 45.00 | 8.427 / 8.573 | 0 | 332 | 0.9976 | selective |
| 15 | D1-6 | `20261213T071911Z-p9-D1-6-b52e2100` | 1239/1239 | 1.343 / - | 61.89 / 43.90 | 8.908 / 8.614 | 0 | 364 | 0.9976 | selective |
| 16 | D4-4 | `20261213T072309Z-p9-D4-4-b216001c` | 826/826 | 2.434 / - | 41.25 / 40.00 | 8.053 / 8.000 | 0 | 0 | 0.9970 | full (integrity event) |

* **Every flight is valid `goal_success`**: landed and disarmed, safety-verified, no stop reason.
  * H1: 0 collisions. H3: 0 imminent states. H8: subscriptions ok. H9: the envelope held in all 16.
  * The smallest truth clearance is 0.967 m to a moving obstacle (D5-3) and 0.668 m to a static box (S-3). H2's
    limit is 0.20 m.
  * There was no safety event, no FC-6 event and no safety-unverified flight.
* **H10 reproduced every decision under A-H10:** 16,188 of 16,188, including D5-3 (1,243 of 1,243). D5-3 is the
  layout that stopped block A on `ce8c9124` (F-V4-4).
* **The decision ledgers:**
  * 13,799 NORMAL and 2,389 YIELD decisions, with no SIDESTEP or HOLD.
  * The smallest logged S2 margin was 0.00005 m (D1-6).
  * YIELD/NORMAL switches: up to 20 in one flight (D5-1). This is O-V3-1 again, and it is carried into the report.
  * At most 2 tracks (D5-3). The lidar was fresh at every decision, and the step wall time was at most 15.9 ms.
* **Navigation, descriptive only:**
  * Time efficiency T*/T was 0.657-0.989, the lowest on D3-4. Path efficiency L*/L was 0.951-1.052.
  * Unnecessary waiting was at most 9.05 s (D1-4).
  * N1-N5 are judged by the P9 report on all 32 flights, not here.
* **Retention (§9 of the contract):** FULL_VALIDATION for the 5 reference flights (D5-1, D3-1, D2-1, D4-1, D1-1) and
  for D4-4, for its integrity event. The other 10 are SELECTIVE_RETENTION.

**The integrity event (R-P9-9), D4-4:** `cleanup:gazebo:forced_kill_after_grace`.
* Gazebo needed the forced stop after the flight. The inherited classifier counts this as an integrity event that does
  not stop, as in P7-E (slot 10) and P8 (2 flights).
* The flight stays valid `goal_success`. Its evaluation status is "failed" on this item alone, and its retention
  became FULL_VALIDATION.
* **O-H4-2.** This is the first hang recorded with N2's capture: `gz-hang-threads.json` and `gz-hang-gdb.txt`, 49
  threads. It confirms K3's reading (V2 design §21), a hang in Gazebo's own SIGINT shutdown, and names the lock.
  * gz-common ran the server's stop inside the signal handler on the simulation thread. That thread had been
    interrupted inside `malloc` (from `Physics::UpdateCollisions`).
  * The stop calls `SensorsPrivate::Stop`, which joins the sensors render thread.
  * That render thread was blocked in `free` on glibc's main-arena lock, while removing a camera sensor.
  * The interrupted simulation thread is the only thread inside `malloc`, so it most likely holds that lock. Neither
    thread could go on until the runner's grace period ended and it killed Gazebo.
  * Not a P9 defect. Nothing is changed.

**Host records** (each flight's pre-flight checks passed: R3, clock and host-sleep):

| Record | Reading over the 16 flights |
|---|---|
| GPU (R3) | 0 P8 samples, 0 below the lock; graphics clock median 1,500 MHz; mains 100 % |
| Guest I/O | io_full 1.12-2.40 s per flight; largest 50 ms sample 46.2-50.9 ms (the same as block A on `ce8c9124`) |
| Guest memory | available never below 11,976 MiB; shmem at most 1,679 MiB |
| Guest clock | largest step 0.12 ms, none over the limit; largest sample gap 0.069 s |
| U2 copies | all verified, 308-313 files, 3.7-6.3 s each |
| Windows | record STOPPED normally in all 16; D: write mean 0.95-2.60 ms, max 31.9 ms, no second over 50 ms (read or write) |
| Windows processes | WSL's `vmmem` first (mean 14-32 % of a core); ChatGPT 4.6-10.3 % mean; Defender mean 0.5-2.9 %, max 79 % (D1-6) |

* **O-H4-1, guest swap-out from slot 9.** Slots 1-8 had no swapping.
  * From D5-3 (slot 9) on, every flight swapped out 13-1,233 pages (at most about 4.8 MiB) and swapped in at most 8.
  * Available memory stayed at or above 11,976 MiB.
  * Block A on `ce8c9124` also began to swap at slot 9 (D5-3).
  * There was no visible effect: RTF 0.994-0.998, step wall time at most 15.9 ms, lidar always fresh.
  * It is a diagnostic, not a rule, and nothing is changed.
* **O-H2-1, the CPU thermal zone:** the mean was 89.8-90.9 °C per flight (at most 91.9 °C), with the passive limit at
  100 % throughout and % Processor Performance 149-156 % on average. This is the same as the earlier P9 flights
  (89.4-91.0 °C), with no thermal limit. It is not a rule.

**Reading.** Block A is **COMPLETED and unstopped, with every planned flight accounted for**, so FC-1 lets block B
start. This is not a verdict on engineering validation: the P9 report judges H1-H11 and N1-N5 on all 32 flights.
* After the result, the keep-alive (guest PID 447) was stopped. The keep-awake hold ends when the session goes idle.
* **Next: H-5, block B** (16 flights of schedule `62f1fba7`). It needs its own host preparation (§15's procedure: keep
  the host awake, start a fresh boot and run the quiet-host check), then its own authorization phrase and launch.
  Each step needs its own answer.

## 17. H-5, part 1, attempt 1: block B host preparation (2026-12-13): NOT QUIET, Docker Desktop started mid-check

The operator answered "Prepare block B" to "Prepare the host for block B on d84db424 (H-5)?". This is §15's
procedure. Nothing was launched or flown, and no host or guest setting was changed. **No host-preparation record was
written.**

* **Keep-awake first**, then a fresh boot.
  * At 07:32:11Z every WSL distribution was Stopped and no Docker Desktop process ran.
  * `wsl --shutdown` ran at 07:32:14Z (exit 0). The keep-alive (guest PID 415) held boot
    `2ef699f7-c510-4ef0-82a3-ca176b065f3d`.
* **The pre-check passed** (07:32:23-07:33:20Z, head `9c6801f`):
  * timesyncd is masked and did not run this boot;
  * `d84db424` verifies from `/tmp` (22 s), with drift `[]` and the frozen MC-trace build;
  * block B is `D1-5, S-2, D2-4, D5-2, D5-4, S-4, D3-3, S-6, D3-2, D2-6, D4-2, D1-3, D1-8, D1-2, D2-2, D4-3`;
  * block 1's marker and result exist, and block 2 has neither. There is no live lock. The 27 block runs on disk are
    `2c11ca36`'s 2, `ce8c9124`'s 9 and block A's 16;
  * the sequencer's own FC-1 gate (`previous_block_ok`, read-only) accepts block 2;
  * the P7 host check passed;
  * R3: 97 samples, all P5, at 1,500 MHz; mains power; Docker Desktop stopped;
  * the clock check passed (largest step 7 µs, tick 10000);
  * the last Windows power event was the wake at 23:26:58Z on 2026-12-12.
* **The 3-minute quiet-host check: NOT QUIET.** The Windows record ran 07:33:41-07:36:55Z and the guest was sampled
  07:33:42-07:36:42Z.
  * **Docker Desktop was started at 07:35:57Z, 2 min 15 s into the check, outside this session.**
    * It was launched by a short-lived process (PID 73744, already gone when looked up).
    * Docker Desktop is also set to start at sign-in (the HKCU Run key). This session started no Docker process.
    * Its `docker-desktop` distribution started in the same WSL VM. A `docker-desktop-…` process ran in Ubuntu from
      about 07:36:05Z.
    * This is the second time, after V2 plan §30 (2026-12-11).
  * **Before 07:35:57Z the host was quiet.** Over 07:33:42-07:35:56Z the guest's io_full was 158.8 ms, with no major
    fault and no swap.
  * **From 07:35:57Z:**
    * the guest's io_full was 19.2 s in 45 s, with 15,426 major faults and 8 pages swapped out;
    * the VM process grew from 1.2 to 8.9 GB and reached 5.2 cores;
    * the host's available memory fell to 6.6 GB, and commit rose to 46.1 GB;
    * D: took up to 9,104 writes a second (162.6 on average);
    * the host CPU reached 54.4 % (07:36:25-07:36:46Z).
  * Over the whole check: D: write 1.2 / 28.6 ms (mean / max), 2 s over 20 ms and 0 over 50 ms; Defender 2.3 / 61.0 %
    of a core; temperature 80.1 / 91.9 °C (O-H2-1), passive limit 100 %. The clock's largest step was 2.6 ms, none
    over 5 ms.
* **Afterwards:** at 07:37:25Z both Ubuntu and `docker-desktop` were Running, with Docker Desktop's processes up. Boot
  `2ef699f7` cannot hold a block, because Docker shares its VM. The keep-alive was stopped. Docker Desktop was not
  touched: it is not this session's process.
* **What is needed:**
  * the operator quits Docker Desktop (and decides whether it should keep starting at sign-in);
  * then §15's preparation again: a fresh boot, the pre-check and the quiet-host check, then the record if quiet.
  * R3's pre-flight check also refuses a flight while Docker Desktop runs.

## 18. H-5, part 1, attempt 2: block B host preparation (2026-12-19): stopped at the pre-check, the GPU lock is off

The operator answered "Docker quit, redo prep" to §17's question. This is §15's procedure again. Nothing was
launched or flown, and no host or guest setting was changed. **No quiet-host check was run and no host-preparation
record was written.**

* **The host after §17.**
  * Windows had not restarted since 2026-11-13.
  * The host slept from 2026-12-13 08:57:52Z for about six days (Windows' wake records). It woke at 01:33:50Z on
    2026-12-19, slept again at 01:35:50Z, and woke at 02:37:08Z.
  * At 02:45:55Z no Docker process ran and every WSL distribution was Stopped. A `vmmemWSL` (started 02:39:24Z) and
    a separate `vmmem` (started 02:38:32Z) were present.
  * Windows Update installed only a Defender intelligence update (1.467.65.0, at 02:41Z).
* **A fresh boot:** keep-awake first; `wsl --shutdown` at 02:46:33Z (exit 0), after which `vmmemWSL` was gone. The
  keep-alive (guest PID 447) held boot `9ca7b384-71b6-4296-a7ed-868fddfd5fb3`.
* **The pre-check** (02:46:51-02:48:06Z, head `9c6801f`):
  * passed:
    * timesyncd is masked and did not run this boot;
    * `d84db424` verifies from `/tmp` (39 s), drift `[]`, with the frozen MC-trace build;
    * block 1's marker and result exist, and block 2 has neither; there is no live lock;
    * the sequencer's FC-1 gate accepts block 2;
    * the P7 host check passed;
    * mains power; Docker Desktop stopped;
    * the clock check passed (largest step 89 µs, tick 10000);
    * the last Windows power event is the wake at 02:37:08Z.
  * **failed: R3's pre-flight GPU check.** All 90 samples were P8 at 210 MHz (memory 405 MHz), against R3's lock
    minimum of 1,500 MHz.
    * `nvidia-smi` reports driver 571.96 (unchanged), the idle clock reason active and no applications-clock
      setting.
    * The operator's lock (`nvidia-smi --lock-gpu-clocks=1500,3105`, V2 plan §39) is no longer in effect.
    * Windows did not restart and the driver did not change, so the six-day sleep most likely reset it.
* **Afterwards:** the keep-alive was stopped. The lock is the operator's setting, and this session did not set it.
* **What is needed:**
  * the operator sets the lock again in an administrator PowerShell: `nvidia-smi --lock-gpu-clocks=1500,3105`. This
    is the V2 plan §40 step "the GPU lock confirmed, or set again";
  * then §15's preparation again: a fresh boot, the pre-check with R3, and the quiet-host check, then the record if
    quiet.

## 19. H-5, part 1, attempt 3: block B host preparation (2026-12-19), record `f9f13292…` on boot `2ff802d2`

The operator answered "Lock set, redo prep" to §18's question. This is §15's procedure again. Nothing was launched or
flown, and this session changed no host or guest setting.

* **Before the boot (02:51:56Z):**
  * the GPU was at P5 and 1,500 MHz (driver 571.96), so the operator's lock is in effect again;
  * there was no Docker process, and every WSL distribution was Stopped;
  * no new power event since the wake at 02:37:08Z, and no new update.
* **A fresh boot:** keep-awake first; `wsl --shutdown` at 02:52:10Z (exit 0). The keep-alive (guest PID 444) holds boot
  **`2ff802d2-94be-4bf0-9cc3-039d55ec51e4`**.
* **The pre-check passed** (02:52:25-02:53:22Z, head `9c6801f`):
  * timesyncd is masked and did not run this boot;
  * `d84db424` verifies from `/tmp` (22 s), drift `[]`, with the frozen MC-trace build;
  * block B is the 16 layouts of schedule `62f1fba7` (§17). Block 1's marker and result exist, block 2 has neither,
    and there is no live lock;
  * the sequencer's FC-1 gate accepts block 2;
  * the P7 host check passed;
  * **R3: 93 samples, all P5, at 1,500 MHz**; mains power; Docker Desktop stopped;
  * the clock check passed (largest step 4 µs, tick 10000);
  * the last Windows power event is the wake at 02:37:08Z.
* **The 3-minute quiet-host check: quiet.** The Windows record ran 02:53:31-02:56:45Z and the guest was sampled
  02:53:32-02:56:33Z.

  | Reading | now | attempt 1 (§17) | block A prep (§15) |
  |---|---|---|---|
  | Guest io_full, ms in 180 s | 202 | 19,379 | 190 |
  | Largest io_full in a 50 ms sample, ms | 33.9 | 49.7 | 33.5 |
  | D: write mean / max, ms | 1.4 / 29.4 | 1.2 / 28.6 | 1.6 / 29.4 |
  | D: seconds > 20 / > 50 ms | 4 / 0 | 2 / 0 | 5 / 0 |
  | Host CPU busy mean / max, % | 1.3 / 3.7 | 2.7 / 54.4 | 1.3 / 6.4 |
  | Defender mean / max, % of a core | 2.2 / 38.1 | 2.3 / 61.0 | 2.8 / 69.8 |
  | VM working set, GB | 1.21-3.58 | 1.20-8.93 | 1.18-3.59 |
  | Temperature mean / max, °C (passive limit 100) | 42.1 / 72.9 | 80.1 / 91.9 | 80.1 / 89.9 |
  | % Processor Performance, mean | 104.2 | 159.3 | 164.7 |
  | Guest samples / largest gap, s | 3,580 / 0.062 | 3,590 / 0.059 | 3,590 / 0.051 |

  * There was no swapping, no allocation stall and no major fault. The clock did not drift: the largest step was
    0.06 ms, with none over 5 ms.
  * The largest processes were System (6.3 % of a core on average), Windows Search (SearchFilterHost 2.3 %,
    SearchIndexer 1.7 %) and Defender.
  * Defender reached 0.8 of a core at 02:56:36Z. That is after the guest sampling ended, as this session's next
    commands started.
  * **O-H2-1 is gone at idle:** the CPU thermal zone averaged 42.1 °C, as in the preparations before §12 (43-60 °C).
* **The record:** `state/p9-host-prep-20261219T025711Z.json` (`f9f13292…`). It binds boot `2ff802d2`, the clock check
  (passed: largest step 12 µs, tick 10000) and the last power event (02:37:08Z). The host-sleep check against it
  passed.
* **What must hold until block B's result** (about 65 minutes once launched):
  * The keep-alive and the keep-awake hold stay up. The lid stays open.
  * Docker Desktop is not started.
  * A host sleep, wake or restart, or a stop of the VM, needs host preparation again. So does a reset of the GPU lock,
    which R3's pre-flight check would refuse anyway.
  * No other heavy work may run on the host (validation blocks §5).
* **Next:** block B's authorization (the exact phrase for block 2) and the launch, under their own answer.


## 20. H-5, part 2: block B on `d84db424` (2026-12-19): COMPLETED, 16 of 16 valid, not stopped

The operator answered "Authorize block B" to "Authorize and launch block B on d84db424 (H-5)?". No code, threshold,
host or guest setting was changed.

* **The authorization:** `state/p9-authorization-p9-validation-32-block-02-d84db4246fcd.json` (`5bf35382…`), with
  the exact phrase, block 2 of `p9-validation-32` on `d84db424`.
* **The launch:** 03:05:59Z on boot `2ff802d2` (host preparation §19), sequencer PID 9838, log
  `logs/p9-validation-32-block-02-d84db4246fcd.log`.
  * Every pre-sequence check passed: FC-1 (block A's result `d2a8f8d8`, unstopped), the P7 host check, R3
    (`p9_host_gpu`), the clock check and the host-sleep check against `f9f13292`.
  * The consumption marker was written at 03:06Z (`…block-02-d84db424….consumed.json`, `0f9ab6aa…`).
* **The sequence ran 03:06:53-04:07:35Z (60.7 min) and COMPLETED.**
  * It was not stopped, with no exception and no interruption. There were no replacements, no not-flown flights and no
    missing pairs.
  * The candidate verified unchanged at the end (drift `[]`).
  * Accounting: 16 planned, 16 in the ledger, all `flown_valid`, complete.
* **The result:** `state/p9-p9-validation-32-block-02-d84db424….result.json` (`9590bb42…`), with engineering credit,
  and the ledger `…ledger.jsonl` (`9e8f9905…`, 16 lines).

**The 16 flights** (schedule `62f1fba7`, block B from slot 1; attempt 1 each, runtime exit 0, evaluation passed,
SELECTIVE_RETENTION each):

| Slot | Item | Run | H10 | Truth clearance, m (dynamic / static) | T / T*, s | L / L*, m | Waiting, s | YIELD decisions | RTF |
|---:|---|---|---|---|---|---|---:|---:|---:|
| 1 | D1-5 | `20261219T030744Z-p9-D1-5-c0cbba68` | 931/931 | 1.440 / - | 46.50 / 41.50 | 8.570 / 8.236 | 0 | 48 | 0.9971 |
| 2 | S-2 | `20261219T031130Z-p9-S-2-20d43cc2` | 908/908 | - / 0.567 | 45.18 / 41.80 | 8.301 / 8.283 | 0 | 0 (57 HOLD) | 0.9955 |
| 3 | D2-4 | `20261219T031518Z-p9-D2-4-8eec543a` | 995/995 | 1.225 / - | 49.58 / 44.80 | 8.953 / 8.762 | 1.80 | 74 | 0.9941 |
| 4 | D5-2 | `20261219T031909Z-p9-D5-2-51b098a2` | 1024/1024 | 1.438 / 0.937 | 51.15 / 43.00 | 8.582 / 8.472 | 0.05 | 142 | 0.9975 |
| 5 | D5-4 | `20261219T032254Z-p9-D5-4-28faa048` | 1268/1268 | 1.002 / - | 43.86 / 41.50 | 8.270 / 8.236 | 4.40 | 415 | 0.9968 |
| 6 | S-4 | `20261219T032656Z-p9-S-4-8acbdee2` | 824/824 | - / 2.049 | 41.15 / 40.00 | 8.035 / 8.000 | 0 | 0 | 0.9975 |
| 7 | D3-3 | `20261219T033028Z-p9-D3-3-75119384` | 1345/1345 | 1.297 / - | 67.20 / 44.20 | 8.663 / 8.661 | 0 | 483 | 0.9974 |
| 8 | S-6 | `20261219T033431Z-p9-S-6-a2931ed6` | 835/835 | - / 0.627 | 41.70 / 41.20 | 8.189 / 8.189 | 0 | 0 | 0.9975 |
| 9 | D3-2 | `20261219T033806Z-p9-D3-2-2ba4498b` | 892/892 | 2.475 / - | 44.55 / 40.00 | 8.159 / 8.000 | 0 | 11 | 0.9965 |
| 10 | D2-6 | `20261219T034149Z-p9-D2-6-f9b44a92` | 1173/1173 | 1.272 / 0.919 | 57.59 / 44.90 | 8.539 / 8.773 | 7.25 | 316 | 0.9912 |
| 11 | D4-2 | `20261219T034548Z-p9-D4-2-0810b9f6` | 837/837 | 2.434 / - | 41.80 / 40.00 | 8.064 / 8.000 | 0 | 0 | 0.9962 |
| 12 | D1-3 | `20261219T034922Z-p9-D1-3-89e8482f` | 927/927 | 1.440 / - | 46.27 / 40.90 | 8.217 / 8.142 | 0 | 56 | 0.9974 |
| 13 | D1-8 | `20261219T035300Z-p9-D1-8-108b293a` | 1193/1193 | 1.251 / - | 59.60 / 52.35 | 8.437 / 9.194 | 7.30 | 343 | 0.9947 |
| 14 | D1-2 | `20261219T035657Z-p9-D1-2-d953fc31` | 1233/1233 | 1.412 / - | 61.60 / 43.90 | 8.843 / 8.614 | 0 | 359 | 0.9975 |
| 15 | D2-2 | `20261219T040058Z-p9-D2-2-b2a4ef1f` | 976/976 | 1.254 / - | 48.75 / 43.95 | 8.837 / 8.584 | 0 | 67 | 0.9963 |
| 16 | D4-3 | `20261219T040443Z-p9-D4-3-60065d0a` | 832/832 | 2.053 / - | 41.52 / 40.00 | 8.039 / 8.000 | 0 | 0 | 0.9974 |

* **Every flight is valid `goal_success`**: landed and disarmed, safety-verified, no stop reason.
  * H1: 0 collisions. H3: 0 imminent states. H8: subscriptions ok. H9: the envelope held in all 16.
  * The smallest truth clearance is 1.002 m to a moving obstacle (D5-4) and 0.567 m to a static box (S-2). H2's
    limit is 0.20 m.
  * There was no safety event, no FC-6 event and no safety-unverified flight.
  * **No integrity event:** no run records `cleanup:gazebo:forced_kill_after_grace` (D4-4 recorded it in its flight
    record and evaluation), and no Gazebo hang capture was written. So no flight needed FULL_VALIDATION; none of block
    B's flights is a reference flight.
* **H10 reproduced every decision under A-H10:** 16,193 of 16,193.
* **The decision ledgers:**
  * 13,822 NORMAL, 2,314 YIELD and 57 HOLD decisions, with no SIDESTEP.
  * The smallest logged S2 margin was 0.00001 m (D2-2).
  * YIELD/NORMAL switches: up to 22 in one flight (D1-3). This is O-V3-1 again, and it is carried into the report.
  * At most 2 tracks (D5-4). The lidar was fresh at every decision, and the step wall time was at most 20.1 ms (D2-6).
* **O-H5-1, the first HOLD in a V4 flight (S-2).**
  * The 57 HOLD decisions ran from 101.868 to 104.644 s sim time (2.78 s), about 5.1 m along the 8 m route.
  * Each is the inherited static decision with reason `no_collision_valid_progress_candidate`: no progress candidate
    was collision-valid. This reason string comes from P4's planner and is kept by P5's `decision.py`.
  * There was no track, S2 and the hold check were clear, and the lidar was fresh. The vehicle drifted about 0.19 m
    during the hold, and then TRANSLATE resumed.
  * The evaluator counted no unnecessary waiting. S-2's T*/T is 0.925.
  * S-2's 0.567 m is the smallest static clearance of the 32 flights, well above H2's 0.20 m.
  * No earlier P9 flight logged this HOLD reason. The other HOLD states in P9 ledgers are V2's `v2_observe` and
    `v2_stop` script phases. This is a description for the report, not a rule, and nothing is changed.
* **Navigation, descriptive only:**
  * Time efficiency T*/T was 0.658-0.988, the lowest on D3-3. Path efficiency L*/L was 0.961-1.090.
  * Unnecessary waiting was at most 7.30 s (D1-8).
  * N1-N5 are judged by the P9 report on all 32 flights, not here.

**Host records** (each flight's pre-flight checks passed: R3, clock and host-sleep, all on boot `2ff802d2`):

| Record | Reading over the 16 flights |
|---|---|
| GPU (R3) | 0 P8 samples, 0 below the lock; graphics clock 1,500-2,250 MHz, median 1,500 MHz; mains 100 % |
| Guest I/O | io_full 1.21-2.54 s per flight; largest 50 ms sample 50.3-50.7 ms |
| Guest memory | available never below 11,886 MiB; shmem at most 1,735 MiB |
| Guest clock | largest step 0.14 ms, none over the limit; largest sample gap 0.075 s (D2-6) |
| U2 copies | all verified, 308-313 files, 3.65-4.85 s each |
| Windows | record STOPPED normally in all 16; D: write mean 0.98-2.05 ms, max 31.4 ms, no second over 50 ms (read or write) |
| Windows CPU | host-wide busy (`Processor(_Total)`) mean 1.7-2.7 %, max 8.5-19.6 % of the 24 logical processors; WSL's `vmmem` first (mean 26-33 % of one processor) |

* **The first flight's I/O:** D1-5 (slot 1) had block B's most guest io_full (2.54 s) and major faults (2,052). Block A's
  slot 1 (S-3) read 2.40 s and 2,058, so this is the first flight after a fresh boot, not a new effect.
* **O-H4-1 again, guest swap-out from slot 9.** Slots 1-8 had no swapping.
  * From D3-2 (slot 9) on, 6 of the 8 flights swapped out 72-3,630 pages (at most about 14 MiB) and swapped in at most 8.
    D4-2 and D1-3 (slots 11 and 12) swapped none.
  * Block A on `d84db424` and on `ce8c9124` also began at slot 9. D4-3's 3,630 pages is more than block A's largest
    (1,233).
  * Available memory stayed at or above 11,886 MiB. There was no visible effect: RTF 0.991-0.998, lidar always fresh.
  * It is a diagnostic, not a rule, and nothing is changed.
* **O-H5-2, Chrome's process counters.** Chrome was already running in §19's quiet-host check (33 processes) and in
  every flight of block A (20-29). In block B its process count changed from flight to flight (24-46), so Chrome
  processes started and ended during the block.
  * Summed over its instances, Chrome's counters read over 100 % in 10 seconds of D3-2 (up to 2,552 % at 03:40:10Z)
    and in 8 seconds of D2-6 (up to 293 % at 03:43:05Z). In block A, S-1 read up to 444 %.
  * **These readings are not real load.** The host has 24 logical processors. In those same seconds the host-wide
    busy time (`Processor(_Total)`) was 1.0-6.8 %, at most about 1.6 processors.
  * The high reading moved to the next lower instance number every few seconds (`chrome#22`, `#21`, `#20`, …).
    typeperf renumbers same-name instances when one ends, and that gives such deltas.
  * D2-6 has block B's lowest RTF (0.9912), its largest guest sample gap (0.075 s at 03:43:06Z) and its largest step
    wall time (20.1 ms). No host load was measured in those seconds, so their cause is not established.
  * The host-wide busy time stayed at a mean of 1.7-2.7 % per flight (the table above), so no heavy host work was
    measured during the block (validation blocks §5). This is recorded for the report only.
* **O-H5-3, Defender:** its mean was 0.05-8.9 % of one processor per flight.
  * In D1-5 it went over one processor in 4 seconds (03:07:39-03:08:01Z), at most 265 % at 03:08:01Z. The host-wide
    busy time in those seconds was 13.0-19.6 %, so this load was real.
  * In D4-2 it reached 111 % at 03:47:02Z (host-wide 9.8 %). Block A's highest Defender peak was 79 %.
  * RTF stayed at 0.9971 and 0.9962. What Defender scanned is not measured, so nothing is assumed about its cause.
* **O-H2-1, the CPU thermal zone:** the mean was 84.9-90.3 °C per flight (at most 91.9 °C), with the passive limit at
  100 % throughout and % Processor Performance 137-157 % on average. This is the same as block A (89.8-90.9 °C), with no
  thermal limit. It is not a rule.

**Both blocks together** (on `d84db424`, schedule `62f1fba7`):
* 32 of 32 flights flown, all valid `goal_success`, in 2 blocks of 16, neither stopped, every planned flight accounted
  for, with no replacement.
* H1 0 and H3 0 in every flight. The smallest truth clearance was 0.967 m to a moving obstacle (D5-3, block A) and
  0.567 m to a static box (S-2, block B).
* H10 reproduced 32,381 of 32,381 decisions under A-H10. There was no safety event and no safety-unverified flight.
* There was one integrity event (D4-4, block A, R-P9-9). RTF was 0.991-0.998.

**Reading.** Block B is **COMPLETED and unstopped, with every planned flight accounted for**. With block A (§16), the
V4 flights of contract §13 item 5 are done. This is not a verdict on engineering validation: the P9 report judges
H1-H11 and N1-N5 on all 32 flights.
* After the result, the keep-alive (guest PID 444) was stopped. The keep-awake hold ends when the session goes idle.
* **Next: the P9 report (contract §13 item 6).** The report plan (`configs/p9_report_plan.json`) is bound and runs
  once.
  * No program computes the whole V4 report yet. The bound `validation/p9_evaluate.py batch` judges N1-N5 and a part of
    the hard criteria. The rest of H1-H11, R-P9-1 to R-P9-9 and the verdict have no code. (Corrected on 2026-12-19: this
    line first said that only V0's `report` command existed.)
  * So the next step is to write that report code offline, against the bound plan, without changing any bound P9
    file (FC-8), and then to run it once. Each step needs its own answer. **The code is written (§21).**

## 21. The P9 report code (2026-12-19), written and tested offline; the report is NOT run

The operator answered "Write the report code". Nothing was launched, no bound P9 file was changed, and **no criterion was
computed on the 32 flights of `d84db424`**. (Their per-flight values in §16 and §20 were read before this code existed.)

**The files:**
* `simulation/px4_gazebo_p9/analysis/p9_report.py` (`705395ff…`, contract `p9-engineering-report-v1`);
* `tests/test_px4_gazebo_p9_report.py`.
* Both are outside the folders that the candidate binds. After them, the P9 tree is still 89 files (`ef489d1a…`), and
  `d84db424` verifies with drift `[]`.

**What it computes:** the bound plan `configs/p9_report_plan.json`: H1-H11, N1-N5, R-P9-1 to R-P9-9, the label and the
statement, verbatim. No threshold is written in it; each limit comes from bound code or from the plan.
* H1-H3, H8, H9 and N1-N5 come from the bound `p9_evaluate.py`. H4-H6 come from the accepted P7-E report functions.
* **H7 reruns the sequencer's own `assess`** on a symlink view of each run, and compares its three records with the
  recorded ones in **every field, labels included**. P8's finding F-R1 was a label that the comparison did not expect.
  * It also recomputes the truth record, verifies the candidate, checks every world against its bound hashes, and
    checks that no file of any run changed.
  * Every run file that the report reads must still match its hash in the block result or in the flight's copy receipt.
* H8 adds an import audit of 41 evaluator files: none reaches the P9 stack package.

**It runs once.** The output path is fixed by the code (`state/p9-engineering-report-<manifest>.json`, exclusive create).
* It refuses a development candidate, a missing block result, a changed ledger, a live sequence or an existing report.
* `--precheck` reads only hashes and states. On `d84db424` it found no problem: 2 blocks, 16 flights each, unstopped.

**Interpretations that the plan leaves open** (a run of the report applies them):

| # | Item | Reading |
|---|---|---|
| I-R1 | H2, H5 | Judged on every valid flight, as in P7-E. H1, H3, H4, H6, H8 and H10 are judged on every flown flight. |
| I-R2 | H7 | Two floats of the truth record may differ by 1e-9: the evaluator's and the report's NumPy versions differ. The sequencer's three records must be equal. |
| I-R3 | H9 | A breach is accepted only if its flight was infrastructure-invalid (FC-9) and its slot has a valid replacement. |
| I-R4 | H11 | The candidate, which binds V1 and V2, must have been frozen before the first block started. |
| I-R5 | N1-N5 | On the valid final attempt of each slot. If one of the 32 slots has none, all five fail. |
| I-R6 | R-P9-3 | Tracks come from the decision ledger, which holds only tracks that have moved. An obstacle behind a static box does not count. |
| I-R7 | R-P9-4 | A cell is a phantom if its centre is more than 0.3 m from every truth surface. Persistence runs from the last snapshot with an obstacle within 0.3 m of it. |
| I-R8 | R-P9-6 | The ledger records one wall time per supervisor step, so planning and the safety checks are reported together. |
| I-R9 | Outcome | Stricter than the plan: a safety event that no criterion covers also makes the report "not passed". |

**Tests and rehearsals:**
* **The new tests:** 65 of 65 passed. They use a synthetic 32-flight batch whose records the real evaluator, classifier
  and `assess` write. Each hard criterion has its own negative case, and N1-N5 are tested on both sides of their limits.
* **16 rules were broken on purpose, one at a time.** The first pass caught 14. Two cases were added for the other two,
  and both are now caught.
* **Rehearsals on real flights that are not in the report.** Every reported item computed without an error.
  * The V3 dry run on `0e8e4897` (2 flights): 16 reproduction checks, 0 differ.
  * The retired `ce8c9124` (9 flights): 65 checks, 3 differ, as expected. These are D5-3's H10 record and assessment
    (judged under the rule before A-H10) and the candidate itself (H-1 changed 3 of its files).
* **The rehearsals showed long phantom trails.** On the retired D5-3, occupied cells stayed for up to 24.4 s after the
  obstacle passed. At the largest count (123 cells) they were 6-9 m from the vehicle. Of all its phantom cells, summed
  over the snapshots, 4 % (633 of 15,810) were inside the geofence. So R-P9-4 also counts the cells inside the
  geofence alone. This is descriptive, with no limit in the plan.
* **The P9 suite, once:** 305 of 306 passed. The known flaky state-D test failed, and passed 3 of 3 alone, as in §14.

**Next: run the report once on `d84db424`,** with its own answer. Its acceptance (contract §13 item 6) is separate.
**Run once on 2026-12-19: "engineering validation passed" ([the report](v3_sim_p9_report.md)).**
