# v3-SIM P9-M3 step 7: the production Policy A and the real freeze

**Status: APPROVED by the operator on 2026-12-12 ("Approve as recommended"), with D7-1 = freeze unchanged and
carry O-V3-1 into the V4 report (§5).** Approving the plan authorizes nothing else: items 7a and 7b each need their
own answer. **Item 7a is done: the production approval `0f8d5fc1…` is written (§7).** **Item 7b
is done: the real candidate `2c11ca36…` is frozen (§8). M3 is complete.** Nothing was written, frozen or flown for it. The only execution was one read-only readiness check (§4).

Contract: [v3_sim_p9_contract_draft.md](v3_sim_p9_contract_draft.md) §13 item 4. Precedent: P8's production approval
and real freeze ([v3_sim_p8_m3_candidate.md](v3_sim_p8_m3_candidate.md) §8).

## 1. Where M3 stands

* **Step 5 is done:** V2 record r12 `1ba728d6…` passed ([V2 design](v3_sim_p9_v2_plan.md) §63).
* **Step 6 is done:** the development candidate `26d96cd4…` flew the V3 dry run, which read CLEAN
  ([v3 plan](v3_sim_p9_v3_plan.md) §10, commit `c7ad73e`).
* **Step 7, this plan,** is the last step of M3: the production Policy A and the real freeze.
* **After M3** come the two V4 blocks (contract §13 item 5), each authorized separately, then the P9 report (item 6).

## 2. What step 7 does

There are two items, as in P8, and each needs its own answer. Neither flies anything.

| # | Item | What happens | Writes |
|---|---|---|---|
| 7a | **Production Policy A** for the real P9 candidate | the approval of §2.1, with **`development_only: false`**, binding the 88 P9 files with canonical `f98bd9cc…` | `state/p9-policy-A-approval-<commit>.json` |
| 7b | **The real freeze** | `p9_manifest.py freeze --policy-approval <absolute path of 7a> --output ~/uav_autonomy/state/p9-candidate-<commit>.json`, with neither `--development` nor `--stage`; then `verify` from `/tmp`; then the P9 test suite once, offline (no SITL) | the real P9 candidate manifest |

### 2.1 The production approval (item 7a)

It has the same fields as the development approvals, except:
* `"development_only": false`;
* `"candidate_phase": "P9 p9-dynamic-fusion-v1, the real (non-development) candidate"`;
* `"candidate_p9_source_files": 88`, with `"candidate_p9_source_files_sha256"` `f98bd9cc8059f095dfd6bbdc6dd7fc8b9e0c74137c767ef4430aed9ee1662bf3`, asserted at write time;
* `"candidate_repository_commit"`: the head at write time;
* **`"scope"`:** the real P9 candidate whose 88 files have that digest.
  * It covers the 2 blocks of `p9-validation-32` (A, then B), each separately authorized, in simulated flight only.
  * It covers no V2 flight, dry run or U2 diagnostic, and it never transfers to another candidate.

Policy `bf1ef9b1…`, `allowed` and the QGC fields are unchanged. It is written with exclusive create, and it must pass
`check_policy_approval(…, False)`.

### 2.2 The real candidate (item 7b)

Expected manifest content:
* `development` false; `engineering_credit_possible` true; `execution_allowed_without_authorization` false.
* `stage` none; scope `p9-validation-32`; blocks 1 = A and 2 = B; replacement cap 2 (B6).
* **Bindings,** the same as the development candidate `26d96cd4…`:
  * P8 `fe2a0c6e`, specs `83037c29`;
  * V1 r3 `ee8d6f40` and V2 r12 `1ba728d6`;
  * package `60761030`, build receipt `6b62c0dc`, owner `0d1c2d27`;
  * the 34 V3 and V4 worlds, base world `457a363a22c4`, server config `dbb151d3`, and the vehicle.
* **Against `26d96cd4`,** only these differ:
  * `development` and `engineering_credit_possible`;
  * the approval;
  * the frozen head and time.

### 2.3 After the freeze

* **No P9 bound file may change.** Drift stops a block (FC-8).
* **The development candidate `26d96cd4…` and its approvals are retired.** The dry-run approval's 2 live runs are
  already used.
* **Only the real candidate can fly blocks A and B.** Each block needs:
  * its own phrase, "authorize P9 p9-validation-32 block <n> <manifest-sha>" (`max_attempts` 1, a permanent marker);
  * host preparation before it, as in the V2 design §62 and the v3 plan §9;
  * then a detached launch.
* **Block B needs block A's result**, unstopped, with every planned flight accounted for (FC-1).

## 3. Code: nothing changes

The manifest and the sequencer were written in M2 and are tested.
* A real freeze takes a production approval only. A development approval is refused (checked in §4).
* The block authorization binds the scope, the block, the manifest, the schedule `62f1fba7…`, `max_attempts` 1 and
  simulated flight only.
* **Retention (contract §9):**
  * FULL_VALIDATION for the 5 reference flights (D1-1, D2-1, D3-1, D4-1, D5-1) and for every flight with a safety or
    integrity event;
  * SELECTIVE_RETENTION otherwise.
* **The host baseline applies in every scope:** R3, C1's clock and host-sleep checks, U2 with FC-10, X1's guard, and
  the GPU, I/O and Windows records.

## 4. Readiness, checked read-only on 2026-12-12

| Check | Result |
|---|---|
| P9 source and test files | 88, canonical `f98bd9cc…`, the same as `26d96cd4`'s |
| P8 binding; specs | `fe2a0c6e` verifies (P7-E, P7, P3-P6 inside); `83037c29` |
| Offline records (H11) | V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`, both passed on package `60761030` |
| Build; owner | receipt `6b62c0dc`, package `60761030` equal to the source; owner `0d1c2d27` |
| Worlds | 34, base `457a363a22c4`, server config `dbb151d3`, the same as `26d96cd4`'s |
| Generated nodes | `p9_nodes.py check`: ok |
| Development approval for a real freeze | refused: "A development-only Policy A approval binds development candidates only" |
| Development candidate `26d96cd4` | still verifies, drift `[]` |
| Schedule | `62f1fba7…`, blocks A and B of 16 each |
| Live locks; production approval; real candidate; block authorization, marker or run | none |
| Disk | 525.9 GiB free |
| Git | head `c7ad73e`, clean |

## 5. Decision for the operator

**Decided on 2026-12-12 ("Approve as recommended"):** D7-1 = freeze unchanged, and carry O-V3-1 into the V4 report.

* **D7-1: observation O-V3-1 before the freeze.** In V3-1, at the edge of S2's margin, YIELD and NORMAL alternated four
  times, one decision each (v3 plan §10).
  * **Freeze unchanged, and carry O-V3-1 into the V4 report (recommended).**
    * It had no consequence: no unnecessary waiting, a minimum clearance of 1.44 m, and H10 reproduced 980 of 980
      decisions.
    * Supervisor activity is reported anyway (R-P9-5).
    * Any change to the stack would change the package and the bound stack parameters. That would void V1 r3, V2 r12
      and the specs' approval.
  * **Study it first:** a read-only study of the alternation before the freeze, with no code change.
    * It delays the freeze.
    * Any fix it suggests would need its own decision, and re-runs of V1, V2 and V3.

## 6. Risks

* **The freeze is final for V4.** A defect found during a block needs a new candidate, and the block's result stays
  as recorded.
* **Known host faults** stay covered:
  * the guest disk stall (F-V2-9) by U2;
  * the slow start (F-V2-14) by the Windows record;
  * the shutdown crash (F-V2-13) by X1's guard.

  Defender bursts are recorded, never assumed to be a cause.
* **Block length.** Each block is 16 flights, about 4-5 minutes each, so about 65-80 minutes plus any replacement.

**Unchanged:** the P2 package and P3's runner, the frozen P2-P8 code and records, the specs, the evaluator, every
threshold (H1-H11, N1-N5), the GPU lock (1500,3105, the operator's) and the host procedure. Nothing is pushed.

## 7. Item 7a: the production Policy A (2026-12-12), `0f8d5fc1…`

The operator answered "Write the approval" to "Write the production Policy A approval (item 7a)?". Nothing was frozen
or flown.

* **The file.** `state/p9-policy-A-approval-03f0179.json` (`0f8d5fc1208bedb383a76104d0501cfbac1f2a6e9f17d58527e939926bad5f3b`),
  written with exclusive create.
* **Its content:**
  * `development_only: false`;
  * the phase "P9 p9-dynamic-fusion-v1, the real (non-development) candidate";
  * 88 P9 files with canonical `f98bd9cc…`, asserted at write time and equal to the development candidate's;
  * commit `03f0179` (only documents differed from it, checked with Windows git);
  * the scope: blocks A and B of `p9-validation-32`, each separately authorized, simulated flight only, no transfer.
* **Against the development approval `d07a9af5…`,** only the approval channel, the time, the phase, the commit,
  `development_only` and the scope differ. Policy `bf1ef9b1…`, `allowed` and the QGC fields are the same.
* **Checks:**
  * it passes `check_policy_approval(…, False)` and is refused for a development candidate;
  * it passes P3's accepted `load_policy` for Policy A.
* **No real candidate exists yet.**
* **Next:** item 7b, the real freeze, under its own answer.

## 8. Item 7b: the real freeze (2026-12-12), manifest `2c11ca36…`

The operator answered "Freeze it" to "Do the real freeze (item 7b)?". Nothing was flown, and no host or guest setting
was changed.

* **The freeze.**
  * Run as `p9_manifest.py freeze` with the absolute path of the production approval `0f8d5fc1…`, and with neither
    `--development` nor `--stage`.
  * The candidate is `state/p9-candidate-03f0179.json` (`622fbe05…`). Its manifest is
    **`2c11ca36d904d7310a3685b7c8470e7b03f4861a1421139fa5e797746e676253`**, frozen at 15:30:25Z on head `03f0179`.
  * Verified from `/tmp`, its drift is `[]`.
* **What it holds:**
  * `development` false; `engineering_credit_possible` true; `execution_allowed_without_authorization` false;
  * `stage` none; scope `p9-validation-32`; blocks 1 = A and 2 = B (a third block is refused); replacement cap 2;
  * P8 `fe2a0c6e` and specs `83037c29`;
  * V1 r3 `ee8d6f40` and V2 r12 `1ba728d6`;
  * package `60761030`, build receipt `6b62c0dc` and owner `0d1c2d27`;
  * the 34 V3 and V4 worlds, base world `457a363a22c4`, server config `dbb151d3`, and the vehicle;
  * 88 P9 files, `f98bd9cc…`.
* **Against the development candidate `26d96cd4`,** only these differ, as §2.2 expected:
  * `development` and `engineering_credit_possible`;
  * the approval and its path, inside the runtime's native-command policy;
  * the frozen head and time.
* **The P9 suite, once, offline (no SITL): 301 of 302.**
  * The one failure is the known flaky state-D test, `test_gazebos_threads_name_the_one_with_sigint_blocked`: a
    `sleep` child was seen in state D for an instant. It was the same at `51fae2b`. Alone it passed 3 of 3, and its
    file with `test_p9_x1` passed 58 of 58.
  * `p9_nodes.py check` is ok; the specs show no differences from `83037c29`; the package is still `60761030`.
  * The candidate still verifies as `2c11ca36…` after the suite.
* **From now on, no P9 bound file may change.** Drift stops a block (FC-8). The development candidate `26d96cd4…` and
  its approvals are retired.
* **No block authorization, marker, result or run exists, and no live lock is held.**
* **M3 is complete.**
* **Next:** the V4 blocks (contract §13 item 5), in order, each separately authorized.
  * Before each block: host preparation, as in the v3 plan §9.
  * Then the block's phrase, "authorize P9 p9-validation-32 block <n>
    2c11ca36d904d7310a3685b7c8470e7b03f4861a1421139fa5e797746e676253", and a detached launch.
  * Block B needs block A's result, unstopped, with every planned flight accounted for (FC-1).
