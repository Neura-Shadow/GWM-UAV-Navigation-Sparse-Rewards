# v3-SIM P9 V4 validation blocks: the real candidate `2c11ca36…`

**Status (2026-12-19): both blocks on the third real candidate `d84db424` are COMPLETED, 16 of 16 valid and not
stopped each (H10 fix design §16 and §20). The [P9 report](v3_sim_p9_report.md) was run once and records "engineering
validation passed"; P9's acceptance is the operator's decision. The history below covers the earlier attempts: block A on `2c11ca36` stopped (§4), and block A on `ce8c9124`
stopped (§6).**
* Launch 1 was not flown, because the host slept (§2).
* After host preparation was redone (§3), launch 2 flew S-3 (valid, `goal_success`) and D2-5 (valid, `failure`: a
  pre-transit controller abort).
* The block then stopped on D1-7's pre-flight check, while the Windows host's CPU was saturated by other work the
  operator ran on the host at that time (F-V4-1).
* 13 flights were not flown. Block B cannot start (FC-1).
* **The operator decided to re-fly with the same code (§5):** `2c11ca36` is retired, and a second real candidate with
  the same files will fly both blocks from the start. Each step needs its own answer.
  * R-1, the production Policy A r2, is written (§5.1).
  * R-2 froze the second real candidate **`ce8c9124`** (§5.2).
  * R-3 prepared the host for block A (§5.3). A Windows feature update had started after block A (O-V4-1). The
    operator paused updates, the update was cancelled, and the host was checked quiet again (§5.4). During that check,
    another project's files on D: were rewritten for about 1.5 minutes (O-V4-2).
  * **R-4: block A on `ce8c9124` is STOPPED after 9 flights (§6).**
    * All 9 flights are valid `goal_success`, with no collision and no imminent state.
    * The 9th, D5-3, stopped the block as safety-unverified (FC-5). H10 did not reproduce 4 of its 1,258 decisions.
    * The stack's logged margins reproduce exactly with the bound stack code, and the 4 actions pass S2 under both the
      stack's bound and the checker's exact set. What failed is the H10 checker's tolerance (`POLYGON_SLACK` 0.05 m),
      which is smaller than the stack's 48-direction polygon can be loose on a BLIND track's line (F-V4-4).
    * 7 flights were not flown. Block B cannot start (FC-1), and engineering validation can no longer pass with
      `ce8c9124`.
    * The operator chose "Study the H10 fix". The study and design,
      [v3_sim_p9_h10_fix_design.md](v3_sim_p9_h10_fix_design.md), were then **approved as recommended** (2026-12-13):
      * F3, H10 reproduces the stack's 48-direction bound exactly;
      * a V3 dry run before the real freeze;
      * amendment A-H10.
    * H-1, the code step, is done (design §10): A-H10 is in force, the suite passed 306 of 306, and every logged
      margin of the 63 P9 flights reproduces.
    * H-2 is done (design §11-§13): the development candidate `0e8e4897`, host preparation (O-H2-1, the CPU ran hot
      while idle), and the V3 dry run, read CLEAN (both valid `goal_success`, H10 969/969 and 829/829 under A-H10,
      RTF 0.997).
    * H-3 is done (design §14): the production Policy A r3 (`91813e6f`) and the third real candidate **`d84db424`**
      (89 files `ef489d1a`). `ce8c9124` is retired.
    * H-4, part 1: the host is prepared for block A on `d84db424` (design §15; record `1febe7c0`, boot `5fc1f8b4`).
    * **H-4, part 2: block A on `d84db424` is COMPLETED (design §16).**
      * 16 of 16 flights are valid `goal_success`, with no stop, no replacement and no safety event.
      * H10 reproduced 16,188 of 16,188 decisions, D5-3 included. The smallest truth clearance was 0.967 m
        (moving) and 0.668 m (static). RTF was 0.994-0.998.
      * Result `d2a8f8d8`. D4-4 carries one integrity event, a Gazebo cleanup kill (O-H4-2, the first hang
        recorded with N2's capture).
      * Next is H-5: block B, with its own host preparation, authorization and launch, each with its own answer.
    * H-5, part 1, attempt 1: block B host preparation was NOT QUIET (design §17). Docker Desktop was started
      outside the session 2 minutes into the quiet-host check, and no record was written. The operator quits
      Docker Desktop, then the preparation is repeated.
    * H-5, part 1, attempt 2 (2026-12-19, design §18) stopped at the pre-check. After a six-day host sleep, the
      GPU lock was no longer in effect, and R3's check failed (P8 at 210 MHz). The operator sets the lock again,
      then the preparation is repeated.
    * H-5, part 1, attempt 3 (design §19): the host is prepared for block B, with the lock set again (record
      `f9f13292`, boot `2ff802d2`). The authorization and launch need their own answer.
    * **H-5, part 2: block B on `d84db424` is COMPLETED (design §20).**
      * 16 of 16 flights are valid `goal_success`, with no stop, no replacement, no safety event and no integrity
        event.
      * H10 reproduced 16,193 of 16,193 decisions. The smallest truth clearance was 1.002 m (moving) and 0.567 m
        (static, S-2, which also logged V4's first HOLD, O-H5-1). RTF was 0.991-0.998.
      * Result `9590bb42`. Host observations O-H5-2 (Chrome's process counters, not real load) and O-H5-3 (Defender
        up to 2.6 processors in D1-5) are recorded for the report.
      * Both blocks: 32 of 32 valid `goal_success`, H10 32,381 of 32,381. Next is the P9 report (contract §13
        item 6). It was run once on 2026-12-19 and records "engineering validation passed"
        ([report](v3_sim_p9_report.md)).

* **Contract:** [v3_sim_p9_contract_draft.md](v3_sim_p9_contract_draft.md) §6 (V4), §7 (H1-H11, N1-N5), §8 (FC-1..FC-10)
  and §13 item 5.
* **Candidate:** the real P9 candidate `state/p9-candidate-03f0179.json`, manifest
  `2c11ca36d904d7310a3685b7c8470e7b03f4861a1421139fa5e797746e676253` ([freeze plan](v3_sim_p9_freeze_plan.md) §8).
* **Scope** `p9-validation-32`, schedule `62f1fba7…`, 2 blocks of 16 flights:
  * **block 1 = A:** S-3, D2-5, D1-7, D1-4, D3-4, D5-1, D3-1, S-1, D5-3, D2-1, S-5, D4-1, D1-1, D2-3, D1-6, D4-4;
  * **block 2 = B:** D1-5, S-2, D2-4, D5-2, D5-4, S-4, D3-3, S-6, D3-2, D2-6, D4-2, D1-3, D1-8, D1-2, D2-2, D4-3.
* **Rules:**
  * each block needs its own phrase, "authorize P9 p9-validation-32 block <n> <manifest-sha>" (`max_attempts` 1, a
    permanent marker);
  * an infrastructure-invalid flight is replaced once, at the block's end, at most 2 per block (B6). A third stops
    the block (FC-9);
  * block B needs block A's result, unstopped, with every planned flight accounted for (FC-1);
  * FULL_VALIDATION for the reference flights D1-1, D2-1, D3-1, D4-1 and D5-1 and for any flight with a safety or
    integrity event; SELECTIVE_RETENTION otherwise;
  * the host baseline applies to every flight.

## 1. Block A: host preparation (2026-12-12), record `3d47fb84…` on boot `a117fc5f`

The operator answered "Prepare block A" to "Start host preparation for V4 block A?". This is the procedure of the v3
plan §9. Nothing was launched or flown, and no host or guest setting was changed.

* **Shutdown and keep-alive.**
  * At 15:37:03Z every WSL distribution was already Stopped, and Docker Desktop was not running.
  * `wsl --shutdown` ran at about 15:37:04Z. The non-WSL `vmmem` (PID 8244) stayed, as before.
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 449) holds boot
    **`a117fc5f-ebee-4c4c-a1ce-809426f33f95`** until the block starts.
* **Pre-check (15:37:24-15:38:21Z): passed.**
  * timesyncd is masked and did not run this boot.
  * The real candidate verified from `/tmp` as `2c11ca36…` with drift `[]`. The MC-trace build is the frozen one.
  * There is no block marker, result, authorization or run, and no live lock.
  * The P7 host check passed.
  * R3: 93 samples, all P5, at 1,500 MHz; mains power; Docker Desktop stopped.
  * The clock check passed: largest step 97 µs, tick 10000.
  * The last Windows power event was at 02:50:18Z.
* **The 3-minute quiet-host check (15:38:26-15:41:26Z): quiet.**

  | Reading | now | dry-run prep (v3 plan §9) | r12 prep (V2 §62) |
  |---|---|---|---|
  | guest io_full, ms in 180 s | 250 | 323 | 240 |
  | largest io_full in a 50 ms sample, ms | 36.0 | 41.4 | 44.2 |
  | D: write latency mean / worst second, ms | 1.6 / 31.7 | 1.5 / 29.1 | 1.5 / 29.4 |
  | D: seconds over 20 / 50 ms | 6 / 0 | 4 / 0 | 6 / 0 |
  | CPU busy mean / max, % | 0.9 / 3.0 | 2.8 / 36.0 | 1.1 / 4.1 |
  | Defender CPU mean / max, % | 0.85 / 28.9 | 11.4 / 250 | 0.87 / 12.2 |
  | CPU temperature mean / max, °C | 43.4 / 71.9 | 60.5 / 91.9 | 48.9 / 69.9 |
  | guest samples / largest gap, s | 3,580 / 0.061 | 3,584 / 0.052 | 3,582 / 0.053 |

  * There was no swapping, and the clock had no step over 5 ms (largest 0.06 ms).
  * Defender had no burst; its two short peaks were 29 % and 24 % of one core.
  * The CPU passive limit stayed at 100 %.
* **The host-preparation record.** `state/p9-host-prep-20261212T154159Z.json` (`3d47fb84…`) binds boot `a117fc5f`, the
  clock check (met: largest step 21 µs) and the last power event (02:50:18Z). The host-sleep check against it passed.
* **What must hold until block A starts.** The keep-alive stays up. A host sleep, wake or restart, or a stop of the VM,
  needs host preparation again.
* **Next:** the operator's block-A authorization, with the phrase "authorize P9 p9-validation-32 block 1
  2c11ca36d904d7310a3685b7c8470e7b03f4861a1421139fa5e797746e676253", then a detached launch of the 16 flights.

## 2. Block A, launch 1 (2026-12-13): NOT FLOWN, the host slept after host preparation

The operator answered "Authorize block A" to "Authorize and fly V4 block A (16 flights) on 2c11ca36?".

* **The authorization.** `state/p9-authorization-p9-validation-32-block-01-2c11ca36d904.json` (`96247a6e…`) was
  written with the exact phrase "authorize P9 p9-validation-32 block 1
  2c11ca36d904d7310a3685b7c8470e7b03f4861a1421139fa5e797746e676253" (`max_attempts` 1).
* **The launch.** Detached at 00:24:57Z on boot `a117fc5f`, which the keep-alive had held since 15:37Z.
* **The sequencer refused before consuming anything.** At 00:25:51Z its pre-sequence host check failed on one item:
  * the host-sleep check, with reason `host_power_events_since_host_preparation:6`;
  * every other item passed: the P7 host check, R3 (93 samples, all P5, at 1,500 MHz), the clock check (largest step
    11 µs), the disk floor, the host CPU and mains power.
* **What it wrote:**
  * the record `state/p9-p9-validation-32-block-01-2c11ca36….not-flown-1797121551549834144.json` (`adfe4aac…`,
    contract `p9-not-flown-v1`), with `authorization_consumed: false`;
  * no marker, no result, no ledger, no run and no live lock.

  The authorization is still unconsumed.
* **The power events** (Windows, since the host-preparation record at 15:41:49Z):

  | UTC (2026-12-12) | Event | Meaning |
  |---|---|---|
  | 15:46:02 | Kernel-Power 42 | the host entered sleep, about 4 minutes after host preparation |
  | 15:46:06 | Kernel-Power 107 | resume (time stamped at the sleep transition) |
  | 18:46:06 | Power-Troubleshooter 1 | the host woke |
  | 18:46:07 | Kernel-Power 42 | the host entered sleep again |
  | 18:46:22 | Kernel-Power 107 | resume (time stamped at the sleep transition) |
  | 23:26:58 | Power-Troubleshooter 1 | the host woke |

* **Why only the host-sleep check caught it.** The WSL VM was suspended with the host and resumed on the same boot.
  The guest clock check also passed. The C1 host-sleep rule (V2 design §53) exists for exactly this case, and it
  failed closed.
* **Cause, on my side.**
  * Nothing kept the computer awake while it waited for the operator's answer.
  * The app holds the machine awake only during a turn, and I asked it to keep the machine awake only after the
    launch.
  * The host's own sleep setting then applied.
* **What changes in the procedure (no code, setting or threshold change):**
  * keep-awake is requested right after the keep-alive starts, for the whole wait until the launch;
  * a closed lid or a manual Sleep still sleeps the host, and is then caught by this same check.
* **The keep-alive was stopped** after the record was read. Boot `a117fc5f` and record `3d47fb84` are void for any
  launch.
* **Next,** each separately authorized:
  1. host preparation again, as in §1;
  2. a relaunch of block A with the unconsumed authorization `96247a6e…`.

## 3. Block A: host preparation again (2026-12-13), record `5bdcd8fe…` on boot `c410d4e9`

The operator answered "Prepare block A again" to "Redo host preparation for block A, keeping the computer awake from
the start?". This is §1's procedure, with one addition. Nothing was launched or flown, and no host or guest setting
was changed.

* **The addition: keep-awake from the start.** At about 00:30Z, before the shutdown, the app was asked to keep the
  computer from idle-sleeping. The hold lasts while this session has a turn or a background task (the keep-alive is
  one), up to 12 hours. A closed lid or a manual Sleep still sleeps the host, and the host-sleep check would then
  refuse the launch.
* **Shutdown and keep-alive.**
  * At 00:30:51Z every WSL distribution was already Stopped, and Docker Desktop was not running.
  * `wsl --shutdown` ran at about 00:30:52Z. The non-WSL `vmmem` (PID 8244) stayed.
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` (guest PID 440) holds boot
    **`c410d4e9-9e3b-4fb7-b9f3-e46c6601b11d`**.
* **Pre-check (00:31:12-00:32:08Z): passed.**
  * timesyncd is masked and did not run this boot.
  * The real candidate verified from `/tmp` as `2c11ca36…` with drift `[]`. The MC-trace build is the frozen one.
  * The only block-A records are the unconsumed authorization `96247a6e…` and §2's not-flown record. There is no
    marker, result, run or live lock.
  * The P7 host check passed.
  * R3: 78 samples, all P5, at 1,500 MHz; mains power; Docker Desktop stopped.
  * The clock check passed: largest step 67 µs, tick 10000.
  * The last Windows power event was the wake at 23:26:58Z (2026-12-12).
* **The 3-minute quiet-host check (00:32:14-00:35:14Z): quiet.**

  | Reading | now | block-A prep 1 (§1) | dry-run prep (v3 plan §9) |
  |---|---|---|---|
  | guest io_full, ms in 180 s | 191 | 250 | 323 |
  | largest io_full in a 50 ms sample, ms | 36.0 | 36.0 | 41.4 |
  | D: write latency mean / worst second, ms | 1.4 / 29.6 | 1.6 / 31.7 | 1.5 / 29.1 |
  | D: seconds over 20 / 50 ms | 5 / 0 | 6 / 0 | 4 / 0 |
  | CPU busy mean / max, % | 0.9 / 4.3 | 0.9 / 3.0 | 2.8 / 36.0 |
  | Defender CPU mean / max, % | 1.22 / 22.8 | 0.85 / 28.9 | 11.4 / 250 |
  | CPU temperature mean / max, °C | 48.1 / 75.9 | 43.4 / 71.9 | 60.5 / 91.9 |
  | guest samples / largest gap, s | 3,579 / 0.054 | 3,580 / 0.061 | 3,584 / 0.052 |

  * There was no swapping, and the clock had no step over 5 ms (largest 0.015 ms).
  * The CPU passive limit stayed at 100 %.
  * One `svchost#93` sample read 2,002 %. This is a per-process counter artifact of the kind seen in r12; the total
    CPU at most 4.3 %.
* **The host-preparation record.** `state/p9-host-prep-20261213T003547Z.json` (`5bdcd8fe…`) binds boot `c410d4e9`, the
  clock check (met: largest step 35 µs) and the last power event (23:26:58Z). The host-sleep check against it passed
  with no events.
* **What must hold until the relaunch.**
  * The keep-alive and the keep-awake hold stay up.
  * A host sleep, wake or restart, or a stop of the VM, needs host preparation again.
* **Next:** the operator's go-ahead to relaunch block A with the unconsumed authorization `96247a6e…` (detached, 16
  flights).

## 4. Block A, launch 2 (2026-12-13): STOPPED after 2 flights; the host CPU was saturated

The operator answered "Relaunch block A" to "Relaunch block A with the unused authorization 96247a6e?".

* **The launch.**
  * Detached at 00:37:23Z on boot `c410d4e9`, with the same, unconsumed authorization `96247a6e…`.
  * The pre-sequence host check passed, and the marker was consumed: `…block-01-2c11ca36….consumed.json`
    (`0dd34d19…`).
  * The sequence ran 00:38:19-00:45:59Z and **STOPPED**.
  * Result `state/p9-p9-validation-32-block-01-2c11ca36….result.json` (`d18f38ac…`, contract `p9-block-result-v1`),
    stop reason `runtime_did_not_create_evidence`.
  * Ledger `a3da1cce…` (3 flights).
  * Accounting: 2 flown and valid, 1 stopped, 13 not flown of the 16 planned.
  * The candidate was unchanged at the end. Block A's single execution is used, and its result is never overwritten.
* **Per flight.**

  | Slot | Item | Run | Outcome |
  |---|---|---|---|
  | 1 | S-3 | `20261213T003907Z-p9-S-3-c22d27d6` | **valid, `goal_success`**; the evaluation passed with no failures; H1 0; static clearance 0.695 m; H3 0; H8 and H9 ok; H10 866 of 866; transit 43.25 s vs T* 42.70 s; path 8.43 m vs L* 8.42 m; no waiting; RTF 0.996; all NORMAL |
  | 2 | D2-5 | `20261213T004247Z-p9-D2-5-f7dbc932` | **valid, `failure`** (no stop reason). The runtime aborted with `Abort:controller_failed:stale_action` at about 41 s of simulated time (72 s of wall time), in the climb after the handover (29.8 s) and before the transit (75 s), so the stack made no decision (H10 0 of 0). RTF 0.568. Perception compute p99 0.140 s (V3: 0.03 s). P2's integrity record had a stale `vehicle_land_detected`. H1 0, H3 0, dynamic clearance 8.50 m. FULL_VALIDATION. U2's copy was verified. |
  | 3 | D1-7 | not started | the pre-flight R3 check failed: its Docker Desktop part could not list Windows processes (`tasklist:TimeoutExpired`, limit 30 s), and the check took 40.7 s (00:45:08-00:45:49Z). The GPU part passed: 92 samples, all P5, at 1,500 MHz. Stop reason `host_gpu_check_failed`, so the block stopped. |

* **Finding F-V4-1: the Windows host's CPU was saturated during D2-5 and after it.**
  * D2-5's Windows record: from 00:42:55Z, about 8 s after D2-5's runtime started, the total CPU of all 24 logical
    processors stayed at 99-100 % until the record ended at 00:44:30Z.
  * `tasklist` still timed out at 00:45:49Z.
  * During S-3 (00:38-00:42Z), and in the dry run, the total was 2-3 %.
  * The processes the record names account for at most about 5 of the 24 processors:
    * `vmmemWSL`, 3-4 cores, against 0.3-0.4 in S-3;
    * PredatorSense, about 1 core;
    * Defender, up to 0.8 core.
  * By 00:48Z the host was idle (0.3-3.3 %), the guest had no simulator process and no lock, and its 5-minute load
    average was 1.9. The load was on the Windows side.
  * **The process is not identified.** No process started in 00:40-00:48Z is still running, apart from two Chrome
    helpers at 00:46Z and my own shells. The System, Application, Defender, Task Scheduler, Windows Update and
    Diagnostics-Performance logs have no event in that window.
  * It is not assumed to be Defender, which used at most 0.8 core.
  * **The operator confirmed the cause:** asked "Did you run anything heavy on this PC around 08:43 local time?"
    (00:43Z), the operator answered "Yes, something ran". So the saturation was other work on the host during the
    block, not the stack, the simulator or the guest. What ran is not recorded.
* **Finding F-V4-2: X1's Windows record cannot name a process that starts after the record does.** typeperf expands
  `\Process(*)` once, at its start. This is a limit of the record (descriptive, never a gate), not a cause.
* **Finding F-V4-3: the frozen assessment counts D2-5 as a valid navigation failure.**
  * D2-5's abort came from the inherited controller's stale-action guard before the transit, while the host was
    saturated. FC-3 was not applied.
  * Under the frozen rules it would count against N1 (D2 family). This is reported, not changed.
* **What this means under the contract.**
  * Block A is stopped with 13 flights not flown.
  * Block B cannot start (FC-1).
  * "Engineering validation passed" needs both blocks completed and none stopped (§7), so it can no longer be
    reached with candidate `2c11ca36`.
  * P9-C9 does not apply (E-10 and E-11 are not involved).
  * Nothing is retried, replaced or re-run. How P9 continues is the operator's decision.
* **Host state.** The keep-alive was stopped after the reading. The GPU lock is unchanged.

## 5. Operator decision (2026-12-13): re-fly with the same code, as a second real candidate

**The decision.**
* The operator answered "Re-fly, same code" to "How should P9 continue after block A's stop?".
* This follows P7-E's precedent: the stopped real candidate `38e23bad` was retired, and a second real candidate,
  `e9561f05`, with the same files, flew all blocks from the start.

**What it means.**
* No code, specs, record, world, threshold or rule changes.
* `2c11ca36` is retired as a stopped attempt. Its marker, result, ledger and the S-3 and D2-5 runs are kept as
  evidence and are never re-used, edited or deleted. Its block B can never start (FC-1).
* The second real candidate binds exactly what `2c11ca36` binds. Its manifest differs only in the approval, the
  approval's path, the frozen head and the frozen time.
* Its blocks fly the same schedule `62f1fba7` from slot 1. So S-3 and D2-5 are flown again, as block A's first
  flights. The V4 report will state that both were first flown on `2c11ca36`.
* F-V4-3 stays as reported. The frozen assessment would again count a host-caused abort before the transit as a
  navigation failure.
* **New procedure rule, from F-V4-1:** from the quiet-host check until the block's result exists, the host runs no other
  heavy work, such as builds, games, video, other virtual machines or large downloads. Nothing checks this during a
  block: the pre-sequence host check runs only once, at the start.
  * A block of 16 flights takes about 65 minutes, at about 3.8 minutes a flight in the dry run and in block A.
  * Host preparation adds about 15 minutes before that.

**Readiness, read-only (2026-12-13, head `1b24194`; nothing written).**
* The 88 P9 files have the canonical digest `f98bd9cc`, the same as in `2c11ca36`, and `2c11ca36` verifies with drift
  `[]`. Since the freeze, only documents have changed (03f0179..1b24194).
* Every binding is the same as `2c11ca36`'s:
  * P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`;
  * package `60761030`, build `6b62c0dc`, owner `0d1c2d27`;
  * the 34 worlds.
* `2c11ca36`'s block 1 result is stopped (`runtime_did_not_create_evidence`), and nothing exists for its block 2.
* No live lock.
* The schedule is `62f1fba7`, with 16 flights in each block.
* The new paths are free: `state/p9-policy-A-approval-1b24194.json` and `state/p9-candidate-1b24194.json`.
* 524.6 GiB is free, and the nodes check is ok.
* The production approval `0f8d5fc1` still passes `check_policy_approval`. Its scope names commit `03f0179` and
  excludes "any other candidate", so, as P7-E's r2 did, a new approval is written rather than re-used.

**The steps, each with its own answer (nothing else is authorized by the decision).**

| Step | What | Answer |
|---|---|---|
| R-1 | The production Policy A r2: `state/p9-policy-A-approval-1b24194.json`, exclusive create. Content as `0f8d5fc1` (`development_only` false, the same phase, policy `bf1ef9b1`, the same allowed and QGC fields, 88 files with `f98bd9cc` asserted at write time), with commit `1b24194` and a scope naming the second real candidate. It must pass `check_policy_approval(..., False)` and P3's `load_policy`. | "Write the approval" |
| R-2 | The second real freeze with that approval's absolute path, no `--development`, no `--stage`: `state/p9-candidate-1b24194.json`; verify from `/tmp` (drift `[]`); compare with `2c11ca36` (only the approval, its path, the head and the time may differ); the P9 suite once offline. | "Freeze it" |
| R-3 | Block A host preparation, keep-awake first, as §3, plus the new procedure rule. | "Prepare block A" |
| R-4 | Block A's authorization with the exact phrase for the new manifest, then the detached launch. | "Authorize block A" |
| R-5 | Block B, after block A's result (FC-1), with its own host preparation and phrase. | its own answers |

### 5.1 R-1: the production Policy A r2 (2026-12-13)

The operator answered "Write the approval" to "Write the production Policy A r2 approval (step R-1)?".

* **The file:** `state/p9-policy-A-approval-1b24194.json` (`9ea7eaee…`), written at 02:11:52Z by exclusive create.
* **Its content is that of `0f8d5fc1`, with four keys changed:** `approval_channel`, `approved_utc`,
  `candidate_repository_commit` (`1b24194`, where only documents differ from `03f0179`) and `scope`.
* **Kept from `0f8d5fc1`:**
  * `development_only` false;
  * the phase "P9 p9-dynamic-fusion-v1, the real (non-development) candidate";
  * policy `bf1ef9b1`, and the allowed and QGC fields;
  * the 88 P9 files with canonical digest `f98bd9cc`, asserted at write time and equal to `2c11ca36`'s.
* **The scope** is the second real P9 candidate only: the 2 blocks of p9-validation-32, each separately authorized,
  simulated flight only. It excludes V2 flights, dry runs, U2's diagnostic, the retired `2c11ca36` and any other
  candidate, and any transfer.
* **Checks:**
  * it passes `check_policy_approval(..., False)`;
  * it is refused for a development candidate;
  * it passes P3's `load_policy` for Policy A.
* No live lock. No second candidate exists yet.
* Next: R-2, the freeze, needs its own answer.

### 5.2 R-2: the second real candidate `ce8c9124` (2026-12-13)

The operator answered "Freeze it" to "Freeze the second real candidate (step R-2)?".

* **The freeze:** with the absolute approval path, no `--development`, no `--stage`.
  * File: `state/p9-candidate-1b24194.json` (`fab93218…`).
  * Manifest: **`ce8c9124baa5a8f0271b96aef3f39cfdcf61bd84e57e1780df2d35e12bc7cff3`**.
  * Frozen at 02:15:21Z on head `1b24194`, and verified from `/tmp` with drift `[]`.
* **What it is:**
  * development false, engineering credit possible, no execution without authorization;
  * scope p9-validation-32, blocks A and B, replacement cap 2.
* **What it binds:**
  * P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40`, V2 r12 `1ba728d6`;
  * package `60761030`, build `6b62c0dc`, owner `0d1c2d27`;
  * the 34 worlds, base world `457a363a22c4`, server config `dbb151d3`;
  * the 88 P9 files with `f98bd9cc`;
  * approval `9ea7eaee…`, policy `bf1ef9b1`.
* **Against `2c11ca36`**, only these differ: `frozen_git_head`, `frozen_unix_ns`, and in the runtime's
  native-command policy the approval and its path.
* **The P9 suite, once, offline:** 301 of 302 passed.
  * The one failure is the known flaky state-D test `test_gazebos_threads_name_the_one_with_sigint_blocked`, as at the
    first freeze. It passed 3 of 3 runs alone.
  * The nodes check is ok, specs `83037c29` show no differences, and the package is `60761030`.
  * After the suite, `ce8c9124` verifies, and the retired `2c11ca36` still verifies.
* **Not changed or written:** no live lock, and no block authorization, marker, result or run for `ce8c9124`.
* **From now on,** no P9 bound file may change (FC-8), and `ce8c9124` is the candidate for both blocks.
* Next: R-3, block A host preparation (§5's procedure rule included), needs its own answer.

### 5.3 R-3: block A host preparation on `ce8c9124` (2026-12-13)

The operator answered "Prepare block A" to "Prepare the host for block A on ce8c9124 (step R-3)?".

* **Keep-awake first.** The app was asked to keep the computer awake (until the session goes idle) before anything else.
* **A fresh boot.**
  * WSL was already stopped. `wsl --shutdown` ran at 02:21:58Z, Docker Desktop was not running, and the non-WSL
    `vmmem` (PID 8244) stayed.
  * One idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 453) holds boot `42a8b98e`.
* **The pre-check passed** (02:22:16Z, head `ca9bd34`):
  * timesyncd masked and not run this boot;
  * `ce8c9124` verifies (24 s), drift `[]`, MC-trace build as frozen;
  * no marker, result, authorization or lock for `ce8c9124`;
  * the P7 host check passed;
  * R3: 93 samples, all P5, at 1,500 MHz; power on mains; Docker Desktop stopped;
  * the clock check passed (largest step 7 µs, tick 10000);
  * the last power event was 23:26:58Z (before block A's second launch).
* **Quiet-host check, 02:23:21-02:26:38Z: quiet.**

  | Reading | now | block A prep 2 (§3) | dry-run prep |
  |---|---|---|---|
  | Guest io_full, ms in 180 s | 204 | 191 | 323 |
  | D: write mean / max, ms | 1.6 / 29.4 | 1.4 / 29.6 | 1.5 / 29.1 |
  | D: seconds > 20 / > 50 ms | 5 / 0 | 5 / 0 | 4 / 0 |
  | Host CPU busy mean / max, % | 1.7 / 3.6 | 0.9 / 4.3 | 2.8 / 36.0 |
  | Defender mean / max, % of a core | 0.8 / 30.4 | 1.2 / 22.8 | 11.4 / 250 |
  | Temperature mean / max, °C (passive limit 100) | 56.9 / 69.9 | 48.1 / 75.9 | 60.5 / 91.9 |
  | % Processor Performance, mean | 125.2 | 84.0 | 112.3 |

  * Guest: 3,581 samples, largest gap 0.053 s; no swap, no major fault, no allocation stall; no clock step over
    5 ms (largest 50 µs).
  * The largest process was `SetupHost` (mean 18.5 % of a core, max 36.5 %); see O-V4-1.
* **The record:** `state/p9-host-prep-20261213T022810Z.json` (`06bac044…`). It binds boot `42a8b98e`, and the
  clock check passed. The host-sleep check against it passed.
* **Observation O-V4-1: a Windows update is running.**
  * Windows Update's pause expired on 2026-12-11 at 10:21:44Z. Active hours are 07:00-01:00 local.
  * The update processes, still running:
    * `MoUsoCoreWorker` from 00:55:23Z;
    * `WindowsUpdateBox.exe` from 01:07:59Z, which started `SetupHost.exe` (Windows' setup engine for a feature
      update; 749.9 CPU seconds by about 02:30Z);
    * `TrustedInstaller` and `TiWorker` from 01:18:48Z.
  * From 01:12:46Z, Windows Update started and failed to download driver and app updates many times (Realtek and Acer
    drivers, a Store app).
  * No restart is pending. The OS is 23H2, build 22631.5335.
  * `SetupHost` was absent from both of block A's Windows records, and it started after block A, so it is not F-V4-1's
    cause.
  * A setup phase that uses many processors, or an install, during a block could repeat F-V4-1. A feature update would
    also change the host between the blocks.
  * Nothing was changed: Windows Update settings are the operator's.
* **F-V4-1's process list re-checked with CIM.** `Get-Process` cannot read the start time of elevated processes, so the
  §4 list could have missed them. `Win32_Process` creation times show no process created in 00:38-00:50Z still
  running, elevated ones included. F-V4-1 stands as written.
* The keep-alive and the keep-awake hold stay up. R-4 (block A's authorization and launch) needs its own answer.

### 5.4 The Windows update paused; the host checked again (2026-12-13)

The operator answered "I paused updates" to "How should block A handle the running Windows update?". Everything below
was read-only. Nothing was written to `state/`, and no Windows setting was changed by me.

* **The pause:** Windows Update is paused from 02:39:21Z to 2027-01-17T02:39:21Z, for feature and quality updates.
* **The feature update stopped.**
  * Windows Update logged "Windows 11, version 25H2" as failed at 03:15:04Z with `0x800704C7`, the operation was
    cancelled.
  * Setup's log (`C:\$WINDOWS.~BT\Sources\Panther\setupact.log`) was last written at 03:06:58Z.
  * At 03:34:57Z, `WindowsUpdateBox`, `SetupHost`, `TrustedInstaller` and `TiWorker` were no longer running. A new
    `MoUsoCoreWorker` had started at 03:34:33Z with no CPU time yet.
  * A Defender security intelligence update (KB2267602, version 1.465.70.0) installed at 03:24:16-03:24:23Z. A pause
    does not hold these.
  * No restart is pending, and Windows has not restarted. There is no power event after 23:26:58Z.
* **Quiet-host check again, 03:35:51-03:38:51Z: quiet by every reading used so far.**

  | Reading | now | R-3 prep (§5.3) | block A prep 2 (§3) |
  |---|---|---|---|
  | Guest io_full, ms in 180 s | 12 | 204 | 191 |
  | D: write mean / max, ms | 0.9 / 28.6 | 1.6 / 29.4 | 1.4 / 29.6 |
  | D: seconds > 20 / > 50 ms | 1 / 0 | 5 / 0 | 5 / 0 |
  | D: writes per second, mean | 89.7 | 0.5 | 1.1 |
  | Host CPU busy mean / max, % | 1.9 / 11.8 | 1.7 / 3.6 | 0.9 / 4.3 |
  | Defender mean / max, % of a core | 12.3 / 220.8 | 0.8 / 30.4 | 1.2 / 22.8 |
  | Temperature mean / max, °C (passive limit 100) | 59.8 / 90.9 | 56.9 / 69.9 | 48.1 / 75.9 |
  | % Processor Performance, mean | 129.5 | 125.2 | 84.0 |

  * Windows: 174 samples. Guest: 3,586 samples, largest gap 0.051 s; no swap, no major fault, no allocation stall; no
    clock step over 5 ms (largest 140 µs).
* **Observation O-V4-2: another project's files on D: were rewritten during the check.**
  * From 03:37:47Z, D: writes rose to 200-700 per second and 12-32 MB/s (10 s means). Defender rose to 73 % of a core
    (10 s mean; 2.2 cores at most), and the thermal zone reached 90.9 °C.
  * The source was a folder of another of the operator's projects on D: (not this repository and not WSL's disk). There,
    22,129 entries (1.76 GB of files) changed between 03:34:46Z and 03:38:15Z, 21,241 of them under one web-assets
    folder.
  * By 03:39:34Z, D: writes were back to 0. At about 03:42Z, no process named that folder on its command line.
  * It was not this session's work.
  * The quiet readings were met even during it: no D: second over 50 ms, and guest io_full 12 ms. But it is the kind of
    heavy host work §5's procedure rule excludes during a block.
* **The pre-launch checks again, 03:40:48Z (head `ca9bd34`):**
  * the same boot `42a8b98e` (uptime 4,719 s), and the keep-alive (guest PID 453) is up;
  * timesyncd masked and not run this boot;
  * `ce8c9124` verifies (28 s), drift `[]`, MC-trace build as frozen;
  * no marker, result, authorization or lock for `ce8c9124`;
  * the P7 host check passed;
  * R3: 96 samples, all P5, at 1,500 MHz; power on mains; Docker Desktop stopped;
  * the clock check passed (largest step 54 µs, tick 10000);
  * the host-sleep check against `06bac044` passed (no events).
* `06bac044…` stays block A's host-preparation record; no new record was written.
* R-4 (block A's authorization and launch) needs its own answer. §5's rule applies from now until block A's result:
  no other heavy work on the host, including work by apps or agents in other projects.

## 6. Block A on `ce8c9124` (2026-12-13): STOPPED after 9 flights; H10 tolerance (F-V4-4)

The operator answered "Authorize block A" to "Authorize block A on ce8c9124 and launch it?" (step R-4).

* **Before the launch:**
  * keep-awake was requested again (until the session goes idle);
  * a 10 s host sample at 03:43:28Z showed D: at 0.9 writes per second, CPU 3.6 %, and no update process.
* **The authorization:** `state/p9-authorization-p9-validation-32-block-01-ce8c9124baa5.json` (`fc81338d…`), with the
  exact phrase "authorize P9 p9-validation-32 block 1 ce8c9124baa5a8f0271b96aef3f39cfdcf61bd84e57e1780df2d35e12bc7cff3".
* **The launch:** detached at 03:44:24Z (sequencer PID 14672) on boot `42a8b98e`, with the keep-alive.
  * Every pre-sequence check passed: the P7 host check, R3, the clock and host-sleep checks, and no simulator.
  * The marker was consumed (`c938519c…`) at 03:45:18Z.
* **The sequence:** 03:45:17-04:19:41Z (34.4 min). STOPPED, with stop reason
  `stop_rule:safety_unverified:fc5_decision_ledger`.
  * Result `f5fa7bad…`, ledger `3b6418c3…` (9 lines).
  * 9 flown, all valid; 7 not flown: D2-1, S-5, D4-1, D1-1, D2-3, D1-6, D4-4.
  * No replacement, no automatic retry, and the candidate was unchanged at the end.

| Slot | Flight | Outcome | H2 min truth clearance, m | H10 | Transit / T*, s | Wait, s | RTF | Retention |
|---|---|---|---|---|---|---|---|---|
| 1 | S-3 | goal_success | 0.627 static | 866/866 | 43.24 / 42.70 | 0 | 0.9972 | SELECTIVE |
| 2 | D2-5 | goal_success | 1.202 dynamic | 990/990 | 49.45 / 44.80 | 1.75 | 0.9966 | SELECTIVE |
| 3 | D1-7 | goal_success | 1.457 dynamic | 915/915 | 45.56 / 40.90 | 0 | 0.9950 | SELECTIVE |
| 4 | D1-4 | goal_success | 1.397 dynamic | 1194/1194 | 59.64 / 52.35 | 8.96 | 0.9977 | SELECTIVE |
| 5 | D3-4 | goal_success | 1.291 dynamic | 1328/1328 | 66.35 / 43.60 | 0 | 0.9978 | SELECTIVE |
| 6 | D5-1 | goal_success | 1.457 dynamic, 0.963 static | 1029/1029 | 51.40 / 44.65 | 1.65 | 0.9975 | FULL |
| 7 | D3-1 | goal_success | 2.449 dynamic | 941/941 | 44.95 / 40.00 | 0 | 0.9975 | FULL |
| 8 | S-1 | goal_success | 0.620 static | 829/829 | 41.40 / 40.90 | 0 | 0.9964 | SELECTIVE |
| 9 | D5-3 | goal_success, **FC-5** | 0.950 dynamic | **1254/1258** | 43.70 / 41.50 | 3.90 | 0.9977 | FULL |

* **Every flight:**
  * evaluation passed with no failures;
  * H1 0, H3 0, H8 and H9 met, no safety event, tracking at most 0.253 m;
  * the U2 copy was verified, and the pre-flight R3, clock and host-sleep checks passed.
* **Host records:**
  * GPU: no P8 sample, never below the lock.
  * Guest io_full: 1.17-2.47 s per flight, and its largest 50 ms interval at most 50.9 ms.
  * D: writes: one second over 50 ms in D3-4 (261 ms) and one in D3-1 (132 ms); none in the others.
  * Defender: mean at most 3.3 % of a core.
  * The Windows records stopped normally.
* **Observation O-V4-3:** D5-3's I/O record shows paging for the first time in a block flight: 33 pages swapped out and
  1,082 major faults. At least 12.3 GB was available throughout. The flight's RTF was 0.9977, and the paging plays no
  part in F-V4-4 below. Its cause is not identified.

**Finding F-V4-4: H10's reproduction tolerance is smaller than the stack's polygon looseness on a BLIND track's line.**

All of the following was recomputed offline and read-only, with the bound files and nothing written: `safety.py` and
`params.py` for the stack, and `p9_h10_check.py` for the checker.

* **The 4 records:** D5-3's records 396-399 (sim 93.948-94.096 s) are `TRANSLATE` (progress) decisions.
  * Their worst track is obstacle 1, BLIND since 92.864 s, with its line of motion known. A2's `blind_path` applies: the
    obstacle may be anywhere on a segment ahead of where it was last seen, up to `v_max` 0.4 m/s × t. That segment is
    6.65-6.67 m long at the worst τ, 15.4-15.6 s.
* **The stack's margin reproduces exactly.** `Predictions(...).segment(...)` gives the logged margins 0.1066, 0.0914,
  0.0765 and 0.0613 m, with no difference.
* **The checker's exact margin is 0.1559 m larger:** 0.2625, 0.2473, 0.2324 and 0.2172 m.
  * The checker measures the distance to the segment itself. The stack measures the distance to the segment's
    support-function polygon in 48 directions, which is a lower bound.
  * H10 accepts `checker − logged` only within [−1e-6, `POLYGON_SLACK` = 0.05 m], so the 4 records "do not
    reproduce".
* **Why the slack is too small.** The polygon of a segment of length L in D directions can extend beside the segment by
  up to L·tan(π/D)/2. That is 0.218-0.219 m here, so 0.156 m is within what the frozen stack does by design.
* **Safety.** All 4 actions pass S2 under both computations, and H10 reports no S1-S5 violation. The truth clearance
  stayed at least 0.950 m, with H1 0 and H3 0.
* **The other 8 flights** (6,276 decisions with a logged margin) differ from the checker by at most 0.0159 m. Only D2-5
  had BLIND records (51), and they differ by at most 0.0145 m, because their worst point was near the segment's end.
* **The rules.**
  * The contract's FC-5 names "H10 finds an executed action violating S1–S5". H10's row asks "100 % reproduce".
  * The frozen sequencer stops on any H10 violation entry, including a non-reproduction. That is what happened.
  * The checker and its tolerance are bound files of `ce8c9124` (FC-8), and nothing was changed.
  * The tolerance is an error in the H10 checker as written in M2/M3: it did not account for A2's `blind_path` set.
* **Consequences.**
  * Block A is stopped, so block B cannot start (FC-1). Engineering validation can no longer pass with `ce8c9124`.
  * P9-C9 does not apply. Nothing was retried, re-run or changed. The operator decides.
* **State left:**
  * the keep-alive was stopped;
  * no live lock and no simulator process;
  * 514 GB free in WSL;
  * `ce8c9124` is unchanged.
* **Files** (in `state/`): the authorization, marker, ledger and result above, and the 9 flights' GPU, I/O and Windows
  records.
* **Runs** (in `runs/`): `20261213T034605Z-p9-S-3-77af5de7` through `20261213T041626Z-p9-D5-3-f28d82ae`. D5-3's run
  has `p9/h10-record.json` `f0f1b9b0…` and `p9/decision-ledger.jsonl` `7fcc3a65…`.
