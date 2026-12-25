# v3-SIM P9: the V0b measurement plan (D3 follow-up)

**Status: EXECUTED 2026-11-29: 12 of 12 runs valid. D3 lidar configuration, by the pre-registered rule: C3 (lidar
30 Hz, 1,080 beams, ±134.5°) (§9).** The authorization was consumed once ("Authorize V0b"), and the sequence ran from
06:58:40Z to 07:40:41Z UTC. The rest of this document describes the plan as it was authorized.

**Authorization record:**
* The operator prepared V0b ("Prepare V0b (C3/C4/C5)"), then approved the plan with the order C3 > C4 > C5
  ("Approve, prepare auth").
* The plan is `simulation/px4_gazebo_p9/configs/p9_v0b_plan.json`, SHA-256
  `86340ff7dd09bcf49eb7b3b85f2728bd88ff0c251701d03a420370ef44bbe945`.
* The authorization is `~/uav_autonomy/state/p9-v0-authorization-86340ff7dd09.json`, SHA-256
  `5907526cbfbd962b1f27cff7ed213a78186da60f52d629857e456a6cc17a32a7`.
  * It binds this plan and the 20 harness files, and requires three gates.
  * Its phrase is
    `authorize p9 v0b 86340ff7dd09bcf49eb7b3b85f2728bd88ff0c251701d03a420370ef44bbe945 running 12 ground runs`.
* V0b runs only after the final approval. Changing the plan or any harness file invalidates the authorization.
* The options and the evidence behind them are in `docs/v3_sim_p9_d3_options.md`.

## 1. What V0b decides

* **The question:** which of three lidar candidates, if any, adds the lidar to the accepted depth workload within
  every V0 limit. The first one that does, in the pre-registered order, is the D3 lidar configuration.
* **What it does not establish:** like V0, it measures sensor rendering, transport and recording overhead only.
  * It establishes no PX4-integrated navigation, perception quality, freshness requirement or dynamic safety.
  * It creates no candidate and credits nothing.

## 2. Configurations and runs

| | Configuration | Option | What it tests |
|---|---|---|---|
| C0 | depth only, PX4's `x500_depth` | — | the baseline the decision rule needs, measured again in this sequence |
| C3 | lidar 30 Hz, 1,080 beams, **±134.5°** | O3 | 3 cube faces instead of possibly 4 (the ±135° scan ends exactly on the rear face's boundary) |
| C4 | lidar 30 Hz, **540 beams**, ±135° | O2 | a quarter of the first-pass pixels, with the same faces |
| C5 | lidar **15 Hz**, 1,080 beams, ±135° | O1 | half the lidar renders, if its instants fall on the depth camera's |

| Item | Value |
|---|---|
| **Run count** | **12**: 3 per configuration |
| Order | C0 C3 C4 C5 · C3 C5 C0 C4 · C5 C4 C3 C0: each configuration once per block of four, in a different position each block |
| Per run | as V0: startup ≤ 75 s; settle 10 s sim; **window 180 s sim**; deadline 360 s; graceful stop ≤ 15 s |
| Expected time | about **45 min**; at most 12 × 480 s = **96 min** |
| Disk | about 0.1 GB per run; V0 used 62 MB for nine runs |

The world, the mount, the vehicle, the depth camera, the pinned PX4 assets (14), the isolation and the host checks
are V0's, unchanged. Only the lidar's beam count, angles and rate differ per configuration.

## 3. Validity and limits: V0's, unchanged

* **Validity:** V-1 to V-7, as in V0. V-7 now checks each configuration's own scan parameters:
  * the model SDF;
  * the native scan's count, angles and step;
  * the rate.

  A scan whose beam count differs from the configuration's is invalid.
* **Definitions:** D-1 to D-9, as in V0.
* **Limits:** **every L-1..L-7 number is V0's** (accepted 2026-11-29). A test checks all 21 numbers against the V0
  plan.
  * L-4 scales to each configuration's nominal rate, as in V0: at 15 Hz, ≥ 12.5 Hz delivered and a source gap
    ≤ 0.24 s.
  * L-5 is unchanged. All seven boxes lie inside ±134.5°; the outermost bearing is ±128.2°.
* **L-4 remains a screening limit** (V0 clarification 4), not P9's freshness or safety threshold.

## 4. Offline geometry check (as for V0)

`validation/p9_v0_geometry.py` was run on the C3, C4 and C5 models with the pinned PX4 meshes.
* The sensor is at (0, 0, 0.315) m, level.
* Only the lidar's own housing lies in the beam plane, inside the minimum range.
* The propellers are 0.0056 m below the plane, reachable at a tilt of about 0.0315 rad.
* All seven boxes lie wholly inside each field, and no two share a bearing.
* The evaluator's SDF reading of all four worlds matches the plan, and `gz sdf -k` reports every file valid.

## 5. Decision rule (pre-registered)

1. **The C0 baseline:** all three C0 runs valid and meeting the absolute L-1, the absolute L-2 and L-3. Otherwise D3
   remains undecided.
2. **A candidate qualifies** when:
   * all three of its runs are valid and meet L-1 to L-6;
   * it meets L-1, L-2 and L-7 at configuration level (D-9) against this sequence's C0.
3. **The first qualifying candidate in the preference order is the D3 lidar configuration.**
   * **Proposed order: C3 > C4 > C5.** 30 Hz comes before 15 Hz, for freshness with moving obstacles. At 30 Hz, full
     angular resolution comes before half; the extra 1° of rear blind sector is negligible.
   * **The operator confirms or changes this order with the plan.** Changing it changes the plan hash.
4. If none qualifies, D3 returns to the operator. No further measurement happens without a new plan and authorization.

## 6. Stop conditions: V0's, unchanged

* S-1 to S-7 apply.
* The stop file is the same, `~/uav_autonomy/state/p9-v0.stop`.
* A missed limit is a result, not a stop. Nothing is retried.

## 7. Harness

**The V0 harness, generalized** (no frozen P2–P8 file changes):
* `p9_v0_runner.py` and `p9_v0_sequence.py` take the plan with `--plan` (only a JSON file in this phase's `configs/`).
* They bind the plan with the same 19 common files, and require the plan's own gate, `GWM_ALLOW_P9_V0B`, in addition
  to V0's two.
* The phrase is `authorize p9 v0b <plan SHA-256> running 12 ground runs`, and the run directories are named
  `…-p9v0b-…`.
* The asset generator, the probe and the evaluator take each configuration's lidar overrides.
* The evaluator decides by the plan's `decision_preference`.

**Robustness found while testing:**
* A scan whose size differs from its own info is now counted as not seen, not a crash.
* The codec measurement uses the frame's own width.

**V0 is unaffected:**
* The V0 plan is unchanged.
* Re-evaluating the nine V0 runs with the generalized evaluator reproduces all nine run records and the V0 report
  exactly (codec timings aside); the report only gains the `preference` and `adopted` fields.
* The V0 run itself is bound to the harness of commit 7a0f30d.
* `p9_v0_probe.py` was normalized from CRLF to LF; its V0 bytes are recorded in the V0 plan §12.

**Tests:** 37 pass (27 V0 + 10 V0b; 98 with the Recorder V2 suites). The V0b tests cover:
* the unchanged numbers and conditions, and the balanced order;
* each model's parameters, and the mesh-based mount check for all three;
* valid runs per configuration, the L-4 scaling at 15 Hz, and a wrong beam count;
* the preference order through every fallback, the C0 baseline, and an incomplete sequence;
* the authorization's plan, phrase, gates and 20-file binding, and the refusal without the V0b gate;
* plans outside `configs/` refused.

## 8. Execution, after approval

1. `p9_v0_sequence.py prepare --plan simulation/px4_gazebo_p9/configs/p9_v0b_plan.json` writes the authorization,
   which is presented for the final approval.
2. `p9_v0_sequence.py execute --authorization … --confirm "<phrase>" --operator Neura-Shadow` runs from WSL, in the
   background, with `GWM_ALLOW_OPTIONAL_RUNTIME=1 GWM_ALLOW_P9_V0=1 GWM_ALLOW_P9_V0B=1`.
3. Afterwards:
   * the report is copied to `docs/evidence/v3_sim_p9_v0b_report.json`;
   * the results are added here;
   * one milestone commit holds the options note, this plan, the generalized harness and the results.

## 9. Results (executed 2026-11-29)

**Sequence:** completed, no stop condition, nothing retried.
* The 12 runs used 42 min of wall time and 99 MB of disk.
* Evidence, in `~/uav_autonomy/state/`:
  * `p9-v0-86340ff7….result.json` (`2e954a6b…`);
  * `.ledger.jsonl` (`907c8789…`);
  * `.consumed.json` (`17640f53…`);
  * `.report.json` (`e11cc96e…`, copied byte-identical to `docs/evidence/v3_sim_p9_v0b_report.json`).
* The run directories are `~/uav_autonomy/runs/20261129T0*-p9v0b-*`.

**Per run** (all 12 valid):

| # | Config | RTF mean | Stalled intervals (longest) | Lidar delivered | Lidar instants at a depth instant | Box error max | Gazebo RSS | Gazebo CPU | Per-run limits |
|---|---|---|---|---|---|---|---|---|---|
| 0 | C0 | 0.99960 | 0 | — | — | — | 518 MiB | 0.62 | L-1..L-3 met |
| 1 | C3 | 0.98044 | 1 (0.278 s) | 30.3 Hz | 5,455 of 5,455 | 0.0036 m | 702 MiB | 1.02 | L-1..L-6 met |
| 2 | C4 | 0.91834 | 69 (0.367 s) | 30.3 Hz | 5,455 of 5,455 | 0.0086 m | 747 MiB | 1.09 | **L-1 missed**; L-2..L-6 met |
| 3 | C5 | 0.97693 | 0 | 15.15 Hz | 2,728 of 2,728 | 0.0078 m | 643 MiB | 0.85 | L-1..L-6 met |
| 4 | C3 | 0.99738 | 0 | 30.3 Hz | 5,455 of 5,455 | 0.0040 m | 703 MiB | 0.90 | L-1..L-6 met |
| 5 | C5 | 0.98592 | 0 | 15.15 Hz | 2,728 of 2,728 | 0.0082 m | 642 MiB | 0.79 | L-1..L-6 met |
| 6 | C0 | 1.00001 | 0 | — | — | — | 523 MiB | 0.59 | L-1..L-3 met |
| 7 | C4 | 0.98629 | 0 | 30.3 Hz | 5,455 of 5,455 | 0.0079 m | 747 MiB | 1.01 | L-1..L-6 met |
| 8 | C5 | 0.96720 | 1 (0.115 s) | 15.15 Hz | 2,728 of 2,728 | 0.0083 m | 641 MiB | 0.88 | L-1..L-6 met |
| 9 | C4 | 0.98247 | 0 | 30.3 Hz | 5,455 of 5,455 | 0.0083 m | 740 MiB | 1.05 | L-1..L-6 met |
| 10 | C3 | 0.97123 | 0 | 30.3 Hz | 5,455 of 5,455 | 0.0037 m | 702 MiB | 0.97 | L-1..L-6 met |
| 11 | C0 | 0.99980 | 0 | — | — | — | 518 MiB | 0.62 | L-1..L-3 met |

Every run:
* depth 30.3 Hz delivered, with 30.3 distinct render instants per sim second;
* every lidar run: 0 self-hit beams, every box seen in every check, 0 recorder drops, every range exact in float32.

**Configuration level** (D-9), against this sequence's C0:

| | C0 | C3 | C4 | C5 |
|---|---|---|---|---|
| RTF mean | 0.99980 | **0.98302** | 0.96237 | 0.97668 |
| L-1 (≥ 0.97980) | — | **met (+0.0032)** | missed | missed (−0.0031) |
| stall rate (intervals / 100 s; ≤ C0 + 1.0) | 0.00 | 0.18: met | 12.29: missed | 0.18: met |
| Gazebo RSS (median; increase ≤ 512 MiB) | 518 MiB | 702 MiB, +184 MiB: met | 747 MiB, +229 MiB: met | 642 MiB, +124 MiB: met |
| every run meets L-1..L-6 | yes | **yes** | no (run 2, L-1) | yes |
| **qualifies** | — | **yes** | no | no |

**Decision (pre-registered rule):**
1. The C0 baseline is suitable: 3 of 3 runs are valid and meet L-1, L-2 and L-3, with RTF 0.99980.
2. C3, the first in the order, qualifies.
3. **The D3 lidar configuration is C3: lidar_2d_v2 at 30 Hz, 1,080 beams, ±134.5°.**

**Descriptive findings** (post hoc; not part of the decision):
* **Every candidate rendered in step with the depth camera.**
  * 15 Hz fired on every second depth instant (2,728 of 2,728), so it added no render cycles, unlike V0's 10 Hz.
  * C5 still cost RTF −0.023 for half the lidar renders, so halving the rate did not halve the cost. Presumably the
    cycles in which the lidar renders take longer; V0b does not measure per-cycle time.
* **Fewer faces helped most.**
  * C3 used about 40–45 MiB less Gazebo memory than every ±135° 30 Hz run (702–703 MiB against 740–747 MiB, here
    and in V0), consistent with one cube face fewer.
  * Across sequences, C3's mean RTF is 0.983 against V0's C1 0.974.
* **Fewer beams helped too, but C4 is out by the rule.** C4's later two runs averaged 0.984. Its first run (0.918,
  69 stalled intervals, the only run with a stall burst) looks like a host disturbance. The rule required every run
  to meet L-1 and was applied as written.
* **Run-to-run spread is real:** C3 ranged 0.971–0.997 and C5 0.967–0.986. C3's configuration margin is small
  (+0.0032), and the full stack (PX4 and the P9 nodes) adds load on top.
* **Lidar recording:** hds-zlib1 stores 22.2 % of raw at 1,080 beams and 27.1 % at 540, round-trip byte-exact.

**What C3 means for M1:**
* 30 Hz scans with 0.25° spacing over ±134.5°, leaving a 91° rear blind sector that M1 must state among its blind
  zones (D5).
* Gazebo-only overhead: RTF −0.017, +0.36 core of Gazebo CPU, +184 MiB.
* V0b establishes no PX4-integrated performance. The full-stack cost is measured when PX4 runs with it (V2).
