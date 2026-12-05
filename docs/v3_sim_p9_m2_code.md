# v3-SIM P9-M2: code and tests, offline, and V1 (contract `p9-dynamic-fusion-v1` §13 item 3)

**Status: ACCEPTED by the operator on 2026-12-05 ("Accept M2"), together with interpretations I-1 to I-9 of §6. P9-M2 is
COMPLETE** (code commit `d171269`, V1 record `e57e3957…`). M2 was authorized with "Authorize P9-M2" (2026-11-29) and
continued with "Continue M2".
* The acceptance authorizes nothing to build, run or freeze. Next, each separately authorized, comes P9-M3 (§7).
* Nothing was built, no SITL or PX4 ran, no candidate exists and nothing was deleted. The only simulator runs of M2 were
  the separately authorized Gazebo-only C6 and C6b prototypes ([C6](v3_sim_p9_c6_plan.md)).
* No P2–P8 file and no accepted record changed. The approved specs `83037c29…` reproduce (`p9_specs.py check`: no
  difference), and the bound P8 candidate `fe2a0c6e…` still verifies.
* The runtime paths (the nodes, the runner, the launcher and the sequencer) run for the first time in P9-M3: in V2, then
  in the development candidate's dry run.

The findings and the decisions on the way are in the [M2 checkpoints](v3_sim_p9_m2_checkpoint.md) 1–5, the amendments
[A2](v3_sim_p9_amendment_a2_draft.md) and [A3](v3_sim_p9_amendment_a3_draft.md), the [C6 decision](v3_sim_p9_c6_plan.md)
and the [F-CT-1 addendum](v3_sim_p9_fct1_addendum_draft.md).

## 1. Files (all in `simulation/px4_gazebo_p9/` unless named otherwise)

| Area | File | Lines | SHA-256 | Role |
|---|---|---:|---|---|
| Package `gwm_dynamic_navigation` | `params.py` | 39 | `86c0e986…` | the bound parameter files, checked by file hash (B5, FC-8) |
| | `fusion.py` | 160 | `92e07da5…` | the log-odds grid: depth columns and lidar beams; export to the P4 tri-state grid (S1, S3) |
| | `tracker.py` | 358 | `760df87f…` | lidar clusters off the static map, a CV Kalman filter per track, confirmation, coasting, the blind-zone keep (E-10) |
| | `safety.py` | 155 | `ed9bfb30…` | S2 footprints over T_h = 18 s for every plan, HOLD included (S2, S4; A2) |
| | `planner9.py` | 67 | `93dfeac0…` | the frozen P4 lattice for progress, plus 360° evasive candidates |
| | `supervisor9.py` | 156 | `be657046…` | NORMAL, YIELD, SIDESTEP, HOLD, ABORT; staleness; `no_safe_action` (S4, S5, S8; A3) |
| | `mission9.py` | 96 | `3ab09cd2…` | `P9Mission(P4Mission)`: `Supervisor9` in TRANSIT, the decision ledger (S9) |
| | `perception9.py` | 147 | `41b8776e…` | the frozen P3 depth path, the lidar, the fused grid and the tracks at 10 Hz |
| | `ledger.py` | 43 | `8f038489…` | `p9/decision-ledger.jsonl`, fsynced, closed in the controller result |
| | `p9_control_node.py`, `p9_perception_node.py` | 410, 228 | `95ea9857…`, `6ae42995…` | **generated** from the accepted P4 nodes by `scripts/p9_nodes.py` (declared edits); they record their subscriptions (S10) |
| Runtime | `scripts/p9_manifest.py` | 462 | `eea641f4…` | the candidate identity and bindings, authorizations, dry runs, live locks (§2.1) |
| | `scripts/p9_runner.py` | 343 | `b2040163…` | the flight supervisor over the accepted P7-E/P4 runner (§2.2) |
| | `scripts/run_p9_block.py` | 300 | `3f66d529…` | the block sequencer: FC-1..FC-3 reused, FC-5..FC-9 (§2.3) |
| | `scripts/p9_flight_assets.py` | 151 | `7bc1ba35…` | the flight world, the C3 vehicle, the lidar bridge and the PX4 `gz_env` rewrite |
| | `scripts/run_p9.sh`, `owner/p9_namespace_owner.py`, `owner/p3_runner.py` | 37, 15, 13 | owner `0d1c2d27…` | the launcher; the owner copy (byte-identical to P3's); the shim |
| | `scripts/verify_p9_evidence.sh` | 26 | `960559dc…` | evaluation and classification in the accepted evaluators' environment |
| | `scripts/p9_build.py`, `scripts/build_p9.sh` | 56, 18 | — | the build (an M3 step; **not run**) |
| Validation | `validation/p9_truth_observer.py` | 131 | `951ec7e6…` | vehicle and obstacle truth and contacts; imports nothing of the stack (B4) |
| | `validation/p9_lidar_recorder.py` | 114 | `aadb7819…` | the lidar stream (Recorder V2, hds-zlib1), evidence only |
| | `validation/p9_evaluate.py` | 217 | `e6383a52…` | H1–H11, N1–N5 per flight against the specs and the oracle |
| | `validation/p9_flight_evaluate.py` | 219 | `6b99ab8f…` | the P4/P3 flight checks inherited, plus the P9 truth side → `p9-evaluation.json` |
| | `validation/p9_classify.py` | 173 | `ea52ea18…` | P7-E §8 through the frozen P7 classifier, plus FC-6, FC-7 and the FC-9 fact |
| | `validation/p9_h10_check.py` | 185 | `2bd97a12…` | H10: every decision re-checked offline, S2 written from the contract |
| V1 | `v1/p9_lidar_sim.py`, `p9_pose_drift.py`, `p9_dev_scenarios.py` | 83, 59, 183 | — | the C3 lidar simulator, the P8 localisation error, the development and held-out sets |
| | `v1/p9_tracking_accuracy.py`, `p9_static_replay.py`, `p9_closed_loop.py`, `p9_hold_error.py` | 129, 145, 275, 70 | — | V1 items 2, 3–4 and 5; the A2 hold-error record |
| | `v1/p9_v1_record.py` | 180 | `25d724ad…` | the V1 record (§3) |
| Tests | `validation/test_p9_*.py`, `diagnostics/p9/test_p9_fct1_recheck.py` | — | — | 144 tests (§5) |

V0, V0b, C6 and the specs code (M1) are unchanged by this report.

## 2. The flight path

### 2.1 Manifest (`p9_manifest.py`)

A P9 candidate binds, besides the P8 candidate `fe2a0c6e…` (and through it P3–P7-E):
* every P9 source file (`configs`, `gz`, `owner`, `scripts`, `specs`, `validation`, `v1`, the package);
* the approved specs: the canonical hash reproduced from the bundle body, and every file and code hash it lists
  matching the disk (B5);
* the two parameter files by raw file hash, as the nodes check them;
* the flight worlds: for each of the 34 flown scenarios (V3 and V4) the world, scenario and trajectory hashes, built
  from the pinned PX4 tree's base world; the C3 vehicle model, the lidar bridge and the obstacle system;
* the V1 and V2 records, which must exist and record a pass (H11; FC-8 on drift);
* the build receipt, the namespace owner, Policy A and the runtime identity, as P8.

It refuses a specs bundle that is not `83037c29…`, a world whose assets differ from the V0b pins, an unauthorized
block, a second use of an authorization, and a dry run of anything but the two V3 scenarios on a development candidate.
Block authorizations bind the schedule hash and one attempt.

### 2.2 Runner (`p9_runner.py`)

`P9Runner(P9Flight, P7P4Runner)` reuses the accepted P7-E flight supervisor (the D15 window, the P2 checks, the P4
controller and its stop) and changes only:
* **preconditions:** the P9 manifest, the dry-run approval or the block authorization and its marker, the slot, the
  WSL host;
* **the world:** the scenario's world, rebuilt from the pinned base world, must hash as the candidate binds it, or the
  flight aborts before PX4 starts (`p9_world_differs_from_the_bound_world`);
* **PX4:** the run-local `gz_env.sh` points PX4 at the P9 world and the C3 model (`x500_depth_71`);
* **sensing:** the truth observer and the lidar recorder start first, then the lidar bridge and the P9 perception node;
* **the controller:** `p9_control` with the two parameter files and their hashes;
* **stop:** perception and the lidar bridge stop before the sensor bridge; the truth observer and the recorder last.

### 2.3 Sequencer (`run_p9_block.py`)

The P7-E block functions, with:
* **FC-3** (P7-E assessment) unchanged; **FC-9**: an H9 envelope breach makes the flight infrastructure-invalid;
* **FC-5:** H10 runs on every flight; a missing, unparseable or unclosed decision ledger, or an H10 failure, stops
  the batch as safety-unverified;
* **FC-6, FC-7** through the classification (§2.4);
* **B6:** an invalid flight is replaced once at the block's end, at most 2 per block; a third invalid flight stops
  the block;
* **retention** (§9) written in each flight's assessment.

### 2.4 Evaluation and classification

* `p9_flight_evaluate.py`: the inherited P4/P3 checks (artifacts, depth stream, P4 performance, RGB absence, the P2
  integrity, native commands, RTF, renderer, competing publisher), plus the P9 truth side: truth intervals ≤ 0.05 s
  while airborne, the contact ledger, H1, H2, H3, H8, H9, setpoint containment, tracking and response latency.
* `p9_classify.py`: the frozen P7 classifier (validity, classes, D15), plus `safety:contact_ledger_missing` as
  unverified, the FC-6 ledger events as safety events, FC-7 as an integrity stop and the FC-9 fact.

## 3. V1

**The V1 record** `docs/evidence/v3_sim_p9_v1_record.json` (`e57e3957…`) was compiled once by `v1/p9_v1_record.py`
on 2026-12-05 (about 4 minutes, offline). **`summary.passed`: true.** It binds:
* the package hash `2c083b87…` (all 16 package files);
* the parameter files (stack `9ce88ae7…`, impl `2f25b003…`);
* the approved specs `83037c29…`.

| Item | Result | Gate |
|---|---|---|
| 1 Unit and property tests | 144 passed (the 10 P9 test files) | met |
| 2 E-10, held-out set | **Seed 7771**, never used before (the M2, A2 and A3 studies used 7731–7761, 9021 and 9022). 31 scenarios, 26 measured (the turning D3 ones are outside the envelope since A2-5); 10,160 samples, 64 confirmations. Over all: confirmed within 0.40 s at most (limit 1.0 s); p95 errors 0.070 m (0.15 m), 0.027 m/s (0.10 m/s), 0.0004 m (0.10 m). Every family is within every limit. | met |
| 3 Static replay | The record of checkpoint 5: 35 P8 flights, 53,400 frames, 1,434,709 held returns, **0 erased**. It counts because its five sources (`fusion.py`, `perception9.py`, both parameter files, `p9_static_replay.py`) are unchanged on disk. | met |
| 4 D7, depth only | agreement with P4's grids: median 99.1 %, minimum 98.0 % of the known cells | descriptive |
| 5 Kinematic closed loop, the 32 V4 scenarios | 32 of 32 goals; 0 `no_safe_action`; 0 aborts; 0 H3 steps; minimum truth clearance 1.044 m to moving obstacles, 0.624 m to boxes; 2,172 holds judged clear, none breaking H2 (minimum margin 0.366 m); N3 time efficiency median 0.907, minimum 0.665; N5 wait median 0 s, maximum 6.9 s | descriptive; credits nothing |

The record's outputs (`v3_sim_p9_v1_tracking.json` `9753f07a…`, `v3_sim_p9_v1_closed_loop.json` `699a0a96…`) sit
beside it, and the compiler refuses to run again while they exist. The held-out set is not stored: its seed, the
generator's hash and the set's own hash (`49ddebf4…`) reproduce it.

## 4. The flight worlds against the pinned PX4 tree (read-only)

Checked in WSL without starting anything:
* the pinned mc-trace PX4 tree matches every V0b asset pin; its base world hashes `457a363a…`;
* all 34 flight worlds build from it; every contact sensor writes its topic under `<contact>` (F-CT-1; 0 problems);
* the vehicle is the V0b C3 model (`p9_x500_depth_lidar_30hz_fov269`): `model.sdf` `751f51d0…`, `model.config`
  `5661ce22…`; the lidar bridge `3796fadd…`; the obstacle system `0e6bffe2…`.

## 5. Tests

144 P9 tests pass in WSL (`validation/`, `diagnostics/p9/`), among them 28 for the flight path and 6 for the V1
record. They include every flight world and its contact topics, the refusal of the P4 world form, the manifest's
tamper checks, the runner's launch and stop order and its world check, classification, FC-5 and FC-9 assessment, B6
(the cap of 2 and the third invalid flight), an 18-flight block with complete accounting, and the evaluator's truth
side on synthetic flights.

## 6. Interpretations, for acceptance with this report

| # | Item | Interpretation |
|---|---|---|
| I-1 | H3 | An imminent-contact state fails H3 in the report but does not stop the batch: neither the inherited stop list nor §8 holds it. |
| I-2 | FC-5 | Applied literally: H10 runs on every flight, so a missing ledger stops the batch even when the controller never started (as P8). |
| I-3 | Dry runs | They fly only V3-1 and V3-2, so the V4 scenarios stay unflown before V4. |
| I-4 | B6 | The cap of 2 replacements per block is a subclass of the P7-E block rules; dry runs replace nothing. |
| I-5 | P4 §6.1 | The inherited P4 performance items remain integrity events, not stops. |
| I-6 | Controller identity | The generated node keeps the P4 name, so the controller result says `p4_control`; the evaluator also requires the process to be `p9_control`. |
| I-7 | Retention | The lidar stream's profile is set at launch (FULL_VALIDATION for the 5 reference flights and the dry runs). Both profiles store every scan in flight; the profile governs only later retention. A safety or integrity event promotes the flight to FULL_VALIDATION in its assessment, before any retention runs. |
| I-8 | Owner | The owner copy and its `p3_runner` shim live in `owner/`, because `scripts/` holds the V0 runner, which imports P3's own `p3_runner`. |
| I-9 | V1 | E-10 is measured on a held-out set with a fresh seed, on the code to be frozen; the static replay counts by the identity of its sources, without a re-run (§3). |

## 7. Open, for P9-M3 (each step separately authorized)

1. **V2 (5 flights, a passive vehicle hovering in the start zone).** The hover mode is not written: the runner refuses
   V2 items. Its design (a hover-only controller path, and a manifest variant without the V2 record, since V2 itself
   produces it) is presented before V2's authorization. The lidar adds 0.37 kg to the vehicle; V2 measures the
   full-stack cost (RR-P9-5) and E-10/E-11 against truth.
2. The build (`build_p9.sh --build`).
3. The development candidate, its dry run on V3, the production Policy A and the real freeze.

Any change to the package after the V1 record invalidates it (FC-8): the record is then compiled again with a fresh
seed.
