# v3-SIM P9-M0: the V0 measurement plan

**Status: EXECUTED 2026-11-29: 9 of 9 runs valid. D3 decision: NEITHER RATE; D3 RETURNS TO THE OPERATOR (§12).**
The authorization was consumed once, and the sequence ran from 05:28:01Z to 06:00:07Z UTC. The rest of this document
describes the plan as it was authorized.
* The operator accepted the architecture, the nine ground runs, the Latin-square order, the 180 s windows and the
  L-1..L-7 numbers. The operator asked for five clarifications (§11). They are made here without changing any number,
  the run cap, the stop conditions or the no-retry rule.
* The plan is `simulation/px4_gazebo_p9/configs/p9_v0_plan.json`, SHA-256
  `617b43a7af09cc87ce3f4a362709b9785405256dba201f45b18894b04af8bcd7`.
* The authorization is `~/uav_autonomy/state/p9-v0-authorization-617b43a7af09.json`, SHA-256
  `45ca0666b7edca502ab8ede15869cc27f7bf86b1e0cabac328af3ca7a8fe28d9`. It binds this plan and the 20 harness files.
* Nothing has run. Changing anything in the plan or the harness invalidates the authorization.

## 1. What V0 decides, and what it does not

* **What it measures:** what adding `lidar_2d_v2` to the accepted OakD-Lite depth workload costs, at 30 Hz and at
  10 Hz. That decides the D3 lidar rate.
* **What it does not establish (operator clarification 5):** V0 measures sensor rendering, transport and recording
  overhead only. It does not establish:
  * PX4-integrated navigation performance;
  * perception quality;
  * freshness requirements;
  * dynamic safety.

  Those belong to M1 and the formal validation. V0 creates no candidate and credits nothing.
* **Ground-only is sufficient here:**
  * Gazebo owns the clock and the sensor rendering.
  * PX4 only follows the Gazebo clock (`GZBridge::clockCallback`); it never gates the step.
  * So the cost of a sensor is measurable without the autopilot. The PX4 interaction is exercised later, in V2.

## 2. What runs, and what does not

| Runs in every V0 run | Never runs in V0 |
|---|---|
| the Gazebo server with the V0 world, on the pinned P3 D3D12 profile and shim | PX4, the DDS agent, QGC |
| the native probe: clock, vehicle truth pose, depth headers, lidar scans, and the lidar ranges into Recorder V2 | the P2 controller, any flight API |
| the `ros_gz` bridge: the depth image, plus the LaserScan in C1/C2 | any P3–P8 perception, planning or recovery code |
| a ROS receipt counter, as the P9 stack would subscribe | arming or any command to a vehicle |
| `nvidia-smi` at 1 Hz (optional: it is recorded if it cannot run in the namespace) | |

**Isolation:** each run executes inside a private PID and network namespace that holds the workspace lock, as the
P3–P8 runs did. The vehicle rests on the ground, and its motors get no command.

## 3. Runs, order and durations (unchanged)

| Item | Value |
|---|---|
| C0 | depth only: PX4's `x500_depth`, unchanged (the model of every accepted phase) |
| C1 | depth + lidar at 30 Hz: `p9_x500_depth_lidar_30hz` |
| C2 | depth + lidar at 10 Hz: `p9_x500_depth_lidar_10hz` |
| **Run count** | **9**: 3 per configuration |
| Order | C0 C1 C2 · C1 C2 C0 · C2 C0 C1 (a Latin square: each configuration runs once in each third, so host drift does not favour one) |
| Per run | startup ≤ 75 s wall; settle 10 s sim; **measurement window 180 s sim**; graceful stop ≤ 15 s per process |
| Run deadline | 360 s wall; the sequence kills a run's namespace if it is still alive 120 s after that |
| Expected time | about 4–5 min per run, about **40 min** in total; at most 9 × 480 s = **72 min** |
| Disk | about 0.1 GB per run (no depth pixels are stored; the lidar stream is ~25 MB at 30 Hz); WSL has 679 GB free |
| Memory | 8.1 GB available at preparation; a run starts only with at least 5 GiB available |

## 4. World, model and the geometry check (operator clarification 3)

**World:** the pinned PX4 `default.sdf`, renamed `gwm_p9_v0`. It holds seven static 4 m boxes around the vehicle:
* front (4, 0), front-left (3, 2), left (0, 3), right (0, −2.5), rear-left (−2, 3), rear-right (−2, −3);
* a 0.3 × 3 m wall at (6, −2).

**Model:** PX4's `x500_depth` unchanged (x500, OakD-Lite, CameraJoint), plus one `lidar_link`.
* The link carries `lidar_2d_v2`'s inertia, collisions, mesh and `gpu_lidar` sensor: 1,080 beams over ±135°, 0.1–30 m,
  0.01 m resolution, noise σ 0.001 m. The topic is explicit: `/gwm/p9/lidar/scan`.
* **Mount:** the link sits at (0, 0, 0.26) in the model frame, with the sensor 0.055 m above it. That is PX4's
  `x500_lidar_2d` height, moved to x = 0 because the OakD-Lite occupies x = 0.12. The model frame lies 0.24 m below
  `base_link`, because x500_base carries its own 0.24 m pose into the merge.

**Pinned inputs:** the plan pins the SHA-256 of 14 PX4 inputs. A run refuses to start if any differs:
* the world, 5 model files, the lidar mesh and `server.config`;
* new with the clarification: the six vehicle meshes the geometry check reads (two propellers, motor base, motor bell,
  frame, OakD-Lite).

**Offline geometry check** (`validation/p9_v0_geometry.py`). It is independent of the asset generator. It composes
the model SDF as Gazebo does (merge includes, link and visual poses) and reads every vehicle visual from the pinned
meshes. The `gpu_lidar` renders visuals, so visuals are what a beam can hit. Result for C1 and C2:

| Check | Result |
|---|---|
| sensor origin (model frame) | (0, 0, 0.315) m; level |
| vehicle visuals in the beam plane | only the lidar's own housing, within 0.0413 m, inside the 0.1 m minimum range |
| closest visual outside the plane | the four propellers: top at 0.3094 m, **0.0056 m below the beam plane** |
| tilt at which a beam would reach them | about **0.0315 rad (1.8°)** |
| other visuals | frame and FMU ≥ 0.0235 m below; motor bells 0.026 m; motor bases 0.032 m; OakD-Lite 0.045 m |
| field of view | all seven boxes lie wholly inside ±135° (the rear boxes reach ±128.2°) |
| occlusion | no two boxes share a bearing, so no box hides another |

**Consequence:** a beam can reach a propeller only if the vehicle rests tilted by about 1.8° or more. L-5 (0 self-hit
beams) measures this at run time, and the truth tilt is reported per run.

**Consistency with the L-5 evaluator:**
* The evaluator takes the boxes and the ground from the world SDF the run loaded, and the mount and scan parameters
  from the model SDF it loaded. V-7 checks both against the plan.
* It takes the vehicle pose from the simulator's truth (`/world/gwm_p9_v0/pose/info`, recorded by the probe as P3
  did), composed with the mount.
* The analytic range is a 3D ray against every box and the ground. A beam counts for a box only when that box is its
  first hit inside the range limits.
* **Why the pose source changed:**
  * The prepared evaluator used the scan's own `world_pose`.
  * The gz-sensors source copies that field from the sensor's `Pose()` without composing it with the parent, so it
    is probably the link-relative pose.
  * That version worked only because the vehicle sits at the origin with yaw 0.
  * The field is now recorded for comparison only.
* `gz sdf -k` reports every generated world and model valid, and the evaluator's SDF reading of all three worlds
  matches the plan.

## 5. What is measured (per run, inside the 180 s window)

| Item | Source |
|---|---|
| RTF mean and minimum; stalled intervals and merged stalls (§6.1) | native Gazebo clock |
| depth delivered rate, maximum source gap, sequence jumps | native depth headers |
| lidar delivered rate, maximum source gap | native lidar scans |
| ROS-side rate and longest receipt stall, depth and lidar | the ROS counter |
| self-hit beams (finite range < 0.35 m) | lidar ranges |
| box check, once per simulated second: each box's measured minimum against the analytic first-hit range from the truth pose | lidar ranges, world and model SDF, vehicle truth pose |
| float32 exactness of every range | probe |
| Recorder V2: drops, encode p99, `stream_eval_v2` | probe and evaluator |
| *descriptive:* the vehicle's truth drift and largest tilt; the scan `world_pose` against the truth; CPU fraction and RSS per process; the Gazebo increase over C0; MemAvailable; load; GPU memory and utilization; codec ratios (raw / zlib1 / hds-zlib1) with a byte-exact round trip; run bytes | truth ledger, 1 s resource ledger, `nvidia-smi`, evaluator |

## 6. Validity, definitions and limits

**Validity:** a run that fails any of these is invalid and stops the sequence.

| ID | Requirement |
|---|---|
| V-1 | the renderer is `D3D12 (NVIDIA GeForce RTX 4060 Laptop GPU)`, from a fresh ogre2 log, with no software renderer; the pinned D3D12 libraries match |
| V-2 | every required process stops gracefully within 15 s (the frozen P3 classifier) |
| V-3 | startup within 75 s; the whole window observed within 360 s |
| V-4 | the probe and the counter close their ledgers without an error |
| V-5 | MemAvailable ≥ 2 GiB at every 1 s sample |
| V-6 | the lidar stream closes complete and passes `stream_eval_v2` (C1/C2); there is no lidar stream in C0 |
| V-7 | the declared world and model ran (details below) |

V-7 in detail:
* The world SDF holds exactly the plan's boxes (static, axis-aligned, visual = collision), a ground plane, and the
  vehicle include at the plan pose.
* In C1/C2:
  * the model SDF holds the plan's mount and scan parameters;
  * the native scans report them: 1,080 beams, ±135°, the plan's step and range limits, at the configured rate;
  * the vehicle truth pose covers the window.
* In C0: no lidar topic.
* In all configurations: depth at 640 × 480 from `camera_link`.

### 6.1 Definitions (operator clarification 2)

| ID | Definition |
|---|---|
| D-1 time bases | **Simulation time** is Gazebo's clock and the sensor header stamps. **Wall time** is the host monotonic clock at receipt. Source gaps and delivered rates are in simulation seconds. Receipt stalls, clock intervals and stall durations are in wall seconds. |
| D-2 window | [begin, end] in simulation seconds. A message belongs to the window when its sensor stamp lies inside; a clock row when its simulation time does. |
| D-3 source | Measured by the native probe. Delivered rate = (n − 1) / (last − first stamp). **Source gap** = the largest difference between consecutive stamps, in arrival order (sim s). |
| D-4 ROS | ROS rate = the messages received whose stamps lie in the window / the window length (sim s). **Receipt stall** = the largest wall time between consecutive receipts (wall s). |
| D-5 interval | The time between two consecutive retained clock rows (at least 0.1 s wall apart). Its RTF = simulation advance / wall duration. Run RTF mean = total simulation advance / total wall time over the window's rows. |
| D-6 stall | An interval is stalled when its RTF < 0.5. **A maximal run of consecutive stalled intervals is one stall**, and its duration is the sum of their wall durations. L-2's "longest stall" is the longest merged stall. |
| D-7 stall rate | Counts stalled intervals (the P7-E/P8 unit): 100 × stalled intervals / window wall seconds. Merged stalls are also reported. |
| D-9 configuration level | Computed only when all three runs of the configuration and of C0 are valid. **RTF** = the mean of the run RTF means. **Stall rate** = stalled intervals pooled over the runs / their pooled window wall seconds × 100. **Gazebo RSS** = the median of the per-run maxima. Each value is compared with C0's, computed the same way. |

### 6.2 Limits (numbers accepted 2026-11-29, unchanged)

Evaluated on valid runs only.

| ID | Limit | Basis |
|---|---|---|
| L-1 | every run's RTF mean ≥ 0.95; configuration mean ≥ C0's − 0.02 | P8-P4R depth-only flights: median 0.9987, min 0.9963. P3 readiness with the RGB consumer: 0.803. |
| L-2 | no stall longer than 1.0 s wall (merged, D-6); stall rate ≤ C0's + 1.0 per 100 s (D-7) | the P7-E/P8 stall definition; the P3 receipt-stall limit |
| L-3 | depth: ≥ 25 Hz delivered, source gap ≤ 0.12 s, ROS ≥ 25 Hz, ROS receipt stall ≤ 1.0 s | the accepted P3 limits, unchanged, must still hold with the lidar |
| L-4 | lidar: ≥ 25/30 of nominal delivered, source gap ≤ 3.6 periods (0.12 s at 30 Hz, 0.36 s at 10 Hz), ROS ≥ 25/30 of nominal, ROS receipt stall ≤ 1.0 s | the P3 depth limits scaled to the lidar rate |
| L-5 | 0 self-hit beams; every box seen in every check, within ±0.10 m of the analytic range (§4) | no beam may hit the vehicle; the declared geometry must appear where it is |
| L-6 | lidar recording: 0 drops, encode p99 ≤ 15 ms, `stream_eval_v2` passed | the Recorder V2 R2-2 thresholds |
| L-7 | the Gazebo RSS increase over C0 ≤ 512 MiB | the 15 GB host; P8 flights fell to 6.66 GB available |

**L-4 is a V0 screening limit only (operator clarification 4).** It does not become P9's operational freshness limit or
a dynamic collision-avoidance safety threshold. M1 derives those from the avoidability envelope (D5).

A missed limit is a **measurement result**, not a stop condition.

## 7. Decision rule (pre-registered)

1. **The C0 baseline (operator clarification 1).** Each of the three C0 runs must:
   * be valid (V-1 to V-7);
   * meet the absolute L-1 (run RTF mean ≥ 0.95);
   * meet the absolute L-2 (longest stall ≤ 1.0 s);
   * meet L-3.

   Otherwise the baseline is unsuitable: the result is reported and D3 remains undecided. A sequence that stopped
   early is undecided too.
2. If C1 meets L-1 to L-7 in every run and at configuration level, the D3 lidar rate is **30 Hz**.
3. Otherwise, if C2 meets them, it is **10 Hz**.
4. Otherwise neither rate is adopted, and D3 returns to the operator (fewer beams, another rate or another mount). No
   further V0 run happens without a new authorization.

## 8. Stop conditions (unchanged)

| ID | Condition | Effect |
|---|---|---|
| S-1 | the pre-sequence host check fails (Best performance overlay, AC power, Windows CPU ≤ 15 %, no simulator process, the lock free, disk floor 150 GB, MemAvailable ≥ 5 GiB) | nothing runs; the authorization is not consumed |
| S-2 | a per-run pre-check fails (the same WSL checks) | the sequence stops before that run |
| S-3 | a run is invalid (V-1 to V-7) | the sequence stops; the remaining runs are not executed |
| S-4 | MemAvailable < 2 GiB during a run | the run aborts with an ordered shutdown, is invalid, and the sequence stops |
| S-5 | a run exceeds 360 s | the run aborts with an ordered shutdown, is invalid, and the sequence stops |
| S-6 | disk free minus the planned use < 150 GB | the sequence stops |
| S-7 | the operator creates `~/uav_autonomy/state/p9-v0.stop` | the current run stops in order, then the sequence stops |

**Nothing is retried.** A stopped sequence resumes only under a new authorization, with new run identities.

## 9. Harness (prepared, offline-verified)

* **Files** (`simulation/px4_gazebo_p9/`):
  * `configs/p9_v0_plan.json`;
  * `scripts/p9_v0_assets.py`, `p9_v0_runner.py`, `run_p9_v0.sh`, `p9_v0_sequence.py`;
  * `validation/p9_v0_probe.py`, `p9_v0_ros_counter.py`, `p9_v0_evaluate.py`, `p9_v0_geometry.py`, `test_p9_v0.py`.
* **What it reuses read-only:** the P3 process supervisor, wire parser, exit classifier, D3D12 profile and shim; the
  P7 host-check functions; Recorder V2 and `stream_eval_v2`. No frozen file changes.
* **Independence:** the evaluator and the geometry check import neither the runner nor the asset generator. Their
  geometry is their own. Records are written once.
* **Binding:** the authorization binds the SHA-256 of the plan and of all 20 harness files, including the reused
  frozen ones.
* **Offline verification:**
  * **27 tests** pass (88 with the Recorder V2 suites). They cover:
    * the assets, and the 3D ray geometry against the generator's 2D one;
    * tilted beams meeting the ground;
    * the SDF reading of world and mount;
    * the mesh-based mount check;
    * validity, including a moved box, a moved mount and a missing truth pose;
    * every limit;
    * merged stalls: five 0.25 s stalled intervals make one 1.25 s stall, which misses L-2;
    * the truth pose used instead of a bogus scan pose, including a vehicle resting off the origin;
    * the C0 baseline missing L-1, L-2 or L-3 in one run;
    * the pooled configuration rate and the RTF mean;
    * the decision rule;
    * the sequence: wrong phrase, changed harness, stop on the first invalid run, consumed once, S-1 runs nothing,
      the stop file.
  * `gz sdf -k` reports every generated file valid;
  * the D3D12 pins match;
  * `unshare --kill-child` is available.

## 10. Execution, after the final approval

1. Done: `p9_v0_sequence.py prepare` wrote the authorization (header). Its phrase is
   `authorize p9 v0 617b43a7af09cc87ce3f4a362709b9785405256dba201f45b18894b04af8bcd7 running 9 ground runs`.
2. On approval, `p9_v0_sequence.py execute --authorization ~/uav_autonomy/state/p9-v0-authorization-617b43a7af09.json
   --confirm "<phrase>" --operator Neura-Shadow` runs from WSL, in the background, with
   `GWM_ALLOW_OPTIONAL_RUNTIME=1 GWM_ALLOW_P9_V0=1`.
3. The outputs are:
   * the run records;
   * `state/p9-v0-<plan>.ledger.jsonl`, `.result.json` and `.report.json`.

   A copy of the report goes to `docs/evidence/v3_sim_p9_v0_report.json`, and the results are added here.
4. The P9-M0 commit follows V0: the proposal, this plan, the harness and the results together.

## 11. Operator clarifications (2026-11-29) and where they are met

| # | Clarification | Where |
|---|---|---|
| 1 | C0 must be valid and meet the absolute L-1, the absolute L-2 and L-3 in all three runs, or D3 stays undecided | §7 rule 1; plan `decision_rule`; evaluator `report` |
| 2 | distinguish simulation-time source gaps from wall-clock receipt stalls; define consecutive stalls and configuration-level comparisons | §6.1; plan `definitions`; evaluator `clock_metrics`, `report` |
| 3 | world geometry, mount, field of view and occlusion consistent with the L-5 evaluator | §4; `p9_v0_geometry.py`; plan `offline_geometry_check`, L-5 `geometry`, V-7 |
| 4 | L-4 is a V0 screening limit, not P9's freshness or safety threshold | §6.2; plan L-4 `scope` |
| 5 | V0 measures rendering, transport and recording overhead, not PX4-integrated navigation or dynamic safety | §1; plan `interpretation` |

## 12. Results (executed 2026-11-29)

**Sequence:** completed, no stop condition, nothing retried.
* The 9 runs used 32 min of wall time and 62 MB of disk.
* Evidence, in `~/uav_autonomy/state/`:
  * `p9-v0-617b43a7….result.json` (`04c2e225…`);
  * `.ledger.jsonl` (`b7abf9cc…`);
  * `.consumed.json` (`d9815756…`);
  * `.report.json` (`1f5355d9…`, copied byte-identical to `docs/evidence/v3_sim_p9_v0_report.json`).
* The run directories are `~/uav_autonomy/runs/20261129T05*-p9v0-*`. Each holds its `p9v0/run-record.json`.
* **Line endings of one bound file:**
  * The authorization bound 20 harness files. 19 are LF and are committed byte-identical.
  * `validation/p9_v0_probe.py` ran with CRLF line endings, introduced by a Windows-side edit during preparation. Its
    bound SHA-256 is `65c788fc…aad8b`.
  * Git stores it LF-normalized (`29e745b2…161c7`); the text is otherwise identical.
  * `simulation/px4_gazebo_p9/.gitattributes` now keeps every P9 config, script and Python file LF on checkout, as
    P3 and P6 do.

**Per run** (all 9 valid: V-1 to V-7 held):

| # | Config | RTF mean | Stalled intervals (longest merged stall) | Lidar delivered | Box error max | Gazebo RSS max | Gazebo CPU | Per-run limits |
|---|---|---|---|---|---|---|---|---|
| 0 | C0 | 0.99988 | 0 | — | — | 523 MiB | 0.65 | L-1..L-3 met |
| 1 | C1 | 0.97145 | 3 (0.113 s) | 30.3 Hz | 0.0077 m | 747 MiB | 1.04 | L-1..L-6 met |
| 2 | C2 | 0.91136 | 0 | 10.0 Hz | 0.0081 m | 599 MiB | 0.75 | **L-1 missed**; L-2..L-6 met |
| 3 | C1 | 0.97727 | 0 | 30.3 Hz | 0.0076 m | 746 MiB | 1.04 | L-1..L-6 met |
| 4 | C2 | 0.91086 | 0 | 10.0 Hz | 0.0077 m | 597 MiB | 0.76 | **L-1 missed**; L-2..L-6 met |
| 5 | C0 | 0.99996 | 0 | — | — | 524 MiB | 0.61 | L-1..L-3 met |
| 6 | C2 | 0.91271 | 0 | 10.0 Hz | 0.0086 m | 601 MiB | 0.75 | **L-1 missed**; L-2..L-6 met |
| 7 | C0 | 0.99993 | 0 | — | — | 523 MiB | 0.61 | L-1..L-3 met |
| 8 | C1 | 0.97280 | 0 | 30.3 Hz | 0.0088 m | 747 MiB | 1.02 | L-1..L-6 met |

Every run, all configurations:
* depth 30.3 Hz delivered, source gap 0.036 s, ROS 30.3 Hz, ROS receipt stall ≤ 0.094 s.
* MemAvailable ≥ 6.79 GiB.
* The vehicle truth pose: at rest at (0, 0, −0.013) m, tilt 0, drift 0.

Every lidar run:
* 0 self-hit beams; every box seen in all 176 (30 Hz) or 180 (10 Hz) checks.
* ROS receipt stall ≤ 0.161 s.
* 0 recorder drops; encode p99 ≤ 0.52 ms; `stream_eval_v2` passed.
* every range exact in float32.

**Configuration level** (D-9):

| | C0 | C1 (30 Hz) | C2 (10 Hz) |
|---|---|---|---|
| RTF mean | 0.99992 | 0.97384 | 0.91164 |
| L-1 (≥ C0 − 0.02 = 0.97992) | — | **missed by 0.0061** | **missed** |
| stall rate (intervals / 100 s) | 0.00 | 0.54 (L-2 met) | 0.00 (L-2 met) |
| Gazebo RSS (median of maxima) | 523 MiB | 747 MiB: +224 MiB (L-7 met) | 599 MiB: +75 MiB (L-7 met) |
| Gazebo CPU increase over C0 (descriptive) | — | +0.43 core | +0.14 core |

**Decision (pre-registered rule):**
1. The C0 baseline is suitable: 3 of 3 runs are valid and meet L-1, L-2 and L-3.
2. C1 meets every per-run limit but misses the configuration-level L-1, so 30 Hz is not adopted.
3. C2 misses L-1 in every run, so 10 Hz is not adopted.
4. **Neither rate is adopted. D3 returns to the operator.** No further V0 run happens without a new authorization.

**Descriptive findings** (post hoc; not part of the decision):
* **The 10 Hz cost is a render-scheduling effect, not lidar rendering.** The physics step is 4 ms, so the 30 Hz depth
  camera renders every 32 or 36 ms. A 30 Hz lidar is due at exactly the same instants. A 10 Hz lidar is due every
  100 ms, which coincides with a depth instant only sometimes. Counting distinct sensor stamps inside the window, from
  the native depth and lidar ledgers of every lidar run:

  | | Depth frames | Lidar frames | Lidar frames at a depth instant | Distinct render instants per sim second |
  |---|---|---|---|---|
  | C1 (each run) | 5,455 | 5,455 | 5,455 | 30.3 |
  | C2 (each run) | 5,455 | 1,800 | 273 | **38.8** |

  Each render cycle holds the step. About 28 % more cycles give the C2 RTF of about 0.911, while Gazebo used less CPU
  than in C1: it was waiting for rendering, not computing. GPU utilization averaged about 19.5 % in C0, 28 % in C2 and
  33 % in C1.
* **The 30 Hz cost is the lidar rendering itself**: RTF −0.026, +0.43 core of Gazebo CPU, +224 MiB.
* **The scan's `world_pose` is link-relative, as suspected.** It differed from the truth sensor pose by exactly
  0.247 m in every lidar run (the truth sensor height 0.302 m minus the 0.055 m sensor-in-link offset). The prepared
  evaluator would have placed the lidar 0.247 m too low. In 2D that is harmless here, but it would have been wrong for
  a moving or tilted vehicle.
* **Lidar recording:** hds-zlib1 stores 22.2 % of raw and zlib1 26.3 %. Both round-trip byte-exact, with encode p99
  ≤ 0.11 ms in the evaluator. Float32 suffices for the ranges.

**What this leaves for the operator's D3 decision (options, none adopted):**
* a lidar rate whose instants coincide with the depth camera's (30 Hz does; whether a lower rate such as 15 Hz would
  needs its own check);
* a 30 Hz lidar with fewer beams, to cut its own rendering cost;
* accepting the measured 30 Hz cost by a separate decision.

V0 shows the cost of each, not which is acceptable. Any further measurement needs its own plan and authorization.
