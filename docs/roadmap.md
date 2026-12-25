# Development Roadmap

This document tracks implementation progress for the World-Model-Guided
Digital-Twin UAV Navigation Research Framework.

---

## Project Completion Status

`v0.7.1-cosys-airsim-live-validation` completes the current
research-framework artifact. The repository now contains the mock-first,
guarded-runtime, pure-simulation/SITL, and optional multi-simulator layers
needed for the scoped project.

Remaining legacy roadmap ideas are not required completion blockers. They are
classified below as completed in mock-first / guarded-runtime form, planned
research extensions, deferred work beyond the current project scope, or
explicitly out of scope for safety reasons.

---

## Phase 1: Research-Ready Refactor

Establish a clean, modular codebase with abstract interfaces and mock
implementations that allow the full research stack to be developed and tested
without external dependencies.

- [x] Repository structure (`src/`, `tests/`, `scripts/`, `configs/`, `examples/`, `docs/`)
- [x] World model interface (`WorldModelBase`, `DummyWorldModel`)
- [x] Digital twin scene specification (`ScenarioSpec` dataclass)
- [x] ROS2 mock adapter (`MockROS2Adapter`)
- [x] Takeover logic (`TakeoverController` with distance and uncertainty thresholds)
- [x] Evaluation metrics (`EpisodeMetrics`, `MetricsTracker`)
- [x] Multi-agent stubs (`AgentState`, `SharedSpatiotemporalMap`, `FleetCoordinator`)
- [x] Example configurations
- [x] Placeholder scripts
- [x] Architecture and research documentation
- [x] Basic tests

---

## Phase 2: Simulation-Driven Training

Build out the training and data pipelines, enabling world model pre-training
and RL fine-tuning entirely in simulation.

- [x] Domain randomization pipeline (`DomainRandomizer` with configurable parameter ranges)
- [x] Real2Sim2Real loop
- [x] World model pre-training
- [x] Sparse reward curriculum
- PPO / SAC fine-tuning: planned research extension
- Metrics dashboard: planned research extension
- [x] Automated test suite
- Sim2Real gap tracking: planned research extension

---

## Phase 3: ROS2 / Isaac Sim / Multi-Agent Integration

Connect the framework to real-world platforms and high-fidelity simulators for
deployment-ready validation.

- [x] Mock-first ROS2 bridge and adapter (`ROS2Bridge`, `RealROS2Adapter`, guarded `rclpy`)
- [x] Isaac Sim / OpenUSD scene descriptor generation (`IsaacSimSceneBuilder`, mock-first)
- [x] Guarded Isaac Sim runtime adapter (`IsaacSimRuntime`, `IsaacSimNavigationEnv`; optional, mock-first)
- Full Isaac Gym wrapper: deferred beyond current project scope
- [x] Distributed multi-agent coordination infrastructure (`ROS2DDSChannel`, `PriorityCoordinator`, `SharedLatentMap`)
- [x] Swarm coordination strategy extension (round-robin and priority; consensus remains future work)
- Live digital twin mirroring: deferred beyond current project scope
- `ros2_control`: completed in mock-first / guarded-runtime form; real controller plugins explicitly out of scope for safety reasons
- Nav2: completed in mock-first / guarded-runtime form; real Nav2 plugins explicitly out of scope for safety reasons
- [x] Guarded PX4 SITL MAVSDK command path (`MAVLinkBridge`; optional, fake-client tested)
- Real deployment interface: completed in guarded-runtime/SITL form; physical UAV deployment explicitly out of scope for safety reasons
- [x] Mock deployment hardware interface (`MAVLinkBridge`, `MockHardwareInterface`, Nav2-style skeletons)
- [x] Baseline CBF-style safety filter (runtime filter only, not certification proof)
- SITL / HIL launch automation: deferred beyond current project scope; HIL/hardware automation explicitly out of scope for safety reasons
- Real hardware validation: explicitly out of scope for safety reasons
- Safety certification proof: explicitly out of scope for safety reasons

---

## Phase 4: Generated World Model UAV Navigation

Evolve the mock-first framework toward generated observation rollouts and
real-runtime integration while keeping every slice independently testable.

- [x] Generated World Model core (`ObservationEncoder`, `ActionConditioner`, `VideoDynamicsModel`, `AutoregressiveRollout`, `TrajectoryScorer`)
- [x] Future Frame Projection geometry prior (`FutureFrameProjection`, `CameraIntrinsics`, masked projection loss)
- [x] Guarded Isaac Sim runtime environment wrapper (`IsaacSimRuntime`, `IsaacSimNavigationEnv`)
- [x] Mock-first ROS2 image/depth/lidar/odom synchronization (`ROS2SensorSynchronizer`)
- [x] MAVSDK / PX4 SITL command path (`MAVLinkBridge`, guarded optional MAVSDK)
- [x] End-to-end Generated World Model navigation demo (`GWMDemoRunner`, mock-first CLI)

---

## Phase 5: Real-Runtime Readiness and SITL Integration

Validate optional runtime paths gradually while preserving safe defaults and
mock-first normal tests.

- [x] Runtime capability detection (`RuntimeCapabilityDetector`, read-only probes)
- [x] Guarded Isaac Sim runtime smoke test (`run_isaac_runtime_smoke`, env-gated)
- [x] Guarded ROS2 sensor synchronization runtime smoke test (`run_ros2_sensor_sync_smoke`, env-gated)
- [x] Guarded MAVSDK / PX4 SITL command-path smoke test (`run_mavsdk_sitl_smoke`, env-gated)
- [x] Closed-loop mock-to-SITL integration readiness (`run_closed_loop_readiness`, mock-first)

---

## Phase 6: Pure-Simulation Full-Stack Runtime Integration

Use real simulation/runtime technologies for a simulation-only UAV stack while
continuing to reject real hardware and autonomous real flight.

- [x] Pure simulation runtime profile (`configs/runtime_profiles/pure_sim_isaac_px4_ros2.yaml`)
- [x] Isaac Sim / Isaac Lab sensor runtime execution (`run_isaac_sensor_runtime`, env-gated)
- [x] ROS2 simulation sensor bridge (`run_ros2_sim_sensor_bridge`, env-gated)
- [x] PX4 SITL + MAVSDK command validation (`run_px4_sitl_command_validation`, env-gated)
- [x] Isaac + PX4 SITL closed-loop bridge design (`run_isaac_px4_bridge_design`, dry-run)
- [x] GWM / WAM closed-loop simulation demo (`run_phase6_gwm_simulation_demo`, env-gated)

---

## Phase 7: Multi-Simulator Backend Expansion

Add Cosys-AirSim / `cosysairsim` as the primary AirSim-family optional backend,
with legacy AirSim / `airsim` as a fallback, while leaving the Phase 6 Isaac +
ROS2 + PX4 SITL + MAVSDK mainline stable. The backend registry name remains
`airsim`.

- [x] Simulator backend registry (`mock`, `isaac`, `airsim`)
- [x] Guarded Cosys-AirSim primary / legacy AirSim fallback runtime and navigation environment hardening
- [x] AirSim-family capability detection and disabled-by-default runtime smoke
- [x] Optional live Cosys-AirSim validation runner for externally started sessions
- [x] Multi-simulator GWM demo wrapper with mock default
- [x] Backend comparison report for mock / Isaac readiness / AirSim-family readiness
- Operator-run live validation on an externally started Cosys-AirSim or legacy AirSim session: planned research extension

---

## Completion Classification Matrix

These classifications close the legacy roadmap items that remain useful as
research directions but are not required for the completed `v0.7.1` framework.

| Item | Classification |
| --- | --- |
| PPO / SAC fine-tuning | planned research extension |
| Metrics dashboard | planned research extension |
| Sim2Real gap tracking | planned research extension |
| Full Isaac Gym wrapper | deferred beyond current project scope |
| Live digital twin mirroring | deferred beyond current project scope |
| ros2_control | completed in mock-first / guarded-runtime form; real controller plugins explicitly out of scope for safety reasons |
| Nav2 | completed in mock-first / guarded-runtime form; real Nav2 plugins explicitly out of scope for safety reasons |
| Real deployment interface | completed in guarded-runtime/SITL form; physical UAV deployment explicitly out of scope for safety reasons |
| SITL / HIL launch automation | deferred beyond current project scope; HIL/hardware automation explicitly out of scope for safety reasons |
| Real hardware validation | explicitly out of scope for safety reasons |
| Safety certification proof | explicitly out of scope for safety reasons |
| Optional live Cosys-AirSim / legacy AirSim validation | planned research extension |

The category vocabulary is:

- completed in mock-first / guarded-runtime form
- planned research extension
- deferred beyond current project scope
- explicitly out of scope for safety reasons

---

## Timeline

| Phase | Status | Key Milestone |
| --- | --- | --- |
| Phase 1 | Complete | All interfaces defined, mock stack testable |
| Phase 2 | Complete framework baseline | World model training, sparse curriculum, Real2Sim2Real, and planned research extensions classified |
| Phase 3 | Complete guarded interfaces | ROS2, Isaac, MAVLink, Nav2-style, hardware-style, and CBF interfaces completed in mock-first / guarded-runtime form |
| Phase 4 | Complete | Generated observation rollouts and guarded runtime paths |
| Phase 5 | Complete | Runtime readiness checks and guarded SITL validation |
| Phase 6 | Complete | Pure-simulation Isaac / ROS2 / PX4 SITL closed-loop integration |
| Phase 7 | Complete | Optional Cosys-AirSim primary / legacy AirSim fallback backend and multi-simulator comparison |
| Phase 8-A | Complete | Roadmap closure and research-framework completion framing |
| Phase 8-B | Complete | v0.7.1 documentation artifact consistency pass |
| Phase 8-C | Complete | Placeholder audit and intentionally scoped extension-point cleanup |
| Phase 8-D | Complete | Final verification bundle and mock/no-write-output evidence |
| Phase 8-E | Complete | Final archive tag and GitHub Release documentation |

---

## How to Contribute

1. Start from the completion classification matrix above.
2. Treat `planned research extension` and `deferred beyond current project scope`
   items as explicit new research proposals, not unfinished project blockers.
3. Do not implement items marked `explicitly out of scope for safety reasons`
   inside this project without a separate safety review and scope reset.
4. Keep normal tests runnable without GPU, Isaac Sim, ROS2, Cosys-AirSim,
   legacy AirSim, MAVSDK, PX4, Nav2, SITL, or real hardware.

---

## Post-v1 Optional Extension: GWM-UAV-C2

`v1.0.0-research-framework-complete` remains the completed archived research
artifact.

GWM-UAV-C2 v2 is complete in mock-first / readiness-oriented form. The
completion summary is tracked in
`docs/v2_gwm_uav_c2_completion_summary.md`.

- [x] v2-0 C2 concept and scope freeze
- [x] v2-1 Mission data model and event bus
  - [x] v2-1 planning spec
  - [x] v2-1A Mission dataclasses and validation
  - [x] v2-1B Event bus and state store
  - [x] v2-1C Mock replay and metrics
- [x] v2-2 Mission dispatcher and fleet manager
  - [x] v2-2 planning spec
  - [x] v2-2A Mission dispatcher
  - [x] v2-2B Fleet manager
  - [x] v2-2C Dispatcher/Fleet integration and replay validation
- [x] v2-3 Defensive threat and risk prediction
  - [x] v2-3 planning spec
  - [x] v2-3A Defensive risk predictor core
  - [x] v2-3B Rule-based risk mapping and recommendation policy
  - [x] v2-3C Risk event, state store, and replay metrics integration
- [x] v2-4 Risk-aware planning and UTM-style airspace layer
  - [x] v2-4 planning spec
  - [x] v2-4A UTM-style airspace constraint core
  - [x] v2-4B Risk-aware route candidate scoring
  - [x] v2-4C Planner, airspace, state-store, and replay integration
- [x] v2-5 Dashboard replay and metrics
  - [x] v2-5 planning spec
  - [x] v2-5A Dashboard replay payload core
  - [x] v2-5B Metrics exporter and audit report builder
  - [x] v2-5C Optional no-write-output replay report CLI
- [x] v2-6 Optional simulator benchmark integration

These are optional post-v1 extensions and are not blockers for `v1.0.0`.

---

## Post-v2 Optional Extension: GWM-UAV-C2 AgentOps

The completed GWM-UAV-C2 v2 extension remains the stable deterministic C2
foundation.

AgentOps is a separate optional v3 extension for a human-supervised multi-agent
ground operations center. Agents remain proposal-oriented and operate through
typed messages, allowlisted tools, deterministic v2 authorities, explicit
human approval, and guarded simulator/SITL boundaries.

- [x] v3-0 Agentic C2 scope and permission freeze
- [x] v3-1 Typed agent contracts and tool registry
  - [x] v3-1 planning spec
  - [x] v3-1A Typed agent message dataclasses
  - [x] v3-1B Tool registry and permission manifests
  - [x] v3-1C Mock tool-call validation and audit records
- [ ] v3-2 Supervisor agent and shared situation memory
- [ ] v3-3 Mission, fleet, risk, and planning agents
- [ ] v3-4 Simulation validation agent
- [ ] v3-5 Safety review and human approval workflow
- [ ] v3-6 Ground operations dashboard
- [ ] v3-7 End-to-end mock and gated simulator demonstration

### Immediate implementation priority: v3-SIM

The operator-directed [simulation amendment](v3_simulation_scope_amendment.md)
places P0/P1 and then P2 before v3-2 without changing AgentOps permissions or phase numbers.
See [P0/P1 validation](v3_sim_p0_p1_validation.md) and [P2 validation](v3_sim_p2_validation.md).

- [x] P0 Version pinning and environment build
- [x] P1 PX4/Gazebo simulator boot
- [x] P1 Initial measured non-AI flight smoke
- [x] P1 Repeated-flight acceptance: 20 consecutive trials
- [x] P2 ROS 2 control, ACK verification, and coordinate tests: R3 traced the
  native Fast DDS SHM publication wait and applied controller-only UDPv4.
  Three new ground diagnostics, a complete new nominal smoke and a fresh
  **20/20** consecutive batch passed, including independent timing, reference,
  motion and LAND checks. R2 yaw policy and all original limits are unchanged.
  Strict-v1, R1 and R2 failures remain preserved. P3 is eligible as the next slice.
- [x] P3 Depth sensing — **COMPLETE — Contract v1.6 — Qualification 3/3 PASSED** (PX4 SITL,
  depth-only flights; no hardware). [Final acceptance](v3_sim_p3_final_acceptance_v1_6.md),
  [contract and operation](v3_sim_p3_contract.md). P4 is the next phase.
- [x] P4 Non-learning obstacle avoidance — **P4 COMPLETE — Qualification 3/3 PASSED** (contract
  `p4-acceptance-v1`, revisions 2–5; Gates A, B, S and C passed; PX4 SITL, depth-only flights; no
  hardware). Candidate `c110bd30`; safety S1/S5/S6 3/3; seven flights, 0 collisions.
  [Final acceptance](v3_sim_p4_final_acceptance.md), [contract](v3_sim_p4_contract.md),
  [design](v3_sim_p4_plan.md). P5 is the next phase.
- [x] P5 Fixed-weight policy substitution — **P5 COMPLETE — Qualification 3/3 PASSED** (contract
  `p5-acceptance-v1`, revisions 1–3; Gates A, B, S and C passed for manifest `2becfbbb`; frozen
  model `ee006a80`, no fallback, no online learning; PX4 SITL only, no hardware). Seven flights,
  0 collisions, 0 policy failures. [Contract](v3_sim_p5_contract.md), [plan](v3_sim_p5_plan.md).
  The earlier candidate `db4c4779` failed Gate C and remains on record.
- [x] P6 Failure validation — **P6 COMPLETE — Gates A, B, S and C ACCEPTED** (contract
  `p6-acceptance-v1`, with the operator decisions of M5–M6; manifest `22292775`, the accepted P5 stack `2becfbbb`
  unchanged; PX4 SITL only, no hardware). 26 evaluated rows (Gate A 18/18, B 2/2, S 5/5, C 5/5), 12 flights:
  0 collisions, minimum truth clearance 0.370 m, 0 unsafe commands, every flight landed and disarmed; every
  required fault class covered. Existence demonstrations only, no rates. [Final acceptance](v3_sim_p6_final_acceptance.md),
  [contract](v3_sim_p6_contract.md), [plan](v3_sim_p6_plan.md), [fault matrix](v3_sim_p6_fault_matrix.md),
  [M0 audit](v3_sim_p6_m0_audit.md), [M3 report](v3_sim_p6_m3_offline_report.md),
  [P3–P5 evidence backup plan](v3_sim_p3_p5_evidence_backup_plan.md). The development dry runs (no credit) remain
  on record. P7 is the next phase.
- [ ] P7 Batch evaluation — **planning underway (2026-11-21): plan and draft contract `p7-evaluation-v1`; decisions
  D1–D14 approved as recommended (2026-11-21); the contract as a whole is not yet approved; nothing implemented or
  run.** P7-A, the confirmatory part: paired P4 vs P5 SITL flights on fresh pre-registered layouts from the P5
  layout generator (primary: goal success, exact McNemar; 200 pairs after a 40-flight pilot). D5 was revised to a
  Selective Dependency Backup: the M0 dependency inventory is done and proposes a ≈ 12.6 GB minimal set
  ([inventory](v3_sim_p7_m0_dependency_inventory.md)), set and C: destination approved 2026-11-21; **backup executed and verified 2026-11-21** (14 tars, 12.79 GB on
  C:, restore check 0 problems). **M0 read-only audit done 2026-11-21** ([audit](v3_sim_p7_m0_audit.md));
  its decisions D13 and D14 were approved as recommended the same day, so **M0 is complete**. **M1 specifications
  generated and tested 2026-11-21** ([report](v3_sim_p7_m1_specs.md)): layout sets, schedules and analysis plan,
  **approved 2026-11-21, so M1 is complete**. **M2 (runner and orchestrator, offline) built and tested
  2026-11-21** ([report](v3_sim_p7_m2_runner.md)): C6 is met offline and 48 P7 tests pass. **Accepted 2026-11-21,
  so M2 is complete.** **M3 classifier and frozen analysis code built and tested 2026-11-21**
  ([report](v3_sim_p7_m3_classifier_analysis.md)): 113 P7 tests pass. M3 found that the M0 backup missed
  `venv-px4`, now added as a verified Part E. **M3 accepted 2026-11-21, so M3 is
  complete.** **M4 parity dry run done 2026-11-21** ([report](v3_sim_p7_m4_parity_dry_run.md)): S2 was flown
  by P4 and P5 through the P7 path, the unchanged evaluators passed, and the result is identical to the accepted
  S2 outcome. **Accepted 2026-11-21, so M4 is complete.** **M5 pilot stopped 2026-11-21 after 6 of 40 flights** ([record](v3_sim_p7_m5_pilot.md)): a safe P2
  observation-gap RECOVERY was classified safety-unverified. D15 (Option A) fixed it. **The pilot completed
  2026-11-22 on candidate `0799c37e`:** 40/40 flights, no stop; the pilot rule gives 200 pairs. **2026-11-22: the P7-E engineering-validation contract was
  approved** ([plan](v3_sim_p7e_engineering_plan.md), [contract](v3_sim_p7e_contract_draft.md)): 30 pairs from pool
  indices 200–229 in 3 blocks. P7-A is suspended (the selection is not written), and every P7-E step is separately
  authorized. P7-B (repeated P6 fault rates) and P7-C (load sensitivity) follow, each
  decided separately. [Plan](v3_sim_p7_plan.md), [draft contract](v3_sim_p7_contract.md).
- [x] P7-E Engineering validation — **COMPLETE (2026-11-28; tag `v3.7.0-p7e-engineering-validation`)**: the accepted
  P4 and P5 stacks flew 60 SITL flights on 30 fresh layouts through the P7 infrastructure on candidate `e9561f05`;
  report "engineering validation passed" (H1–H9 met), accepted. [Report](v3_sim_p7e_e5_report.md),
  [release closure](v3_sim_p7e_release_closure.md).
- [x] P8 Navigation robustness and recovery — **COMPLETE (2026-11-28; tag `v3.8.0-p8-navigation-recovery`)**: a
  recovery layer around the accepted P4 and P5 stacks (P8-P4R, P8-P5R), candidate `fe2a0c6e`; 60 SITL flights in
  blocks V3, V4 and V5, none stopped, 60 of 60 valid, 0 safety events. **Accepted by the operator on two records
  together:** the engineering report, which reads "engineering validation not passed" for the single reason
  "H9 not met" (finding F-R1, a label comparison in the bound report code), and the independent H9 addendum, which
  records "explained" on all 60 flights. Outcomes are descriptive only. [Release](v3_sim_p8_release.md),
  [report](v3_sim_p8_report.md), [validation blocks](v3_sim_p8_validation_blocks.md),
  [contract](v3_sim_p8_contract_draft.md). The Evidence Retention Manager and the executed cleanup C-7 are part of
  the same release ([design](v3_sim_evidence_retention_design.md)).
- [x] P9 Dynamic environment and sensor fusion — **COMPLETE (2026-12-19; tag `v3.9.0-p9-dynamic-fusion`)**: a new
  depth-and-lidar stack that tracks and avoids moving obstacles inside a declared avoidability envelope, candidate
  `d84db424`; 32 SITL flights (26 dynamic, 6 static) in 2 blocks, none stopped, 32 of 32 valid, 0 collisions; report
  "engineering validation passed" (H1–H11 and N1–N5 met), accepted. It is the third real candidate: two earlier ones
  stopped and stay on record. The flights establish no rate. [Release](v3_sim_p9_release.md),
  [report](v3_sim_p9_report.md), [validation blocks](v3_sim_p9_validation_blocks.md),
  [contract](v3_sim_p9_contract_draft.md).

Runtime-free tests and actual simulated-flight evidence are separate categories.
The existing Isaac and Cosys-AirSim integration paths retain their own status.

These are optional post-v2 research extensions and are not blockers for the
completed v1 or v2 artifacts. AgentOps does not add direct vehicle command,
real hardware, autonomous real flight, or offensive/weaponized behavior.
