# v3-SIM P9: Dynamic Environment & Sensor Fusion (preliminary proposal)

**P9 was carried out and ACCEPTED on 2026-12-19 ([report](v3_sim_p9_report.md)). The status below is of 2026-11-29.**

**Status: PROPOSAL; DECISIONS P9-D1..D9 APPROVED WITH ADJUSTMENTS (operator, 2026-11-29; §8).**
* It was prepared under read-only auditing and proposal preparation only ("Begin P9 planning").
* Nothing of the P9 stack is implemented. No candidate exists, and no P2–P8 file has changed.
* The operator authorized M0/V0 preparation, then the V0 run itself; not the full P9 stack, not formal validation.
  The V0 plan is `docs/v3_sim_p9_v0_plan.md`.
* **V0 executed on 2026-11-29:** 9 Gazebo-only ground runs, all valid. Neither 30 Hz nor 10 Hz met L-1, and D3
  returned to the operator (V0 plan §12).
* **V0b executed on 2026-11-29:** 12 runs, all valid. **D3 lidar configuration: lidar_2d_v2 at 30 Hz, 1,080 beams,
  ±134.5°** (V0b plan §9; options in `docs/v3_sim_p9_d3_options.md`).
* Every step below needs its own explicit authorization. Thresholds are set in the P9 contract before any flight, and
  are never relaxed afterwards.

## 1. Motivation

* **P2–P8 validated static worlds only.** Every accepted phase flew among static boxes. The P8 report lists "results
  outside the declared layouts, mission, speed, static boxes" among the things it does not claim.
* **The next capability gap has two parts:**
  * moving obstacles;
  * perception beyond one forward depth camera, which cannot see an object approaching from the side or behind.
* **The platform is ready for it:**
  * Recorder V2 and `stream_eval_v2` exist for new streams;
  * the retention lifecycle is in place;
  * the PX4/P2 control path is frozen and accepted.

## 2. What the read-only audit found (2026-11-29)

| Area | Finding |
|---|---|
| Simulator | PX4 v1.17.0; Gazebo Harmonic (gz-sim 8.15.0, ROS Jazzy vendor packages); the D3D12 renderer on an RTX 4060 Laptop GPU (8 GB), pinned by P3; 24 threads; 15 GB RAM in WSL. |
| Sensors shipped as PX4 models | `x500_depth` (OakD-Lite; today's sensor); `x500_lidar_2d` (`lidar_2d_v2`: `gpu_lidar`, 1,080 beams over 270°, 30 m, 30 Hz); `x500_lidar_front` (a single-beam 50 Hz rangefinder); `x500_lidar_down`; `x500_flow`; `x500_vision`; `x500_mono_cam`. No shipped model carries **both** depth and a 2D lidar, so P9 needs its own composed model, pinned like P3's assets. |
| Moving obstacles | gz-sim 8 ships `trajectory-follower`, `velocity-control` and `follow-actor` systems. PX4 moves its `moving_platform` with its own `MovingPlatformController` system. Under PX4 lockstep, motion that is a pure function of simulation time is the deterministic option. |
| Frozen static-world assumptions | P4's local map: "free never clears an occupied cell (static world)". A moving obstacle would leave a permanent trail of phantom occupied cells. The P4 truth observer records only the vehicle's pose (plus contacts), and clearance is computed against the boxes' declared positions. P8's recovery plans on map snapshots of a static occupancy. The accepted transit speed is 0.2 m/s (P4 revision 4). |
| Rendering cost | P3 removed RGB from flights (contract v1.3) because RGB production in the Gazebo step stalled it. In the 30 P8-P4R flights (R-P8-8), Gazebo already used 0.73–0.95 of a core, the sensor adapter 0.57–0.81, RTF stayed at a median of 0.999, and available memory fell to 6.66 GB at the lowest. A `gpu_lidar` adds rendering work, so it **must be measured before adoption**. |
| Evidence | Recorder V2: 0.26 × V1 for depth, 0 drops at 30 Hz, an independent evaluator. A `lidar` stream type is reserved but has no measured codec yet. A 2D scan is small (1,080 floats at 30 Hz, about 130 KB/s). |

**Consequence:** unlike P8, P9 cannot be a wrapper around the frozen stacks, because their map is wrong when things
move. P9 needs its own perception and safety layer. It keeps the frozen PX4/P2 control path and reuses the evidence,
retention and block infrastructure.

## 3. Goals and non-negotiable constraints

**Goals:**

| ID | Goal |
|---|---|
| G1 | **Dynamic worlds:** static boxes plus moving obstacles on pre-registered trajectories driven by simulation time. Scenario families: crossing, head-on, following and overtaking, intermittent (stop-and-go). |
| G2 | **Sensor fusion:** front depth plus a 270° 2D lidar, fused into one occupancy grid with free-space clearing and decay. Moving obstacles are tracked (position and velocity) from the fused returns. |
| G3 | **Dynamic-aware safety and planning:** time-to-collision and predicted-clearance checks against the tracks; yield, stop and sidestep behaviours. Static-world behaviour stays a regression requirement. |
| G4 | **Truth and evaluation:** a P9 truth observer records every obstacle's pose. Contact and clearance are computed against moving obstacles, time-synchronised. A P9 evaluator, plus `stream_eval_v2` for the depth and lidar streams. |
| G5 | **Retention by design:** Recorder V2 with SELECTIVE_RETENTION by default and FULL_VALIDATION for designated reference flights (the retention design's R-1, adopted for P9). |

**Constraints:**
* **No frozen file changes.** No P2–P8 source, manifest, evaluator or record changes. P9 lives in its own
  `simulation/px4_gazebo_p9/`, with its own contract, manifest, candidate and Policy A. It reuses the frozen P2
  control path and PX4 SITL in lockstep.
* **Inherited hard criteria:** 0 collisions; truth clearance ≥ 0.20 m (now against moving obstacles too); landing and
  disarm with the vehicle's own commands; 0 unsafe commands; 0 Policy A breaches; complete evidence; reproducibility.
* **Navigation performance is accepted too (operator, D-adjustment):** M1 defines measurable navigation criteria
  (for example goal success, time to goal, yield and hold time, path efficiency) next to the safety criteria. Safety
  alone does not pass P9.
* **Truth stays independent (operator):** the simulation truth observer and evaluator take nothing from the
  operational navigation stack. They read Gazebo directly and import no P9 perception, tracking or planning code.
* **HOLD is not safe by default (operator):** in a dynamic world a hovering vehicle can still be hit. Every HOLD and
  yield is checked against predicted obstacle motion, like any other action.
* **Avoidable by contract.** Obstacle motion must stay inside a declared envelope (P9-D5):
  * a speed limit, and no obstacle steering toward the vehicle;
  * protected start and goal zones, and a declared escape space.
  * Otherwise a collision would say nothing about the stack.
* **Deterministic:** trajectories pinned by hash, driven by simulation time, under lockstep.
* **Simulation only.** No hardware.

## 4. Preliminary architecture

| Option | Summary | Assessment |
|---|---|---|
| **A. New P9 perception and safety stack over the frozen P2 control path** | lidar adapter (`ros_gz` bridge), fusion grid (depth + lidar, log-odds with free-space clearing and decay), tracker (clustering + constant-velocity filter), dynamic safety monitor (TTC and predicted clearance over a ≥ 2 s horizon), a P4-style lattice planner with time-parameterised checks against tracks, a supervisor with yield / hold / retreat | **recommended**: it addresses the static-map assumption at its source |
| B. P8-style wrapper: keep P4's map and add a dynamic monitor that holds on low TTC | small | rejected: the phantom trails accumulate, and the static map stays wrong |
| C. A learned (P5-style) dynamic policy | needs dynamic training data that does not exist yet | later (P10+), using P9's recordings |

**Variants (P9-D7 as decided):**
* P9-F, the fusion stack, is the variant under validation.
* No P8-P4R dynamic baseline block is flown. Existing P8 evidence and offline replay come first.
* If a comparison is needed, it is P9 depth-only against P9 depth plus lidar, under the same dynamic-aware
  architecture.

## 5. Validation plan (offline first; SITL only where a requirement needs it)

| Stage | What | Flights |
|---|---|---|
| V0 (M0) | **Cost measurement** (stationary on the ground, no autopilot, no candidate, no credit): RTF, Gazebo CPU, stalls and sensor delivery for depth only, depth + `lidar_2d_v2` at 30 Hz, and at 10 Hz. Plus Recorder V2 codecs on the recorded scans. Exact plan: `docs/v3_sim_p9_v0_plan.md`. | 9 ground runs |
| V1 | **Offline:** the fusion grid, tracker, TTC monitor and planner on synthetic scans and tracks. Replay on retained P8 depth shows that free-space clearing never erases static boxes. | 0 |
| V2 | **World and truth validation:** dynamic worlds with a passive (hovering) vehicle. The trajectories must repeat run-to-run, obstacle poses must be recorded, and both sensors must see the obstacles. | a few |
| V3 | **Development dry run** on a development candidate | 2–4 |
| V4 | **Validation blocks:** dynamic families D1 (crossing), D2 (head-on, following), D3 (mixed static + dynamic), and a static regression set on accepted static layouts | **about 32**, requirement-driven (operator); more only where a named coverage requirement justifies it |

**Pre-registered in the contract:**
* the hard criteria and the navigation-performance criteria;
* the dynamic safety items: minimum time-synchronised clearance to any obstacle, TTC-floor violations, contacts;
* descriptive items: goal success per family, yield time, phantom-occupancy rate (map against truth), tracker
  position and velocity error against truth.

## 6. Milestones (each separately authorized; one meaningful commit each)

| Milestone | Content |
|---|---|
| P9-M0 | the audit (this note) and the V0 measurements |
| P9-M1 | contract and specs: the scenario families, trajectories and layouts with hashes, the schedule, the thresholds, the report plan |
| P9-M2 | the code, offline: adapter, fusion, tracker, safety, planner, truth observer, evaluator, runner, manifest; V1 |
| P9-M3 | V2 world validation, the build, the development candidate and its dry run (V3), the production Policy A and the real freeze |
| P9-M4 | the V4 blocks, each authorized separately |
| P9-M5 | the report, written once, and its acceptance |

## 7. Risks

| Risk | Mitigation |
|---|---|
| `gpu_lidar` rendering cost on D3D12/WSLg lowers RTF or stalls the step (the P3 RGB precedent) | the V0 measurement is a gate. Fallbacks: a lower rate or fewer beams, decided on measured numbers. |
| Moving obstacles are not deterministic under lockstep | motion as a function of simulation time; V2 checks run-to-run repeatability |
| Free-space clearing erases thin static obstacles | V1 replay on retained static recordings; the static regression block in V4 |
| A slow vehicle (0.2 m/s) limits avoidance | the avoidability envelope (P9-D5) and the speed decision (P9-D6), set against measured capability |
| More dynamic poses load the truth observer and the host (15 GB RAM) | measured in V0 and V2 |
| Scope creep (RGB, semantics, learned policies) | deferred to P10+ |

## 8. Decisions (operator, 2026-11-29: "I approve P9-D1 through D9 with the following adjustments")

| ID | Decision | Operator decision |
|---|---|---|
| P9-D1 | Adopt P9: moving obstacles + depth/2D-lidar fusion. RGB and semantic fusion are deferred to P10+. | accepted |
| P9-D2 | Architecture: Option A, a new P9 stack over the frozen P2 control path | accepted |
| P9-D3 | Sensors: OakD-Lite depth unchanged + `lidar_2d_v2` (270°, 30 m) on a P9 composed model; 30 Hz or 10 Hz decided by V0 | accepted |
| P9-D4 | Obstacle motion: kinematic, driven by simulation time, pinned by hash | accepted |
| P9-D5 | The avoidability-envelope principle | accepted. **M1 must also define:** obstacle acceleration limits, sensor blind zones, tracking uncertainty, braking capability, prediction horizon, safe escape space. **HOLD is not automatically safe** in dynamic worlds. |
| P9-D6 | Vehicle speed | keep the accepted 0.2 m/s initially |
| P9-D7 | Dynamic baseline | **changed:** no P8-P4R dynamic block. Existing evidence and offline replay first. If a comparison is needed, P9 depth-only against P9 depth plus lidar under the same architecture. |
| P9-D8 | Evidence | accepted: Recorder V2, SELECTIVE_RETENTION, FULL_VALIDATION for designated reference flights |
| P9-D9 | V0 | **prepare** bounded V0 measurements: depth-only, depth + lidar at 30 Hz, depth + lidar at 10 Hz. Stationary ground-only measurements where sufficient. The exact run count, duration, limits and stop conditions are presented before execution (`docs/v3_sim_p9_v0_plan.md`). |

**Further operator directions for M1:**
* about **32 requirement-driven formal validation flights** by default (not 60–80); more only if a specific
  engineering coverage requirement justifies it;
* measurable **navigation-performance** acceptance criteria in addition to the safety criteria;
* simulation truth independent of the operational navigation controller;
* every frozen P2–P8 baseline preserved;
* milestone-based commits, with no unnecessary administrative commits and no AI co-author attribution;
* the full P9 stack is not implemented and formal validation does not start yet.
