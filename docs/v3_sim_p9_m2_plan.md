# v3-SIM P9-M2: the offline code and V1 (plan)

**Status: COMPLETE, M2 ACCEPTED 2026-12-05 ("Accept M2"): [docs/v3_sim_p9_m2_code.md](v3_sim_p9_m2_code.md); authorized 2026-11-29 ("Authorize P9-M2"); checkpoints in `docs/v3_sim_p9_m2_checkpoint.md`.** It is governed by contract
`p9-dynamic-fusion-v1` (A1), §13 item 3, and the approved specs `3a166c5c…`.
* M2 is offline: code, tests and V1.
* The one runtime step in M2 is the P9-C6 prototype, a Gazebo-only ground run (no PX4) like V0. It is **prepared
  in M2 but runs only after its own explicit authorization.**
* M2's acceptance is separate (§13 item 3).

## 1. Package and reuse

New ROS package `simulation/px4_gazebo_p9/ros2_ws/src/gwm_dynamic_navigation/`. Frozen code is reached only by
import, as P8 did:

| Frozen source (read-only) | What P9 reuses |
|---|---|
| P2 `gwm_px4_control` | the `Mission` state machine (through P4), contracts, timing, transport, setpoint encoding |
| P3 `gwm_sensor_adapter` | the depth `DepthProcessor`, its calibration and extrinsics |
| P4 `gwm_obstacle_avoidance` | `local_map.Grid` (UNKNOWN/FREE/OCCUPIED), `planner` (L2 `collision_check`, the L5 `yaw_permitted`, the candidate lattice), `perception.extract_scan` (depth columns), `P4Mission` (MAP_SCAN, GOAL_HOVER, abort landing) |
| P7-E and P8 | the sequencer, host-check and block functions; the evidence layout |
| Recorder V2 | the lidar stream |

## 2. Components (contract §5)

| Module | Role | Contract items |
|---|---|---|
| `params` | loads the bound `p9_stack_params.json` and checks it against the specs bundle | B5, FC-8 |
| `fusion` | log-odds grid: depth columns and lidar beams clear and mark; occupied cells decay without hits; export to the P4 tri-state `Grid` | §5 fusion, S1, S3 |
| `tracker` | clusters of lidar returns not explained by the persistent static map; a constant-velocity Kalman filter per cluster; confirmation, coasting and the blind-zone keep | E-10, S3 |
| `safety` | predicted footprints (CV + `e_p` + `e_v`·t, and the reachable set for tracks at rest or changed in the last 2 s), checked over T_h = 18 s for every plan, HOLD included | S2, S4 |
| `planner9` | the P4 lattice (frozen `evaluate_candidates`, S1) for progress, plus evasive candidates over 360° for SIDESTEP and retreat, each a time-parameterised plan at 0.2 m/s | §5 planner |
| `supervisor9` | NORMAL, YIELD, SIDESTEP, HOLD, ABORT; staleness; `no_safe_action`; the timers within 150 s | S4, S5, S8 |
| `mission9` | `P9Mission(P4Mission)`, whose TRANSIT runs `supervisor9` and writes the decision ledger | S9 |
| perception node | the P3 depth path plus the bridged lidar give the fused snapshot and tracks at 10 Hz | |
| control node | the P4 control node's structure, with `P9Mission`, the decision and track ledgers, and the recorded subscriptions | S6, S7, S10 |
| truth observer (validation) | vehicle and obstacle poses from the same Gazebo pose message, plus contacts; it imports nothing of the stack | B4, H2, H9 |
| evaluator (validation) | H1–H11 and N1–N5 per flight against the specs and oracle | §7 |
| runner, sequencer, manifest | as P8, with `-p9-` run directories | |

## 3. V1 (offline)

1. **Unit and property tests** of S1–S10 on synthetic grids, scans and tracks.
2. **E-10 on synthetic sequences:** an offline 2D lidar simulator casts the C3 scan (1,080 beams, ±134.5°, noise
   σ 0.001 m) against the specs' truth trajectories. The tracker must meet E-10 against truth.
3. **Static replay:** the fusion grid runs on the retained P8 raw depth and truth poses. No static box cell, once
   observed occupied, is ever cleared while it stays in view.
4. **D7, descriptive:** the depth-only variant on the same replays.
5. **Kinematic closed loop (descriptive, for tuning):** the stack runs on the 32 V4 scenarios with a kinematic
   vehicle (P4 tracking lag) and simulated perception. It reports S1–S5, `no_safe_action` and goal success. It
   credits nothing; SITL is V4's.

## 4. The P9-C6 prototype (prepared in M2; runs only with authorization)

* **Candidates:**
  * gz-sim actors with scripted trajectories (no physics; contacts are unavailable, so H1 rests on truth
    clearance);
  * a P9 model-scoped Python system (gz-sim 8 `PythonSystemLoader` inside each obstacle model, never at world level,
    so PX4's `server.config` keeps its systems) that sets each obstacle's pose from its trajectory at every step.
* **Measured:**
  * whether the pinned `gpu_lidar` and the depth camera see the obstacle;
  * pose determinism run-to-run;
  * whether contacts are reported;
  * RTF.

  It is Gazebo-only, on the ground, a few short runs, in V0's harness style.

## 5. Order of work

1. The offline core (`params`, `fusion`, `tracker`, `safety`, `planner9`, `supervisor9`) with tests.
2. The lidar simulator, then the E-10 and closed-loop V1 parts.
3. The truth observer and the evaluator.
4. The mission, the nodes, the runner and the manifest.
5. The C6 prototype harness, presented for authorization.
6. The static replay (V1 item 3), then the M2 report.
