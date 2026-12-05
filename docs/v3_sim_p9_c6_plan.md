# v3-SIM P9-C6: the moving-obstacle prototype (plan)

**Status: PREPARED (2026-12-05) under P9-M2. It runs only after its own authorization.** The contract left one choice to
M2 (P9-C6): how the obstacles move. This prototype decides it.

## 1. What is tested

* **The mechanism:** a small Python system inside each obstacle's own model (`gz/p9_obstacle_system.py`). At every step it
  sets the model's pose to the trajectory's value at that simulation time. The motion does not depend on forces, on the
  vehicle or on wall time. PX4's world systems stay as they are.
* **Why not gz-sim actors:** an actor is a skinned mesh without collision, so it could not report contacts. It is not
  tried.

## 2. The runs

| Run | Content | Purpose |
|---|---|---|
| 1 and 2 (M1) | two cylinders pass in front of the parked vehicle; one stops for 8 s and resumes | motion, repeatability, both sensors, speed |
| 3 (M2) | a cylinder drives into the parked vehicle | contact reports |

* **Gazebo only, on the ground.** No PX4, no flight software, no arming.
* **Time:** about 3 minutes per run, so about **10 minutes** in all; at most 18 minutes.
* The V0 harness runs them: private namespace, host checks, one authorization consumed once, no retries. The sequence
  stops at the first invalid run.

## 3. Criteria, fixed before the runs

| ID | Criterion | Limit |
|---|---|---|
| K-1 | distance between the simulator's truth and the trajectory (one constant delay of at most 2 steps) | ≤ 1 mm |
| K-2 | difference between the two identical runs at the same simulation times | ≤ 1 mm |
| K-3 | lidar beams on an obstacle that measure its range within 2 cm | ≥ 99 % |
| K-4 | depth frames that see an obstacle where it is, within 5 cm | ≥ 95 % |
| K-5 | contact messages between the obstacle and the vehicle | ≥ 1 |
| K-6 | real-time factor, each run | ≥ 0.95 |

**Decision:**
* all met: the obstacles use this system, with contacts;
* only K-5 missed: the same, and H1 rests on truth clearance;
* anything else missed: C6 returns to the operator.

## 4. Files

`configs/p9_c6_plan.json` (the plan, its trajectories and limits), `gz/p9_obstacle_system.py`, `scripts/p9_worlds.py`,
`validation/p9_c6_depth.py`, `validation/p9_c6_evaluate.py`, `validation/test_p9_c6.py`.
