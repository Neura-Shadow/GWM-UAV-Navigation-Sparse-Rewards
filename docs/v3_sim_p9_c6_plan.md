# v3-SIM P9-C6: the moving-obstacle prototype (plan)

**Status: DECIDED on 2026-12-05. The obstacles are moved by the model-scoped system, with contact reports (P9-C6).**
* C6 ran first ("Authorize C6"): 3 of 3 runs valid, but three criteria were missed, so it returned to the operator (§5).
* C6b, corrected, ran next ("Authorize C6b"): 3 of 3 runs valid, every criterion met (§7).
* C6b also confirmed finding F-CT-1: the contact sensors of the accepted P4 to P8 worlds never delivered a message.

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

## 5. Result of C6

The three runs took 5 minutes. Record: `docs/evidence/v3_sim_p9_c6_record.json` (`9cc18bdd…`).

| ID | Result | Met |
|---|---|---|
| K-1 | 0.14 mm at most, no delay | yes |
| K-2 | 0.0 mm over 1,398 common stamps | yes |
| K-3 | 99.9 % of 99,453 beams | yes |
| K-4 | 0 of 584 frames | **no** |
| K-5 | no contact message | **no** |
| K-6 | 0.983, 0.969 and **0.948** | **no** (run 3) |

**Why they were missed:**
* **K-4: a fault of the measurement.** The vehicle stood on the ground, and the sampler's lower rows saw the ground at 2.71 m,
  in front of the obstacle at 3.47 m. The nearer obstacle (2.17 m) was measured correctly: all 244 frames within 5 cm, median
  error 0.2 mm. This is a later look at the same data, not part of the criterion.
* **K-5: the contact topic was in the wrong place,** so nothing listened where Gazebo published (§5.1). The vehicle was also
  not pushed while the obstacle passed through it.
* **K-6:** only run 3 missed it, by 0.002. The speed fell while the obstacle overlapped the vehicle and for about 15 s after.

After the runs, the evaluator's file reading and output format were corrected. No criterion changed.

### 5.1 Finding F-CT-1: the contact sensors of P4 to P8 never delivered a message (confirmed in §7)

* The accepted P4 to P8 worlds write the contact topic as `<sensor><topic>`. Gazebo reads it from `<contact><topic>` and
  otherwise uses a default name. The C6 run, written the P4 way, announced the default name in its log.
* **All 345 earlier runs with a contact ledger recorded zero contact messages.**
* **What it changes:** the "no contact message" half of the collision criterion (P4 §6, and H1 since) was empty evidence.
* **What it does not change:** the other half, the clearance computed from the simulator's true positions, was measured in
  every accepted flight and does not depend on the sensor. No accepted result rests on the contact messages alone.
* **Nothing frozen was changed.** C6b tests a box with exactly the accepted P4 sensor. What to do about the accepted records
  is the operator's decision.

## 6. C6b, the corrected test

Three runs again, about 5 minutes, at most 18. Plan: `configs/p9_c6b_plan.json`. Changes from C6:
* the depth is sampled above the horizon;
* the contact topic is where Gazebo reads it;
* in run 3, a second obstacle drives through a box whose contact sensor is written exactly as in P4 (F-CT-1);
* K-6 counts the two runs without collisions.

Every other criterion and number is C6's.

## 7. Result of C6b

The three runs took 5 minutes. Record: `docs/evidence/v3_sim_p9_c6b_record.json`.

| ID | Result | Met |
|---|---|---|
| K-1 | 0.14 mm at most, no delay | yes |
| K-2 | 0.0 mm over 1,592 common stamps | yes |
| K-3 | 99.9 % of 99,453 beams | yes |
| K-4 | 99.4 % of 828 frames | yes |
| K-5 | 633 contact messages between the obstacle and the vehicle | yes |
| K-6 | 0.986 and 0.994 (run 3, not counted: 0.995) | yes |

**Decision, by the fixed rule: the obstacles are moved by the model-scoped system, with contacts.** P9-C6 is decided. V2 to
V4 use `gz/p9_obstacle_system.py` and `scripts/p9_worlds.py`.

**F-CT-1 confirmed.** An obstacle drove through a box whose contact sensor is written exactly as in the accepted P4 worlds
(a test checks that the XML is identical):

| Topic | Messages |
|---|---:|
| the topic the P4 worlds name, `/gwm/p4/contacts/v0_rear_left` | **0** |
| Gazebo's default topic for that sensor | **667** |

The P4 to P8 truth observers listened on the first topic, so their contact ledgers stayed empty whatever happened. The
accepted collision results still rest on the truth clearance, which every accepted flight measured. How to record this for
the accepted phases was the operator's decision: the [F-CT-1 addendum](v3_sim_p9_fct1_addendum_draft.md), with a read-only
re-check of all 146 accepted flights, was adopted on 2026-12-05 ("Adopt the addendum").
