# v3-SIM infrastructure and integration repairs (P3 to P9)

**Status: consolidated engineering report, 2026-12-19.** It is written from existing evidence only. Nothing was launched,
re-run or changed for it, and it changes no frozen file, accepted record or threshold.

It is the single entry point to the repairs that P9 needed outside its own navigation code. Each section states the
finding, the fix and what remains, and links the investigation that holds the details. Short names: "V2 plan" is the
[V2 design](v3_sim_p9_v2_plan.md), "findings" is the [heading offset findings](v3_sim_p9_heading_offset_findings.md).

## 1. Summary

| ID | Defect | Where it was | Status |
|---|---|---|---|
| F-HD-1 | PX4's heading was 5.97° off truth in every flight since P3 | the Gazebo-to-PX4 magnetometer path | **fixed in P9** by F2b; P3–P8 keep it, as accepted |
| F-CT-1 | the obstacle contact sensors of P4–P8 never delivered a message | the frozen P4 world generator | **fixed in P9's worlds**; P4–P8 covered by the adopted addendum |
| F-V2-8, F-V2-10 | simulation slower than the 0.95 RTF limit | the host GPU's lowest power state | **mitigated**: the operator locks the GPU clocks (R3) |
| F-V2-9 | flights aborted with `observation_gap` | write stalls on WSL's virtual disk, inside the control thread | **mitigated**: run files in memory during the flight (U2) |
| F-V2-13 | a startup abort, then a crash in the shutdown | the frozen P3 shutdown, when the controller had not started | **fixed in P9's runner** (X1) |
| F-V2-14, F-V4-1 | slow start; a control abort under a saturated host | other work on the Windows host | **procedure**: quiet-host check and Windows counters |
| clock steps | the guest's wall clock stepped about 0.5 s every 32 s | two time services pulling against each other | **fixed**: one time source (C1) |
| K3, O-H4-2 | Gazebo hangs in its own shutdown and is killed | Gazebo's signal handler | **open upstream**; recorded when it happens |

Two of these matter beyond the simulator: the heading accuracy that avoidance needs (§2), and the control loop that waits
for its own evidence writes (§6). Both are inputs to [P10](v3_sim_p10_architecture_proposal.md).

## 2. F-HD-1: the heading offset

**Root cause** (findings §2–§3). Two parts add up:
* Gazebo's magnetometer takes the field from its own table (declination +2.56° at the world's origin) and writes it in
  ENU axes. PX4's Gazebo bridge converts the sensor as if the field were in its own convention. The east component comes
  out mirrored, so PX4 senses −2.56°.
* PX4's estimator then adds the declination of its own table, +3.41°.
* The sum is **5.97°**. Over 367 retained runs the measured ground offset differs from that prediction by +0.015° on
  average (standard deviation 0.071°).

**Why it went unnoticed until P9.** The offset turns sensor data around the vehicle, while the vehicle's own position
(from GNSS) stays correct. An obstacle is misplaced by range × sin(5.97°): 0.10 m at 1 m, 0.52 m at 5 m. Static avoidance
at short range tolerated that. P9's tracker limit E-10 (position p95 at most 0.15 m) was the first check of a position at
long range against truth, and it failed.

**Effect on P3–P8:**
* Every flight and depth map of those phases carried the rotation. Their records stay frozen and unchanged.
* Their no-collision results rest on clearance computed from truth poses, not on the estimated heading, so they stand.
* Whether the rotation contributed to any other P3–P8 observation has not been examined. It is stated here as a known
  condition of those results, not as a reason to repeat them.

**What was tried:**

| Attempt | Idea | Result |
|---|---|---|
| **F1** (V2 plan §10–§13) | give the estimator the simulator's declination | **Failed.** PX4 v1.17 does not use the parameter in the mode flown. The heading stayed 3.2–3.8° off, and E-10 was unmet in 5 of 5 flights. |
| **H1** (V2 plan §14–§16) | use the magnetometer only for the initial heading | **Failed in its first flight**, which stopped the sequence. The frozen P2 controller never got its reference lock, and PX4 overwrote the parameter with its own table (5.95° on the ground). |
| **F2b** (V2 plan §17–§19) | make PX4's own simulated magnetometer the only one | **Adopted.** |

F1 and H1 both relied on PX4's parameter documentation. The source showed different behaviour (findings §8, §9). No
parameter setting gives both the controller's reference lock and a correct heading.

**F2b as implemented:**
* `SENS_EN_MAGSIM` 1 starts PX4's `sensor_mag_sim`. It builds the field from the same table that the estimator uses.
* Each run gets a copy of Gazebo's server configuration without the magnetometer system, so only one magnetometer
  publishes. The vehicle model, the PX4 build, Gazebo and every P2–P8 file are unchanged.
* The estimator runs on PX4's defaults. A boot check aborts the flight if the settings or the number of magnetometers
  are wrong.

**Measured results:**

| | Before (r1) | F1 (r2) | F2b, first flights (r4) | F2b, passing record (r12) |
|---|---|---|---|---|
| Mean heading error per flight | 5.7° | 3.2–3.8° | −0.26° to +0.34° | −0.14° to +0.12° |
| Track position p95 (limit 0.15 m) | 0.908–0.959 m | 0.790–0.951 m | 0.056–0.085 m | 0.046–0.133 m |
| E-10 met | 0 of 5 | 0 of 5 | 5 of 5 | 5 of 5 |

**What remains for hardware.** F2b is a simulator fix and has no counterpart on a real vehicle.
* The sensitivity does carry over. E-10 was met in all ten re-evaluated flights with a residual error up to 0.35°, in 7 of
  10 at +0.5°, and in none at +0.84° (findings §10), with tracks out to 15 m.
* A real compass also has interference and calibration errors, which nothing here has modelled. A heading error budget
  has to be set and measured before any hardware flight.

## 3. F-CT-1: the contact sensors

* **Cause.** The P4 generator writes the contact topic under `<sensor>`. Gazebo reads it under `<contact>` and otherwise
  publishes on a default name. The observers listened to a topic that never carried a message.
* **Proof.** With an obstacle driven through a box, the written topic received 0 messages and the default topic 667.
* **Extent.** All 345 retained runs with a P4 contact ledger hold 0 contact rows.
* **Effect on P4–P8.** "0 collisions" could not have been anything else on its contact half. The other half stands: truth
  clearance was recomputed for all 146 accepted flights, with a minimum of 0.310 m (limit 0.20 m) and no overlap.
* **Resolution.** The operator adopted the [addendum](v3_sim_p9_fct1_addendum_draft.md): those results are read as "no
  envelope overlap by truth clearance". No accepted record changed. P9's own worlds declare the topic correctly, and its
  [C6b run](v3_sim_p9_c6_plan.md) received contact messages.

**Lesson.** A check that can only return "pass" is not evidence. A safety sensor needs one positive test (an event that
must trigger it) before its silence counts.

## 4. Coordinate frames

The navigation stack works in the ENU world frame. PX4 works in NED, and the conversion is in the P2 control package.

| Link | Check | Result |
|---|---|---|
| Moving obstacle: truth against its formula | V2-1 | 0.0 mm |
| Lidar beams against truth geometry | V2-3, within 2 cm | at least 99.5 % per flight |
| Depth frames against truth geometry | V2-4, within 5 cm | at least 99.9 % per flight |
| Stack's vehicle position against truth | residual study (findings §8) | 0.05–0.06 m (p95) |
| Vehicle heading against truth | recorded in every V2 flight | at most 0.011 rad (0.63°) in r12 |
| Body and compass axes in the PX4 bridge | findings §2 | **the one wrong link**, bypassed by F2b |

V2-1, V2-3 and V2-4 values are those of the first F2b flights (V2 plan §19).

The heading comparison is descriptive. The contract has no pass limit for it, and adding one would need a decision.

## 5. GPU, render timing and simulation speed

* **Finding** (V2 plan §32–§39). The lidar and the depth camera render on the host GPU. When the NVIDIA driver let the GPU
  fall into its lowest power state (P8), a render step took about 8.5 ms instead of 4 ms, and Gazebo waited for it.
  That wait explains the RTF of all 28 V2 flights flown until then (r = −0.998).
* **Not shown to play a part:** P9's stack or F2b (V2 plan §20), and Microsoft Defender or CPU throttling (§29).
* **What was tried.** The driver's "maximum performance" preference (R1) left the GPU in P8 for 27 % of the time.
  Changing the lidar's rate (R2) was withdrawn before any change. **Locking the GPU clocks (R3) removed P8 completely.**
* **Result.** RTF rose from 0.89–0.98 to 0.998 in V2, and was 0.991–0.998 in the accepted V4 flights.
* **Earlier precedent.** In P3 the RGB camera stalled the Gazebo step, so RGB left the flights (P3 v1.3). RGB stays out.

The lock is a setting of the operator's host. It says nothing about an onboard computer, where nothing is rendered.

## 6. Storage stalls and the control loop

* **Finding** (V2 plan §25). WSL's virtual disk sometimes blocks every writer at once for 0.2 to 0.6 s. The controller
  writes its rosbag and event log in the same thread that runs the 20 Hz control step. When a write blocked, the control
  step missed PX4's state for longer than P2's 0.2 s limit, and P2 landed the vehicle.
* **Effect.** It ended flights in V2 sequences r5, r6, r9 and r10, and two P7 pilot flights before them. In r6 the vehicle
  could not send its own landing command. PX4's offboard-loss failsafe brought it home, which counted as a safety event.
* **What caused the disk to block is not identified.** No kernel message or Windows log event matched the two moments
  that were checked.
* **Fix, U2** ([design](v3_sim_p9_u2_design.md)). The run directory is a memory file system (tmpfs) during the flight. It
  is copied to disk and verified by hash afterwards, under contract amendment A-U2. The limits were not relaxed.
* **Result.** r12 and all 32 accepted V4 flights ran without a stall. The copy took 5–6 s per V2 flight.

**This one matters for hardware.** U2 removes the slow disk, not the coupling. On an onboard computer with an SD card or
eMMC, the same thread would wait on slower storage. The evidence writer must be separated from the control step there.

## 7. Host clock, host load and startup

* **Clock (C1).** The guest's `systemd-timesyncd` and Hyper-V's time sync disagreed by about 0.5 s and stepped the clock
  every 32 s. The operator masked `timesyncd`. A 3-minute recheck found no step over 0.1 ms. Evidence uses monotonic and
  simulation time, so absolute UTC may be about 0.5 s off.
* **Startup and shutdown (X1).** P9's runner guards P3's shutdown when the controller has not started, which removed
  F-V2-13. Windows' counters are recorded around each flight.
* **Host load.** A V4 flight of the first real candidate (D2-5) aborted on a stale action while other work used all 24
  processors (F-V4-1). The flight counts as a valid failure and is kept. Since then nothing else runs on the host during
  a block.
* **Host preparation** is a fixed routine: Docker Desktop closed, WSL restarted, GPU lock and mains power checked, clock
  check, then a three-minute quiet-host check. Any sleep, restart or WSL update means repeating it.

## 8. Gazebo's forced shutdown

* **Rate.** 7 of the first 414 retained runs since P6, in several worlds and stacks, and once more in the accepted V4
  flights (D4-4).
* **Cause.** Gazebo runs its whole stop sequence inside the operating system's signal handler. In D4-4 the recorded
  thread dump showed the simulation thread, interrupted inside a memory allocation, waiting for the render thread, while
  the render thread waited for the allocator's lock (H10 fix design, O-H4-2). An upstream report describes the same path
  (gazebosim/gz-sim#4173, open when it was read on 2026-12-06).
* **Effect.** It happens after landing and disarming. The flight's result is not affected. It is recorded as an
  integrity event, and P9's runner stores the thread states and Gazebo's log before killing it.
* **Not changed.** Other ways to stop Gazebo were considered (V2 plan §21) and not adopted.

## 9. Recorder and runtime measures in force

| Measure | Purpose | State |
|---|---|---|
| Run files in memory, verified copy back (U2) | no disk stall during flight | used in every P9 flight since r11 |
| GPU, I/O, clock and Windows records | explain a slow or aborted flight | recorded outside the flight's own processes |
| Gazebo hang capture | thread states and log before a kill | worked in D4-4 |
| Boot check of the magnetometer | F2b cannot be missing unnoticed | aborts the flight |
| [Evidence Recorder V2](v3_sim_evidence_recorder_v2_spec.md) | asynchronous, lossless, about a quarter of the raw size | built and benchmarked for depth; P9 flies it for the lidar stream, and depth still uses the P3 recorder |

## 10. Remaining limitations for hardware

1. **Sensor realism.** Simulated depth has no noise and no missing pixels. The lidar's noise is 1 mm. Real stereo depth
   and real lidars are much worse, and the tracker's thresholds have not been tested against that.
2. **Heading.** No error budget exists yet, and the stack needs a few tenths of a degree at long range (§2).
3. **Time.** Every node uses Gazebo's clock. A real vehicle needs the camera, lidar and PX4 times aligned.
4. **Storage.** The control step still writes evidence synchronously (§6).
5. **Simulation identity.** The frozen control configuration accepts only the simulated vehicle (instance 71 and its topic
   names). It cannot address a real one without new code.
6. **Host conditions.** The P9 result holds for a prepared, quiet host with locked GPU clocks. It is not evidence about any
   other computer.
7. **Ground station.** Every flight had QGroundControl running. Operation without it, and loss of its link, were never
   flown. The simulated airframe's setting (`NAV_DLL_ACT` 2) makes PX4 refuse to arm without one.
