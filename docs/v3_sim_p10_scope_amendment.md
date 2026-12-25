# v3-SIM P10 scope amendment: progress without an onboard computer

**Status: APPROVED 2026-12-19** by the operator's "核准，開始 M3A": P10-D9, D10, D12 and D13 (§8). **M3A is
done** (2026-12-20); its results are in §9. **M4A's step 1**, code and offline tests, is done (2026-12-24, "開始第 1 步"); its
results are in §4.4. **Step 2**, the ground rehearsal, is done (2026-12-25, "開始第 2 步" and "重跑第 2 步"): the first
attempt stopped, the second one passed (§4.5). **Step 3**, the frozen candidate, is done (2026-12-25, "開始第 3 步"; §4.6).
**Step 4**, the flights, is done (2026-12-25): the first attempt ("開始第 4 步") stopped before take-off (§4.7); after a
correction and a new freeze ("一路做到飛完") all five flights met the criteria of §4.2 (§4.8). **Step 5**, the report, is done
(2026-12-25, "開始第 5 步"; §10). Its one open point, 1.2 s without a safe action in flight 3, was
decided on the same day: accepted, with the event on record (P10-D14, "接受並記錄"; §10.2). **M5A**, the report on
P10-A as a whole, is written (2026-12-25, "開始 M5A"; §11). **P10-A IS ACCEPTED by the operator (2026-12-25, "接受 P10-A";
P10-D15)**, with the open points of §11.5 on record. P10-B waits for a board. The ARM64 check (P10-D11) stays open.
The [proposal](v3_sim_p10_architecture_proposal.md) and the [runtime specification](v3_sim_p10_runtime_spec.md) apply in all
other points.

**Why.** There is no Jetson or other onboard computer, and none has to be bought. P10's approved M3 and M4 both need one.

**In short:**
* **P10 splits in two.** P10-A shows on the workstation that the software is ready to be deployed. P10-B measures it on a
  real board, later. The approved board requirements move to P10-B unchanged.
* **P10-A needs no new hardware, no Docker, no administrator rights and no change to the host** (one optional check, §3.4,
  uses Docker).
* **Most of it already exists.** The scenario search can start with tools that P9 left behind.
* **P10-A never says anything about a Jetson.** A slowed-down PC and an emulated ARM64 processor are not a board.

## 1. Milestones

| Milestone | Content | Status |
|---|---|---|
| **P10-A: software deployment readiness** | | **ACCEPTED 2026-12-25** (§11) |
| M0, M1, M2 | audit, specification, onboard package | **done**, unchanged |
| **M3A** | validation without hardware, offline (§3) | **done** (2026-12-20), §9 |
| **M4A** | the onboard runtime in its own sealed environment, with PX4 and Gazebo next to it; at most 5 flights (§4) | **done** (2026-12-25), report in §10; all five flights meet §4.2; flight 3 accepted with an event on record (P10-D14) |
| **M5A** | one report; you accept or reject P10-A | **done** (2026-12-25), §11; accepted (P10-D15) |
| **P10-B: physical edge deployment** | | **deferred until a board exists** |
| M3 | specification §12, steps 1 and 2: replay on the board, go or no-go | approved rules, unchanged |
| M4 | specification §13: at most 6 flights with the board | approved rules, unchanged |
| M5 | acceptance and release | as approved |

* **Step 3 of the approved M3** (noise, `no_safe_action`, the search for SIDESTEP) moves to M3A. The specification already
  allowed it on the workstation.
* **P10-A can be complete while P10-B is open.** It then means "ready to be put on a board", not "works on a board".
* **P10-D1 (which board) stays open.** The Orin Nano is used for planning only.

### What P10-B keeps

| Requirement | What P10-A can contribute | What only the board can answer |
|---|---|---|
| ARM64 gives the same numbers | an early warning from emulation | the result under the rule of specification §11.1 |
| Sustained speed | how much slower a processor may be before a limit breaks | the speed |
| CPU and memory use | the memory need and the CPU time on x86 | the real use |
| Temperature and throttling | nothing | everything |
| Electrical power | nothing | everything |
| Physical network | behaviour on a virtual cable, including a cut | a real cable, its driver and its load |
| PX4 simulation with the board | the same software in the same roles, without the board | the approved six flights |

## 2. What the audit found

| Question | Finding |
|---|---|
| Limiting CPU and memory | **Works today without Docker, root or host changes.** Linux resource groups (cgroups) started as a normal user: a test process was held to half a processor and 512 MB. |
| Separating the onboard side from the simulator | **Works the same way.** Inside a flight's sealed environment, a second one was created with its own network, joined by a virtual cable, and limited on its own. |
| Docker | Not needed for timing or flights. P9's flights were made with Docker Desktop closed. It is useful only for ARM64 (§3.4). |
| The 16 reference flights | **11 serve everything.** The 5 V2 flights serve perception only: in them the vehicle hovers and watches, a mode the onboard runtime deliberately does not have. A check for this draft repeated their 10,243 maps exactly, so 24,763 maps match in total. |
| SIDESTEP, `no_safe_action` | Neither occurred in the 32 accepted flights or in the 32 offline scenarios with the final P9 settings. Whether a permitted scenario can cause one is unknown. |
| Searching for such scenarios | P9's scenario generator and its offline closed loop can be used as they are: no Gazebo, about 12 minutes for 500 scenarios. |
| ARM64 packages | Ubuntu 24.04 has the same NumPy version (1.26.4). ROS Jazzy exists for ARM64, but its current versions are slightly newer than the workstation's (`rclpy` 7.1.13 against 7.1.12, Fast DDS 2.14.7 against 2.14.6). `px4_msgs` has to be built from source. |
| Compiled code of our own | None in the onboard package: only Python and NumPy. |
| P9's evaluator | Cannot judge the new runtime as it is. It requires files that only the old nodes write (rosbag, ROS event log, depth adapter result) and the name `p9_control`. Its checks from the simulator's truth can be reused. |

## 3. M3A: validation without hardware

### 3.1 The work

All new code goes into `onboard/` and `tests/`. Nothing under `simulation/` changes, and M2's tests are not repeated except
where a run needs them.

| # | Topic | Already there | Minimum to add |
|---|---|---|---|
| 1 | SIDESTEP and `no_safe_action` | P9's generator and closed loop | a small script that collects the results |
| 2 | CPU and memory limits | paced replay from M2 | a launcher that puts each process in its own resource group and records CPU time, throttling and peak memory |
| 3 | Memory growth and latency over a long time | paced replay, one flight at a time | the player gets a list of flights and runs on without a pause |
| 4 | Sensor noise and lost data | exact replay; truth of every obstacle in the records | added noise, and gaps in chosen streams, in the player and the offline replay |
| 5 | Portable package | `onboard/` plus 43 checked accepted files, still inside the repository | a script that builds one self-contained folder, a list of required packages with versions, and a start file |
| 6 | ARM64 | nothing | one container recipe (§3.4) |
| 7 | Open P9 observations | the replay counts them | a table over runs 2 and 4 |

Estimated size: about 700 lines of code and 300 lines of tests.

### 3.2 How the limits are applied

* **Profile "small computer":** 6 logical processors and 4 GB for the whole onboard side.
* **Slower processor:** each process may additionally use only 1/2, 1/3, 1/4 and so on of one processor, in slices of
  10 ms, until the first existing limit breaks.
* **The result is one number:** how many times slower the processor may become. It can be compared with any board later.
* **It is not a Jetson.** A limited PC processor runs at full speed in short bursts. It does not show a board's memory
  speed, its heat or its ARM64 arithmetic. Every table carries this sentence.

### 3.3 Passes when

Only existing limits are used (specification §9 and §12). No limit is new or relaxed.

| Topic | Passes when |
|---|---|
| Small computer, 11 flights in real time | perception at most 50 ms (99th percentile) and 90 ms (maximum); maps at least 8 Hz, delay at most 0.15 s (95th percentile) and 0.25 s (maximum); no control step over 50 ms; nothing lost |
| Slower processor | reported without a limit: the factor at which the first limit breaks, and which part breaks it |
| Two hours of replay | the same limits hold from the first minute to the last. Memory is reported without a limit. Steady growth must be explained or fixed before M4A |
| Lost data | each gap causes exactly the reaction of specification §10: none up to 0.25 s, then hover, then landing after 10 s |
| Noise | its size comes from the data sheets of a real camera and lidar, named at the start. Judged against P9's tracking limits: confirmed within 1.0 s, position 0.15 m, speed 0.10 m/s. As approved, the result informs and does not block |
| Scenario search | up to 2,000 new permitted scenarios, none from the validation set. **Both answers count:** a SIDESTEP scenario is found, or none exists among 2,000. Any clearance below 0.20 m in a permitted scenario stops the study and goes to you |
| `no_safe_action` | provoked in scenarios outside the permitted range. The runtime records it and takes the action with the largest margin |
| Portable package | every file equals the one tested in M2, and the folder repeats three flights exactly, without the repository and with only the listed packages |
| ARM64 | packages and versions are listed. Emulated results are compared, and every difference is explained. Reported only |

**How the process restarts in the long run.** The control process flies one mission and ends, as on a real vehicle, so it
starts again for each flight. Perception, the monitor and the writers run for the whole two hours.

### 3.4 ARM64 in emulation

* **Tells us:** whether the packages install, whether the code starts, and whether NumPy gives the same digits.
* **Does not tell us:** any speed, and not the official ARM64 result. That stays in P10-B.
* **Needs your permission,** because it downloads files and uses Docker:
  * step 1, numbers only: the official Ubuntu 24.04 ARM64 image (about 30 MB, exact size to be stated before the download)
    and about 22 MB of Ubuntu packages;
  * step 2, ROS and `px4_msgs`: about 155 MB of packages in all. The build is slow in emulation and is stopped after
    one hour.
* Recommended: step 1 now, step 2 only if step 1 is clean.

### 3.5 The open P9 observations

| Observation | In P10-A |
|---|---|
| SIDESTEP never flown | search in M3A; one flight in M4A if a scenario is found |
| `no_safe_action` never flown | offline in M3A; no flight, since it can probably be provoked only outside the permitted range |
| Switching between waiting and moving (up to 11 times) | counted in every limited run. A fix would change P9 and needs its own decision |
| 0.1 m/s read as standing still for about 4 s | measured with noise |
| Phantom cells (up to 25.6 s) | measured with noise and gaps |
| Gazebo's forced shutdown | not part of the onboard software; noted if it happens in M4A |
| Controlled host | M4A keeps P9's host preparation |

## 4. M4A: the onboard runtime next to the simulator

### 4.1 Design

One flight, two sealed environments on the same workstation:

| Simulation side | Virtual cable | Onboard side |
|---|---|---|
| Gazebo, PX4, the sensor bridges, the ground station, the truth and lidar recorders, a new depth recorder | PX4's link, depth, lidar and the clock go in; position targets and commands go out | DDS agent, `onboard_perception`, `onboard_control`, `onboard_monitor`, with profile "small computer" |

**It reuses** P9's launch, isolation, memory-backed runs and truth recorders by importing P9's runner unchanged, the way P9
itself imports P7-E's.

| To assess | Finding and design |
|---|---|
| ROS 2 and DDS | The DDS agent moves to the onboard side, as on a real vehicle. PX4 finds it through its own setting `UXRCE_DDS_AG_IP`. Data crosses a network instead of shared memory, as with a board. |
| Independence from Gazebo | The onboard side starts from the portable package, without Gazebo's files or settings. Each process lists its subscriptions and loaded libraries; neither may contain Gazebo. |
| Sensor and command interfaces | Unchanged (specification §3). |
| Ground station | One flight without it (`NAV_DLL_ACT` 0, P10-D8). |
| Start and stop | Tried on the ground: onboard first, simulator first, orderly stop. |
| Failures | One flight with all onboard processes killed, one with the cable cut for 3 s. |
| Recording | M2's asynchronous records, plus Recorder V2 for depth on the simulation side. |
| Independent evaluation | A new evaluator in `onboard/`. It uses P9's truth checks (collision, clearance, imminent contact, obstacle paths) and the accepted PX4 log checks unchanged. Only the checks of the old record files are replaced. It imports none of the runtime. |
| Resources and delay | Both sides share one clock, so each step from sensor to PX4 can be timed directly. With a real board this is much harder. |

**Restrictions stay:** simulation only; `vehicle` mode remains refused; the start gate still demands a simulation clock; the
onboard side can reach only the virtual cable.

### 4.2 Scenarios

First a **ground rehearsal** without arming. It needs a new option that ends after the start gate. Then at most 5 flights:

| # | Flight | Shows | Must end with |
|---|---|---|---|
| 1 | static, S-2, **without a ground station** | the new runtime flies, and needs no ground station | goal reached, landed |
| 2 | crossing obstacle, D1-1 | waiting or passing with the delays of two separate systems | goal reached, landed |
| 3 | directed SIDESTEP, if M3A finds one | the evasive move, for the first time in flight | SIDESTEP used, goal reached, landed |
| 4 | static, S-2, all onboard processes killed after 2.0 m | PX4 alone brings the vehicle down | landed and disarmed by PX4, never above 3.0 m |
| 5 | static, S-2, cable cut for 3 s after 2.0 m | the runtime does not take control again | landed and disarmed, never above 3.0 m, no new movement |

* **In all five:** no contact, clearance at least 0.20 m, real-time factor at least 0.95, specification §9's limits.
* **Left to the board:** the creeping obstacle D3-1, heat and sustained load. Flight 5 exists only here, because a cable
  between two sealed environments can be cut at an exact moment.
* **P10-B keeps all six of its flights.** None of these replaces one. You can shorten that list later if you want.
* P10-D7 (PX4 lands in place) and P10-D8 were approved for M4. Approving this design extends them to M4A.

**Order:** code and tests; ground rehearsal; frozen candidate; host preparation; flights. The rehearsal, the candidate and
the flights each need your separate word. A spoiled flight is not repeated without it.

### 4.3 Build plan (2026-12-24)

**Checked first, with throw-away probes.** No PX4 or Gazebo was started, and nothing was installed or changed on the host.

| Question | Answer |
|---|---|
| Can two sealed environments be joined by a virtual cable, and can it be cut at an exact moment? | yes, without administrator rights |
| Does PX4 find the DDS agent on the other side without a change to PX4? | yes: it starts its client without an address and then reads `UXRCE_DDS_AG_IP` |
| Does the runtime work across the cable? | yes: the recorded flight S-2 was replayed from one side to the other, twice, each time to its landing and inside every limit |
| Do the depth images arrive? | **8 % are lost with the default network buffer, 0 % with 4 MB** (two runs of 50 s each, 304 Mbit/s). The larger buffer is set in a DDS profile; the host's limit already allows it |
| Can P9's runner be used unchanged? | yes, by import. The table below lists what M4A replaces |

A real board has the same buffer question, so the new DDS profile belongs to the portable package.

**What M4A replaces in P9's launch:**

| P9 | M4A |
|---|---|
| its candidate, schedule and authorization | M4A's own, limited to the rehearsal and the five flights |
| DDS agent next to PX4 | started on the onboard side |
| P3's depth adapter | the new depth recorder. The adapter must not run: it publishes the same health topic as the onboard perception |
| P9's perception and control | `start.py` from the portable package, on the onboard side |
| ground station | not started in flight 1 |
| the wait for control's result | five expected endings, one per flight (§4.2) |
| scenarios | plus `M12190007-D2-20` for flight 3 |

**Steps.** Each needs your word, except that step 1 ends with a report to you.

| # | Step | Starts PX4 | Done when |
|---|---|---|---|
| 1 | Code and tests, all offline. The kill of flight 4 and the cut of flight 5 are first tried with recorded flights across the cable | no | all tests pass; the new evaluator accepts recorded good flights and rejects damaged ones; `simulation/` is unchanged |
| 2 | Ground rehearsal, without arming | yes | both sides start in either order, the start gate passes, an orderly stop leaves nothing running, no image is lost |
| 3 | Frozen candidate | no | every file, setting and package version is recorded and verified again |
| 4 | Host preparation by you, then the five flights | yes | §4.2 |
| 5 | Report and one commit; then M5A | no | you decide |

**Risks and how each is met:**

| Risk | Answer |
|---|---|
| The simulator slows down with two sides on one computer | the real-time factor is checked in the rehearsal, before anything is frozen |
| About 8 of the 15 GB that Linux has are in use while nothing runs. Cause: Docker Desktop's built-in Kubernetes, which runs another application of yours (`opsbridge-staging`) | closing Docker frees about 7 GB. It is closed for the flights anyway, as for P9; that is yours to do. The rehearsal records the free memory |
| Linux updates packages by itself between the freeze and the flights | the candidate records the versions, and each flight checks them |
| PX4's reaction to a dead onboard computer cannot be shown offline | flight 4 is the first proof, so it comes after flights 1 to 3 |
| There is no second copy of the reference flights | the copy was put off on 2026-12-24. M4A only reads them; it never writes to or deletes from `runs/` except its own new flights |

### 4.4 Step 1 results (2026-12-24)

**Step 1 meets its conditions.** Everything ran offline: no PX4 and no Gazebo was started, and nothing under `simulation/`
changed. The code is in `onboard/sitl/`, the tests in `tests/test_onboard_sitl.py`.

| Check | Result |
|---|---|
| Recorded S-2 across the virtual cable, sealed onboard side, "small computer" | passed: 9.98 maps per second, map computed in at most 9.4 ms, delay at most 0.084 s, control step at most 12.8 ms, no image lost |
| The same with all onboard processes killed after 2.0 m (flight 4) | passed: silent at once, nothing left running |
| The same with the cable cut for 3 s (flight 5) | passed 3 times of 3 after the fix below: control notices after 1.0 s, nothing arrives when the cable is back, and control ends by itself |
| The new evaluator on all 43 recorded P9 flights (simulator's side) | 41 accepted. 2 rejected, both rightly: one ran at 0.57 of real time, in the other Gazebo had to be killed |
| The new evaluator on damaged records | every damage is found (22 kinds on the onboard side; contact, clearance, height, gaps, changed files, PX4's log and others on the simulator's side) |
| The whole runner with stand-ins for PX4 and Gazebo, endings 1, 4 and 5 | started, ended and cleaned up in order; every depth image stored; records copied back and verified |

**Fault found and fixed: old setpoints after a cut.** Control needs about 1 s to notice a cut, so it still sends into the dead
cable. Linux keeps such messages for up to about 3 s and delivers them the moment the other side speaks again. In one trial
an old setpoint arrived that way, and the evaluator rejected the trial. It was repeated with cuts of 1 to 3.1 s, each time with
the same result. With a fixed hardware address for PX4's side nothing arrived late in 7 cut lengths, and a test now covers it.
**A real board needs the same setting**, so P10-B takes it over (`onboard/README.md`).

**Also learned:**
* **PX4 lands without a pause.** According to PX4's source, it starts the landing 1 s after the last message
  (`COM_OF_LOSS_T`). The usual 5 s of hovering before a failsafe action do not apply here. Flight 4 has to confirm this.
* **Each flight checks PX4's settings** by reading them back before it starts: the address of the DDS agent, landing after a
  lost link, and in flight 1 the missing ground station.
* **A failed flight stops the sequence.** Nothing is repeated by itself, and each authorization works once per flight.

**Not shown yet, because it needs PX4 and Gazebo:** real speed with both sides on one computer, PX4 finding the agent across the
cable, and PX4's own landing. The first two belong to the rehearsal (step 2), the third to flight 4.

### 4.5 Step 2 results (2026-12-25)

**Step 2 meets its conditions, in the second attempt.** Both sides start in either order, the start gate passes, no image is
lost, and the orderly stop leaves nothing running. Nothing was armed and the vehicle never moved.

| Second attempt (candidate `09b5a382`, development) | Simulator first | Onboard side first |
|---|---|---|
| Verdict of the evaluator | passed | passed |
| Start gate passed after | 15.7 s | 15.6 s |
| Messages from the runtime to PX4 | none | none |
| Real-time factor, at least 0.95 | 0.988 | 0.990 |
| Depth images made / received | 910 / 910 | 912 / 912 |
| Maps per second, at least 8 | 9.99 | 10.0 |
| Map computed in at most (limit 90 ms) | 15.9 ms | 13.0 ms |
| Map delay at most (limit 0.25 s) | 0.052 s | 0.052 s |
| Memory of the onboard side at most | 215 MB | 214 MB |
| Orderly end of every process | yes | yes |
| Run | `20261225T003403Z-…-5be7160c` | `20261225T003559Z-…-7cc7de05` |

* **Docker was open**, and at least 6.7 GB of memory stayed free. The other conditions of P9's host preparation (locked GPU
  clock, no recent sleep) were recorded but not demanded. The flights demand them.
* **A rehearsal cannot show** the speed during a flight, arming without a ground station, and PX4's own landing.

**First attempt: stopped.** The first rehearsal (simulator first) ran to its end but did not pass, so the second one was not
started. The records are in run `20261225T002330Z-p10m4a-r1-simulator-first-209f7732`.

| What the rehearsal was for | Result of the first attempt |
|---|---|
| PX4 finds the DDS agent across the cable | **yes** |
| PX4 has M4A's settings | **yes**, all four read back |
| The start gate passes | **yes**, 3.3 s after the onboard side was started; it then stayed 30 s without sending anything |
| Real-time factor, at least 0.95 | **0.989** |
| Depth images | 910 made, 910 received |
| Maps | 9.99 per second; computed in at most 20.0 ms; delay at most 0.056 s |
| Memory | onboard side at most 215 MB; at least 6.7 GB stayed free with Docker still open |
| Orderly stop | **no**: the ground station had to be killed |

**Two causes, both in M4A's own code and both fixed offline:**

1. **The ground station refused to end.** Its shutdown guard, built for P3, only allows an orderly end when its network holds
   nothing but the loopback. The virtual cable is a second network interface, so it refused, and was killed after 5 s. None of
   the 460 earlier runs had to do that. The guard stays as it is. The runner now removes the cable first, once the vehicle
   is on the ground and disarmed and the onboard runtime has ended.
2. **The evaluator took PX4's own setpoints for the runtime's.** PX4 publishes `trajectory_setpoint` itself while it holds or
   lands. The evaluator now uses only `offboard_control_mode`, which the runtime alone sends. This error would also have
   rejected good flights 4 and 5. With the correction, the same records show only the first problem.

**Found before the start, and fixed:** the frozen candidate could not be verified from its file, because of a wrong data type.
The tests had replaced that step; a new test covers it. Ubuntu had also updated 8 packages overnight, which the check of the
onboard image found, so the image was built again.

### 4.6 Step 3 results (2026-12-25): the frozen candidate

**The candidate is `8a90533be5aa6514ca4f98d0c179595d92f868fdefd4a5476e51b122111bbc5c`** (`state/p10-m4a-candidate-v1.json`). PX4 was
not started for this step. *Replaced on the same day by `dad3af6d` after §4.7; nothing has flown with `8a90533b`.*

* **It holds** P9's accepted candidate `d84db424` (verified again as a whole), M4A's 48 files, the onboard image with its 275
  packages, the five flights, the world of flight 3, and the approval of the ground station's commands for these five flights.
* **It is what was rehearsed:** the files, the image, the flights and the worlds are the same as in the development candidate
  that passed step 2.
* **Checked before the freeze:** all onboard tests pass (121 on Linux). The preparation of flights 1 to 3 ran up to the
  start of PX4. Each made its bound world, and Gazebo's format check accepts all three.
* **Checked after it:** it verifies from its file. Four manipulated copies and the rehearsals' authorization are refused.

**From here, any change to these files needs a new candidate.** Ubuntu's automatic updates count too: the next one is due on
2026-12-26 at about 06:40, so the flights belong before that.

**Host preparation for step 4,** as for P9. The operator closes Docker Desktop, locks the GPU clock
(`nvidia-smi --lock-gpu-clocks=1500,3105` as administrator) and keeps the computer on mains power and awake. Then Linux is
restarted (`wsl --shutdown`), and its clock is checked and recorded. Every flight checks all of this again before it starts.

### 4.7 Step 4, first attempt (2026-12-25): stopped before take-off

**Flight 1, without a ground station, ended while PX4 was starting. Flights 2 to 5 were not started.** Nothing was armed, the
onboard side was never started, and nothing was left running. Every check of the host had passed. The records are in run
`20261225T005850Z-p10m4a-1-no-ground-station-6714fbef`.

* **What happened:** the runner reads PX4's settings back before anything else starts. `NAV_DLL_ACT` was 2 (react to a lost
  ground station) instead of 0, so the runner stopped (`px4_settings_not_applied`). With 2, PX4 refuses to arm without a
  ground station.
* **Cause, a mistake in our runner:** it hands the setting over when PX4 starts. PX4 applies such settings before the
  vehicle's own file, and it skips a value that equals the current one. The firmware's default is 0, so our 0 was skipped, and
  the vehicle's file (`4001_gz_x500`) then made 2 the default. The two settings that differ from the firmware's default were
  applied correctly.
* **Why no earlier step found it:** both rehearsals had a ground station, and the test of flight 1 used a stand-in for PX4
  that always answers with the expected value.
* **A side effect, not a second fault:** the control trace was empty because PX4 ran only for seconds, and the runner reports
  that as an error at the end. The evaluator then named a missing clock file instead of the real reason.
* **Checked in PX4's source:** with 0, arming needs no ground station, and losing it triggers nothing in the flight mode that
  we use.

**The correction** ("一路做到飛完") needed a new candidate, because the runner is one of the frozen files:
* **The setting:** the runner sets `NAV_DLL_ACT` on PX4's console after PX4 has started, for a flight without a ground station
  only, and reads it back as before.
* **The test:** its stand-in now follows PX4's own rules for settings. With the old code it fails with the same message as the
  real flight.
* **The evaluator** names the runner's own reason first.
* **One more ground rehearsal,** `r3-no-ground-station`, passed (run `20261225T012916Z-…-c09d278c`, development candidate
  `ab778b08`). PX4's own log shows the setting change from 2 to 0 and, from 4.2 s on, that PX4 would allow arming, with no
  ground station at any time. It was never armed. Rehearsals 1 and 2 were not repeated: nothing changed for them.
* **All onboard tests pass** (124 on Linux). **The new candidate is
  `dad3af6dd22a2cd3dd9aafbd2114b2236badd8c77c55afd6ff90bf8c8e08660f`** (`state/p10-m4a-candidate-v2.json`): the files, image and
  worlds that were rehearsed. It verifies from its file, and four manipulated copies and both older authorizations are refused.

### 4.8 Step 4 results (2026-12-25): all five flights meet §4.2

Flown once each, in order, between 09:33 and 09:50, with candidate `dad3af6d`. Before each flight the host met every check. The
values below were also computed a second time from the raw records, without the evaluator, and agree.

| | 1 no ground station | 2 crossing obstacle | 3 SIDESTEP | 4 onboard side killed | 5 cable cut |
|---|---|---|---|---|---|
| Ended with | goal, landed | goal, landed | goal, landed | landed by PX4 | landed by PX4 |
| Smallest clearance (at least 0.20 m) | 0.66 m | 1.42 m | 0.79 m | 1.96 m | 1.96 m |
| Greatest height (at most 3.0 m) | 2.03 m | 2.04 m | 2.02 m | 2.10 m | 2.02 m |
| Real-time factor (at least 0.95) | 0.997 | 0.997 | 0.998 | 0.996 | 0.996 |
| Maps per second (at least 8) | 10.0 | 10.0 | 10.0 | 10.0 | 10.0 |
| Map computed, p99 / max (50 / 90 ms) | 8.2 / 11.1 | 11.6 / 14.9 | 15.5 / 20.8 | 9.4 / 12.5 | 8.6 / 9.9 |
| Map delay, max (0.25 s) | 0.048 s | 0.048 s | 0.052 s | 0.052 s | 0.052 s |
| Longest control step (50 ms) | 10.8 ms | 10.1 ms | 20.2 ms | 7.8 ms | 7.0 ms |
| Depth images made / received | 3679 / 3679 | 3824 / 3824 | 4415 / 4415 | 2372 / 2372 | 2391 / 2391 |
| Image to setpoint, p95 | 0.108 s | 0.142 s | 0.123 s | 0.114 s | 0.134 s |
| Memory of the onboard side, max (4 GB) | 305 MB | 293 MB | 311 MB | 269 MB | 280 MB |
| Records | 451 MB | 399 MB | 446 MB | 353 MB | 356 MB |
| Run | `…013504Z…9cc27b99` | `…013827Z…bd9c0249` | `…014156Z…14211144` | `…014544Z…4844dae0` | `…014835Z…ee54c0ea` |

* **Flight 1:** no message from any ground station, and PX4 armed, flew and landed. P10-D8 works in flight.
* **Flight 2:** the vehicle waited for the obstacle (64 decisions in YIELD) and then passed.
* **Flight 3:** 96 decisions in SIDESTEP, for the first time in flight, and 344 in YIELD. *Added on the same day with the report:
  in 25 of the 96 there was no safe action. P9 counts that as a safety event; see §10.2.*
* **Flights 4 and 5, PX4 alone:**

| | 4 killed | 5 cut for 3.0 s |
|---|---|---|
| Last message from the onboard side | at the fault | at the fault |
| PX4 starts to land after | 0.99 s | 1.03 s |
| On the ground and disarmed after | 7.7 s | 7.7 s |
| Horizontal movement from the fault to the ground | 0.29 m | 0.31 m |
| Sent by control once the cable was back | – | nothing |

* **Confirmed:** PX4 lands about 1 s after the last message, without the usual 5 s of hovering (§4.4).
* **Clean end:** nothing was left running, every process ended in order except the one side killed on purpose, and all records
  were copied and verified.

**What this does not show:** each flight was flown once, in simulation, with an onboard side limited to 6 processors and 4 GB
of a PC. It says nothing about the speed or heat of a real board (P10-B).

## 5. Time and storage

Computer times follow from measured runs (a flight takes about 3 minutes, 3.8 with copying; a paced replay about 2.5). My
own time is an estimate from M1 (24 minutes) and M2 (82 minutes, replays included).

| | My work | Computer time | Your part | Kept on disk |
|---|---|---|---|---|
| **M3A** | 2 to 3 h | 5.5 to 6.5 h, of which about 3.5 h with nothing else running | permission for §3.4 | under 50 MB |
| – scenario search | | about 1 h | | |
| – limited processor | | about 1 h, quiet | | |
| – long run | | 2 h, quiet | | |
| – lost data, noise | | about 1 h, partly quiet | | |
| – package, ARM64 | | 0.5 to 1.5 h | | |
| **M4A** | 2 to 3 h | about 1 h | host preparation, about 15 min; three approvals | about 3 GB |
| **M5A** | under 1 h | – | your decision | – |

* **M3A** needs up to 5 GB of temporary space. Detailed records are kept only if a run fails.
* **M4A:** about 0.45 GB per flight with Recorder V2, against 1.3 GB in P9.
* **Available:** 473 GB in WSL and 710 GB on D:.
* **Commits:** one for M3A, one for M4A with its report.

## 6. What each part delivers

| Without hardware (P10-A) | With hardware (P10-B) |
|---|---|
| self-contained onboard package and list of requirements | the package installed on a board |
| the factor by which a processor may be slower | go or no-go for a board |
| memory and delays over two hours | sustained speed under heat |
| reactions to noise and lost data | power, temperature, throttling |
| answer on SIDESTEP and `no_safe_action` | the official ARM64 comparison |
| the runtime flying in simulation as a separate system | the six flights over a real cable, with the fixed address of §4.4 |
| a new evaluator that P10-B can use again | |

## 7. Recommended order

1. **Copy the 16 reference flights to C: first** (24.2 GB; part of the open P9-R5, 72 GB). There is no second copy, and M2,
   M3A and P10-B all depend on them.
2. **The scenario search.** It needs almost no code, answers P9's most important open safety question and decides whether
   M4A has four flights or five.
3. **The rest of M3A,** in the order of §3.1.
4. **M4A,** after M3A's results.
5. **No AI work in P10.** See the [separate assessment](v3_sim_p10_ai_navigation_assessment.md).

## 8. Decisions

| ID | Decision | Status |
|---|---|---|
| P10-D9 | Split P10 into P10-A and P10-B (§1) | **approved 2026-12-19** |
| P10-D10 | Start M3A with §3's rules | **approved 2026-12-19**, done 2026-12-20 (§9) |
| P10-D11 | The ARM64 check in Docker, step 1, about 52 MB of downloads (§3.4) | **open**; recommended |
| P10-D12 | M4A's design and flight list (§4) as the direction; building it waits for M3A | **approved 2026-12-19** as the direction; built, flown and reported by 2026-12-25 (§10) |
| P10-D13 | AI navigation as a separate later milestone | **approved 2026-12-19** |
| P10-D14 | How the 1.2 s without a safe action in flight 3 counts (§10.2) | **decided 2026-12-25** ("接受並記錄"): flight 3 is accepted, the event stays on record |
| P10-D15 | Accept P10-A (§11.6) | **accepted 2026-12-25** ("接受 P10-A"), with the open points of §11.5 on record |
| P9-R5 (open) | Copy evidence to C:, at least the 16 reference flights | **open**; put off by the operator on 2026-12-24 |

The status and milestone tables of the two older documents follow this table.

## 9. M3A results (2026-12-19 and 20)

**M3A meets the criteria of §3.3, with one intended exception:** three files of the package are not the ones tested in M2,
mainly because of the fix below (§9.6). The two-hour run needed three attempts. The first found a fault in the onboard
runtime, the second one in the replay tool. Both are fixed, and the third run passed (§9.3). Nothing here was measured on a
Jetson or on ARM64.

| # | Topic | Result | State |
|---|---|---|---|
| 1 | SIDESTEP, `no_safe_action` | **both occur in permitted scenarios**, always with at least 0.68 m of clearance | done |
| 2 | Small computer, 11 flights | all 11 flights inside every limit | done |
| 2 | Slower processor | **all 11 flights pass at 2.5 times slower**; at 3 times the busiest flight misses | done |
| 3 | Two hours of replay | **all 54 flights inside every limit**, in the third run (§9.3). Memory growth small and explained | done |
| 4 | Lost data | 5 of 5 runs react exactly as specification §10 says | done |
| 4 | Noise | no close call with data-sheet noise, but the lidar then confirms obstacles at about 10 m instead of 15 m | done |
| 5 | Portable package | three flights repeated exactly, without the repository or a network | done |
| 6 | ARM64 | recipe and versions listed; nothing was run | waits for P10-D11 |

### 9.1 Scenario search

Offline, with P9's generator, its closed loop and a simple vehicle model. No PX4.

| | Permitted | Outside the permitted range (D3-turn) | Stress |
|---|---|---|---|
| Scenarios | 2,139 | 360 | 320 |
| Reached the goal | **2,139** | 272 | 316 |
| With SIDESTEP | 65 (3.0 %) | 277 | 115 |
| With `no_safe_action` | 53 (2.5 %) | 277 | 101 |
| Closer than 0.20 m | **0** | 93 | 3 |
| Smallest clearance | 0.68 m | 0.06 m | 0.12 m |

* **§3.5 was wrong about `no_safe_action`.** It also occurs in permitted scenarios. It lasts 0.55 s in the median case and
  7.7 s at most. All 53 reached the goal, none closer than 0.68 m.
* **A SIDESTEP lasts** 1.7 s in the median case and 8.4 s at most. 15 of the 65 scenarios have no `no_safe_action`.
* **Where it occurs:** mostly with a slanted crossing at 0.4 m/s (family D2, 37 of the 65).
* **Best scenario for M4A's flight 3:** `M12190007-D2-20`. The obstacle crosses at 65°; the vehicle moves aside for 4.0 s in
  two moves, never without a safe action, and keeps 0.97 m (offline; in flight it was different, §10.2).
  Second choice: `M12190006-D2-32`, 50°, 2.7 s, 1.04 m.
* **Outside the permitted range** the close cases are obstacles that stop and then turn towards the vehicle. P9 excluded
  that movement for this reason.
* The search runs whole seeds of about 240 scenarios, so it ended at 2,139 and not at exactly 2,000.

### 9.2 Processor and memory

**A limited PC processor is not a Jetson** (§3.2). 6 logical processors and 4 GB for all three processes together.

| Small computer, 11 flights in real time | Limit | Worst flight |
|---|---|---|
| Perception, 99th percentile | 50 ms | 12.6 ms |
| Perception, maximum | 90 ms | 20.8 ms |
| Local maps | at least 8 Hz | 9.92 Hz |
| Map delay, 95th percentile | 0.15 s | 0.052 s |
| Map delay, maximum | 0.25 s | 0.164 s |
| Control step, maximum | 50 ms | 11.0 ms |
| Memory of all processes, peak | reported | 586 MB, most of it file cache |
| Processor time | reported | about 0.6 of one logical processor |

* **The first run missed on flight 1 (D1-1).** The fault was in the replay tool, not in the runtime. After a jump the tool
  sent one PX4 state again with a stamp 35 ms newer than the next recorded one. The runtime saw time go backwards and
  refused, as it must. The other 10 flights passed. The tool is corrected and has a test for it.
* **The second run was stopped from outside during its last flight.** Its 10 finished flights passed, D1-1 included. The
  two-hour run then began with all 11 flights, and all 11 passed.

| Slower processor, flight D5-3 (the busiest) | 1 | 1.5 | 2 | 2.5 | 3, first run | 3, second run | 4 |
|---|---|---|---|---|---|---|---|
| Perception, 99th percentile / maximum (ms) | 13 / 14 | 13 / 20 | 21 / 30 | 27 / 47 | 39 / 79 | **51 / 92** | **79 / 97** |
| Control step, maximum (ms) | 10 | 7 | 11 | 12 | **68** | 20 | 30 |
| Result | passed | passed | passed | passed | **missed** | **missed** | **missed** |

* **At 2.5 times slower all 11 flights pass:** perception at most 30 ms (99th percentile) and 42 ms (maximum), control step
  at most 20 ms, map delay at most 0.15 s.
* **Perception breaks first, at 3 times slower.** It is then just over its limits on D5-3 (51 of 50 ms, 92 of 90 ms); D3-4
  and D5-1 still pass. At 4 times slower it is clearly over.
* **Control is not the weak part.** Its one step of 68 ms in the first run at 3 times did not come back, not even at 4
  times. Perception had its slowest map in the same tenth of a second, so the whole PC probably paused. The runtime noticed
  it and landed by itself, as specified.

### 9.3 Two hours of replay

**The third run passed: 54 of 54 flights in 123 minutes.** Worst flight of each run:

| Two hours, small computer | Limit | First run | Second run | **Third run** |
|---|---|---|---|---|
| Flights passed | all | 54 of 55 | 54 of 55 | **54 of 54** |
| Perception, 99th percentile / maximum (ms) | 50 / 90 | 20.0 / 24.6 | 12.9 / 18.6 | **15.7 / 40.5** |
| Local maps (Hz) | at least 8 | 9.92 | 9.92 | **9.92** |
| Map delay, 95th percentile / maximum (s) | 0.15 / 0.25 | 0.052 / 0.164 | 0.048 / 0.164 | **0.052 / 0.112** |
| Control step, maximum (ms) | 50 | 37.2 | 12.6 | **24.2** |
| Maps / control steps recorded, none lost | 0 lost | 71,791 / 143,850 | 71,700 / 143,809 | **71,618 / 144,064** |

The first two columns show the flights that passed. No run missed a timing limit. The first and the second lost one flight
each, on the ground and before arming. A run ends with the first flight that is over after 120 minutes.

**First run: a fault of the onboard runtime, fixed.** Flight 18 (D1-4) ended 0.15 s after control started, with
`competing_control_publisher` on all three PX4 input topics. There was no second controller.

* **Cause:** when control starts, ROS can report its publishers before it reports their node's name. Until then the name is
  `_NODE_NAME_UNKNOWN_`. The monitor passes that on, and control took its own publisher for somebody else's.
* **Reproduced** with the real processes, the same limits and a monitor that asks every 2 ms. The name usually came at once
  or 2 ms late, but once 0.14 s and once 0.9 s late. That last start ended with the same message. The publishers of the
  flight before were gone within 10 ms, so they are not the cause.
* **It came with M2, not with P9.** P2's and P9's check only counts the publishers; one is allowed. The runtime also compares
  names, which is stricter, and did not expect a missing name.
* **On a vehicle** a start would have failed for no reason, on the ground and before arming. The runtime sends nothing then.
* **The fix** (`control.graph_state`): after the start, a single publisher whose name ROS does not know yet counts as "not
  ready". The mission waits for the name, and its existing time limits apply. A second publisher still stops everything at
  once, with or without a name, and so does a single one with another name. Before the start gate passes nothing changed.
* **Checked:** two new tests, which fail on the old code. With a name forced to come 0.9 s late, the old code failed and the
  fix flew the whole mission. The second and third runs had 109 good starts.

**Second run: a fault of the replay tool, fixed.** Flight 20 (D3-4) ended 2.0 s after control began to send setpoints,
with `clock_epoch_mismatch:vehicle_local_position`.

* **Cause:** the player must not answer a command before it was sent. If the runtime is later than the recorded flight, the
  player goes back 2 s in the record. It then continued with time stamps 0.1 s higher. P2 accepts states up to 0.1 s ahead
  of `/clock`. At some places of the record a PX4 state comes first after that step, and `/clock` up to 3.4 ms later.
  Meanwhile the state is exactly 0.1 s ahead, so the rounding of the numbers decides. Here it was 2649.508 s against
  2649.608 s, which is just above the limit. A control step that falls into these 3 ms ends the flight.
* **The runtime was right to stop.** A recorded stream without such a step is at most 0.02 s ahead. The gap comes
  from `onboard/tools/player.py`, which is never used on a vehicle.
* **Why only now:** it needs an unlucky place, rounding and moment together. M3A's other replays did not meet it. It can
  only end a good flight, never hide a bad one, so the results above and below stand.
* **The fix:** a step of 0.05 s instead of 0.1 s (`MARGIN_S`, one number of the test tool). No limit of the runtime changed.
* **Checked:** a new test, which fails with 0.1 s. The real player code ran with a simulated clock over the 11 recorded
  flights, 275 times with 708 steps back, and the accepted check judged the state after every message. With 0.1 s it
  rejected 114 moments; with 0.05 s none of 13.8 million. No time stamp went backwards. The third run stepped back 43 times
  without a fault.

**Memory.** Third run, sampled every 5 s. Private memory of each process, median per quarter of an hour; the trend is for all
three runs:

| | First | After one hour | Last | Trend |
|---|---|---|---|---|
| Perception | 75 MB | 88 MB | 99 MB | **+9 to 11 MB per hour** |
| Control (starts again for each flight) | 51 MB | 51 MB | 51 MB | level |
| Monitor | 48 MB | 48 MB | 48 MB | level |

* **Perception's growth is explained.** It keeps six times per map until it ends, to compute the percentiles in its result:
  two of its own and four in Evidence Recorder V2. That is 240 bytes per map or 8.4 MB per hour. The rest differs from run
  to run. A measurement line by line found no other data that grows, so the rest is probably memory that Python keeps for
  later use; this was not proven. The earlier runs of 24 minutes were too short to show any of it.
* **It does not need a fix.** A flight lasts at most 7 minutes, which costs little more than 1 MB. Evidence Recorder V2 is an
  accepted file.
* All processes together peaked at 540 MB, most of it file cache, which the system frees when it needs memory.

### 9.4 Lost data

| Loss | Reaction | |
|---|---|---|
| 10 % of all frames, and gaps of 0.15 and 0.2 s | the flight goes on and ends normally | as specified |
| gaps of 0.5, 2 and 5 s | no new movement until the data are back, then onward to the goal | as specified |
| depth missing for 15 s | stops, LAND after 10.05 s | as specified |
| lidar missing for 15 s | stops, LAND after 10.05 s | as specified |
| PX4's state missing for 0.3 s | gives up and sends nothing more; PX4 then reacts by itself | as specified |

No decision moved the vehicle while its data were too old.

### 9.5 Sensor noise

Sizes from the data sheets: Hokuyo UTM-30LX-EW (repeat accuracy 10 mm up to 10 m, 30 mm beyond) and Luxonis' depth cameras
(2 % below 3 m, 4 % to 6 m, 6 % to 8 m).

| | Recorded flights: P9's tracking limits met | Closed loop, 60 scenarios of every family: goal / closer than 0.20 m | Closed loop, the 65 SIDESTEP scenarios: goal / closer than 0.20 m |
|---|---|---|---|
| no noise | 13 of 13 obstacles | 60 / 0 | 65 / 0 |
| camera noise only | 13 of 13 | 60 / 0 | not run |
| **camera and lidar, data sheet** | **9 of 13** | 60 / 0 | 65 / 0 |
| lidar 3 mm at every distance | 13 of 13 | 60 / 0 | not run |
| lidar 5 mm at every distance | 13 of 13 | 60 / 0 | 65 / 0 |
| lidar 15 mm at every distance | 9 of 13 | 60 / 0 | 65 / 0 |
| lidar 20 mm at every distance | 5 of 13 | **55 / 6** | **56 / 9** |

* **What the 4 missed of 13 mean.** These obstacles are confirmed 3 to 11 s late, because the lidar is too rough beyond
  10 m: P9 only accepts an obstacle whose points fit a circle within 15 mm. Within 10 m every obstacle is confirmed at once.
  Position (at most 0.11 m) and speed (at most 0.10 m/s) stay inside the limits.
* **What it costs in flight:** nothing measurable offline. With data-sheet noise all 125 scenarios reach the goal, none
  closer than 0.68 m, which is also the smallest clearance without noise.
* **The reserve is small.** With 20 mm some obstacles are never recognised; 14 of 125 scenarios end early, and the vehicle
  comes as close as 0.09 m. A real lidar should be measured before it is chosen. Changing the 15 mm would change P9 and
  needs its own decision.
* **Evasion depends on details.** With data-sheet noise only 45 of the 65 scenarios still need a SIDESTEP; the others solve
  the same conflict by waiting. The two candidates for M4A (§9.1) keep theirs in every noise case.

### 9.6 Portable package

* **60 files, 620 KB.** Compared with the version tested in M2, `control.py` has the fix of §9.3, `replay.py` has one new
  optional argument, and `start.py` is new. All other files are identical.
* **Three flights repeated exactly**, also after the fix (D1-1, D3-4, S-2: 3,966 maps, 3,185 decisions) in an environment with no repository, no
  home directory, no network, and only the listed packages: 44 for the numbers, 275 with ROS.
* **Outside the Ubuntu and ROS packages** it needs only `px4_msgs`, built from source.
* NumPy uses Ubuntu's plain BLAS 3.12.0. Another BLAS could change the last digits.
* **ARM64:** `onboard/arm64/Dockerfile` is ready and was not run.

### 9.7 The open P9 observations

| Observation | Result |
|---|---|
| SIDESTEP never flown | a scenario for M4A exists (§9.1) |
| `no_safe_action` never flown | understood offline; also possible in permitted scenarios |
| Switching from waiting to moving | at most 28 times in a permitted scenario, 4 in the median case; data-sheet noise changes the total by less than 10 % |
| 0.1 m/s read as standing still | up to 4.2 s in D3-1; noise does not change it |
| Phantom cells | up to 26 s; noise does not change it |

**Tests:** all onboard tests pass. Nothing under `simulation/` changed. The small records of the missed runs (17 MB)
and all results are in `~/uav_autonomy/p10_m3a/`.

## 10. M4A report (2026-12-25)

**Conclusion.** The onboard runtime flies the simulated vehicle from its own sealed environment, over a network link, inside
every timing limit. All five flights meet the criteria written in §4.2. **In flight 3 the runtime had no safe action for 1.2 s. P9
counts that as a safety event. The operator accepted the flight with this event on record (§10.2, P10-D14).** Nothing here
was measured on a Jetson or on ARM64.

### 10.1 What M4A was to show

| Question (§4.1, §4.2) | Answer | Where |
|---|---|---|
| Does the runtime work as a separate system, across a network link? | **yes**: no image lost in five flights, every limit met | §4.8 |
| Is it independent of Gazebo? | **yes**: no Gazebo topic or library in any of its processes; it runs from the portable package (60 files) | §4.8 |
| Does it need a ground station? | **no** (flight 1) | §4.8 |
| Does PX4 bring the vehicle down alone? | **yes**, twice: landing about 1 s after the last message, on the ground after 7.7 s, 0.3 m of movement | §4.8 |
| Does it stay silent after a cut link comes back? | **yes** (flight 5) | §4.8 |
| SIDESTEP in flight | **yes**, goal reached with 0.79 m of clearance, **but with the event of §10.2** | §10.2 |

### 10.2 Flight 3: 1.2 s without a safe action (accepted, on record)

**Found while this report was written.** The evaluator had counted the 25 decisions without judging them. §4.8 and the message
to you after the flights left them out; they should not have.

**What happened.** The obstacle started to move at 82.7 s, and the vehicle moved aside, as planned. From 85.70 to 86.90 s no way
was safe for the whole time that P9 looks ahead, neither moving nor waiting. The runtime then did what P9 prescribes: it
recorded `no_safe_action` and took the least bad way. After that a safe way existed again.

| | Value |
|---|---|
| Decisions without a safe action | 25 of 1,334, in one stretch of 1.2 s |
| Real clearance during that time | 6.10 m, falling to 5.80 m |
| Predicted shortfall of the chosen way | 0.002 to 0.61 m, always 18 s ahead |
| Predicted shortfall of waiting instead | 0.51 to 1.15 m |
| Smallest real clearance of the flight | 0.79 m, about 18 s later, while the vehicle waited |
| The same scenario offline (§9.1) | no such decision, 0.97 m; one such decision with lidar noise of 15 or 20 mm |

**Why it matters:**
* **P9's rule is stricter than §4.2.** In P9 every `no_safe_action` is a safety event: the flight counts as "not verified as
  safe", and the sequence stops (contract FC-6 and H6). The specification keeps P9's safety criteria for the flights with a
  board (§13).
* **§4.2 does not repeat that rule, and the evaluator does not check it.** So flights 4 and 5 followed without a question to you.
  Whether §4.2 was meant to include it was the operator's question to answer (below).
* **The scenario was chosen because this did not happen offline.** §9.1 names 15 scenarios with a SIDESTEP and without such a
  decision. The offline vehicle model is simple. What exactly made the difference in flight was not examined.

**What speaks for the flight:** the reaction was the prescribed one, an independent check confirms every decision (§10.3), the
obstacle was about 6 m away, and the smallest real clearance was almost four times the limit.

**P10-D14, decided on 2026-12-25 ("接受並記錄"): (a).** The two choices were:
* **(a) Accept flight 3 with this event on record.** M4A was to show the runtime as a separate system, and it
  behaved exactly as P9 prescribes. P9 as a navigation method is not judged again here.
* **(b) Apply P9's rule.** Flight 3 would then not have passed, and SIDESTEP would have stayed an open item before hardware.

**The decision covers this one flight.** P9's rule is unchanged. For P10-B it must be settled before the SIDESTEP flight, because
the specification applies P9's criteria there.

### 10.3 Independent check of every decision

P9's own checker (H10) works out every decision a second time, without the navigation code. M4A's evaluator does not include it,
although the specification expected that this check could be reused. It was run for this report, unchanged.

| Flight | Decisions | Confirmed | Broken safety rules |
|---|---|---|---|
| 1 | 844 | 844 | none |
| 2 | 944 | 944 | none |
| 3 | 1,334 | 1,334 | none; the 25 of §10.2 were recorded as P9 demands |
| 4 | 220 | 220 | none |
| 5 | 249 | 248 and 1 stop | none |

In flights 4 and 5 the checker also reports that the number of decisions differs from the number of position targets. Both have a
known cause and come from the fault itself:
* **Flight 4:** the killed process lost the last 0.45 s of its event record, which was still in memory. PX4's log shows messages up
  to 0.05 s before the kill.
* **Flight 5:** the simulation clock arrives over the cable, so it stood still at 85.44 s. The planner decided 20 times in that
  moment, and one position target was sent.

### 10.4 Compared with P9's accepted flights of the same scenarios

| | Clearance: P9 / M4A | Start to goal: P9 / M4A | Waiting decisions: P9 / M4A |
|---|---|---|---|
| Static, S-2 (flight 1) | 0.57 / 0.66 m | 42.0 / 38.7 s | 57 (HOLD) / 0 |
| Crossing obstacle, D1-1 (flight 2) | 1.41 / 1.42 m | 44.1 / 43.7 s | 68 / 64 (YIELD) |

One flight each, so small differences mean nothing. There is no sign that the separation makes navigation worse.

### 10.5 Faults found on the way

| Fault | Found in | State |
|---|---|---|
| 8 % of the depth images lost with the default network buffer | probes before step 1 | fixed: 4 MB in the new DDS profile |
| Old position targets delivered after a cut | step 1 | fixed: fixed hardware address |
| Candidate not verifiable from its file | step 2, before the start | fixed, tested |
| Ground station had to be killed at the end | step 2 | fixed: the cable goes first |
| PX4's own position targets taken for the runtime's | step 2 | fixed |
| PX4 setting for flights without a ground station not applied | step 4, before take-off | fixed, rehearsed again |
| Evaluator checks neither P9's rule on `no_safe_action` nor H10 | this report | **open**: the evaluator belongs to the frozen candidate; to be added before P10-B |

All were in M4A's own code or settings. The accepted P9 code was not changed.

### 10.6 What P10-B takes over

* **The board's network settings:** buffers of 4 MB and a fixed hardware address for PX4's side (`onboard/README.md`).
* **The evaluator,** with the two missing checks added. The delay from image to position target was easy to measure here because
  both sides share one clock. A board has its own.
* **The end of the records.** If the onboard computer dies, its records can end about 2 s early. PX4's log covers that time.
* **Two confirmed facts about PX4:** it lands about 1 s after the last message without hovering first, and `NAV_DLL_ACT` 0 is
  enough to fly the simulated vehicle without a ground station.

### 10.7 Limits

* Each flight was flown once, in simulation, without added sensor noise.
* The onboard side had 6 processors and 4 GB of a PC. That is not a Jetson.
* A virtual cable is not a real one. It has no driver, no load from others and no loose contact.
* The creeping obstacle D3-1, heat and sustained load are left to P10-B (§4.2).

### 10.8 Records

Everything is in `~/uav_autonomy/`: the five flights and the ground runs 2.1 GB, the images and offline trials 1.2 GB. The runs
were only read for this report. There is no second copy.

| Record | SHA-256, first 16 digits |
|---|---|
| `state/p10-m4a-candidate-v2.json` (the candidate `dad3af6d`) | `625630ad854eef68` |
| `state/p10-m4a-policy-A-approval-v2.json` | `84efd8576de8898c` |
| `state/p10-m4a-authorization-v2.json` | `2598e28e13df1d49` |
| `state/p10-m4a-dad3af6dd22a-2598e28e13df-1798163433579015731.json` (the sequence) | `67f4dbbb2d7fc579` |

| Flight | `summary.json` | `m4a-evaluation.json` | Check of §10.3 (`p10_m4a/decision-check/`) |
|---|---|---|---|
| 1 | `15a61c4e6245d35f` | `13b8e6bc0235f233` | `1faf07edc319c2ca` |
| 2 | `ee738537f5a86365` | `e70a17c417dee2df` | `4492c77cdd1c3adf` |
| 3 | `346ba1632da39f34` | `840eacc1873dec47` | `d042572928a44941` |
| 4 | `a04f3531df30f7e2` | `6e63505ab38372e3` | `0dbbfcec569555c6` |
| 5 | `bc277667bcf72a46` | `7382f4f6eccbdcc3` | `9cf83158b5a75c9e` |

## 11. P10-A report (M5A, 2026-12-25)

**Conclusion.** The onboard software is ready to be put on a board. It is a portable package, it gives the same results as P9 in
every recorded P9 flight that can be repeated, and it has flown the simulated vehicle as a separate system. **This does not say that it works on a
board:** nothing has run on ARM64, not even in emulation. **The operator accepted P10-A on 2026-12-25 with the open
points of §11.5 on record (P10-D15, §11.6).**

### 11.1 What was asked, and what came out

| Topic | Result | State | Where |
|---|---|---|---|
| Same behaviour as P9 | every decision identical in all 42 recorded flights that can be repeated | met | §11.2 |
| Limited processor and memory | 6 processors and 4 GB: every limit kept. 2.5 times slower passes, 3 times slower misses | met | §9.2 |
| Two hours without a pause | 54 of 54 flights inside every limit; memory growth small and explained | met, third run | §9.3 |
| Lost data | 5 of 5 cases as specified | met | §9.4 |
| Sensor noise | no close call with data-sheet noise; little reserve with a rougher lidar | reported | §9.5 |
| SIDESTEP, `no_safe_action` | both understood offline and seen once in flight | met; event on record (P10-D14) | §9.1, §10.2 |
| Portable package | 60 files; repeats flights without the repository or a network | met | §9.6 |
| **ARM64 compatibility** | packages and versions listed, recipe written, **nothing run** | **partly** (P10-D11) | §9.6 |
| Flying as a separate system | five flights, all inside §4.2: no ground station, kill and cable cut included | met | §4.8, §10 |
| Independent evaluation | new evaluator; two checks are missing and were done by hand | met, with a gap | §10.3, §10.5 |
| AI navigation | assessed; nothing integrated or trained | done | [assessment](v3_sim_p10_ai_navigation_assessment.md) |
| Real-vehicle mode | still refused; a test covers it | kept | `onboard/README.md` |

No limit was changed. Nothing under `simulation/` was changed. No hardware was bought.

### 11.2 New check: the final software against every recorded P9 flight

**Why it was repeated.** M2 showed the exact match with its own version. `control.py` changed after that, in M3A and M4A, and the
final version had repeated only one flight. So the replay was run again, offline, with the committed version that also flew
(`4c4c8b4`), and this time over all 43 recorded V4 flights.

| | Flights | Maps | Decisions | Position targets |
|---|---|---|---|---|
| Repeated exactly | **42 of 42** | 54,776 | 42,597 | 99,060 |
| – of these, P9's 32 accepted flights | **32 of 32** | 41,713 | 32,381 | 75,407 |

* **One of the 43 cannot be repeated:** D2-5 of P9's first candidate. It was aborted during the climb, before any decision, and its
  lidar record starts too late.
* **In 4 flights the replay tool first reported differences** (D3-4 of a stopped candidate, and D2-3, D1-8 and D4-3). The cause is
  the tool, not the runtime. At the start of a flight some maps are unusable because PX4's state has not arrived yet. The tool
  guesses that moment, and guessed wrong. With the recorded answer all 4 are identical. Their decisions, computed from the
  recorded maps, were identical from the start.
* The tool belongs to the frozen candidate and was not changed. The corrected version and all results are in
  `~/uav_autonomy/p10_m5a/` (`SHA256SUMS`: `63ee33a0fc18ab73…`).

### 11.3 Correction: two of the eleven reference flights

The 11 reference flights of M2 and M3A should all be accepted P9 flights ([retention document](v3_sim_p9_closure_and_retention.md)
§2.1). 9 of them are. For D3-1 and D5-1 the runs of the stopped candidate `ce8c9124` were taken by mistake
(`…6a607454`, `…43fd8cb2`), not the accepted ones (`…c83b8568`, `…39350eb3`).

* **The results stand.** Both flights were complete and are repeated exactly. The check of §11.2 now covers the accepted ones too.
* **For P10-B** the accepted runs are the reference. The two other runs are on the retention document's list for a possible
  cleanup. If they are removed, M2's and M3A's exact numbers can no longer be repeated.

### 11.4 What P10-A does not show

* **Anything about a board:** speed, heat, power, a real cable, the last digits on ARM64. A limited PC is not a Jetson.
* **How often something works.** Each of the five flights was flown once.
* **Real sensors.** Noise was studied offline only.
* **The long runs with the final version.** The runs with a limited processor, two hours, lost data and noise used the version of
  2026-12-20. M4A then added the ground rehearsal, a start record of each process and the network profile. The five flights show the
  timing of the final version; all tests pass with it (124 on Linux, 107 on Windows).

### 11.5 Open points

| Point | Needed for | Yours to decide |
|---|---|---|
| Which board (P10-D1) | P10-B | yes, when there is one |
| ARM64 check in emulation, 52 MB of downloads (P10-D11) | nothing in P10-A; an early warning before a board is chosen | yes |
| How P9's rule on `no_safe_action` applies to the SIDESTEP flight with a board | P10-B | yes |
| Evaluator: add P9's two checks. Replay tool: use the recorded state for unusable maps | P10-B | no; both need a new candidate |
| Measure the noise of a real lidar before choosing it (§9.5) | P10-B, real sensors | no |
| P9-R1 to R5, retention and copies of the evidence | – | yes |

### 11.6 P10-D15: P10-A is accepted

Decided on 2026-12-25 ("接受 P10-A"): **(a)**. The choices were:
* **(a) Accept, with the open points on record.** Most of them need a board, or are needed only when there is one.
  The ARM64 check can be done now, but by the approved rules it only informs (§3.3).
* **(b) ARM64 check first, then decide.** It would show whether the packages install and whether the numbers are the same.
* **(c) Do not accept.**

**P10 now waits for a board.** P10-B and each of its steps need their own authorization. The next work that needs no board is
the separate milestone from the AI assessment: recovery from dead ends, first without AI. It needs its own proposal and your word.
