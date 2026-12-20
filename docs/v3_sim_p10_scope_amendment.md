# v3-SIM P10 scope amendment: progress without an onboard computer

**Status: APPROVED 2026-12-19** by the operator's "核准，開始 M3A": P10-D9, D10, D12 and D13 (§8). **M3A is
done** (2026-12-20); its results are in §9. The ARM64 check (P10-D11) and everything in M4A still need their own
authorization. The [proposal](v3_sim_p10_architecture_proposal.md) and
the [runtime specification](v3_sim_p10_runtime_spec.md) apply in all other points.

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
| **P10-A: software deployment readiness** | | |
| M0, M1, M2 | audit, specification, onboard package | **done**, unchanged |
| **M3A** | validation without hardware, offline (§3) | **done** (2026-12-20), §9 |
| **M4A** | the onboard runtime in its own sealed environment, with PX4 and Gazebo next to it; at most 5 flights (§4) | design approved; not started |
| M5A | one report; you accept or reject P10-A | approved, not started |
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
| the runtime flying in simulation as a separate system | the six flights over a real cable |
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
| P10-D12 | M4A's design and flight list (§4) as the direction; building it waits for M3A | **approved 2026-12-19** as the direction; building and flying need their own words |
| P10-D13 | AI navigation as a separate later milestone | **approved 2026-12-19** |
| P9-R5 (open) | Copy evidence to C:, at least the 16 reference flights | **open**; recommended before M4A |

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
  two moves, never without a safe action, and keeps 0.97 m. Second choice: `M12190006-D2-32`, 50°, 2.7 s, 1.04 m.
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
