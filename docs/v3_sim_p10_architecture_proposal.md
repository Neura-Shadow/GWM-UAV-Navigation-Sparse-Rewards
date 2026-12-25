# v3-SIM P10 proposal: onboard inference and edge deployment

**Status: SCOPE AND MILESTONES APPROVED by the operator on 2026-12-19 ("核准，開始 M1"): P10-D2 to P10-D5 (§7).**
**M1 and M2 are done** (2026-12-19). The [runtime specification](v3_sim_p10_runtime_spec.md) holds the rules and M2's
results (its §17). Nothing was flown. Every later milestone needs its own authorization.

**Split on 2026-12-19, because no board exists** ([scope amendment](v3_sim_p10_scope_amendment.md)): P10-A shows on the
workstation that the software is ready to be deployed (M3A, done 2026-12-20; M4A, flown 2026-12-25; M5A).
**P10-A was accepted on 2026-12-25** (amendment §11). P10-B is this document's M3 to M5 on a real board. It is
deferred, and P10-D1, the board, stays open.

This document rests on a read-only audit of the accepted P5, P8 and P9 code and runs, and on public documentation for the
boards (sources at the end).

**Corrected while M1 was written (2026-12-19):**
* **The perception limit.** The first version compared perception with its 100 ms period. The accepted limit is stricter:
  99th percentile 50 ms, maximum 90 ms (P4 contract §6.1, inherited by P9). §2, §3 and the conclusions now use it.
* **The ground station.** The navigation code does not need one, but PX4 does as the simulated airframe is configured (§1).
* **PX4's return altitude** (§1.1).

**Corrected in M2 (2026-12-19):** the navigation code needs Python 3.9 or newer, so the original Nano's own Python 3.6
cannot run it (§3). The first version only checked that the files can be read by 3.6.

**Conclusions:**
* **P9 uses no AI model.** It is deterministic CPU code. P10's main work is therefore a portable runtime, not model
  conversion.
* **Nothing in the navigation runtime needs a GPU.** The GPU is used only to render the simulation.
* **The original Jetson Nano cannot run P9 as it is,** by estimate: it would need about 12 processor cores and has 4. A
  Jetson Orin Nano would also miss the accepted perception limit by about a factor of two, unless perception is made
  faster without changing its results. Neither board has been measured.
* **The first milestones need no flights and no new hardware.** A replay of retained flights on the board decides whether
  it is suitable.

## 1. What runs today

| Question | Answer |
|---|---|
| Which AI models run? | **None in P9.** The only learned model used in any accepted runtime is P5's candidate ranker (P5, P7, P7-E and P8's P5 variant). |
| What is that model? | A small network (46-64-64-1, 7,233 parameters) that scores 26 candidate moves. It runs in NumPy on the CPU in 0.2–0.4 ms. |
| Does P9 use the P5 policy? | **No.** P9 imports nothing from `gwm_policy_control`. |
| Does P9 include P8's recovery? | **No.** P9 imports nothing from `gwm_navigation_recovery`. P9 waits, sidesteps or holds, and aborts after its time limits. It has no way out of a dead end. |
| What about the world models in `src/`? | Earlier prototypes. No accepted v3-SIM runtime calls them, and PyTorch is not used in any of these packages. |
| What is deterministic? | All of P9: grid fusion, tracker, predictions, planner, supervisor and control sequence. The offline check reproduced 32,381 of 32,381 decisions. |
| What needs a GPU? | Only Gazebo's camera and lidar rendering. |
| Does it work without a ground station? | **The navigation code yes, the simulated vehicle no.** No navigation node reads from QGroundControl. But the simulated airframe sets `NAV_DLL_ACT` 2: PX4 then refuses to arm without a ground station, and returns home about 15 s after losing it. Every flight had one running. This is a PX4 setting, and M1 §8 handles it. |

### 1.1 Who does what

| Where | Responsibilities |
|---|---|
| **PX4 (flight controller)** | state estimation, attitude and position control, arming, failsafes, landing detection, disarming |
| **Onboard computer** | depth adapter, lidar and depth fusion, tracking, planning and supervision, position targets, the mode, arm and land commands, flight records |
| **Simulation only** | Gazebo, sensor and clock bridges, truth observers, the runner, evaluators, QGroundControl |

If the onboard computer stops sending targets, PX4's failsafe takes over after 1 s. In the simulated setup it climbs to at
least 4 m, above P9's 3 m ceiling, and flies straight home without avoidance. The one P9 flight in which it happened
climbed to 7.8 m. M1 proposes a better reaction (its §8).

### 1.2 What can move to an onboard computer

| Part | Lines | Portable? |
|---|---|---|
| P9 core: perception, fusion, tracker, safety, planner, supervisor, mission | about 1,360 | **Yes.** Python and NumPy, no ROS or Gazebo import. |
| P4 planner and gate, P2 mission logic (used by P9) | part of 3,161 | **Yes**, the parts without ROS |
| The two P9 ROS nodes | 640 | **Needs a new version.** They require the simulation's clock, gates and configuration. |
| P2 controller configuration | one file | **Not reusable for a real vehicle.** The frozen loader accepts only simulated vehicle 71 and its topic names. |
| Depth adapter | 1,090 | **Partly.** It expects noise-free 32-bit depth in metres and simulation time stamps. |

So P10 needs a **new package around the accepted cores**. No frozen file has to change.

### 1.3 Simulation-only assumptions to replace

* **Time:** every node uses Gazebo's clock. A real vehicle needs the camera, lidar and PX4 times aligned.
* **Sensors:** simulated depth has no noise or gaps, and the lidar's noise is 1 mm. Real stereo cameras typically deliver
  16-bit millimetres with holes.
* **Heading:** the simulator's fix (F2b) does not exist on hardware. See the
  [infrastructure report](v3_sim_infrastructure_integration_repair.md), §2.
* **Evidence:** records are written inside the 20 Hz control step. Slow storage already caused aborts in simulation
  (same report, §6).

## 2. Measured performance, simulation and navigation apart

Measured in the 32 accepted flights on the workstation (i7-13700HX, WSL2). CPU is in processor cores, as the median over
flights.

| Navigation runtime (would fly) | CPU | Peak memory |
|---|---|---|
| Depth adapter, including compressed recording of every frame | 0.62 | 174 MB |
| P9 perception | 0.45 | 180 MB |
| Controller, including its records | 0.41 | 218 MB |
| PX4 link (DDS agent) | 0.03 | 27 MB |
| **Total** | **1.51** | **about 600 MB** |

| Simulation infrastructure (would not fly) | CPU | Peak memory |
|---|---|---|
| Gazebo | 1.09 | 707 MB |
| PX4 in simulation | 0.28 | 187 MB |
| QGroundControl | 0.11 | 313 MB |
| Bridges, probes and recorders | 0.37 | not totalled |

| Latency | Median | 99th percentile | Maximum | Accepted limit |
|---|---|---|---|---|
| Perception step (10 Hz) | 20.4 ms | 29.0 ms (median flight), 39.1 ms (worst flight) | 83.2 ms | p99 50 ms, maximum 90 ms |
| Decision step (20 Hz) | 5.4 ms | 8.8 ms | 20.1 ms | 50 ms for the whole control step |

The depth stream is 640 × 480 at 30 Hz, about 37 MB/s.

**These figures hold for this workstation.** Passing P9 here does not show that a small board can do the same.

## 3. Feasibility on Jetson-class boards

The repository does not say which Jetson Nano is meant. The two boards with that name are very different.

| | Original Jetson Nano (4 cores) | Jetson Orin Nano (6 cores) |
|---|---|---|
| Software | JetPack 4.6.x is the last version and has reached end of life: Ubuntu 18.04, CUDA 10.2, TensorRT 8.2 | JetPack 7.2: Ubuntu 24.04, CUDA 13 |
| ROS 2 Jazzy | not native; only in a container, unverified | Ubuntu 24.04 on ARM64 is a first-tier platform |
| Assumed slowdown per core | about 7.5–8× | about 3.3–3.5× |
| Perception, median / p99 (limit: p99 50 ms) | **about 160 / 225 ms** | **about 70 / 100 ms** |
| Decision, median / p99 (limit 50 ms) | **about 42 / 69 ms** | about 19 / 30 ms |
| Processor need with today's recording | **about 12 of 4 cores** | about 5 of 6 cores |
| Judgement | **not feasible unmodified** | **not unmodified**: perception has to become about twice as fast. Needs a measurement |

**How reliable this is.** The slowdowns come from public single-core benchmark scores, some of them for similar
processors. They show an order of magnitude and can be wrong by a wide margin. They are a reason to measure, not a result.

**The other aspects:**

| Aspect | Finding |
|---|---|
| Model conversion, ONNX | The P5 ranker would convert easily. It gains nothing: the model takes under 0.4 ms of a step that takes milliseconds. |
| TensorRT, GPU | **Slower for this model.** P5's benchmark found a 99th percentile of 13.0 ms on the GPU against 2.3 ms on the CPU, and scores that were not bit-identical. Useful only for a future perception network. |
| ARM64 | The cores need only Python and NumPy, so they should run. Not tested. Results may differ in the last digits from x86, so P10 needs a stated comparison rule. |
| Python version | **3.9 or newer is needed** (found in M2: `math.dist` and joining dictionaries with `|`). The original Nano's own Python 3.6 cannot run the code; it would need a newer Python or a container even for a replay without ROS. |
| ROS 2 dependencies | `rclpy`, standard messages, PX4's messages matching v1.17, and the DDS agent. Rosbag is used for records only. |
| Memory | About 600 MB. Not a limit on either board. |
| Throughput | Perception at 10 Hz and decisions at 20 Hz are the fixed targets. |
| Power and heat | **No data.** The Orin Nano runs in modes between 7 and 25 W. Speed under sustained heat must be measured on the board. |

**Where the time can be saved, without changing behaviour:** move recording out of the control and depth processes, stop
compressing every 30 Hz frame in flight, and use array operations in the hot parts of perception. How much this saves is
unknown until M3 measures it.

## 4. Open P9 issues

None of these blocks P10's offline milestones (M1 to M3), and none of them changes the accepted P9. **Since M4A (2026-12-25)** the first
two have occurred in one simulated flight ([amendment §10.2](v3_sim_p10_scope_amendment.md)); the operator accepted it with
the event on record (P10-D14).

| Issue | Engineering impact | Covered offline? | Blocks P10? | Minimum further validation |
|---|---|---|---|---|
| **SIDESTEP never flown** | The evasive move is unproven in flight, including PX4's response to it | Logic: yes, unit tests. Closed loop: short uses in one development study, none in the final V1 record | Not M1–M3. Before hardware: yes | One directed simulated flight, in M4 |
| **`no_safe_action` never flown** | The last-resort reaction is unproven in flight | Logic: yes, unit tests and the A2 study. Final V1 record: none | Not M1–M3. Before hardware: yes | Offline scenarios in M3. A flight only if it can be provoked inside the declared envelope |
| **YIELD/NORMAL switching** (up to 11 returns, D1-3) | Stop-and-go motion. No unsafe effect was seen. A slower computer could make it worse | Visible in replay; no limit exists | No | Count it in the M3 replay on each board. A fix would change P9's behaviour and needs its own decision |
| **Velocity at low speed** (0.1 m/s read as 0 for about 4 s) | Prediction starts late for creeping obstacles. The safety margin still grows with time | Partly: unit tests for parked and stopped obstacles; seen in flights D3-1 and D3-2 | No | Replay with realistic sensor noise in M3, because the threshold sits close to the noise |
| **Phantom cells** (up to 25.6 s) | Free space stays blocked, which costs time and is not unsafe. At most 26.5 s follows from the grid settings | Partly: the clearing logic is tested, the trails are not | No | Measure it in the noise replay of M3 |
| **Gazebo's forced shutdown** | None in flight; it can mark a run as an integrity event | Not applicable | No | None. It does not exist onboard |
| **Controlled host conditions** | The simulation result holds for a prepared host. One part carries over: records are written in the control step | The stall was analysed, not tested by injection | **M1 must specify the separation** | An injected one-second storage stall in M2, offline: the control step must not notice |

## 5. Recommended scope

1. **Deploy the accepted P9 stack first,** unchanged in behaviour, in a new onboard package.
2. **Use the P5 ranker only as a conversion test** (NumPy against ONNX, offline). Letting it steer P9 would be a new
   behaviour, trained on other maps, with a new contract and new flights.
3. **Leave P8's recovery out of P10.** It wraps the static P4 and P5 stacks. Combining it with moving obstacles is a design
   task of its own.
4. **Do not buy hardware now.** Measure on the board that exists.

## 6. Milestones

One meaningful commit per milestone. Documents are updated in place, not multiplied.

| Milestone | Content | Done when | Flights | Board needed |
|---|---|---|---|---|
| **M0** Audit | This document | **Done** (2026-12-19) | 0 | no |
| **M1** Runtime and interface specification | Topics, rates, time base, units, frames, sensor formats, configuration without simulation constants, reaction to loss of the onboard computer, separation of records from control, and the limits. Limits come from existing contracts (0.25 s data age, 0.2 s state gap, 20 Hz decisions). | **Done** (2026-12-19): the specification is approved | 0 | no |
| **M2** Onboard package and model interface | A new package that imports the accepted cores unchanged, with an asynchronous recorder (Recorder V2) and a replay input. ONNX comparison for the P5 ranker. Storage stall test. | On the workstation, the package repeats the recorded decisions of the 11 V4 reference flights exactly from their recorded inputs. M1 states the comparison rule for perception and for ARM64. **Done** (2026-12-19), M1 §17 | 0 | no |
| **M3** Replay and profiling (P10-B, deferred) | The 16 reference flights replayed, plus versions with realistic sensor noise and offline scenarios for `no_safe_action`. Latency, CPU, memory, then power and temperature on the board. | **Go or no-go for the board**, against M1's limits | 0 | for the board part |
| **M4** Edge integration (P10-B, deferred) | The board runs navigation while PX4 and Gazebo stay on the workstation, linked by cable | All flights of a small fixed list pass | **at most 6** | yes |
| **M5** Acceptance and release (P10-B, deferred) | One report, one release note, one tag | The operator accepts | 0 | no |

**The M4 list** (details in M1 §13, not started automatically): one static, one crossing, one creeping obstacle, one
directed SIDESTEP, one without a ground station, and one in which the onboard computer stops.

**If M3 says no:** the choices are optimising perception in compiled code, a smaller recording load, or another board. M3's
numbers would make that choice; nothing needs to be assumed now.

**Cost.** M1 to M3 need no simulator. Six flights would add about 7 GB with today's depth recorder, and less with
Recorder V2.

**Later phases, for planning only:** P11, cooperation of several vehicles. P12, hardware-in-the-loop and hardware
integration. Neither is designed here.

## 7. Decisions

| ID | Decision | Status |
|---|---|---|
| P10-D1 | Which board is the "existing Jetson Nano": the original Nano or the Orin Nano? | **open**; needed before M3 (M1 §14) |
| P10-D2 | Scope: deploy P9 unchanged, with the P5 ranker only as an offline conversion test | **approved 2026-12-19** |
| P10-D3 | Leave P8's recovery out of P10 | **approved 2026-12-19** |
| P10-D4 | The milestones of §6, with M3 as go or no-go and at most 6 flights, all in M4 | **approved 2026-12-19** |
| P10-D5 | Start M1: the specification only, no code | **approved 2026-12-19** |
| P10-D6 to D8 | The specification, and PX4's two failsafe settings for M4 (M1 §15) | **approved 2026-12-19** ("核准，開始 M2") |
| P10-D9 to D15 | The split into P10-A and P10-B, M3A, M4A's design, AI as a later milestone; D14 (flight 3 of M4A accepted, event on record); P10-A accepted (D15); D11 (ARM64 check) is open | [amendment §8](v3_sim_p10_scope_amendment.md) |

## Sources for the board data (read 2026-12)

* NVIDIA: [end of life of JetPack 4](https://forums.developer.nvidia.com/t/announcing-end-of-life-for-nvidia-jetpack-4-with-the-release-of-jetpack-4-6-6/314300),
  [JetPack 4.6.6](https://developer.nvidia.com/jetpack-sdk-466),
  [JetPack 4.6.1 release notes](https://docs.nvidia.com/jetson/archives/jetpack-archived/jetpack-461/release-notes/index.html),
  [JetPack 7.2 on the Orin Nano](https://forums.developer.nvidia.com/t/jetpack-7-2-jetson-linux-r39-2-on-jetson-orin-nano-developer-kit-getting-started-and-feedback-thread/372151),
  [power modes](https://developer.nvidia.com/blog/nvidia-jetpack-6-2-brings-super-mode-to-nvidia-jetson-orin-nano-and-jetson-orin-nx-modules)
* ROS: [Jazzy platforms](https://docs.ros.org/en/jazzy/Releases/Release-Jazzy-Jalisco.html)
* PX4: [uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds.html)
* Processor scores: [Geekbench 5](https://browser.geekbench.com/v5/cpu/baseline/21470027),
  [cpu-monkey](https://www.cpu-monkey.com/en/cpu-intel_core_i7_13700hx). Which exact boards the scores came from was not
  confirmed.
