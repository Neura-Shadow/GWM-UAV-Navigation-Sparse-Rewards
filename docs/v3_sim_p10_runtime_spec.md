# v3-SIM P10-M1: onboard runtime and interface specification

**Status: APPROVED 2026-12-19** by the operator's "核准，開始 M2", which also decided P10-D6, D7 and D8 and started M2.
Written under "核准，開始 M1". M2's results and the points where the code made this document more precise are in §17.
The [P10 proposal](v3_sim_p10_architecture_proposal.md) holds the scope and the milestones. Since 2026-12-19 the board
part, §12 to §14, belongs to P10-B and waits for a board; its rules are unchanged. §12 step 3 was done without a board as
M3A ([scope amendment](v3_sim_p10_scope_amendment.md) §9). M4A flew the runtime against a real PX4 in simulation (2026-12-25,
amendment §10); its §10.6 lists what the flights with a board take over.

**What this fixes:** how the accepted P9 navigation runs on an onboard computer, and how M2, M3 and M4 are judged.

**Three rules apply everywhere:**
* **P9's behaviour does not change.** The accepted cores are imported, not copied or edited.
* **No flight limit is new and none is relaxed.** Every one already exists in an accepted contract (§9). Only the
  comparison rules for M2 and M3 are new, and §11 says which.
* **P10 never controls a real vehicle.** That is P12.

## 1. Run modes and the start gate

The runtime arms the vehicle and takes off by itself, so it must refuse to start in the wrong place.

| Mode | Use | P10 |
|---|---|---|
| `replay` | recorded inputs, no vehicle | M2, M3 |
| `sitl` | PX4 in simulation, navigation on the board | M4 |
| `vehicle` | a real vehicle | **refused by every P10 build** |

**Before it arms anything in `sitl` mode, the runtime checks:**
1. The mode was given explicitly. There is no default.
2. `/clock` is published and advancing, and PX4's timestamps agree with it within 0.1 s. A real vehicle publishes no
   simulation clock, so this fails there.
3. The vehicle is landed and disarmed. A restart in the air or while armed is refused, as P2 does today.
4. The imported P2, P3, P4 and P9 files, and P9's two parameter files, match their accepted hashes.
5. No other node publishes to PX4's control inputs.

## 2. Processes

| Process | Does | Replaces |
|---|---|---|
| `onboard_perception` | checks depth and lidar, fuses, tracks, publishes the local map **and the depth health message** | P9 perception node and the P3 depth adapter |
| `onboard_control` | mission, planner, supervisor; position targets and commands at 20 Hz | P9 control node |
| `onboard_monitor` | checks twice per second who publishes to PX4; logs processor load, memory, temperature and power | part of the control node |
| DDS agent | link to PX4 | unchanged, v2.4.3 as pinned in P3 |

**Why the depth adapter disappears.** P9's perception already extends the adapter's own class, so it can report the same
health. Today both processes receive the 37 MB/s depth stream. The control node keeps reading the same health message. A
dead perception process is still noticed, because its maps become too old.

**The control step does only control.** Inside the 20 Hz step and its callbacks there is:
* no file access, no compression and no rosbag write;
* no ROS graph query. The control step only reads the monitor's last answer, which must be at most 1.5 s old, as today.

Measured on 8 of the 32 accepted flights: the control thread is busy about 14 % of the time, and a third of that is
writing evidence. Recording `/clock` 250 times per second is the largest part.

**The new code** lives in a new top-level folder, `onboard/`. Nothing under `simulation/` changes.

## 3. Interfaces

All topics are best effort and volatile, as today. The names are settings. The values below are those of the simulation.

**Inputs**

| Topic | Type | Rate | Read by |
|---|---|---|---|
| `/gwm/sensors/front_depth/image_raw` | `sensor_msgs/Image` | 30 Hz | perception |
| `/gwm/sensors/front_depth/camera_info` | `sensor_msgs/CameraInfo` | 30 Hz | perception |
| `/gwm/p9/scan` | `sensor_msgs/LaserScan` | 30 Hz | perception |
| `<px4>/fmu/out/vehicle_local_position_v1` | `px4_msgs/VehicleLocalPosition` | 50 Hz | perception, control |
| `<px4>/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | 100 Hz | perception, control |
| `<px4>/fmu/out/vehicle_status_v1`, `failsafe_flags` | `px4_msgs` | 2 Hz | control |
| `<px4>/fmu/out/vehicle_land_detected`, `estimator_status_flags` | `px4_msgs` | 1 Hz | control |
| `<px4>/fmu/out/vehicle_command_ack` | `px4_msgs/VehicleCommandAck` | on event | control |
| `/clock` | `rosgraph_msgs/Clock` | 250 Hz | all, `sitl` mode only |

**Outputs**

| Topic | Type | Rate | Sent by |
|---|---|---|---|
| `/gwm/p4/local_map` | `std_msgs/String`, JSON `p4-local-map-v1` | 10 Hz | perception |
| `/gwm/sensors/front_depth/health` | `std_msgs/String`, JSON | on change, at least 1 Hz | perception |
| `<px4>/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | 20 Hz | control |
| `<px4>/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | 20 Hz | control |
| `<px4>/fmu/in/vehicle_command` | `px4_msgs/VehicleCommand` | on event | control |
| `/gwm/onboard/graph` | `std_msgs/String`, JSON: who publishes to and reads PX4's topics | 2 Hz | monitor, read by control |

* **Control inputs to PX4:** position and yaw targets only. No velocity, acceleration, attitude or motor commands.
* **Commands:** 176 (Offboard), 400 (arm, never forced) and 21 (land), each sent at most once per flight.
* **PX4 messages** must match PX4 v1.17.0, as today.
* **No ground-truth topic** may be subscribed. Each process records its subscriptions, and the evaluator checks them.
* **Dropped:** `/gwm/p2/events`. It only feeds the simulation's records.

## 4. Time

| | `replay` | `sitl` | `vehicle` (later) |
|---|---|---|---|
| Navigation time | recorded stamps | `/clock` | the onboard computer's system clock |
| PX4 stamps | recorded | simulation time, `UXRCE_DDS_SYNCT` 0 | converted by PX4's time sync, `UXRCE_DDS_SYNCT` 1 |
| Control period and stall checks | none, or paced | monotonic clock | monotonic clock |

* The cores take time as a plain number, so one code path serves all three.
* A frame or scan is stamped when it was **measured**, not when it arrived.
* Each frame is matched with the PX4 state nearest to its stamp, at most 0.05 s away. Nothing is interpolated.
* Time that runs backwards, stops for 1 s, or differs from PX4 by more than 0.1 s ends the mission, as today.

## 5. Units and frames

| Quantity | Convention |
|---|---|
| Lengths, speeds, angles, time | metres, metres per second, radians, seconds; message stamps in their own unit |
| Planning frame | east-north-up, starting at PX4's first local position; yaw counter-clockwise from east |
| PX4 frame | north-east-down; yaw clockwise from north. Yaw converts as π/2 − yaw |
| Body frame | forward-right-down |
| Attitude | quaternion in the order w, x, y, z, body to north-east-down |
| Camera frame | x right, y down, z forward |
| Lidar | angles counter-clockwise from the vehicle's forward axis; mounted at (0, 0, 0.26) + (0, 0, 0.055) m |

Only the PX4 input and output code converts between frames.

## 6. Sensor data

**Depth image**

| Property | Required |
|---|---|
| Size and format | 640 × 480, 32-bit float (`32FC1`), little-endian, no padding |
| Value | metres along the camera's forward axis |
| NaN | invalid: the cell stays unknown |
| Below 0.2 m | too close: treated as occupied at the near limit |
| 19.1 m or more, or infinite | no return: free up to 6 m |
| Image geometry | rectified, no distortion, no cropping or binning; field of view from the configuration |

**Lidar scan:** 1,080 beams over ±134.5°, 0.1 to 30 m, 30 Hz. A scan with another layout, or one not newer than the last,
is rejected.

**Real sensors, not built in P10.** Two points are recorded now because they affect the choice of a camera:
* 16-bit millimetre images need one conversion before the core: value × 0.001, and 0 becomes NaN.
* Many stereo cameras report "nothing in range" and "no measurement" with the same value. Both would then be unknown, so
  the camera alone would clear less space than in simulation.

## 7. Configuration

| Group | Content | May change per deployment? |
|---|---|---|
| Mode and time | §1, §4 | yes |
| Vehicle link | PX4 topic prefix, system number, agent address | yes |
| Topics | §3 | yes |
| Sensors | image size, field of view, range limits, mounts, lidar layout | yes, but M2 to M4 use P9's values |
| Navigation | P9's two parameter files, P4's planner values | **no, pinned by hash** |
| Limits | §9 | **no, pinned by hash** |
| Recording | §8 | yes |

**Simulation constants that the new loader removes.** The accepted loaders accept only instance 71, system number 72, DDS
domain 71, port 8888, the prefix `/px4_71` and one Gazebo world and model. In the onboard package these become settings,
and the start gate (§1) protects the vehicle instead. The accepted loaders stay as they are.

**One assumption stays.** P9 expects obstacle radii between 0.20 and 0.40 m. It is a parameter of the declared envelope,
not a property of the real world.

## 8. Recording

Recording must never delay control. Each process puts records into memory, and a separate writer saves them.

| Record | Content | Memory buffer | If the buffer is full |
|---|---|---|---|
| Decisions, commands, events | every one, with its inputs | a whole mission, about 12 MB | cannot happen within the 420 s mission limit |
| Local maps | every one, with the PX4 state it used | a whole mission, about 8 MB | cannot happen |
| Depth and lidar | **only the frames that perception used** (10 Hz) | 3 s, Recorder V2's default | the frame is dropped, counted, and the record marked incomplete |
| Board load and temperature | 1 Hz | a whole mission | cannot happen |

* **Not recorded on board:** `/clock`, a rosbag of PX4's messages, and frames nobody used. PX4's own log already holds its
  state.
* **The saving:** a third of today's depth frames, so roughly a third of today's 1.07 GB per flight.
* **Format:** Recorder V2 for frames, JSON lines for the rest. Both already exist.
* **A full disk or a failed writer does not end the flight.** The flight continues and its record is marked incomplete.

## 9. Limits

Every value is in force today. "P4 §6.1" means the performance limits in `p4_validation.yaml`.

| Limit | Value | Source |
|---|---|---|
| Control rate | 20 Hz | P2 |
| One control step | at most 50 ms, otherwise the mission aborts | P2 |
| Position and attitude age | at most 0.25 s | P2 |
| Gap between two PX4 states | at most 0.2 s | P2 |
| Status and flags age | at most 1.5 s | P2 |
| Command answer | within 3 s of simulation time and 5 s of real time, one attempt | P2 |
| Frame to PX4 state | at most 0.05 s apart | P3 |
| Local map rate | at least 8 Hz (target 10 Hz) | P4 §6.1 |
| Local map delay | 95th percentile at most 0.15 s, maximum 0.25 s | P4 §6.1 |
| **Perception computation** | **99th percentile at most 50 ms, maximum 90 ms** | P4 §6.1 |
| Local map and lidar age for moving | at most 0.25 s | P4, P9 |
| Depth health age | at most 2.0 s | P4 |
| Height, area | 1.0–3.0 m; x −1.0 to 9.5 m, y ±3.0 m | P4 |
| True clearance | at least 0.20 m | P4, P9 |
| Simulation speed in M4 | at least 0.95 of real time | P9 contract §6 (V2) |

## 10. When something is lost

| Loss | Noticed by | Reaction | State |
|---|---|---|---|
| Depth or lidar data, or the perception process | control, after 0.25 s | no new movement, hover; land after 10 s | as P9 |
| PX4's state for more than 0.2 s | control | lands, if a fresh state is already back when control notices (a gap up to 0.25 s); otherwise control stays silent for good and PX4 reacts as in the next row | as P2 |
| **Control process, onboard computer or its link** | PX4, after 1.0 s | **proposed: PX4 lands in place.** Today: PX4 returns home | **P10-D7** |
| A control step over 50 ms | control | lands | as P2 |
| Monitor | control, after 1.5 s | lands (§17.3) | as P2's graph check |
| Recording | the writer | none in flight; the record is marked incomplete | new |
| Ground station | PX4, after 10 s | today: waits 5 s, then returns home | **P10-D8** |

After any of these the runtime does not try to take control again. Each command is sent only once, and a restarted process
refuses a vehicle that is armed or in the air.

**Why landing is better than returning home (P10-D7).**
* The return climbs to at least 4 m, above P9's 3 m ceiling, and flies home in a straight line without avoidance. In the
  one P9 flight where it happened, the vehicle climbed to 7.8 m, flew 8 m, and landed 22 s later.
* Landing in place keeps the vehicle under the ceiling and adds no sideways movement. P9 already keeps every movement
  1.0 m from known static obstacles, so the ground below is clear of them.
* It is also what the stack does when it aborts by itself.
* **The remaining risk:** nothing watches moving obstacles during the landing. That is equally true today.

The setting is PX4's `COM_OBL_RC_ACT` = 4. PX4 v1.17.0's source applies it directly, without needing a remote control.

**Ground station (P10-D8).** The simulated airframe sets `NAV_DLL_ACT` = 2. With it, PX4 refuses to arm without a ground
station. The flight without one needs `NAV_DLL_ACT` = 0, for that flight only. What a real vehicle should do is a P12
decision.

## 11. M2: what the package must prove, offline

| Test | Passes when |
|---|---|
| **Decisions** | all 11,512 recorded decisions of the 11 V4 reference flights are repeated exactly |
| **Perception** | all 14,520 recorded local maps are repeated exactly, using the PX4 state stored in each map |
| **Whole chain** | decisions computed from the package's own maps are also identical |
| **Storage stall** | the writer is blocked for 1 s during a paced replay. No control step exceeds 50 ms and no decision or map is lost |
| **Start gate and losses** | each refusal in §1 and each reaction in §10 that belongs to the runtime is triggered by a test |
| **P5 model in ONNX** | on P5's 833 recorded inputs, every choice is equal and every score differs by at most 1e-9, P5's existing tolerance |

**The exact comparison is feasible.** A scratch replay (not in the repository) was run for this document on the
workstation:
* **Decisions:** 11,512 of 11,512 identical.
* **Perception:** 14,520 of 14,520 identical with the stored PX4 state.
* **Why the stored state is needed.** If the replay chooses the state itself, it chooses differently for three maps in two
  flights (D1-4 and S-2), because a closer PX4 state arrived just after the frame was processed. In D1-4 this is the
  first map, which sets the origin of the grid, so every later map of that flight differs too.
* **Not covered:** the last 86 to 89 maps of each flight, after landing. The controller had already stopped recording
  PX4's state.
* **A condition:** lidar angles must be read as 32-bit numbers, as the ROS message stores them.

**New rules, part of this approval:** the 1 s stall (the longest stall seen in flight was 0.6 s), and the ARM64 rule below.

**These recordings must be kept.** The replay needs the depth, lidar and PX4 records of the 16 reference flights listed in
the [retention document](v3_sim_p9_closure_and_retention.md).

### 11.1 Comparison rule for ARM64

A different processor can change the last digits. P5 already saw this on the same processor with another NumPy and math
library. So:

| Quantity | On the workstation (x86) | On the board (ARM64) |
|---|---|---|
| Decision: state, action, heading, reason | identical | identical |
| Map: usable or not, every grid cell, number and identity of tracks | identical | identical |
| Positions, speeds, angles, margins, targets | identical | within 1e-6 (m, m/s, rad) |

P9's contract already uses 1e-6 m for its safety margins (H10). Using the same number for speeds and angles is new.

Any other difference is listed with its cause. It does not pass by itself: the operator decides.

### 11.2 Making perception faster

By estimate, perception must become about twice as fast for the Orin Nano. Measured offline on the workstation, one step
takes 17.0 ms on average (flight D1-1):

| Part | Time | Share |
|---|---|---|
| Image statistics that only go into the records | 3.2 ms | 19 % |
| Turning the depth image into free and blocked directions | 5.0 ms | 29 % |
| Updating the grid, mostly from the lidar | 6.2 ms | 36 % |
| Tracking | 0.9 ms | 6 % |
| Everything else | 1.7 ms | 10 % |

* No map or decision uses the image statistics, so the onboard version can leave them out.
* Any faster version is a new file in `onboard/`, and it is allowed only if it passes the exact tests above. M2 does this
  only as far as the numbers require.

## 12. M3: measurements and the decision on the board

**In this order, so that a clear "no" comes early and cheaply:**
1. **Replay without ROS** on the board: the two cores only. If this misses a limit, the full setup will too.
2. **The full process set** with recording, fed in real time by the 16 reference flights, one after another without a
   pause (about 45 minutes, which also shows the effect of heat). The inputs come from the workstation over the cable if
   the link of §13 works. Otherwise they are played on the board, and the player's own load is reported.
3. **Offline studies,** which can run on the workstation:
   * flights with added sensor noise and gaps;
   * scenarios that force `no_safe_action`;
   * a search for a scenario inside P9's envelope in which the supervisor chooses SIDESTEP.

**Go needs all of these, in every replayed flight, at the board's sustained speed:**

| Item | Limit |
|---|---|
| Perception computation | 99th percentile at most 50 ms, maximum 90 ms |
| Local map rate and delay | at least 8 Hz; 95th percentile at most 0.15 s, maximum 0.25 s |
| Control step | none over 50 ms |
| Results | the ARM64 rule (§11.1) |
| Records | no decision or map lost |

**Reported without a limit:** processor load, memory, temperature, power mode, power, depth frames dropped, and how often
P9 switches between waiting and moving.

**Noise.** Its size must come from the data sheet of a real camera and lidar, chosen at M3's start. The result is judged
against P9's existing tracking limits: confirmed within 1.0 s, position within 0.15 m, speed within 0.10 m/s. It informs
P12 and does not decide about the board.

**If the board fails,** M3 reports by how much and in which part, and P10 stops for a decision.

## 13. M4: the six flights

The board runs §2's processes, and PX4 and Gazebo stay on the workstation. Six is the maximum. A spoiled flight is not
repeated without a new authorization.

| # | Scenario | Shows | Must end with |
|---|---|---|---|
| 1 | static, S-2 | the basic function | goal reached, landed |
| 2 | crossing obstacle, D1-1 | waiting or passing with the board's delays | goal reached, landed |
| 3 | creeping obstacle, D3-1 (0.1 m/s) | the known weakness at low speed | goal reached, landed |
| 4 | directed SIDESTEP, found in M3 | the evasive move, for the first time in flight | SIDESTEP used, goal reached, landed |
| 5 | static, S-2, **no ground station** | independence from the ground station | goal reached, landed |
| 6 | static, S-2; all onboard processes are killed after 2.0 m of the way | PX4 alone brings the vehicle down | landed and disarmed by PX4, never above 3.0 m |

* **In all six:** no contact, true clearance at least 0.20 m, and §9's limits. P9's safety criteria apply unchanged to
  flights 1 to 5.
* **Flight 6** needs its own rule, because PX4's failsafe and its landing are the expected result there. P9's
  classification would count them as a safety event. The kill position is the one P4 used for its sensor-loss flight.
* **Flight 4** is dropped if M3 finds no such scenario. SIDESTEP then stays an open item before hardware.
* Flights 1 to 3 repeat accepted flights, so their results can be compared directly.

**To settle before M4:**
* **The network link.** Today each run is sealed in a private network. The board must reach PX4 and the sensor topics
  inside WSL, and WSL's default network does not let ROS find nodes from outside. This probably needs a host setting,
  which is the operator's decision. The depth stream needs about 300 Mbit/s, so a gigabit cable is required.
* **The evaluator.** P9's evaluator also checks a rosbag and a timing trace of the control process, which the onboard
  runtime no longer writes. The safety checks can be reused: they read the simulator's truth, the decision record and
  PX4's log. The checks of the records need a new version.
* A frozen candidate and its approvals, as for every earlier phase.

## 14. The board (P10-D1, open)

| | Original Jetson Nano | Jetson Orin Nano |
|---|---|---|
| M3 step 1 | needs Python 3.9 or newer, which its own system does not have | yes |
| M3 step 2 and M4 | need ROS 2 Jazzy in a container, untested | native on Ubuntu 24.04 |
| Expected from the estimates | fails step 1 by a factor of 4 to 5, or about 2 with §17.2 | misses by a factor of about 2; with §17.2 just inside the limit |

**Found in M2:** the accepted code needs Python 3.9 or newer. The original Nano's own system has Python 3.6, so even step 1
would need a newer Python or a container first.

M2 does not depend on this answer. M3 does.

## 15. Decisions

| ID | Decision | Recommendation |
|---|---|---|
| P10-D1 | Which board: the original Nano or the Orin Nano? | needed before M3 |
| P10-D6 | Approve this specification, with §11 to §13 as the rules for M2, M3 and M4 | **approved 2026-12-19** |
| P10-D7 | If the onboard computer is lost in M4, PX4 lands in place (`COM_OBL_RC_ACT` 4) instead of returning home | **approved 2026-12-19** |
| P10-D8 | Flight 5 alone runs with `NAV_DLL_ACT` 0 | **approved 2026-12-19** |

M3, the candidate and each M4 flight need their own authorization.

## 16. Not covered

Real sensors and their time alignment, heading errors, wind, a real flight controller, more than one vehicle, and P8's
recovery. The [infrastructure report](v3_sim_infrastructure_integration_repair.md), §10, lists what hardware needs first.

## 17. M2 results (2026-12-19)

**M2 is done: every test of §11 passes.** Everything ran offline on the workstation. No PX4, Gazebo or flight was started,
and nothing under `simulation/` changed. The code is in [`onboard/`](../onboard/README.md).

### 17.1 Tests

*Corrected on 2026-12-25: two of the 11 flights (D3-1, D5-1) came from P9's stopped candidate `ce8c9124`, not from the accepted one.
The results stand, and the final software has since repeated all 32 accepted flights exactly
([amendment §11.2 and §11.3](v3_sim_p10_scope_amendment.md)).*

| Test | Result |
|---|---|
| Decisions | **11,512 of 11,512 identical**; so are all 26,304 position targets, 33 commands and 198 phase changes |
| Perception | **14,520 of 14,520 maps identical**, computed by the faster version (§17.2) |
| Whole chain | **identical**: the same counts again, with the decisions computed from the package's own maps |
| Storage stall | **passed in 5 of 5 flights**, see below |
| Start gate and losses | each has a test, and all pass (`tests/test_onboard_runtime.py`, `tests/test_onboard_ros.py`) |
| P5 model in ONNX | **passed**: on the 833 inputs every choice is equal and the largest score difference is 1.1e-14. All 4,267 inputs that P5 recorded in five flights pass too (at most 1.2e-14) |

**Storage stall.** Five recorded flights (D1-1, D2-6, D3-4, D5-3, S-2) were played in real time over ROS 2 through the real
processes. In each one the writers of all three processes were blocked for 1.0 s, 95 to 100 s after the start.

| | Worst of the five flights | Limit |
|---|---|---|
| Control step | 21.7 ms | 50 ms |
| Perception computation, 99th percentile and maximum | 14.0 ms and 27.6 ms | 50 ms and 90 ms |
| Local map rate | 9.9 Hz | at least 8 Hz |
| Local map delay, 95th percentile and maximum | 0.048 s and 0.136 s | 0.15 s and 0.25 s |
| Decisions, maps, events and frames lost | 0 | 0 |

**One more paced run failed, because of the test player.** In the first run of D3-4, the player went back in the record
twice within a moment. That left a gap of 0.216 s in PX4's state, and the runtime aborted, as P2's limit of 0.2 s demands.
The player was corrected, a test now covers it, and D3-4 then passed. The runtime was not changed.

### 17.2 Faster perception

`onboard/gwm_onboard/fast.py` computes the same numbers in fewer steps, and the package uses it by default. Measured
offline, one flight at a time, over every map of the flight:

| Flight | Accepted version, mean / 99th percentile | Faster version, mean / 99th percentile |
|---|---|---|
| D1-1 | 16.2 / 20.7 ms | 5.5 / 7.5 ms |
| D3-4 | 18.8 / 27.6 ms | 6.2 / 10.2 ms |
| D5-3 | 18.8 / 28.1 ms | 7.8 / 12.2 ms |
| S-2 | 16.6 / 22.8 ms | 5.3 / 8.0 ms |

It is 2.4 to 3.2 times as fast on average, and 2.3 to 2.9 times at the 99th percentile. All 5,398 maps of these four flights
were identical in both versions. D1-1 was measured twice: in the first run something else held up the accepted version
(one step took 698 ms), so the table shows the second.

**What this suggests for the Orin Nano.** The proposal estimated a 99th percentile of about 100 ms against the limit of
50 ms. With this gain, the same estimate gives about 35 to 45 ms: inside the limit, without much margin. It is still an
estimate, so M3 has to measure it.

### 17.3 Where the code is more precise than this document

* **The monitor has a topic of its own,** `/gwm/onboard/graph` (§3). It reports twice per second, not once, so that a single
  lost message does not land the vehicle.
* **A dead monitor.** P2 lets no command out when the check is too old, and then LAND could not go out either. The runtime
  therefore sends LAND even so. A landing that has already begun is not disturbed. While another node is seen publishing to
  PX4, nothing at all is sent, as today.
* **Before the start gate passes,** the runtime is not even a publisher on PX4's inputs. Any error in that time is a refusal
  and never a LAND, because the vehicle may belong to somebody else.
* **Right after the start,** ROS may list the runtime's own publishers before it knows their node's name. One publisher without
  a name then means "not ready yet"; a second one still stops everything (M3A, [amendment §9.3](v3_sim_p10_scope_amendment.md)).
* **`replay` mode has no start gate.** Its PX4 topics must lie under `/gwm_replay`, so it cannot reach a real PX4.
* **The PX4 state behind each map** is recorded next to the maps, not inside them. The map message keeps its format.
* **Python's garbage collector** is told to ignore everything loaded before the start. In the replay one collection took
  over 50 ms.

### 17.4 What M2 does not show

* **The board:** speed, heat and the last digits on ARM64 are M3's questions.
* **A real PX4.** The `sitl` mode was tested only against a synthetic one. M4 is the first time it meets PX4.
* **The reactions in flight.** The recorded vehicle does not respond, so a paced replay shows timing and records, not
  flying.
