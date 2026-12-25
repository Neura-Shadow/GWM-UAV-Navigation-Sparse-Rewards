# Onboard runtime (P10)

Runs the accepted P9 navigation on an onboard computer. The rules are in the
[runtime specification](../docs/v3_sim_p10_runtime_spec.md).

* **It imports the accepted code** from `simulation/` and changes none of it. At start it checks every one of these files
  against `gwm_onboard/accepted_sha256.json` and refuses to run if one differs.
* **It arms and flies a simulated vehicle by itself.** It refuses to start without an explicit mode, and it refuses the mode
  for a real vehicle.

## Processes

| Process | Does |
|---|---|
| `perception` | depth and lidar to the local map and the sensor health |
| `control` | mission, planner, supervisor; position targets and commands to PX4 at 20 Hz |
| `monitor` | who publishes to PX4 (twice per second); board load, memory, temperature, power (once per second) |

```
cd onboard
python3 -m gwm_onboard <process> --mode replay|sitl --config configs/<mode>.json --records DIR
```

`python3 start.py --mode ... --config ... --records DIR` starts all three with the right transport settings. With
`--rehearse SECONDS` control ends that long after the start gate has passed and never sends anything to PX4.

**The computer's network settings:**
* `net.core.rmem_max` and `net.core.wmem_max` at least 4194304. With smaller buffers 8 % of the depth images were lost.
* A fixed hardware address (permanent neighbour entry) for PX4's side. Without it Linux keeps messages that are sent into a cut
  cable for up to about 3 seconds and delivers these old setpoints when the cable comes back.

ROS 2 Jazzy with `px4_msgs` for PX4 v1.17.0 must be sourced. `control` also needs P2's transport settings and, in `sitl`
mode, P2's four permission variables. It names what is missing. Python 3.9 or newer is required.

## Files

| File | Content |
|---|---|
| `start.py` | starts the three processes together |
| `gwm_onboard/accepted.py` | finds and checks the accepted code |
| `gwm_onboard/config.py` | the settings that may change per deployment; everything else is fixed |
| `gwm_onboard/gate.py` | the start gate |
| `gwm_onboard/control.py`, `perception.py` | the two cores, without ROS |
| `gwm_onboard/fast.py` | faster perception with identical results |
| `gwm_onboard/records.py` | recording that never delays the flight |
| `gwm_onboard/monitor.py` | board and topic checks |
| `gwm_onboard/ros_nodes.py` | the processes as ROS 2 nodes |
| `gwm_onboard/replay.py` | exact comparison with recorded flights |
| `tools/player.py`, `tools/paced_replay.py` | recorded flights in real time through the real processes, also with lost data |
| `tools/limits.py` | processor and memory limits for these runs; **a limited PC processor is not a Jetson** |
| `tools/noise_study.py` | recorded flights and the offline closed loop with the noise of real sensors |
| `tools/scenario_search.py` | new scenarios in P9's offline closed loop, searched for SIDESTEP and `no_safe_action` |
| `configs/network_fastdds.xml` | transport settings for sensor data over a network |
| `sitl/` | P10-M4A: PX4 and Gazebo on one side, this runtime sealed on the other, a virtual cable between them |
| `tools/package.py` | builds one folder that needs nothing else from this repository, and checks it in a sealed environment |
| `arm64/Dockerfile` | recipe for the check of the numbers on an emulated ARM64 processor; not run yet |
| `tools/p5_onnx.py` | P5's ranker as ONNX, compared with its recorded flights |
| `tools/write_accepted_hashes.py` | writes the hash list, for a new accepted release only |

## Checks

```
python3 -m pytest tests/test_onboard_*.py                   # from the repository
python3 -m gwm_onboard.replay RUN...                        # decisions and maps of recorded flights, as fast as possible
python3 tools/paced_replay.py RUN --out DIR                 # the same flight in real time, over ROS 2
python3 tools/paced_replay.py RUN --out DIR --stall-after 95 --stall-for 1.0   # with a blocked disk
python3 tools/paced_replay.py RUN... --out DIR --small --minutes 120            # 6 processors and 4 GB, for two hours
python3 tools/paced_replay.py RUN --out DIR --small --drop depth@90+0.5         # half a second without the camera
python3 tools/package.py build --out DIR                    # the portable folder; `check` repeats flights with it
python3 sitl/offline.py RUN --image DIR --out DIR --fault cut                  # across the virtual cable, with a cut or a kill
```

None of these starts PX4 or a simulator. Only `sitl/run.sh --run` and `sitl/sequencer.py` do. Both need a frozen candidate, an
authorization file that names each flight, and P2's permission variables. `sitl/evaluate.py RUN` judges a flight.
