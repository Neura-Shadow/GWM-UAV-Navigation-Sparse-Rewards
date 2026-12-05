# P9 heading offset (F-HD-1): PX4's heading is about 5.97° off Gazebo truth in every retained flight

**Status: INVESTIGATED, cause identified; F1 CHOSEN by the operator (2026-12-05, "Choose F1"; the change is
specified in the [V2 design](v3_sim_p9_v2_plan.md) §10).** The choice authorizes nothing further: each step of §6
after step 1 needs its own authorization. Investigated at the operator's request
("Investigate the offset") after the V2 record did not pass on E-10 (F-V2-3, [V2 design](v3_sim_p9_v2_plan.md) §9).
* The investigation was read-only: it changed no run, frozen file, candidate, accepted record or threshold, and it
  launched no SITL.
* **M3 stays stopped (P9-C9).** Nothing in §5 or §6 is authorized by this document.

## 1. The finding

PX4's EKF2 heading is **5.97° clockwise (NED) off the Gazebo truth heading**: about −0.104 rad of ENU yaw on the
ground and −0.100 rad in flight.
* It is the same in every retained flight with a PX4 log and truth: 367 flights from P3 (2026-10-25) to the P9 V2
  flights (2026-12-05).
* It is not P9's. It comes from the shared PX4 SITL and Gazebo setup that every phase since P3 runs on.
* The stack projects lidar and depth returns with PX4's attitude. Its tracks are therefore rotated about the vehicle by
  the same angle. In V2 that rotation is the E-10 position error (F-V2-3): at x = 5 m it moves a track about 0.5 m
  sideways, against E-10's 0.15 m.

## 2. The cause

Two frame conventions in the pinned stack (PX4 v1.17.0, Gazebo Harmonic gz-sim 8) mirror the simulated field's
declination. EKF2 then adds its own declination with the opposite sign.

| Step | What happens | Declination |
|---|---|---|
| gz-sim 8 `Magnetometer` system | With spherical coordinates in the world, it computes the field from its own table at the world's latitude and longitude. This replaces the world's `<magnetic_field>`. By default (`use_earth_frame_ned` true, gz-sim PR 2460) it puts the north, east and down components on the world's x, y and z axes, which are east, north and up. | table value D_gz = **+2.5638°** at 47.397971 N, 8.546163 E |
| PX4 `GZBridge::magnetometerCallback` | It maps the sensor's output as x = −y, y = −x, z = z. | |
| What `sensor_mag` reports | At every heading, the field's east component is reversed. | **−D_gz = −2.56°** (measured: −2.49 to −2.57° by phase, §3) |
| EKF2 (`EKF2_DECL_TYPE` 3, `EKF2_MAG_TYPE` 0, `SYS_HAS_MAG` 1) | Bit 0 of `EKF2_DECL_TYPE` takes the declination from PX4's own WMM table (date 2024.41257) once GPS is available. | D_px4 = **+3.4058°** |
| The heading EKF2 settles on | It turns the heading until the sensed field shows D_px4. | off by D_px4 + D_gz = **5.97°** |

* The mechanism is reproduced offline in `diagnostics/p9/test_p9_heading_study.py`:
  * the sensed declination is −D at 13 headings, and +D with a correct mapping;
  * the EKF heading error equals the sum of the two declinations.
* The PX4 tree the flights ran from (the MC-trace build) has the upstream tables (`geo_magnetic_tables.hpp`
  `3e985cba…`).
* The gz-sim 8 table is not on disk (binary install). Its four corner values around the world are quoted from
  `Magnetometer.cc` on the gz-sim8 branch and are interpolated by the same bilinear rule as PX4's table.
* The inclination is not affected. The sensed field's inclination is 63.24–63.40°, and PX4's table gives 63.16°.

## 3. The evidence

The study tool is `diagnostics/p9/p9_heading_study.py` (`b48c051c…`), with 17 tests. Its record is
`docs/evidence/v3_sim_p9_heading_study.json` (`a53d8ef5…`), written once between 11:24:51Z and 11:27:20Z.
* **What was read.** It read 369 retained runs with exactly one PX4 log and the truth poses (`source/poses.jsonl`). Two
  runs could not be measured:
  * `20261107T125708Z-p6dry-A-1-b72222af`: its truth file is empty;
  * `20261107T030823Z-p6dry-A-3-39d02069`: it took off at 4.7 s, before the 10 s ground window.
* **Files unchanged.** No file read changed (size and mtime). Every log has `EKF2_DECL_TYPE` 3, `EKF2_MAG_DECL` 0,
  `EKF2_MAG_TYPE` 0 and `SYS_HAS_MAG` 1, and a GPS position within 0.0002° of the world origin.
* **The prediction holds.** The predicted offset is 5.9696°. The measured ground offset minus the prediction
  (n = 367) has mean **+0.015°** (sd 0.071°, range −0.239 to +0.249°).

| Phase | Runs | Ground offset (°), mean (sd) | Airborne offset (°), mean (n) | Sensed declination on the ground (°) |
|---|---|---|---|---|
| p3 | 5 | 5.997 (0.045) | **4.023** (4) | −2.568 |
| p4 | 14 | 5.969 (0.058) | 5.900 (7) | −2.561 |
| p5 | 30 | 5.988 (0.062) | 5.896 (12) | −2.557 |
| p5diag | 3 | 6.048 (0.032) | 5.859 (3) | −2.536 |
| p6 | 26 | 5.999 (0.052) | 5.887 (12) | −2.566 |
| p6dry | 109 | 5.983 (0.080) | 5.894 (39) | −2.564 |
| p7 | 46 | 5.975 (0.053) | 5.886 (46) | −2.571 |
| p7dry | 2 | 5.963 (0.001) | 5.911 (2) | −2.572 |
| p7e | 63 | 5.973 (0.081) | 5.920 (63) | −2.570 |
| p7edry | 2 | 6.071 (0.097) | 5.811 (2) | −2.554 |
| p8 | 60 | 5.994 (0.063) | 5.861 (60) | −2.567 |
| p8dry | 2 | 6.025 (0.010) | 5.817 (2) | −2.558 |
| p9v2 | 5 | 5.987 (0.078) | 5.735 (5) | −2.490 |

**How the windows are defined.**
* *Ground:* from 10 s to takeoff, with the truth at rest. The heading is EKF2's `vehicle_attitude` minus the true NED
  heading.
* *Airborne:* truth z ≥ 1 m.
* *Sensed declination:* the logged `sensor_mag` field, turned by the true heading.

**The P9 V2 flights agree.** Their airborne offset of 5.735° is 0.1001 rad, which matches the V2 ledger: the stack's
`vehicle_yaw` minus truth is −0.0992 to −0.1001 rad.

## 4. What it affects

* **P9 V2 (F-V2-3).** E-10's position error comes from this rotation; see the V2 design §9. Velocity and radius are
  within limits.
  * Whether E-10 passes once the rotation is removed has not been measured. It must be shown by a V2 record.
* **P9 V1.** It is not affected. V1's open-loop sensor has no PX4 heading. The V1 record r3 (`ee8d6f40…`) is bound to
  the 17-file package, and none of the options below changes that package.
* **P3–P8.** Their flights and depth maps carried the same rotation. Their records stay frozen and unchanged (B1).
  * Their accepted no-collision results rest on truth clearance (H2; [F-CT-1 addendum](v3_sim_p9_fct1_addendum_draft.md)),
    so they stand.
  * Whether the rotation contributed to any other P3–P8 observation is not examined here. How to record F-HD-1 for
    those phases is the operator's decision.

## 5. Options

| | Option | What changes | Assessment |
|---|---|---|---|
| **F1** | **Give EKF2 the declination the simulator produces:** `EKF2_DECL_TYPE` 0 and `EKF2_MAG_DECL` −2.564 in P9's flights | P9 code only. `P9Runner` (`simulation/px4_gazebo_p9/scripts/p9_runner.py`) adds `PX4_PARAM_EKF2_DECL_TYPE=0` and `PX4_PARAM_EKF2_MAG_DECL=-2.564` to PX4's environment. | **Recommended.** It removes the cause in the estimator's input without touching frozen code (details below). |
| F2 | PX4's own simulated magnetometer (`SENS_EN_MAGSIM` 1) | A PX4 parameter | Rejected. The gz magnetometer still publishes, so EKF2 would see two magnetometers that disagree by 5.1°. |
| F3 | gz `use_earth_frame_ned` false on the vehicle's magnetometer | Model files shared with P4–P8 | Rejected. It changes bound assets, and with the bridge's z = z it reverses the vertical component. |
| F4 | Accept the offset and amend E-10 or its measurement | The contract | Not recommended. It relaxes an acceptance limit (not allowed without the operator). The stack would still map obstacles about 6° off. |
| F5 | Move the world to where both tables give 0° | World spherical coordinates | Rejected. It changes every world and the GPS reference that P3–P8 share. |
| F6 | Patch PX4's `gz_bridge` mapping | The pinned PX4 build | Rejected for P9. It rebuilds the PX4 binary that P2–P8 are bound to. |

**Details of F1.**
* **Why the runner must change.** The P3 runner's `environment()` passes on only an allow-list of the caller's
  environment, so the parameters cannot be set from the launch shell.
  * `P9Runner` would add them when it builds PX4's environment, as P3 already does for `UXRCE_DDS_SYNCT` and
    `SDLOG_MODE`.
  * PX4's `rcS` applies `PX4_PARAM_*` (lines 129–136) after the parameter import and before the airframe scripts.
  * No posix init script or x500 airframe sets either parameter.
* **The value.** −2.564° is the gz-sim 8 value at the world with its sign reversed. It holds only at the world's
  location, which all P9 worlds share.
  * With bit 0 clear, EKF2 always uses `EKF2_MAG_DECL`; bit 1 (save on disarm) is clear too.
  * The expected residual is the study's: mean +0.015° (sd 0.071°).
* **What it changes.** It changes one P9 file bound in the V2 candidate manifest. It does not change the 17-file
  package, so the V1 record r3 stays valid. It changes no P2–P8 file (B1).
* **Why it still needs a decision.** It changes how PX4 is configured relative to the approved V2 design, so it needs
  the operator's decision and a note in the V2 design.
* **How it can be checked.** Every PX4 log records both parameters, and the study tool measures the resulting offset
  per flight.

**The evaluator defects (V2 design §9).** F-V2-1 (`p7/` instead of `p9/flight-record.json`) and F-V2-2 (the
link-relative lidar pose) are independent of F-HD-1. Their fixes would go into the same new V2 candidate.

## 6. The path if F1 is chosen (each step separately authorized)

1. **The decision.** The operator chooses F1 (or another option), and whether F-V2-1 and F-V2-2 are fixed with it. A
   note in the V2 design records the change.
2. **Offline code and tests.** The `P9Runner` environment, a test that PX4 gets both parameters, and the two evaluator
   fixes with tests. No SITL is launched.
   **Done on 2026-12-05 ("Authorize step 2"; V2 design §10).** Re-evaluated with the fixes (diagnostic only), the five
   recorded flights meet V2-0 and V2-3. They do not meet V2-5, because they carried this offset.
3. **Optionally, a ground-only check.** One SITL launch with no takeoff. The study tool would confirm both parameters
   in the log and a ground offset near 0°.
4. **A new V2 candidate** on the unchanged package, under a new development-only Policy A approval.
5. **The 5 V2 flights again**, and the V2 record under a new revision. The current record (`ff4992d6…`) stays as
   written: NOT PASSED.
   **Flown on 2026-12-05 (steps 4 and 5; V2 design §12–§13).**
   * **F1 was in effect** in every flight: `EKF2_DECL_TYPE` 0 and `EKF2_MAG_DECL` −2.564 were read back.
   * **The offset only shrank.** The stack's heading is still −0.055 to −0.066 rad off truth, against −0.100 rad
     before F1, not the expected ≈ 0.
   * **The record did not pass.** The V2 record r2 (`b632c787…`) is NOT PASSED: E-10 is unmet. Why the residual
     remains has not been investigated.

## 7. Open observations (not explained, not acted on)

* **P3's airborne offset is lower.** The four P3 flights of 2026-10-25 average 3.85–4.18° airborne, with
  1.6–6.7° within each flight (sd 1.1–1.6°). Airborne offsets in every other phase stay within about 0.1–0.25° of
  their ground value. One possibility is that P3's flight profile let EKF2 partly observe heading from GPS velocity
  under acceleration; this is not established. It does not change the cause: P3's ground offset is 5.997°.
* **The P9 V2 airborne offset is 0.25° below its ground value**, more than in other phases (5.735 against 5.987°).
  * The V2 flight hovers and turns through a 360° scan. The same possibility applies, and it is not established.
* **F-V2-4 (V2-D5 RTF 0.9407 < 0.95) is unrelated.** It needs its own decision before V2 is flown again.
