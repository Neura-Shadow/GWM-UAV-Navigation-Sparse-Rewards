# P9 heading offset (F-HD-1): PX4's heading is about 5.97° off Gazebo truth in every retained flight

**Status: INVESTIGATED, cause identified; F1 CHOSEN by the operator (2026-12-05, "Choose F1"; the change is
specified in the [V2 design](v3_sim_p9_v2_plan.md) §10). F1 was flown and left a residual. That residual is
INVESTIGATED (§8): in PX4 v1.17.0, F1's parameters do not make EKF2 use −2.564°, and E-10's failure is the heading
rotation alone. H1 CHOSEN by the operator (2026-12-05, "Choose H1"; specified in the V2 design §14). H1 was flown on 2026-12-06 and failed (§8, V2 design §16): the frozen P2 controller never locked its reference, and the heading stayed 5.9° off. Why is INVESTIGATED (§9): bit 1 makes PX4 overwrite `EKF2_MAG_DECL` with its table, so no EKF2 parameter setting gives both the P2 lock and a correct heading. H3 ASSESSED (§10). F2b CHOSEN by the operator (2026-12-06, "Choose F2b"; specified in the V2 design §17); its step-2 code is written and tested offline (2026-12-06).** The choice authorizes nothing further: each step of §6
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
    **Correction (§8): this is wrong for PX4 v1.17.0.** It followed the parameter's documentation. In the code,
    `EKF2_MAG_DECL` is used only with bit 1 set. With both bits clear the declination is 0, and EKF2 still sets its
    earth-field state from its own table.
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

## 8. The residual with F1 (F-V2-5), investigated 2026-12-05

Investigated at the operator's request ("Investigate the residual") after the V2 record r2 did not pass (V2 design
§13). It was read-only: nothing was launched, re-run or changed, and no threshold was touched.

**The finding.** F1 did not give EKF2 the declination −2.564°.
* In PX4 v1.17.0, `EKF2_MAG_DECL` is used only when bit 1 of `EKF2_DECL_TYPE` is set.
* EKF2 also sets its earth-field state from its own table whenever a GPS origin exists.
* §5 followed the parameter's documentation, which says otherwise. The code was not read then.

**What E-10's failure is.** It is the heading rotation alone. With every track turned back by the stack's heading
error, all ten V2 flights (r1 and r2) meet E-10.

### The code

The tree the flights ran from is PX4 v1.17.0 (`d6f12ad1`), with `mag_control.cpp` `71cae9f1…`. The study tool finds
all 8 of the passages below.
* **`getMagDeclination()`** returns:
  * after the in-flight alignment: the declination of EKF2's earth-field state;
  * before it: the table's value if bit 0 is set, else `EKF2_MAG_DECL` if bit 1 (SAVE_GEO_DECL) is set and the value
    is non-zero, else **0**.
  * The documentation says that with bit 0 clear EKF2 "always use[s] the EKF2_MAG_DECL value".
* **Heading resets** (`resetMagHeading`) use `getMagDeclination()`.
* **`resetMagStates()`** sets the earth-field state from the table (+3.41° here) whenever the table has been computed,
  whatever `EKF2_DECL_TYPE` is. The table is computed whenever a GPS origin exists. The reset runs:
  * when magnetometer fusion starts;
  * when the table is first computed while the vehicle is at rest;
  * at the in-flight alignment, 1.5 m above the ground.
* **Declination fusion** runs at rest or without north/east aiding. It fuses the parameter only with bit 1 set,
  otherwise 0.
* **In the Auto mode the heading follows the field state.** Ground heading fusion (`mag_hdg`) and in-flight 3-axis
  fusion (`mag_3D`) both compare the measured field with that state.

**So, with F1 (`EKF2_DECL_TYPE` 0)**, EKF2 used a declination of 0 on the ground, and the table's +3.41° from the
in-flight alignment on. The sensed field shows −2.56°.

### The flights

The study tool is `diagnostics/p9/p9_heading_residual_study.py`, with 5 tests. Its record is
`docs/evidence/v3_sim_p9_heading_residual_study.json` (`f36cb696…`), written once between 13:55:46Z and 13:56:00Z.
No file read changed.

| | r1 (no F1, `DECL_TYPE` 3) | r2 (F1, `DECL_TYPE` 0) |
|---|---|---|
| Sensed declination on the ground | −2.49° | −2.57° |
| Field-state declination on the ground | +3.41° | +0.16° |
| Heading minus truth (NED) on the ground | 5.99° | 3.00° |
| Field state in the 10 s after the in-flight alignment | 3.34–3.40° | 2.22–2.62° (reset to +3.41°, then falling) |
| Heading minus truth, 10–50 s after the alignment | 5.81–5.94° | 3.84–4.64° |
| Field state / heading in the last window before landing | 2.53–2.71° / 5.23–5.42° | −0.80 to −0.19° / 1.93–2.52° |
| Heading minus truth, airborne mean | 5.73° | 3.60° |

* **The heading follows EKF2's own field state.** Heading − (field-state declination − sensed declination) is within
  ±0.5° in every window but one: the first 10 s after r2's in-flight alignment (−0.87 to −1.27°). There the field
  state has just been reset, and the heading is catching up.
* **In flight EKF2 slowly learns the true declination from GNSS.** Over a flight the field state falls by 0.7–0.9° in
  r1 and by 2.6–3.4° in r2. That is too slow to settle within a flight.
* **The timings:**
  * yaw aligned at 5.4–6.6 s;
  * takeoff at 18.3–21.0 s;
  * in-flight alignment at 21.4–24.0 s.

### E-10 is the rotation alone

This is diagnostic only and credits nothing. It uses the V2 evaluator's `tracking()`, unchanged.

| | r1 as flown | r1 turned back | r2 as flown | r2 turned back |
|---|---|---|---|---|
| Position p95 (≤ 0.15 m) | 0.908–0.959 m | 0.044–0.057 m | 0.790–0.951 m | 0.052–0.062 m |
| Velocity p95 (≤ 0.1 m/s), turned back | | ≤ 0.023 m/s | | ≤ 0.027 m/s |
| Missed confirmations | 3 | 0 | 1 | 0 |
| E-10 met | 0/5 | 5/5 | 0/5 | 5/5 |

* **The method.** "Turned back" means each track is rotated about the stack's vehicle position by the stack's heading
  error at that decision (`vehicle_yaw` − truth yaw), and its velocity with it.
* **The as-flown numbers reproduce the records.**
* **Only the heading matters.** The stack's vehicle position is within 0.05–0.06 m (p95) of truth.
* **Why r2's p95 barely moved although the rotation shrank by 40 %.**
  * Only tracks within 1.0 m of truth are counted, so while the error is large the p95 sits near that gate.
  * r2 counted more samples (462–1355, against 307–989 in r1).

### Options (the operator decides)

| | Option | What changes | Assessment |
|---|---|---|---|
| **H1** | **Use the magnetometer only to set the heading at the start, with the simulator's declination:** `EKF2_DECL_TYPE` 2, `EKF2_MAG_DECL` −2.564, `EKF2_MAG_TYPE` 6 (Init) | `P9_PX4_PARAMS` in `scripts/p9_runner.py` (the readback then checks three values), and tests | **Recommended**, as a prediction from the code; not yet measured. See below. |
| H2 | `EKF2_DECL_TYPE` 2 and `EKF2_MAG_DECL` −2.564, with the magnetometer mode unchanged (Auto) | the same file | Not recommended. The ground heading would be right, but the in-flight alignment resets the field state to the table, and r2 shows the heading then follows it to 3.4–4.6°. |
| H3 | Change the simulated field or PX4 (F3, F5 or F6 of §5) | bound models, worlds or the PX4 build | Still rejected for P9 (§5). F6, patching `gz_bridge`, would fix the root cause, but it rebuilds the PX4 binary that P2–P8 are bound to. |
| H4 | Amend E-10 | the contract | Not recommended. It relaxes a limit, and the turned-back tracks show that the tracker meets E-10 as it stands. |

**Details of H1.**
* **Why it should work.**
  * Bit 1 makes EKF2 use −2.564° for the initial heading.
  * In Init mode, magnetometer fusion updates only the field states (`fuseMag` zeroes every other gain), and the
    in-flight alignment needs `mag_hdg` or `mag_3D`, so it never runs. The table's +3.41° therefore cannot turn the
    heading.
  * After the start the heading comes from the gyros and GNSS, which are truth-consistent in SITL.
* **Risks.**
  * The heading may drift without a magnetometer over a 210 s flight that includes a 360° hover turn. This is
    unmeasured.
  * The GSF emergency reset acts only above 25°.
  * Bit 1 also writes the table's declination into `EKF2_MAG_DECL` at disarm. That happens after the flight, and each
    boot sets the value again.

**The path if H1 is chosen.** Each step is separately authorized:
1. the decision;
2. the offline code and tests;
3. a new V2 candidate;
4. the 5 V2 flights again, and the V2 record r3.

The flights would show the heading drift. If E-10 is unmet again, M3 stops again (P9-C9).

**Decision: H1 CHOSEN by the operator on 2026-12-05 ("Choose H1").** It replaces F1, and the change is specified in
the V2 design §14. The choice authorizes nothing further: steps 2–4 above each need their own authorization.
**Step 2 done on 2026-12-06 ("Authorize step 2"; V2 design §14):** the runner sets the three values and reads them
back, and the V2 record moves to revision r3. The package is unchanged.

**H1 flown on 2026-12-06 ("Authorize V2 flights"; V2 design §16): it failed on two counts, and V2 stopped after the
first flight.** The V2 record r3 (`387f82cf…`) is NOT PASSED, and M3 stays stopped (P9-C9).
* **The frozen P2 controller never locked its reference.** Its estimator reference needs `cs_mag_3d`, the in-flight
  alignment, or an accepted in-flight heading reset. In Init mode EKF2 set none of them, so the controller timed out
  in STABILIZE_REFERENCE and the vehicle landed (FC-5, safety-unverified).
  * The risks listed for H1 above missed this. The P2 controller was not read before H1 was recommended.
* **The heading was not corrected.**
  * With all three values read back, EKF2 set its field state from the table (+3.41°) at the initial yaw alignment.
  * The heading was 5.93–5.97° off truth on the ground, the same as r1 without any fix.
  * "Bit 1 makes EKF2 use −2.564° for the initial heading" (above) did not hold in this flight. Why is
    established in §9: PX4 overwrites the parameter with its table.
* **Where the parameter routes stand.** F1 and H1 both failed on predictions from PX4's code and documentation. H2
  rests on the same reading and would keep the Auto mode, so the table's field returns at the in-flight alignment.
  §9 withdraws H2.
  H3 (F3, F5, F6) and H4 are unchanged from the table above. The operator decides.

## 9. Why H1 did not correct the heading (F-V2-6), investigated 2026-12-06

Investigated at the operator's request ("Investigate code path") after the H1 V2 flights stopped (V2 design §16). It
was read-only: nothing was launched, re-run or changed, and no threshold was touched. The PX4 tree is the one the
flights ran from (v1.17.0, `d6f12ad1`).

**The finding.** Bit 1 of `EKF2_DECL_TYPE` does not make EKF2 use the operator's `EKF2_MAG_DECL`. It makes EKF2 overwrite
that value with PX4's own table (+3.41° here) as soon as the table is computed, early on the ground. So in v1.17,
with GNSS, EKF2's declination is the table's value or 0, whatever the parameters say. And the mode that the frozen P2
controller needs (Auto) takes the table's field at the in-flight alignment in every case. **No EKF2 parameter setting
gives both the P2 reference lock and a heading that agrees with the simulated field.**

### The code

| File (sha256) | Lines | What it does |
|---|---|---|
| `src/modules/ekf2/EKF2.cpp` (`1984b373…`) | 2751–2763, called every cycle from 854 | `UpdateMagCalibration`: once per boot, as soon as `get_mag_decl_deg` succeeds, it sets `_param_ekf2_mag_decl` to the table's declination and commits it with `commit_no_notification()`. |
| `src/modules/ekf2/EKF/estimator_interface.h` (`304d897d…`) | 269–278 | `get_mag_decl_deg` succeeds when the table's declination is finite **and bit 1 (SAVE_GEO_DECL) is set**. |
| `src/modules/ekf2/EKF2.hpp` (`7e83931f…`) 590, `EKF2.cpp` 136 | | `_param_ekf2_mag_decl` is a `ParamExtFloat` bound to EKF2's own `_params->ekf2_mag_decl`. |
| `platforms/common/include/px4_platform_common/param.h` (`41295830…`) | 170–211 | For a `ParamExt`, `set()` writes through that reference, so EKF2 sees the new value at once. `commit_no_notification()` stores it without a parameter-update notification. |
| `src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp` (`71cae9f1…`) | 602–624 | `getMagDeclination()`: bit 1 returns `_params.ekf2_mag_decl`, which by then holds the table's value. |
| the same | 284–303, 381–419, 568–596 | The initial yaw alignment happens when magnetometer fusion starts: `resetMagStates(…, reset_heading=true)` sets the field state from the table, then `resetMagHeading` sets the heading with `getMagDeclination()`. |
| the same | 187–193 | `mag_3D` is set only in the Auto mode, and only after the in-flight alignment. |
| `src/modules/ekf2/params_magnetometer.yaml` (`37a84d1b…`) | 73–88 | It says bit 1 saves the value "when the vehicle disarms". The code saves it as soon as the table exists. |

* **What each `EKF2_DECL_TYPE` gives with GNSS** (before the in-flight alignment; after it, the field state):

| `EKF2_DECL_TYPE` | Declination EKF2 uses | Flown as |
|---|---|---|
| 3 (bit 0 and bit 1; PX4's default) | the table | r1 (P3–P8 and the first V2 flights) |
| 2 (bit 1) | `EKF2_MAG_DECL`, overwritten with the table before magnetometer fusion starts | H1 |
| 0 (no bit) | 0 | F1 (r2) |
| 1 (bit 0) | the table | not flown |

* **The P2 lock** (`estimator_reference.py`, `d19316d1…`, lines 50–55, 91, 158, 173–174, 184–187) needs `cs_mag_3d`
  and `cs_mag_aligned_in_flight`. Only the Auto mode sets them (`mag_control.cpp` 187–189).
* **In the Auto mode the in-flight alignment** resets the field state from the table, whatever `EKF2_DECL_TYPE` is
  (`resetMagStates`, 390–419). From then on `getMagDeclination()` returns the field state's declination (605–607),
  and 3-axis fusion turns the heading toward it. This is r2's 3.4–4.6° in flight (§8).

### The flights

The saved parameter file (`rootfs/parameters.bson`) of each V2 flight holds the value PX4 stored:

| Flights | `EKF2_DECL_TYPE` | `EKF2_MAG_DECL` set at boot | `EKF2_MAG_DECL` stored by PX4 |
|---|---|---|---|
| r1, V2-D1..D5 | 3 | 0 | **3.4058** (the table) |
| r2, V2-D1..D5 | 0 | −2.564 | −2.564 (unchanged) |
| H1, V2-D1 | 2 | −2.564 | **3.4058** (the table) |

* The V2-D1 files are `7fe2b448…` (r1), `70f6930d…` (r2) and `5136f225…` (H1).
* **Why the readback and the PX4 log missed it.**
  * The readback ran at 00:41:27.8Z, at boot, before PX4 had a GNSS position.
  * The ULog records parameter changes only when notified, and `commit_no_notification()` sends none. So the log shows
    −2.564 from start to end.
* **The timings match the code.** The start branch sets the yaw alignment and starts magnetometer fusion in one step,
  and the flags that depend on fusion follow at the next magnetometer sample. The logs show the yaw alignment at
  6.364 s (r1), 6.224 s (r2) and 6.332 s (H1), and the first magnetometer flag 64–72 ms later.
  * In H1 the field state is 0 at 6.0 s and +3.41° at 6.5 s.
* **The heading on the ground is EKF2's declination minus the sensed one**, within ±0.5°. Per V2-D1, with the
  residual study's method:

| V2-D1 | EKF2's declination (field state) | Sensed | Predicted | Measured heading − truth |
|---|---|---|---|---|
| r1 | +3.41° | −2.64° | 6.05° | 6.07° |
| r2 | +0.14° (0, fused into the field at rest) | −2.44° | 2.58° | 2.92° |
| H1 | +3.40° (the overwritten parameter) | −2.88° | 6.28° | 5.95° |

### PX4's own simulated magnetometer (F2 of §5), checked again

* `sensor_mag_sim` (`SensorMagSim.cpp` `edf78345…`, `.hpp` `0581ec7a…`) computes the field from PX4's table and
  the ground-truth attitude. On its own it would agree with EKF2's table.
* But it publishes with device ID 197388 (`.hpp` line 81). The gz bridge's magnetometer uses the same ID
  (`GZBridge.cpp` `8f6f1d7e…`, 383–391: simulation bus 1, address 3, type MAGSIM).
  * Calibration priorities (`CAL_MAGn_PRIO`) are per device ID, so a parameter cannot keep one and drop the other.
  * EKF2 would see two magnetometers about 6° apart. **F2 stays rejected.**

### What this changes

* **The parameter routes are closed.** F1, H1 and H2 all rest on `EKF2_MAG_DECL` reaching the heading, and in v1.17
  with GNSS it never does. H2 is withdrawn.
* **My errors.** §5 and §8 followed the parameter documentation for bit 1 ("on disarm"). The residual study read
  `mag_control.cpp` but not `EKF2.cpp`, where the overwrite is. The H1 recommendation also missed the P2 lock (V2
  design §16).
* **What remains** (the operator decides; nothing is authorized):
  * **H3:** change the simulated field or PX4 (§5):
    * F6, patching the gz bridge's mapping, fixes the root cause, but rebuilds the PX4 that P2–P8 are bound to.
    * F3 (`use_earth_frame_ned`) and F5 (moving the world) touch shared models or worlds.
    * The magnetometer is in the pinned PX4 tree's `x500_base` model. P9 already serves its own vehicle model
      (`x500_depth`, V0b C3) from the run, so F3 might be done on a P9-owned copy instead. That would change the P9
      package. F3's vertical-component problem (§5) is not re-examined here.
      **Correction (§10):** the flag belongs to the Magnetometer system (server.config), not the model.
  * **H4:** amend E-10. Not recommended (§8).
* **M3 stays stopped (P9-C9).**

## 10. H3 assessed (2026-12-06)

Assessed at the operator's request ("Assess H3 options"). It was read-only: nothing was launched, built or changed, and
no threshold was touched. Sources:
* the pinned PX4 tree (v1.17.0);
* the installed gz-sim (8.15.0, `ros-jazzy-gz-sim-vendor` 0.0.13). Its magnetometer plugin has both `use_units_gauss`
  and `use_earth_frame_ned`;
* gz-sim's `src/systems/magnetometer/Magnetometer.cc` on the gz-sim8 branch, and PX4's `GZBridge.cpp` on its main
  branch (both read from GitHub).

### What E-10 can tolerate

This is diagnostic only and credits nothing. The ten recorded V2 flights (r1, r2) were re-evaluated with every track
turned back as in §8, except for a fixed residual heading error that was left in. The evaluator's `tracking()` is
unchanged.

| Residual left in (NED, + = the current offset's direction) | Position p95 | E-10 met |
|---|---|---|
| 0 (§8) | 0.044–0.062 m | 10/10 |
| ±0.25° | 0.057–0.108 m | 10/10 |
| ±0.35° | 0.071–0.130 m | 10/10 |
| −0.5° | 0.103–0.145 m | 10/10 |
| +0.5° | 0.115–0.165 m | 7/10 |
| +0.84° (F3 + F6 below) | 0.194–0.246 m | 0/10 |

**E-10 needs PX4's heading within about 0.35–0.5° of truth.** The tracks reach 15 m, where 0.01 rad is 0.15 m. So
any route must make the sensed field agree with PX4's own table to within a few tenths of a degree, because EKF2
always uses that table (§9).

### The options

**F6 alone (patch the gz bridge's mapping; gz unchanged) cannot work.**
* With `use_earth_frame_ned` true, gz-sim puts the north, east and down components on the world's x, y and z axes,
  then turns them into the body frame. Its output is the body field of a mirror-image world.
* Any fixed remapping either keeps the field turning correctly with the heading and keeps the mirror, or removes the
  mirror and breaks the turning. The map needed changes with the heading: it is a rotation by 90° − 2ψ.
* PX4's main branch agrees. It keeps the current mapping for this "legacy" output and warns that the heading will be
  wrong.

**F3 alone (the gz frame flag) makes it worse.**
* `use_earth_frame_ned` is a parameter of the Magnetometer *system* (server.config), not of the vehicle model.
  * §5 and §9 placed it in the model files; that was wrong.
  * The pinned server.config loads the system with no parameters, so the default (true) applies.
* Set to false, the field is in true east-north-up axes. v1.17's bridge (x = −y, y = −x, z = z) then reports it
  turned by 90°, with the vertical reversed.
  * With `use_units_gauss` false as well, it also reports tesla as gauss, so the field is 10⁴ times too weak.

**F3 + F6 together (PX4 main's fix) gives the true field, but not E-10.**
* **The fix:** gz-sim with both flags false, plus the bridge from PX4's main branch, which maps FLU tesla to FRD gauss:
  (x, −y, −z) × 10⁴.
* **It leaves the gap between the two tables.** The sensed declination becomes +2.56° (gz's table), and EKF2 still
  uses +3.41° (PX4's). That leaves 0.84°, and E-10 is predicted unmet in 10/10 (above).
* **What it would take:**
  * a second, P9-only PX4 build with the patch. The bound build stays untouched (B1).
  * a new MC-overhead benchmark for that exact build. P3's runtime identity requires one, and P9 now binds P5's run.
  * separate build selection, so that P8's verification inside the P9 candidate still finds P8's build.
  * a P9-owned server.config, and a contract amendment.
  * Removing the 0.84° on top of that would also need a location where the two tables agree.

**F5 (move P9's worlds) is predicted to remove the offset.**
* **Where.** With the mirror in place, EKF2 is right where −D_gz = D_px4. On the world's latitude that is
  **47.397971° N, 1.604092° W** (765 km west): PX4 +0.5999°, gz −0.5999°.
  * The same tables give 5.9696° at the present location, which is exactly the study's prediction (§3).
* **The rest of the field agrees there too.**
  * Inclination: gz 62.36°, PX4 62.48°. At the present location it is 63.25° against 63.16°.
  * Strength: gz 0.472 G. EKF2's default check tests strength only, with a 0.2 G tolerance.
* **Why the heading should hold in flight.** The table field that the in-flight alignment seeds is the field sensed.
  So nothing pulls the heading, unlike F1 and H1. The study's ground residual at the present location has sd 0.07°.
* **What changes:**
  * `p9_flight_assets.world()` sets the generated worlds' latitude and longitude. The pinned base world, the V0b
    pins and every P2–P8 world are unchanged.
  * `P9_PX4_PARAMS` goes back to PX4's defaults (the readback can check the defaults), and tests.
  * Not changed: the 17-file package and so the V1 record r3 (it binds the package, parameters and specs, not
    worlds), the specs (no location in them), and PX4 and gz.
  * The world hashes change, so a new V2 candidate follows.
* **Limits.**
  * It cancels two defects at one place rather than removing either. It holds only near that location, which all P9
    worlds share.
  * P9's GNSS reference differs from P3–P8's. P9 makes no comparison with P8 (contract §1).
  * Its in-flight residual is unmeasured at the new location. The V2 flights would measure it.

**F2b (PX4's simulated magnetometer instead of gz's) is predicted to be exact anywhere, but changes the vehicle.**
* `sensor_mag_sim` builds the field from PX4's table at the ground-truth position and attitude. The gz bridge publishes
  both ground truths.
* Its device ID equals gz's (§9), so the gz magnetometer would have to be removed from a P9-owned copy of
  `x500` / `x500_base`. P9 already serves its own composed vehicle (V0b C3).
* **Costs:**
  * The V0b C3 vehicle identity changes.
  * The simulated noise is 0.02–0.03 G per axis, far above the gz sensor's (`stddev` 0.0001 per axis in
    `x500_base`). Its effect on the heading is unmeasured.
  * `SENS_EN_MAGSIM` 1 is set through the runner's environment, which PX4 applies before `px4-rc.simulator` starts it.

| | Heading predicted | Changes | Re-validation | Main risk |
|---|---|---|---|---|
| F6 alone | wrong (mirror stays) | PX4 build | — | cannot work |
| F3 alone | 90° off | server.config | — | cannot work |
| F3 + F6 | 0.84° off | PX4 build, benchmark, server.config, contract | build, benchmark, V2 | E-10 predicted unmet |
| **F5** | **≈ 0** | P9 world generation, runner parameters | new V2 candidate, V2 flights | in-flight residual unmeasured |
| F2b | 0 by construction | P9 vehicle model copy, runner parameters | V0b identity, V2 candidate and flights | noisier magnetometer, vehicle change |
| H4 | — | contract | — | relaxes a limit; not recommended |

**Recommendation: F5.** It is the smallest change and touches no PX4, gz, model or P2–P8 file. It also rests on the
best-tested part of this work: the table model, which predicted 367 flights to within 0.015° on average (§3).
* Unlike F1 and H1, it does not depend on how EKF2 handles its parameters. EKF2 runs with its defaults, as in P3–P8,
  so the P2 lock is as before.
* **The weak point** is the in-flight heading at the new location, which only flights can show. If E-10 is unmet
  again, M3 stops again (P9-C9).
* **F2b** is the fallback if F5 fails.
* **The path, each step separately authorized:**
  1. the decision;
  2. the offline code and tests;
  3. a new V2 candidate;
  4. the 5 V2 flights and the V2 record r4.

**M3 stays stopped (P9-C9).** Nothing here is authorized.

**Decision: F2b CHOSEN by the operator on 2026-12-06 ("Choose F2b"),** in place of the F5 recommended above. The
operator wants a fix that does not depend on location.
* The change is specified in the V2 design §17.
* While writing it, a smaller route was found. The gz magnetometer is silenced by leaving gz's Magnetometer system
  out of a P9-owned server.config, so no copy of the vehicle model is needed and the V0b C3 identity is unchanged.
* Steps 2–4 each need their own authorization.
* **Step 2 written and tested offline on 2026-12-06 ("Authorize step 2"; V2 design §17).** 209 tests pass, and the
  package `60761030…` is unchanged. The candidate will bind the derived server.config `dbb151d3…`. Next: a new V2
  candidate, which needs its own authorization.
* **The V2 candidate with F2b was FROZEN on 2026-12-06 (`7e51333e…`; V2 design §18).** The V2 flights need their own
  authorization.
* **F2b flown on 2026-12-06 (V2 design §19): the heading offset is gone.**
  * The stack's heading is within −0.26° to +0.34° of truth on average, in all five V2 flights. It was −5.7° in r1
    and −3.2 to −3.8° with F1.
  * E-10 is met in every flight (position p95 0.056–0.085 m).
  * The V2 record r4 did not pass, for reasons other than the heading: RTF under 0.95 in all five flights (V2-7), and
    a Gazebo cleanup kill in V2-D4 (V2-0).
