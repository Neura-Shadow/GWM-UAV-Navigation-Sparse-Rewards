# P9 E-10 coverage fix (draft): count an obstacle only inside the lidar's declared range

**Status: ADOPTED by the operator (2026-12-05, "Adopt the fix", in answer to "Adopt the coverage fix and compile r3
on seed 7791?"), as drafted.** Drafted at the operator's request ("Draft the coverage fix", 2026-12-05) after the V1
record r2 did not pass on E-10 ([V2 design](v3_sim_p9_v2_plan.md) §9). Sections 1 to 6 and 8 are the draft as
adopted; §7 is carried out as written, and its outcome is in §9.
* The measurement accepted with M2 (`p9_tracking_accuracy.py` `c5ca26c5…`) is what V1 r1 and r2 ran. Both records
  stay as written: r1 passed (accepted with M2), and r2 is **NOT PASSED**.
* No seed was drawn while drafting. The study (§5) reran only the two held-out sets already used (7771, 7781).

## 1. The finding

The V1 record r2 (`docs/evidence/v3_sim_p9_v1_record_r2.json`, `c9ecb41c…`, seed 7781) failed item 2 on one
confirmation. Family D1 and ALL had a largest confirmation of **1.2 s** against E-10's 1.0 s. The p95 errors were
within the limits. The tracker, fusion, parameters and measurement are byte-identical to M2's.

The miss comes from one scenario, `V1-D1-4`. A 0.4 m obstacle rests at (3.4, −10) until 58.07 s, then crosses
y = 0 northward at 0.3 m/s. V1's sensor is open-loop: it moves as the nominal vehicle (the 360° scan, then 0.2 m/s along
y = 0) whatever the obstacles do, so it drives straight through the obstacle. The read-only replay and the study (§5)
show:

| sim s | surface distance (centre distance − 0.4 m) | the M2 rule | the drafted rule | track |
|---|---|---|---|---|
| 90.7–90.8 | 0.07, 0.03 m | counted | not counted | |
| 90.9–91.9 | −0.003 to −0.36 m (sensor inside) | counted | not counted | |
| 92.0 | −0.40 m (the centre on the sensor) | not counted | not counted | |
| 92.1–93.1 | −0.36 to −0.003 m (sensor inside) | **counted: E-10's clock starts at 92.1** | not counted | BLIND (no returns) |
| 93.2 | 0.03 m | counted | not counted | BLIND |
| 93.3 | 0.07 m | counted | not counted | **CONFIRMED: 1.2 s under the M2 rule** |
| 93.4 | 0.10 m | counted | **counted: the clock starts, already confirmed (0.0 s)** | CONFIRMED |

The 1.2 s lies entirely in the time when the sensor is inside the obstacle, or within 0.1 m of its surface. The real
lidar returns nothing there. A real vehicle could not be there either: it would be in contact.

## 2. What the contract says

* **E-10** (contract §4): *"For an obstacle within 15 m and in lidar coverage: confirmed within 1.0 s; …"*.
* **E-8** declares the lidar's blind zones: *"the rear 91° sector (outside ±134.5°), < 0.1 m, > 30 m, and everything off
  the beam plane"*. The bound parameters carry it as `contract_derived.blind_zones`: `lidar_half_angle_rad` 2.347468,
  `lidar_range_m` [0.1, 30.0].
* The tracker's own coverage test (`tracker.py` `_in_coverage`, for S3's blind-zone keep) uses the same range,
  `lo ≤ range ≤ hi`, from the same parameter.

So "in lidar coverage" excludes the < 0.1 m zone. The M2 measurement checked three of E-8's four limits and the
occlusion, but not the minimum range:

| Limit | V1 `visible()` (M2) | V2-5 `tracking()` (M3 code) |
|---|---|---|
| within 15 m (E-10) | yes | yes |
| inside ±134.5° | yes | yes |
| not occluded (the first surface toward its centre is its own) | yes | yes |
| ≥ 0.1 m (E-8) | **no** | **no**, except the sensor inside it |

V2-5 already excluded a sensor inside the obstacle, because its ray geometry (C6's `ray_circles`) needs a positive
range. It still counted an obstacle with its surface 0–0.1 m away. V1's ray check (`hit > rng − r − 0.05`) passed when
the sensor was inside, because then the ray hits nothing (`hit` is infinite).

## 3. The defect

The defect is in the measurement, not in the tracker. During 92.1–93.3 s the tracker did what the contract asks: with no
returns from the obstacle, the track was BLIND (S3). It confirmed again 0.07 m outside the surface, as soon as the
obstacle's points came back. The measurement started E-10's 1.0 s clock in a state that E-10 does not cover.

The missed limit is not changed, the tracker is not changed, and the sample is not changed. The fix makes the
measurement count what E-10 says, using the range the contract declares.

## 4. The fix (drafted; working tree only)

**Rule.** An obstacle counts for E-10 only while its surface toward the sensor, along the line to its centre, is at
least `blind_zones.lidar_range_m[0]` (0.1 m) away: `‖c − s‖ − r_o ≥ 0.1`. This also excludes a sensor inside the
obstacle (`‖c − s‖ − r_o < 0`). The line to the centre is the ray both measurements already use for the occlusion check;
a beam along it would return `‖c − s‖ − r_o`, which the lidar drops below 0.1 m.

| File | Change |
|---|---|
| `simulation/px4_gazebo_p9/v1/p9_tracking_accuracy.py` | `visible()`: also not counted when `rng − radius < limits["lidar_range_m"][0]`; docstrings |
| `simulation/px4_gazebo_p9/validation/p9_v2_evaluate.py` | `tracking()` (V2-5): the same condition; module docstring |
| `simulation/px4_gazebo_p9/validation/test_p9_v1_record.py` | `test_e10_counts_an_obstacle_only_inside_the_lidar_range`: the bound minimum is 0.1 m; counted at 3.0, 0.15 and 0.11 m from the surface; not at 0.09, 0.05 and 0 m, nor with the sensor inside (−0.2, −0.4 m) |
| `simulation/px4_gazebo_p9/validation/test_p9_v2.py` | `test_e10_counts_an_obstacle_only_inside_the_lidar_range`: a synthetic V2-D1 flight with the track BLIND until 99.6 s and the sensor 0.05 m, 0 m or −0.1 m from o1's surface until 99.5 s. The interval starts at 99.5 s (latency 0.1 s, met). At 0.15 m it starts at 98.0 s (latency 1.6 s, not met), so the rule reaches no further than 0.1 m |
| `diagnostics/p9/p9_e10_coverage_study.py` | the study of §5 (diagnostic; not part of any candidate) |

**Unchanged:** E-10's limits (1.0 s, 0.15 m, 0.10 m/s, 0.10 m, 15 m) and every other threshold; the bound parameters and
the approved specs (`83037c29…`); the tracker, fusion and the whole package (`ros2_ws/src/gwm_dynamic_navigation`,
hash `60761030…`, 17 files); the V1 gate (`e10_gate`). No threshold is set or relaxed: the 0.1 m is the contract's
declared lidar range, read from the bound parameters.

**Checked offline, on the working tree:**
* the P9 suite: 162 tests (the 160 of 4d697aa and the 2 above), all passing;
* `p9_nodes.py check`: ok;
* the specs: canonical `83037c29…`, nothing differs.

## 5. Diagnostic study: before and after, on the two used samples

`diagnostics/p9/p9_e10_coverage_study.py` (tool `2742b51b…`) was run once while drafting, in 253 s. It wrote
`docs/evidence/v3_sim_p9_e10_coverage_study.json` (`faccc485…`) by exclusive create. It draws no seed. It rebuilds
the two held-out sets already used, with the bound generator, and runs the E-10 measurement on each of the 26 measured
scenarios twice:
* with the M2 rule (a verbatim copy of the accepted `visible()`);
* with the drafted rule (the working-tree `p9_tracking_accuracy.py`, `c5669af5…`).

Both runs then go through the record's own gate (`p9_v1_record.e10_gate`).

| | r1: seed 7771 (M2 record `e57e3957…`, passed) | r2: seed 7781 (`c9ecb41c…`, not passed) |
|---|---|---|
| Held-out set rebuilt = the one the record bound | yes (`49ddebf4…`) | yes (`e4d20552…`) |
| M2 rule reproduces the record's tracking file | **yes, every family exactly** | **yes, every family exactly** |
| E-10 gate, M2 rule | passed | not passed (`ALL`, `D1`: confirmation) |
| E-10 gate, drafted rule | passed | passed (diagnostic only; see below) |
| Largest confirmation (ALL) | 0.4 → 0.4 s | **1.2 → 0.4 s** |
| Confirmations (ALL) | 64 → 66 | 64 → 69 |
| Error samples (ALL) | 10,160 → 10,024 | 10,549 → 10,422 |
| p95 position / velocity / radius (ALL) | 0.0700 / 0.0266 / 0.0004 → 0.0698 / 0.0263 / 0.0004 | 0.0702 / 0.0295 / 0.0004 → 0.0697 / 0.0294 / 0.0004 |
| Ticks no longer counted | 169 in 13 scenarios: 110 with the sensor inside, 59 at 0–0.1 m | 186 in 12 scenarios: 121 inside, 65 at 0–0.1 m |

Per family, the largest confirmation before → after (and the ticks no longer counted):

| Family | r1 | r2 |
|---|---|---|
| D1 | 0.4 → 0.4 s (30) | **1.2 → 0.4 s** (35) |
| D2 | 0.4 → 0.4 s (42) | 0.4 → 0.4 s (9) |
| D3 | 0.4 → 0.4 s (72) | 0.4 → 0.4 s (77) |
| D4 | 0.3 → 0.3 s (0) | 0.3 → 0.3 s (0) |
| D5 | 0.4 → 0.4 s (25) | 0.4 → 0.4 s (65) |

**What it shows:**
* With the M2 rule, the study reproduces both records exactly. The comparison therefore isolates the rule.
* The fix removes r2's one miss (`V1-D1-4`: 1.2 → 0.0 s) and changes nothing else materially. No confirmation grows
  beyond 0.4 s. The p95 errors (all samples, per family) move by at most 0.0105 (r2 D3 velocity: 0.0914 → 0.0809); every other change is at most
  0.0042.
* The fix is not only more lenient. In V1, an obstacle that leaves coverage and comes back starts a new interval, which
  must be confirmed within 1.0 s again. Coming out of the < 0.1 m zone now starts such an interval. This adds 2
  confirmations in r1 and 5 in r2, each at most 0.3 s.
* D4 (the rear approaches, at 2.0 m lateral offset) is untouched: no obstacle comes near the sensor.
* The nominal sensor passes through obstacles often: 13 and 12 of the 26 scenarios. Only r2's V1-D1-4 produced a miss.

**What it does not show.** r2 passing under the drafted rule is **not evidence** that V1 passes. The rule was found on
the r2 sample, so that sample cannot test it (the held-out discipline of the V1 record). Only a fresh seed can decide
(§7, r3). r1 is shown to stay passed under the drafted rule. Its acceptance with M2 rests on the M2 rule and is not
changed.

## 6. What the fix does not exclude

* **Contact states inside the lidar's range still count.** The open-loop sensor still passes within `r_body` (0.39 m)
  of an obstacle's surface, where a real vehicle would be in contact. Under the drafted rule these ticks still count,
  because the lidar sees the obstacle there and E-10 as written covers it:
  * r1: 176 of 14,649 counted ticks (1.2 %);
  * r2: 202 of 15,396 (1.3 %);
  * the nearest counted surface is 0.10 m in both.

  None causes a miss in either set. Excluding them (surface < `r_body`) would be a rule the contract does not state. It
  is **not drafted** and not recommended. It is listed only so the operator can see the remaining gap between the
  open-loop measurement and a reachable state.
* **Part of the obstacle may still be in range.** The rule uses the surface on the line to the centre. When that is
  under 0.1 m but the sensor is outside the obstacle, beams toward its flanks can still return 0.1 m or more. These
  ticks are not counted: 59 in r1 and 65 in r2.
* **V2-5.** The V2 flights are closed-loop. The V2 worlds keep every footprint at least R + 1.0 m from the hover point
  (contract §6 V2). On the offline rig, the V2-D3 script's smallest hold margin was 3.14 m. A surface within 0.1 m of
  the lidar would therefore be a contact, which is already a failure. The change affects nothing flown so far: no V2
  flight exists.

## 7. If the operator adopts it

Adoption (for example "Adopt the coverage fix") would authorize steps 1 to 3. Step 4 stays separately authorized, as
before.

1. **Commit the fix as drafted:** the code, tests, study and its output, and this document marked ADOPTED. The V2
   design §9 and the contract's §13 item 4 are updated. The M2 report, the M2-accepted V1 record r1 (`e57e3957…`) and the
   r2 record (`c9ecb41c…`) are not changed. r2 stays NOT PASSED as the record of the rule it ran.
2. **V1 compiler revision r3** (`v1/p9_v1_record.py`):
   * `REVISION = "r3"`;
   * `PREVIOUS` = the r2 record (named with its sha256, as r2 names r1);
   * 7781 added to `USED_SEEDS`;
   * item 2 also binds the E-10 measurement's own sha256 (`p9_tracking_accuracy.py`), so the record shows which rule
     it ran;
   * `p9_manifest.OFFLINE_RECORDS["V1"]` points to `docs/evidence/v3_sim_p9_v1_record_r3.json`;
   * the revision test asserts the r3 paths.
3. **Compile r3 once on a fresh seed.** The proposed seed is **7791**: it is not in `USED_SEEDS` and no study has used it.
   This is checked again before compiling. The compile takes about 4–5 minutes. As in r2, the tests and the static
   replay run first, so a failure there consumes no seed. The package is unchanged, so r3 binds the same package hash
   (`60761030…`).
4. **Then:**
   * **If r3 passes,** M3 resumes where it stopped: the build of the M3 package, then the V2 candidate and the V2
     flights. Each needs its own authorization.
   * **If r3 fails any gate, E-10 included,** M3 stops and the result is reported (P9-C9). No other seed is drawn, and
     the measurement is not changed again.

**If the operator does not adopt it,** the working-tree changes are reverted. r2 stands as NOT PASSED and M3 stays
stopped.

## 8. Files

As drafted (committed with the adoption, §9):

| File | State |
|---|---|
| `docs/v3_sim_p9_e10_coverage_fix_draft.md` | new (this draft) |
| `simulation/px4_gazebo_p9/v1/p9_tracking_accuracy.py` | modified (§4) |
| `simulation/px4_gazebo_p9/validation/p9_v2_evaluate.py` | modified (§4) |
| `simulation/px4_gazebo_p9/validation/test_p9_v1_record.py` | modified: one test added |
| `simulation/px4_gazebo_p9/validation/test_p9_v2.py` | modified: one test added |
| `diagnostics/p9/p9_e10_coverage_study.py` | new |
| `docs/evidence/v3_sim_p9_e10_coverage_study.json` | new (the study's output, written once) |

## 9. Outcome of the adoption (2026-12-05)

§7 steps 1 to 3 were carried out as written:
* **Step 1.** The fix was committed as drafted, together with steps 2 and 3, in one commit.
* **Step 2.** The compiler was revised to r3. Before compiling, the changed tests passed: 52 in the V2, V1-record and
  runtime files.
* **Step 3.** Seed **7791** was checked as unused and r3 was compiled once with it. The compile took 4 min 32 s.

**The V1 record r3: PASSED** (`docs/evidence/v3_sim_p9_v1_record_r3.json`, sha256 `ee8d6f40…4130`):

| | |
|---|---|
| revision | r3; previous: r2 `c9ecb41c…` |
| package | `60761030…`, 17 files, unchanged |
| compiler | `9220536b…` |
| E-10 measurement | `p9_tracking_accuracy.py` `c5669af5…`, the rule the study ran |
| held-out set | seed 7791 (now used), 31 scenarios, 26 measured, `5c7bf544…` |

| Item | Result |
|---|---|
| 1 tests | 162 passed |
| 2 E-10 | **met in every family and ALL** (`v3_sim_p9_v1_tracking_r3.json`, `b9c36a09…`) |
| 3 static replay | passed |
| 4 D7 | descriptive, unchanged |
| 5 closed loop | descriptive (`v3_sim_p9_v1_closed_loop_r3.json`, `380c2e95…`): 32/32 goals, no `no_safe_action`, smallest dynamic clearance 1.044 m |

Item 2 in detail:

| Family | Samples | Confirmations | Largest confirmation | p95 position / velocity / radius |
|---|---|---|---|---|
| D1 | 3,067 | 16 | 0.4 s | 0.0680 m / 0.0281 m/s / 0.0004 m |
| D2 | 1,636 | 12 | 0.4 s | 0.0692 / 0.0304 / 0.0004 |
| D3 | 1,528 | 9 | 0.4 s | 0.0684 / **0.0799** / 0.0003 |
| D4 | 1,252 | 8 | 0.3 s | 0.0694 / 0.0313 / 0.0003 |
| D5 | 3,121 | 23 | 0.4 s | 0.0696 / 0.0255 / 0.0005 |
| ALL | 10,604 | 68 | 0.4 s | 0.0688 / 0.0291 / 0.0004 |

The limits are 1.0 s, 0.15 m, 0.10 m/s and 0.10 m. The smallest margin is D3's velocity p95: 0.0799 against 0.10 m/s.
D3 also had the largest velocity p95 in r1 and r2 (0.0307 and 0.0914 under the M2 rule; 0.0265 and 0.0809 under the
drafted rule, §5).

The manifest now binds r3 (`OFFLINE_RECORDS["V1"]`). M3 resumes at the build of the M3 package, which, like every later
M3 step, needs its own authorization (§7 step 4).
