# v3-SIM P9-M3: the V2 design (world and truth validation, 5 flights)

**Status: DESIGN APPROVED by the operator on 2026-12-05 ("Approve V2 design"), with I-V2-1 to I-V2-5.** Prepared with
"Prepare V2 design". The approval authorizes the offline code and tests of §5 only; nothing is built, frozen or run.
**§5 is implemented offline (§9). The V1 record r2 did NOT pass (E-10, §9), so M3 stopped (P9-C9). The operator
adopted the E-10 coverage fix ([draft, adopted](v3_sim_p9_e10_coverage_fix_draft.md); "Adopt the fix"), and the V1
record r3 on the same package PASSED (§9).** No candidate can be frozen without a passing V1 record on the current
package. **The M3 package is BUILT (§9; "Authorize the build"), and the V2 candidate is FROZEN (§9; "Authorize V2
candidate"): manifest `e2d28887…`. The 5 V2 flights were flown ("Authorize V2 flights"), all valid, but the V2
record did NOT pass. E-10 is unmet because PX4's heading estimate is about −0.10 rad off truth (also in P7 and P8),
so M3 stopped (P9-C9; §9). The operator decides.** The offset's cause is identified (F-HD-1,
[findings](v3_sim_p9_heading_offset_findings.md); "Investigate the offset"): the simulator's magnetometer frame mirrors
the declination, and EKF2 adds its own. **The operator chose F1 ("Choose F1", §10):** EKF2 is given the simulator's
declination in P9's flights. **The step-2 code is written and tested offline (§10, "Authorize step 2")**; the five recorded flights re-evaluated with it meet V2-0 and V2-3, not V2-5 (diagnostic only). **F-V2-4 was investigated (§11), and G1 was
chosen. The V2 candidate with F1 is FROZEN (`2937b0da…`, §12). Its 5 V2 flights were valid, but the V2 record r2 did
NOT pass. F1 was applied, yet the heading is still about −0.06 rad off truth, and E-10 is unmet in all five flights.
M3 stopped again (P9-C9; §13).** The residual was investigated (findings §8). F1's parameters do not take effect in
PX4 v1.17, and E-10's failure is the rotation alone. **The operator chose H1 ("Choose H1", §14):** the magnetometer
sets only the initial heading, with the simulator's declination. **The step-2 code is written and tested offline (§14,
"Authorize step 2"), and the V2 candidate with H1 is FROZEN (`95ccfc54…`, §15). Its V2 flights STOPPED after the
first (§16): H1 left the frozen P2 controller without its estimator reference, and did not correct the heading. The
V2 record r3 did NOT pass. M3 stays stopped (P9-C9).** **The operator chose F2b ("Choose F2b", §17):** PX4's
simulated magnetometer, built from PX4's own table, is the only magnetometer. **The step-2 code is written and
tested offline (§17, "Authorize step 2"), and the V2 candidate with F2b is FROZEN (`7e51333e…`, §18). Its 5 V2
flights were all valid (§19). E-10 and E-11 are MET in every flight, and F2b removed the heading offset. The V2 record
r4 still did NOT pass: RTF was 0.914–0.945, under V2-7's 0.95, in all five flights, and V2-D4 had a Gazebo cleanup kill
(V2-0). This is not a P9-C9 stop. The operator decides.** The RTF loss was investigated (§20): the host ran about
23 % slower per unit of work for the whole sequence. F2b's own cost is not visible. V2-D4's cleanup kill was
investigated (§21). It is a random hang in Gazebo's own SIGINT shutdown (7 of 414 runs since P6, in other worlds too),
not a property of D4. **K1 with N2 is chosen, and its offline step is written (§22):** record revision r5, and the
runner records a Gazebo hang before the kill. The V2 candidate for r5 is FROZEN (`c6a8964c…`, §23). **Its 5 flights
were all valid, with RTF 0.974–0.979 and E-10 met, but V2-D1 and V2-D2 ended early on the P2 controller's
`observation_gap` abort (F-V2-9). So record r5 is NOT PASSED: E-11 is unmet there, and M3 is stopped (P9-C9, §24).**
F-V2-9 was investigated (§25): WSL's disk blocked every writer at once, and the P2 controller stopped inside a write
of its own rosbag for longer than P2's 0.2 s rule allows. P7's two aborts were the same event. **The operator chose W1
(§25): re-fly unchanged, as V2 record r6. The r6 step is written (§25, "Authorize r6 step"), and the V2 candidate
for r6 is FROZEN (`ab38d1e6…`, §26).** **Its V2 flights STOPPED after V2-D3 on a safety event (§27).** The disk
stall of F-V2-9 came back in V2-D1 and V2-D3. In D3 it ended on P2's freshness rule, so P2 sent no LAND. PX4's
offboard-loss failsafe then flew RTL and landed the vehicle at home with no contact, which the frozen classification
counts as a safety event. RTF was 0.890–0.950. **Record r6 is NOT PASSED, and M3 stays stopped (P9-C9).** **The operator
chose Y1 (§27):** end the host's episode, then re-fly unchanged as V2 record r7. **The r7 step is written (§27,
"Authorize r7 step"), and the V2 candidate for r7 is FROZEN (`7bcd4783…`, §28).** **The host was diagnosed read-only
before any change (§29):**
* No measurable Defender, Search or backup involvement, and no CPU throttling.
* Memory pressure on the host and in the VM.
* Docker Desktop's Kubernetes shares the VM (7.5 GB) and the D: drive, and its disk path showed latency events of
  40–90 ms.

The recommended minimum preparation is to quit Docker Desktop and run `wsl --shutdown`, with no Defender exclusion
and no Windows restart. **The operator chose it (§30).** Docker Desktop was already quit, and WSL was shut down and
restarted. **But the quiet-host check found the host not quiet:** Docker Desktop and its Kubernetes started again
33 s into the check, launched outside this session. The host's available memory then fell to 14 MB, and the guest's
I/O was fully stalled for 24 s of 180. **On the operator's yes, Docker Desktop was quit again and WSL restarted, and
the recheck found the host quiet:** guest I/O fully stalled for 268 ms in 180 s, and 12.5–14.8 GB available on the
host. Between the checks, Windows Update installed WSL 3.0.5.0 (kernel 6.18.54.1 to 6.18.58.1), so r7 would be the
first P9 flights on it. **The r7 flights were authorized and flown (§31): 5/5 valid, with E-10 and E-11 met in every
flight and no disk stall.** But RTF was 0.919–0.943 in all five, under V2-7's 0.95 (F-V2-10). This was not the host's
speed: its index was the fastest yet, and CPU per simulated second fell. V2-D3 also had one perception frame over
P4's 0.090 s limit (F-V2-11). **So record r7 is NOT PASSED**, but not a P9-C9 stop. **The operator chose Z1, a
read-only investigation (§32).** It found that RTF is lost waiting for the lidar's render, in the step after each
scan; that wait explains the RTF of all 28 V2 flights (r = −0.998). In r7 the render waited longer on the fastest
host with the least Gazebo CPU; why it waited is not determined. F-V2-11 was a one-off cost in the perception
process. **The operator chose Q1 (§33).** Preparing it showed that the flights render on the host's GPU through
D3D12, not in software as §32 first said (corrected there), so Q1's settings would not test the cause; nothing was
launched. A read-only study then found that the depth camera alone (134 flights of P6–P8, the same GPU) never made
Gazebo wait, so the wait is the lidar's render on the GPU path. **The operator chose Q1′ (§34) and authorized its
Gazebo-alone measurement (§35).** As flown, Gazebo alone reproduced the flights' wait. Neither sensor alone waited.
With both sensors, a render step took about 4 ms while the GPU was in P5, and about 8.5 ms while it sat in its lowest
power state, P8. The NVIDIA driver chose P8 for 63 % of one run and 35 % of the next. So V2-7 depends on the GPU's
power management, not on P9. **The operator chose R1 (§36):** the operator sets the NVIDIA driver's "Prefer maximum
performance", and a short re-measurement, separately authorized, checks it before any re-fly. **The check (§37)
did not meet its rule.** The GPU was still in P8 27 % of the time, and the excess was 25–28 ms per simulated second
(rule: at most 17.2). No re-fly follows; the operator decides the next means. **The operator chose R2; it was
assessed before any change and withdrawn (§38):** no lidar rate keeps the two sensors' renders apart, and the one
de-phased lidar ever measured (V0's 10 Hz) lost the most RTF. **The operator then locked the GPU's clocks (R3) and
authorized one check (§39): it met the rule.** No P8 sample was taken, the excess was 0.38–0.53 ms per simulated
second, and RTF was 0.9999 in both settings. No re-fly is started; the operator decides. **The r8 step was then
written with R3 as the host baseline (§40):** the V2 sequencer checks the lock, mains power and Docker Desktop before
the sequence and before each flight; each V2 flight records the GPU; and the V2 record revision is r8. **The V2
candidate for r8 was then frozen (§41), and the quiet-host check found the host quiet (§42).** **The r8 flights
(§43): V2-1..V2-7 met in all five, RTF 0.998, but record r8 is NOT PASSED** on V2-0: the r8 step's own GPU recorder
ran inside the flight's process set, and P3's RGB-absence check counted it as an unowned process (F-V2-12). Not a
P9-C9 stop. **The operator chose T1, and the r9 step was written (§44):** the runner is back to r7's file, and the
sequencer records the GPU outside the flight's namespace. **The V2 candidate for r9 is frozen (§45, `435a867f…`),
and the host was prepared and checked quiet (§46).** **The r9 flights (§47):** 5/5 valid. D1, D2, D4 and D5 met
V2-0..V2-7, so T1 removed F-V2-12. In V2-D3 the stall of F-V2-9 came back: a 0.36 s guest-wide write stall ended in
P2's `observation_gap` abort before the first stop. P2 landed the vehicle and no safety event occurred, but E-11 is
unmet there. **So record r9 is NOT PASSED, and M3 is stopped (P9-C9).** **The operator chose U1, and the r10 step
was written (§48):** the next re-fly is unchanged, as V2 record r10. **The V2 candidate for r10 is frozen (§49,
`0d0117e7…`), and the host was prepared and checked quiet (§50).** The check also found the guest's wall clock
stepped about every 32 s, because the Windows clock is about 0.44 s behind NTP; r8's D4–D5 and r9's D2–D5 already
flew with it. **The r10 flights (§51):** 5/5 valid. D1, D2, D4 and D5 met V2-0..V2-7. In V2-D3 the stall of F-V2-9
came back: a 0.215 s guest-wide write stall ended in P2's `observation_gap` abort before the first stop. P2 landed
the vehicle and no safety event occurred, but E-11 is unmet there. **So record r10 is NOT PASSED, and M3 is stopped
(P9-C9).** **The operator chose U2 (§52):** the read-only feasibility study and the design are written
([draft](v3_sim_p9_u2_design.md)). After the operator's replies, revision 2 (§53) uses tmpfs, because ramfs would stop
PX4's logger. It proposes contract amendment A-U2 for FC-5. **The operator approved revision 2 as recommended, A-U2
included, and the code step is written offline (§54): U2, C1's checks and the I/O record in every scope, the
diagnostic scope, and V2 record r11.** The operator masked `systemd-timesyncd` and the 3-minute clock recheck met
(§55). **The V2 candidate with U2 is frozen: `01d1a816…` (§56).** Host preparation is done, with the VM kept running
(§57). **U2's diagnostic ran: DG-0 found no stall, so DG-1 and DG-2 were not flown (§58).** **The r11 V2 flights
stopped after V2-D2: a startup abort, then a crash in the shutdown, then FC-10 `evidence_lost` (F-V2-13). Record r11
is NOT PASSED and M3 is stopped (P9-C9) (§59).** **The operator chose X1; its code step is written offline (§60): P9's
runner guards P3's shutdown before the controller starts (F-V2-13), the sequencer records Windows' counters around
each flight (F-V2-14), and V2 record r12.** **The V2 candidate with X1 is frozen: `e21fab04…` (§61).** Host preparation is done
on boot `37bb7a0c`, held by the keep-alive (§62). **The r12 V2 flights: 5 of 5 valid, every flight met V2-0..V2-7, and
V2 record r12 PASSED (`1ba728d6…`, §63). M3's step 5 is done; the V2 record that H11 requires now passes.**
It is governed by contract `p9-dynamic-fusion-v1` §6 (V2), H11, FC-8, P9-C9 and §13 item 4, with the approved specs
`83037c29…` (the 5 V2 worlds, `V2-D1`..`V2-D5`) and the accepted M2 ([report](v3_sim_p9_m2_code.md)).
* Approving the design authorizes only the offline code and tests of §5. The build, the V2 candidate, the V2 flights
  and every later M3 step each need their own explicit authorization (§8).

## 1. What V2 must show (contract §6)

| # | Contract text | Measured as | Limit |
|---|---|---|---|
| V2-1 | "Run-to-run trajectories repeat (≤ 1 mm)" | each obstacle's truth against its pre-registered trajectory formula, with one constant delay of at most 2 steps (C6's K-1) | ≤ 1 mm (I-V2-2) |
| V2-2 | "Obstacle truth is recorded at ≤ 0.05 s" | the largest interval between truth samples while airborne | ≤ 0.05 s |
| V2-3 | "Both sensors see every obstacle where E-8 says they should": lidar | beams that E-8 places on an obstacle (±134.5°, 0.1–30 m, beam plane, not occluded) and that measure its range within 2 cm (C6's K-3) | ≥ 99 % per flight and obstacle (I-V2-3) |
| V2-4 | the same: depth | depth frames that E-8 says see an obstacle (±36.5°, 0.2–19.1 m or the P3 adapter's lower limit, not occluded) and that see it where it is, within 5 cm (C6's K-4) | ≥ 95 % per flight and obstacle (I-V2-3) |
| V2-5 | "E-10 … holds against truth" | the stack's tracks (decision ledger) against truth, for an obstacle within 15 m and in lidar coverage | confirmed within 1.0 s (every confirmation); p95 errors ≤ 0.15 m, 0.10 m/s, 0.10 m |
| V2-6 | "E-11 … holds against truth" | the braking events of §2's probe, by the M1 braking rule (`specs/p9_braking.py`) on truth | every event: ≤ 0.05 m/s within ≤ 2.5 s and ≤ 0.30 m (A1) |
| V2-7 | "The full-stack cost holds RTF ≥ 0.95 per flight" | the inherited RTF of each flight | ≥ 0.95 |
| V2-0 | (the inherited flight rules) | each flight valid, with no safety event, no safety-unverified item and no integrity stop (the P9 classification, §4) | all 5 |

**Descriptive, credits nothing:** the S2 check of holding at the hover point on the real tracks (the V2 worlds keep
every inflated footprint ≥ 2.4 m away, so it should stay clear: a look for false `no_safe_action`); the RTF margin
over V0b's C3 (RR-P9-5); the goal approach's own braking.

## 2. The V2 flight

The P4 mission is unchanged up to TRANSIT: takeoff, the 360° map scan, the P2 checks. TRANSIT is replaced by a scripted
**V2 mission**; the goal rule, GOAL_HOVER and the landing are again P4's.

| Phase | Simulation time | What the vehicle does |
|---|---|---|
| OBSERVE | from TRANSIT (about 75 s) to **140.0 s** | holds the start (0, 0) at 2.0 m, heading +x (the mission heading of E-8) |
| PROBE | from 140.0 s | 3 legs of 2.0 m along +x at 0.2 m/s (the P4 `apply_action`); after each, HOLD for 6.0 s |
| FINISH | after the third hold | the last 2.0 m to the goal (8, 0), the P4 goal rule, GOAL_HOVER 5 s, landing |

* **The perception path is the full P9 one** (lidar, depth, fusion, tracker; the P9 perception node unchanged), so
  V2-5 and V2-7 measure the stack as V4 flies it. The control node writes one ledger record per tick with the tracks
  and the S2 check of the hold point. Its decisions come from the script, not from `Supervisor9`, and are recorded as
  such (`kind: "v2"`). A supervisor that does not steer would drift into its own timers, so it does not run.
* **The probe** gives E-11 its events: each HOLD directly after NORMAL, with an entry speed ≥ 0.15 m/s, is a braking
  event (the M1 rule, with P9's HOLD in place of P4's HOVER). 3 per flight, 15 in all.
* **140.0 s** is fixed for all five worlds from the approved trajectories (inflated footprint = `r_o` + `r_infl`; Z_c
  is the fence expanded by 1.0 m, x ∈ [−2, 10.5] m, |y| ≤ 4 m):

| World | First obstacle moves (s) | Last inflated footprint in Z_c (s) | Nearest obstacle surface to the hover point (m) |
|---|---:|---:|---:|
| V2-D1 crossing | 74.2 | 113.5 | 4.60 |
| V2-D2 oncoming at 50° | 81.1 | 127.6 | 3.63 |
| V2-D3 stop for 15 s at (5, 0) | 65.5 | 133.6 | 4.60 |
| V2-D4 overtaking, rear-left, y = 3.8 m | 79.2 | 129.7 | 3.40 |
| V2-D5 two crossings | 69.2 | 127.3 | 4.30 |

  The probe starts 6.4 s after the last footprint leaves Z_c, so the vehicle moves only in an empty area. While
  obstacles are present it never moves: it is the "passive vehicle" of §6 (I-V2-1).
* **Length:** about 225 s of simulation per flight. The goal is reached about 126 s after TRANSIT begins, inside the
  inherited 150 s transit deadline. **Wall time, estimated:** about 5 minutes per flight with start
  and evaluation, **about 25–35 minutes for the five**.
* **Retention:** FULL_VALIDATION for all five (V2-3 and V2-4 read every lidar scan and depth frame).

## 3. Evaluation and the V2 record

* **Per flight:** the P9 flight evaluation and classification (as V4), then `p9_v2_evaluate.py` for V2-1..V2-7. It
  reuses C6's K-1, K-3 and K-4 code (imported, unchanged), reading the flight's truth, the lidar recorder's stream
  and the P3 depth stream; E-10 follows `v1/p9_tracking_accuracy.py`'s definitions on the ledger's tracks, at each
  snapshot's acquisition time; E-11 uses `p9_braking.py`'s speed window and limits.
* **The V2 record** `docs/evidence/v3_sim_p9_v2_record.json` (what the P9 manifest requires, H11) binds: the V2
  candidate's manifest hash, the package hash, the five world hashes, each flight's evaluation hash, and
  `summary.passed` (V2-0..V2-7 all met).
* **A later change of the package invalidates V1 and V2** (FC-8): both are done again on the new package.

## 4. Sequence, stops and replacement

* **Order:** V2-D1, V2-D2, V2-D3, V2-D4, V2-D5 (the schedule's list), one attempt each.
* **Stops (inherited):** a safety event, a safety-unverified item or an integrity stop of a flight stops V2 at once
  (FC-5..FC-7 as in V4).
* **Replacement (I-V2-5):** an infrastructure-invalid flight is flown again once, after the fifth; at most 2 in V2; a
  third invalid flight stops V2 (B6 and FC-9 applied to V2).
* **A missed criterion is a result, not a stop:** all five fly, then the evaluation reports. E-10 or E-11 unmet →
  **stop and report** (P9-C9). Any other miss returns to the operator. Nothing is retried automatically.

## 5. Code to write after approval (offline, with tests)

| Where | Change |
|---|---|
| package | `hover9.py`: `P9V2Mission(P9Mission)`, the scripted OBSERVE/PROBE/FINISH and its ledger records; the phase times and lengths of §2 are constants in it (no parameter file changes, so the static replay's bound sources stay as they are) |
| `scripts/p9_nodes.py` | a declared edit: the control node takes `--p9-mode transit|v2` |
| `scripts/p9_manifest.py` | a **V2 candidate** (`stage: "V2"`): binds the V1 record but not the V2 record, the 5 V2 worlds, a development-only Policy A approval, scope `p9-v2-5`; authorization phrase "authorize P9 V2 <sha> running 5 flights". Development and production candidates then require a V2 record on the same package |
| `scripts/p9_runner.py` | V2 items with a V2 candidate only; the V2 mode for the controller |
| `scripts/run_p9_block.py` | the V2 sequencer of §4, as its scope `p9-v2-5` (the same P7-E block functions; written there instead of a separate `run_p9_v2.py`, §9 N-2) |
| `validation/p9_v2_evaluate.py`, `v1/p9_v2_record.py` | §3 |
| tests | the script and its timing against the 5 worlds, the probe's braking events, the candidate stage and its refusals, the sequencer, each criterion on synthetic runs |

The package changes, so **the V1 record is compiled again on the M3 package** with a fresh seed, under a new
revision path (`v3_sim_p9_v1_record_r2.json`); the accepted M2 record `e57e3957…` stays as it is. After the E-10
coverage fix, revision r3 (`v3_sim_p9_v1_record_r3.json`, seed 7791) is the record the manifest binds (§9).

## 6. Interpretations, for approval with the design

| # | Interpretation |
|---|---|
| I-V2-1 | "A passive vehicle hovering in the start zone" holds while any obstacle is in Z_c. The braking probe runs only after every footprint has left Z_c, because a hover has no braking event and E-11 must hold in V2. |
| I-V2-2 | "Run-to-run ≤ 1 mm" is checked per flight against the pre-registered formula (C6's K-1), because the five flights fly five different worlds. Two runs within 1 mm of the same formula differ by at most 2 mm; C6b measured two identical runs at 0.0 mm. |
| I-V2-3 | "Sees every obstacle where E-8 says" uses C6's approved tolerances (K-3 ≥ 99 % of beams within 2 cm, K-4 ≥ 95 % of frames within 5 cm), per flight and per obstacle, inside E-8's declared coverage and without occlusion. |
| I-V2-4 | E-10 is taken per flight (one world per family), at each snapshot's acquisition time, over the ledger's ticks (OBSERVE and PROBE). |
| I-V2-5 | B6's replacement rule (once, at the end, at most 2) applies to V2. |

## 7. Risks

* **The first runtime use** of the P9 nodes, runner, launcher and sequencer. A fault there makes a flight invalid; a
  code fix changes the package, and V1 and V2 then run again.
* **The lidar adds 0.37 kg.** Braking (V2-6) may be slower than the 60 P8 flights' 2.25 s maximum.
* **RR-P9-5:** C3's RTF margin in V0b was 0.0032 without the stack's own cost.

## 8. The M3 order (each step separately authorized)

1. This design (approval).
2. The code of §5 with tests, then the V1 record r2 (offline).
3. The build (`build_p9.sh --build`).
4. The V2 candidate freeze, with a development-only Policy A approval.
5. The 5 V2 flights, then their evaluation and the V2 record.
6. The development candidate and its dry run (V3).
7. The production Policy A and the real freeze.

## 9. Implementation of §5 (offline, 2026-12-05)

Written after the approval; nothing was built, frozen or flown.

| Where | What it does |
|---|---|
| package `hover9.py` | `V2Script` (OBSERVE / PROBE / FINISH of §2, with `Supervisor9`'s deadline, staleness, clearance and `hold_s2` checks before each decision) and `P9V2Mission`, which installs it at TRANSIT. `P9Mission._transit` (ledger, events, `apply_action`, goal rule) is unchanged. |
| `scripts/p9_nodes.py` | the control node's declared edit: `--p9-mode transit|v2` (always given) chooses `P9Mission` or `P9V2Mission` |
| `scripts/p9_manifest.py` | `freeze --stage V2` (development only): the V2 worlds, the V1 record only, scope `p9-v2-5`, no blocks; `authorize-v2` with the phrase of §5; the V2 marker and result paths. Every record the manifest binds must name the current package (FC-8). The V1 record path is now its r2 revision. |
| `scripts/p9_runner.py` | V2 items only with a V2 candidate, its authorization, marker and slot; `-p9v2-` run names; FULL_VALIDATION; `--p9-mode v2` |
| `scripts/run_p9_block.py` | scope `p9-v2-5`: the 5 worlds in the schedule's order, B6 replacement (cap 2), the V2 script check as FC-5, the `p9-v2-result-v1` result (no engineering credit) |
| `validation/p9_v2_evaluate.py` | `script_check` (FC-5) and V2-0..V2-7 per flight, written to `p9/v2-evaluation.json` once |
| `v1/p9_v2_record.py` | the V2 record of §3, compiled once after the flights |
| `validation/p9_evaluate.py` | an oracle-less world gives null N inputs (see N-8) |
| `v1/p9_v1_record.py` | revision r2: new output paths, seed 7771 marked used, the M2 record named as previous |

**Notes on how the text of §1–§5 is implemented** (they make no criterion weaker):
* **N-1:** the ledger's decision `kind` is `v2_observe`, `v2_leg`, `v2_stop` or `at_goal` (and `stale`), not a single
  `"v2"`, so the check and E-11 can tell the phases apart.
* **N-2:** the sequencer is a scope of `run_p9_block.py`, not a new script, so the V2 flights use the same block code.
* **N-3:** the sequence runs only the script check after each flight (FC-5). The V2-1..V2-7 evaluation runs when the V2
  record is compiled (§8 step 5), so no analysis runs between the measured flights.
* **N-4:** K-1 and the ray geometry are C6's functions, unchanged. K-3 and K-4 are C6's rules applied to a vehicle
  that moves: each lidar scan at its own recorded sensor pose (3-D beams, so tilt is included), each depth frame at the
  camera pose from the truth, measured as the median of the 41 rows around the obstacle's predicted image point in the
  column of its centre (C6 used 16 column bins, with an allowance for the bin width that one column does not need).
* **N-5:** E-10 is taken at each tracker output that the control node held (the tracks' own time). The ledger holds
  only tracks that have moved (the tracker's S2 export), so an obstacle confirmed inside the tracker before it moved
  counts from the track's own `confirmed_sim_s`, unless that track was BLIND while the obstacle counted. An obstacle
  that counts for more than 1.0 s with no confirmed track is a miss (V1 only measured the confirmations that happened).
* **N-6:** no criterion passes on nothing: V2-3 needs every obstacle seen and every airborne scan's ranges stored,
  V2-4 at least one checked frame, V2-5 at least one sample and one confirmation, V2-6 all 3 probe stops as braking
  events.
* **N-7:** V2-0 also requires the V2 script check (FC-5) to have passed.
* **N-8, a fault found and fixed:** `p9_evaluate.flight` read every scenario's oracle, and the V2 worlds have none (null
  in the M1 admissibility record). Every V2 flight evaluation would have failed with a `TypeError`, the flight would
  have been unclassifiable, and V2 would have stopped at its first flight. An oracle-less world now gives null N
  inputs; V3 and V4 are unchanged.

**Offline checks.**
* **The 5 worlds:** the timing table of §2 is reproduced from the specs (last footprint in Z_c, nearest surface to
  the hover point); every footprint leaves Z_c at least 6.4 s before 140.0 s.
* **The flight rig** (an ideal vehicle with the real P9 perception, `test_p9_flight.py`) flew V2-D3 with
  `P9V2Mission`: TRANSIT at 74.2 s, first translation at 140.0 s, 3 stops of 6.0 s at x = 2, 4 and 6 m, goal at
  197.95 s (123.8 s after TRANSIT, inside the 150 s deadline). The script check reproduced all 2475 decisions;
  `hold_s2` stayed clear (smallest margin 3.14 m); E-10 on the rig's tracks was met. The rig's vehicle does not lag, so
  it gives no braking: E-11 is tested on synthetic truth.
* **Tests:** `validation/test_p9_v2.py` (each criterion turned off one at a time on a synthetic flight, E-10's
  confirmation rules, E-11 on the probe, the script check against tampering, the V2 candidate and its authorization,
  the runner and the sequencer, the V2 record); the P9 suite has 160 tests, all passing.

**The V1 record r2: NOT PASSED** (`docs/evidence/v3_sim_p9_v1_record_r2.json`, sha256 `c9ecb41c…cfa9`; package
`60761030…d329`, 17 files; held-out seed **7781**, now used; previous record `e57e3957…` named and unchanged).
* Item 1 (160 tests passed) and item 3 (the static replay, D7 unchanged) pass. The descriptive closed loop flies 32/32
  with no `no_safe_action` and a smallest dynamic clearance of 1.04 m.
* **Item 2 (E-10) fails on confirmation:** family D1 and ALL have a largest confirmation of 1.2 s against 1.0 s. The p95
  errors are within the limits (0.070 m, 0.030 m/s, 0.0004 m; 64 confirmations, p95 0.4 s).
* The tracker, fusion, parameters and the E-10 measurement are byte-identical to M2's; only the held-out sample
  differs. The miss is one confirmation in one of 26 scenarios, `V1-D1-4` (a 0.4 m obstacle crossing x = 3.4 m at
  0.3 m/s): a read-only replay shows the 1.2 s lie entirely in the time when **the nominal sensor, which drives along
  y = 0 whatever the obstacles do, is inside the obstacle or within 0.1 m of its surface** (92.1–93.3 s; centre
  distance 0.04–0.47 m against r_o = 0.4 m). That is outside the lidar's declared range (0.1–30 m) and a collision
  state no flight can reach, yet V1's `visible()` counts it. The track was re-confirmed 0.07 m outside the surface.
* By P9-C9 (E-10 unmet → stop and report) nothing further is done: the measurement is not changed and no other seed is
  drawn. The operator decides (for example: E-10 counts an obstacle only inside the lidar's declared range, with a new
  revision and a fresh seed; or the miss stands).

**The E-10 coverage fix: ADOPTED** ([document](v3_sim_p9_e10_coverage_fix_draft.md); "Draft the coverage fix", then
"Adopt the fix").
* **The rule.** E-10 counts an obstacle only while its surface toward the sensor is at least the lidar's declared
  minimum range away (`blind_zones.lidar_range_m[0]`, 0.1 m; E-8). This applies in V1 (`p9_tracking_accuracy.visible`)
  and in V2-5 (`p9_v2_evaluate.tracking`).
* **What is unchanged:** every limit, the package and the tracker.
* **The diagnostic study** (`v3_sim_p9_e10_coverage_study.json`, `faccc485…`; no seed drawn):
  * under the M2 rule it reproduces r1 and r2 exactly;
  * under the new rule r1 stays passed, and r2's 1.2 s becomes 0.4 s. That is not evidence, because the rule was found
    on that sample.

**The V1 record r3: PASSED** (`docs/evidence/v3_sim_p9_v1_record_r3.json`, sha256 `ee8d6f40…4130`).
* It ran on the same package (`60761030…`), with the fixed measurement (`c5669af5…`) and the fresh seed **7791** (now
  used). It names r2 as previous.
* Item 1: 162 tests passed. Item 3: the static replay passed.
* **Item 2 (E-10) is met in every family:** ALL has a largest confirmation of 0.4 s (68 confirmations) and p95 errors of
  0.0688 m, 0.0291 m/s and 0.0004 m. The smallest margin is D3's velocity p95, 0.0799 against 0.10 m/s.
* The descriptive closed loop flies 32/32 with no `no_safe_action` and a smallest dynamic clearance of 1.044 m.
* The manifest binds r3. M3 resumes at the build of the M3 package, which, like each later step, needs its own
  authorization.

**The build (§8 step 3): DONE on 2026-12-05** ("Authorize the build"). `build_p9.sh --build` ran once in WSL, with no
simulator and no node; the evidence folder is `runs/20261205T094126Z-p9-build-b9Q8cU` (exit 0).
* It mirrored the package `60761030…` (17 files) into `~/uav_autonomy/p9_ws/60761030…/` and ran `colcon build` (one
  package, 1.2 s). The receipt `state/p9-built.json` has sha256 `6b62c0dc…c636`.
* **Checks after the build** (read-only):
  * `p9_manifest.build_identity` accepts the receipt;
  * the receipt's source files equal the package source;
  * the 17 mirrored files and the 13 installed `.py` files are byte-identical to the source;
  * both entry points (`p9_control`, `p9_perception`) are installed;
  * every package module imports from the install, with ROS Jazzy and the P2–P4 installs sourced as in the build.
* The V1 record r3 names this package, so it stays valid. Next comes the V2 candidate (§8 step 4), which needs its own
  authorization.

**The V2 candidate (§8 step 4): FROZEN on 2026-12-05** ("Authorize V2 candidate", answering "Authorize the V2
candidate freeze?"). Nothing was run.
* **Read-only pre-check:**
  * no P9 policy, candidate or live-lock file existed;
  * the P8 binding verifies to `fe2a0c6e…`;
  * the specs are `83037c29…`, the V1 record is r3 `ee8d6f40…`, the build receipt is `6b62c0dc…`, and the owner copy is
    `0d1c2d27…` (= the P3 owner);
  * `p9_nodes.py check` is ok;
  * the 81 bound P9 source and test files are exactly the tracked files, at HEAD `ea6da58`.
* **The development-only Policy A approval** `state/p9-policy-A-approval-v2-dev.json` (file `e2a63ed5…`):
  * Policy A `bf1ef9b1…`, the same native-command content as P3–P8;
  * `development_only: true`; the 81 files with canonical digest `d1b48764…`; commit `ea6da58`;
  * `allowed` and the QGC fields are copied unchanged from the P8 approval;
  * its scope is the 5 V2 flights of `p9-v2-5` only, in simulated flight, with at most 7 live runs (B6), and no credit;
  * it passes the accepted `load_policy` and the P9 phase check.
* **The V2 candidate** `state/p9-candidate-v2-dev-ea6da58.json` (file `bfe18aa9…`), **manifest
  `e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b`**:
  * it was frozen with the absolute approval path and verifies to the same sha from `/tmp`;
  * stage V2, development, no engineering credit, scope `p9-v2-5`, no blocks, replacement cap 2;
  * it binds the V1 record r3 only, the build `60761030…`, and the 5 V2 worlds (base world `457a363a…`);
  * `source_drift` is empty.
* **Next: the 5 V2 flights (§8 step 5),** which need their own authorization. The authorization file is written by
  `p9_manifest.py authorize-v2` with the exact phrase "authorize P9 V2
  e2d28887785038492507b9337dde75aa9d281bd8e2b46ee44b0f29c3549ee56b running 5 flights". The flights take about
  25–35 minutes (§2).

**The V2 flights (§8 step 5): FLOWN on 2026-12-05** ("Authorize V2 flights").
* **Pre-check** (read-only): the candidate verifies from `/tmp` to `e2d28887…`; the MC trace build is the frozen one;
  no result, marker or live lock; no drift; the frozen host check (FC-2) passed.
* **The authorization** was written with the exact phrase: `state/p9-authorization-p9-v2-5-e2d288877850.json`
  (`60201850…`).
* **The launch:** detached, PID 48707, log `~/uav_autonomy/logs/p9-v2-5-e2d288877850.log`, 09:50:27Z–10:15:12Z
  (23.9 min of sequence).
* **The sequence COMPLETED, not stopped.** Result `state/p9-p9-v2-5-e2d28887….result.json` (`615574ab…`):
  * 5/5 `flown_valid`, each `goal_success`;
  * every V2 script check (FC-5) passed, with 2,542–2,700 decisions per flight;
  * no replacement; the candidate was unchanged at the end; every flight has FULL_VALIDATION.

**The V2 record: NOT PASSED** (`docs/evidence/v3_sim_p9_v2_record.json`, sha256 `ff4992d6…`).
* It was compiled once, from 10:15:39Z to 10:17:27Z; `summary.p9_c9_stop` is true. **M3 stopped (P9-C9):** nothing was
  re-run, and no code was changed.

| | D1 | D2 | D3 | D4 | D5 | Met |
|---|---|---|---|---|---|---|
| V2-0 flight state | ✗ | ✗ | ✗ | ✗ | ✗ | no (F-V2-1, evaluator) |
| V2-1 truth vs formula (≤ 1 mm) | 0.0 mm | 0.0002 mm | 0.0 | 0.0 | 0.0 / 0.0 | yes |
| V2-2 truth interval (≤ 0.05 s) | 0.04 s | 0.04 | 0.04 | 0.04 | 0.04 | yes |
| V2-3 lidar beams within 2 cm (≥ 99 %) | 12.7 % | 27.0 % | 29.4 % | 22.3 % | 26.2 / 27.9 % | no (F-V2-2, evaluator) |
| V2-4 depth frames within 5 cm (≥ 95 %) | 100 % | 100 % | 100 % | 100 % | 99.9 / 100 % | yes |
| V2-5 E-10 position p95 (≤ 0.15 m) | 0.957 m | 0.939 | 0.908 | 0.922 | 0.959 | **no (F-V2-3)** |
| V2-5 velocity / radius p95 | 0.047 / 0.004 | 0.036 / 0.007 | 0.036 / 0.004 | 0.056 / 0.003 | 0.043 / 0.005 | (within) |
| V2-5 missed confirmations | 1 (o1, never) | 0 | 0 | 0 | 2 (o1) | **no** |
| V2-6 E-11, 3 probe stops each | met | met | met | met | met | yes: 15 events, t_stop ≤ 2.384 s, d_stop ≤ 0.291 m |
| V2-7 RTF (≥ 0.95) | 0.975 | 0.970 | 0.977 | 0.978 | **0.941** | **no (F-V2-4)** |

**Findings** (read-only diagnosis on the recorded flights; nothing was changed):
* **F-V2-1, an evaluator defect (V2-0).** `p9_v2_evaluate.flight_state` reads `p7/flight-record.json`, but the P9
  sequencer writes the classification to `p9/flight-record.json`. With no record, V2-0 is false by construction. The
  P9 records of all five flights say: valid, `goal_success`, no safety, safety-unverified or integrity event, no stop
  reason.
* **F-V2-2, an evaluator defect (V2-3).** V2-3 casts its rays from the scan's recorded `world_pose`. That pose is
  link-relative, which V0 had already established (its evaluator never used it). Every scan row records
  (0, 0, 0.055) with yaw 0, while the vehicle is at 2 m and turns through its 360° map scan.
  * The lidar data itself is right. With the obstacle of V2-D3 stopped at (5, 0) (102–112 s), measured from the truth
    pose:
    * the beam bearing of the return equals the true bearing (mean difference 0.0000 rad);
    * the nearest range equals the true surface distance within about 1 mm.
  * V2-3 has not been recomputed with the correct pose.
* **F-V2-3, a real stack finding (E-10): PX4's heading estimate is about −0.10 rad (−5.7°) off truth.**
  * **The ledger.** In all five flights, the stack's `vehicle_yaw` minus truth yaw has a mean of −0.0992 to −0.1001 rad,
    with sd ≤ 0.003.
  * **The rosbag.** PX4's `vehicle_attitude` (ENU yaw) minus truth (`source/poses.jsonl`) is already −0.106 rad on the
    ground (10–20 s, after alignment) and stays near −0.10 for the whole flight.
  * **It is not P9's.** The same comparison gives −0.104/−0.103 rad on a P8 flight (P8-P4R, `p7c-4000355`, 2026-11-28)
    and −0.105/−0.100 rad on a P7 flight (P4, `p7p-5000010`, 2026-11-21). The cause lies in the shared PX4 SITL setup.
  * **The cause (identified later, F-HD-1; [findings](v3_sim_p9_heading_offset_findings.md)).**
    * gz-sim 8's magnetometer puts the north/east/down field on the world's east/north/up axes, and PX4's `gz_bridge`
      swaps x and y. Together they reverse the sensed declination (−2.56°).
    * EKF2 applies +3.41° from its own table, so the heading is off by 5.97°.
    * The prediction matches 367 retained flights from P3 to P9 (mean residual +0.015°).
  * **How it shows in V2-5.** The stack projects lidar returns with PX4's attitude, as the P4 depth path does, so its
    tracks are rotated by about −0.10 rad about the vehicle. In V2-D1 and V2-D3, the track error is dx ≈ +0.1·y and
    dy ≈ −0.5 m for an obstacle at x = 5 m. In V2-D3, the obstacle stopped at (5, 0) is tracked at about (5, −0.5).
  * **The ungated error.** The p95 above counts only tracks within 1.0 m of truth. Without that gate, p50/p95 is
    1.18/2.82 m in D1 and 0.89/2.25 m in D3. Tracks that never come within 0.5 m give D1's and D5's missed
    confirmations.
  * **Velocity and radius** are within limits (p95 ≤ 0.056 m/s and ≤ 0.007 m).
  * **Why V1 missed it.** V1's open-loop nominal sensor has no heading error.
  * **For P4–P8**, whose records stay frozen: their depth maps carried the same rotation. Their accepted no-collision
    results rest on truth clearance (H2; [F-CT-1 addendum](v3_sim_p9_fct1_addendum_draft.md)), so they stand. How to
    record this is the operator's decision.
* **F-V2-4, a real performance finding (V2-7).** V2-D5 (two obstacles) ran at RTF 0.9407, under 0.95. The other four
  ran at 0.970–0.978. This is RR-P9-5 (§7).

**What it means.** No development or production candidate can be frozen without a passing V2 record (H11). E-10 is a
P9-C9 item, so the operator decides the next step.
* F-V2-1 and F-V2-2 are evaluator path and pose defects. Fixing them changes bound validation files: a new V2
  candidate, and the V2 record under a new revision.
* F-V2-3 and F-V2-4 are results. They need a decision on the heading offset (its cause and whether to correct it) and
  on the RTF of D5 before V2 is flown again.

## 10. The heading change (F1), chosen 2026-12-05

**Decision: F1 CHOSEN by the operator on 2026-12-05 ("Choose F1")**, in answer to "Which option should P9 take for the
heading offset?" ([findings](v3_sim_p9_heading_offset_findings.md) §5). The choice authorizes nothing further.
* The code below, the new V2 candidate and the V2 flights each need their own explicit authorization (findings §6).
* M3 stays stopped (P9-C9) until V2 is flown again.

**What F1 changes in P9's flights.** EKF2 uses the declination the simulator produces instead of PX4's table:
`EKF2_DECL_TYPE` 0 and `EKF2_MAG_DECL` −2.564 (the gz-sim 8 value at the world, 2.5638°, with its sign reversed).
* It applies to every P9 flight from the next V2 candidate on: V2, the V3 dry run and the V4 blocks.
* It does not apply to P8's flights, which stay as they were (B1).

**The F-V2-2 correction (found while drafting this).** The link-relative scan pose also feeds V2-5, not only V2-3.
* `tracking()` takes the sensor's position and yaw for E-10's visibility test (range, ±134.5°, occlusion) from
  `scan_poses`, which is the same recorded `pose`.
* In OBSERVE the vehicle holds (0, 0) facing +x, so that pose is close (yaw off by the 0.10 rad heading error). In
  PROBE the vehicle is 2–6 m further along x, so the pose is wrong there.
* The E-10 errors themselves compare tracks with the truth centres and do not use the sensor pose. Only which samples
  and intervals count is affected, so F-HD-1 remains the cause of F-V2-3.

**Code for step 2** (offline, with tests; authorized on 2026-12-05 with "Authorize step 2" and implemented as described below):

| Where | Change |
|---|---|
| `scripts/p9_runner.py` | `P9Flight.environment(extra)`: when `extra` names `PX4_SIM_MODEL` (only PX4's launch does), add `PX4_PARAM_EKF2_DECL_TYPE=0` and `PX4_PARAM_EKF2_MAG_DECL=-2.564` (a constant `P9_PX4_PARAMS`). After PX4 boots and before any ROS process starts (the `launch` hook for `clock-bridge`), read both with `param show` into `console-param_show_EKF2_*.txt`, and abort the flight if either differs. |
| `validation/p9_v2_evaluate.py` | F-V2-1: `flight_state` reads `p9/flight-record.json`. F-V2-2: V2-3 and V2-5 take the lidar's pose from truth at the scan's stamp (position and attitude interpolated) composed with the declared mount (`p9_stack_params.json` lidar `mount_model_m` + `sensor_in_link_m`), not the scan row's `pose`. Descriptive, credits nothing: the stack's heading offset (ledger `vehicle_yaw` − truth yaw: mean, sd, largest). |
| `v1/p9_v2_record.py`, `scripts/p9_manifest.py` | The V2 record revision r2: `docs/evidence/v3_sim_p9_v2_record_r2.json`, naming the previous record (`v3_sim_p9_v2_record.json`, `ff4992d6…`, NOT PASSED); `OFFLINE_RECORDS["V2"]` points at r2. Written once. |
| tests | PX4's launch gets both parameters and no other launch does; the check refuses a wrong or missing value; `flight_state` on a P9 run layout; V2-3 and V2-5 on synthetic scans whose rows carry the link-relative pose while the vehicle moves and turns; the revision path and its refusal to overwrite. |

* **A diagnostic re-evaluation, not a record.** With the fixed evaluator, the five recorded V2 flights would be
  evaluated again under `diagnostics/p9/`. This checks the evaluator fixes on real data.
  * V2-0 and V2-3 are expected to pass there.
  * V2-5 is expected to fail, because those flights carried the heading offset.
* **What does not change.** The 17-file package (`60761030…`) and therefore the V1 record r3 (`ee8d6f40…`); the build
  receipt; the worlds and parameter files; every P2–P8 file.
* The V2 candidate `e2d28887…` and its record `ff4992d6…` stay as written.
* **Still open before the V2 flights (step 5):** F-V2-4, the RTF of V2-D5 (0.9407 < 0.95), needs its own decision. It is investigated in §11: a host slowdown, not the stack's cost. **G1 chosen:** re-fly unchanged.

**Step 2 implemented (offline, 2026-12-05, "Authorize step 2").** Nothing was launched, built or frozen.
* `scripts/p9_runner.py`: `P9_PX4_PARAMS`, `P9Flight.environment` and `P9Flight.launch` / `check_px4_params`, as
  in the table above. The readback writes `console-param_show_EKF2_DECL_TYPE.txt` and `…_EKF2_MAG_DECL.txt` into the
  run and `summary.p9.px4_params`. A test ties −2.564 to the heading study's gz-sim 8 value at the world.
* `validation/p9_v2_evaluate.py`, contract `p9-v2-evaluation-v2`:
  * `FLIGHT_RECORD = p9/flight-record.json`, which a test keeps equal to the sequencer's;
  * `Truth.attitude` (slerp), `Truth.lidar` and `lidar_mount` (0.315 m above the model origin), used by V2-3 and
    V2-5; `scan_poses` is gone, and V2-4 is unchanged;
  * `descriptive.heading_vs_truth`.
* `v1/p9_v2_record.py`: `REVISION r2`, `PREVIOUS` r1, with `evaluator_contract` in the record.
* `scripts/p9_manifest.py`: `OFFLINE_RECORDS["V2"]` → `…_v2_record_r2.json`.
* **Tests:** 185 pass in `validation/` and `diagnostics/p9/`, plus 3 for the re-evaluation tool. The node and specs
  checks are unchanged (specs `83037c29…`, no difference).
  * The synthetic V2 flight now writes Gazebo's link-relative scan row.
  * The E-10 range test moves the truth vehicle instead of the row.
  * New tests cover a vehicle moved and turned, slerp, V2-0's path, the descriptive heading, PX4's environment and
    the readback.
* **Unchanged:** the package hash is still `60761030…` (= the build receipt), so the V1 record r3 stands.

**The diagnostic re-evaluation** (`diagnostics/p9/p9_v2_reevaluate.py` → `docs/evidence/v3_sim_p9_v2_reevaluation.json`,
`802f97f4…`; 12:08:39Z–12:10:25Z; not a record, credits nothing). It ran revision 2 on the five recorded V2 flights;
every run was unchanged, and their own evaluations and the r1 record stay as written.

| | D1 | D2 | D3 | D4 | D5 | Met |
|---|---|---|---|---|---|---|
| V2-0 (revision 1: not met) | valid, goal_success | valid | valid | valid | valid | **yes** |
| V2-3 lidar beams within 2 cm (revision 1: 12.7–29.4 %) | 99.41 % | 100 % | 99.57 % | 99.45 % | 99.53 / 100 % | **yes** |
| V2-5 position p95 | 0.957 m | 0.939 | 0.908 | 0.922 | 0.959 | no (F-HD-1 in these flights) |
| V2-5 missed confirmations | 1 | 0 | 0 | 0 | 2 | no |
| V2-7 RTF | 0.975 | 0.970 | 0.977 | 0.978 | **0.941** | no (F-V2-4) |
| heading vs truth, mean (descriptive) | −0.1001 rad | −0.0999 | −0.0992 | −0.0992 | −0.0993 | |

* V2-1, V2-2, V2-4 and V2-6 are met, as in revision 1.
* V2-5's errors are unchanged, because they never used the sensor pose. The rotation remains the only E-10 finding.
* **Next (each separately authorized):** the new V2 candidate (findings §6 step 4), after a decision on F-V2-4 (D5
  RTF). The optional ground-only check (findings §6 step 3) would come before it.

## 11. F-V2-4 investigated: the V2-D5 RTF (2026-12-05)

Investigated at the operator's request ("Investigate D5 RTF first"). Read-only: nothing was launched, re-run or
changed, and no threshold is touched.

**Finding: the host, not the stack, slowed down during V2-D5.** For about 90 s of simulation (50–140 s, about
10:11:20Z–10:13:00Z), every fixed unit of work took about 35 % longer. D5's two obstacles did not cause it.

* **The record.** Study tool `diagnostics/p9/p9_rtf_study.py`, with 3 tests. Its record is
  `docs/evidence/v3_sim_p9_rtf_study.json` (`0483c2bf…`); every file it read was unchanged.
* **How RTF is defined.** The inherited RTF is the Gazebo clock's progress over the whole run per wall second
  (`p3_stream_eval.native_rtf`, `source/clock.jsonl`).
  * D5 lost 13.7 s of wall time, against 4.8–6.6 s in D1–D4.
  * The start-up stall is the same in all five (1.7–1.9 s).
  * The rest of D5's loss is spread over many small intervals between 50 and 140 s: no step stalls, they are just
    slower.
* **The host-speed index.** This is the median time the P2 controller takes to serialize one `/clock` message (about
  250 per second, identical every time). It does not depend on the obstacles, the phase or the stack's load.

| | D1 | D2 | D3 | D4 | D5 |
|---|---|---|---|---|---|
| RTF (V2-7) | 0.975 | 0.970 | 0.977 | 0.978 | **0.941** |
| RTF, 50–140 s / other windows | 0.976 / 0.976 | 0.969 / 0.975 | 0.978 / 0.979 | 0.980 / 0.979 | **0.909** / 0.967 |
| index, 50–140 s / other windows (µs) | 21.8 / 21.4 | 23.5 / 22.0 | 21.2 / 21.2 | 22.6 / 22.6 | **31.8** / 23.9 |
| CPU of all owned processes, 60–140 s (cores) | 3.28 | 3.34 | 3.23 | 3.26 | 3.68 |
| VM load average (1 min), 60–140 s | 4.76 | 4.92 | 4.67 | 3.56 | 4.65 |

**Why it is the host.**
1. **Everything slowed together.** In D5's slow block every process used 10–20 % more CPU per wall second, including
   those whose work has nothing to do with obstacles: PX4 (0.304 against 0.27 cores), the clock bridge, the DDS
   agent, the QGC monitor and the source probe. They used it while the simulation advanced *more slowly*, so each
   unit of work cost more.
2. **The index stepped up before anything moved.** It went from about 23.7 to 31.8 µs at sim 50 s and back at
   140 s. D5's first obstacle starts moving at 69.2 s.
3. **One moving obstacle costs nothing visible.** D1–D4's RTF while their obstacle moved is within 0.006 of their
   other windows.
4. **RTF follows the index in every flight.** Across all 100 ten-second windows of the five flights, RTF follows the
   index (r = −0.85), and D5's windows lie on the common line (mean residual −0.0008).
   * D1–D4 alone span only 21–25 µs, so they cannot fix the slope (r = −0.30). Against their line D5 lies 0.019
     lower, so a small extra cost of the second obstacle cannot be excluded.
   * Without the slow block, D5 would have run at about 0.968, near D1–D4.
5. **Nothing visible inside WSL explains it.** The VM's load average did not rise. During the flights this session
   ran only a check of the sequencer's PID every 20 s, the same in all five.
   * The Windows event logs show nothing in the window: a Software Protection service stop at 10:10:15Z, before D5,
     and a time-service note at 10:13:39Z, after the block.
   * The cause lies outside what was recorded: something on the Windows host, or the CPU's clock. It cannot be
     identified now.

**What it means.**
* V2-7 is not a P9-C9 item (only E-10 and E-11 are), so a miss returns to the operator.
* The full stack's own margin is small: 0.020–0.028 above 0.95 in D1–D4 (RR-P9-5). A host slowdown of about 3 % over
  a whole flight is enough to miss V2-7, and the same holds for the V4 blocks.

**Options (the operator decides):**

| | Option | Assessment |
|---|---|---|
| **G1** | **Re-fly V2 with F1 as planned, unchanged; keep the host quiet during the ~25 minutes** (no other heavy work on Windows; this session runs nothing concurrently, as before) | **Recommended.** The re-fly is needed anyway for F1. A repeat miss returns to the operator with this study's method available. |
| G2 | G1, plus the host-speed index per flight as a descriptive item of the V2 evaluation (credits nothing) | Optional. A later miss could be told apart at once. It changes a bound evaluator file before the new candidate is frozen, so the code needs its own authorization. |
| G3 | Reduce the stack's cost (for example the lidar rate) | Not warranted: the stack's cost is not what changed. It would change the package, the specs and V1. |
| G4 | Amend V2-7 (a lower limit, or excluding host slowdowns) | Not recommended: it relaxes a limit. |
| G5 | A replacement rule for RTF misses | Not recommended now: it changes I-V2-5 / B6. |

**Decision: G1 CHOSEN by the operator on 2026-12-05 ("G1: re-fly as is")**, in answer to "How should F-V2-4 be
handled before the V2 re-fly?".
* Nothing changes for F-V2-4: no code, limit, world or rule. V2 is flown again with F1, and the host is kept quiet
  during the flights.
* The choice authorizes nothing further. The new V2 candidate (with its development-only Policy A approval) and
  the 5 V2 flights each need their own authorization.

## 12. The V2 candidate with F1 (2026-12-05)

**The V2 candidate with F1 was FROZEN on 2026-12-05 ("Authorize V2 candidate")**, in answer to "Authorize the new V2
candidate freeze (with F1)?". It is development only.
* **The approval:** a development-only Policy A approval, `state/p9-policy-A-approval-v2r2-dev.json` (`56c6d622…`).
  * Policy `bf1ef9b1…`, the same native-command content as P3–P8 and as the first V2 candidate.
  * It names commit `a553940`, the 81 P9 source and test files (digest `5333a0fe…`), and the 5 V2 flights only, with
    at most 7 live runs.
* **The manifest:** `state/p9-candidate-v2-dev-a553940.json`, sha256 **`2937b0da343d279e14a4e7c9148052e50992258aae3c5159eb01c8fee54ac6ee`**
  (file `f1bed1c0…`). It was verified from /tmp, with drift [].
  * Stage V2, scope `p9-v2-5`, no credit, replacement cap 2.
  * P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`, package `60761030…` and build receipt `6b62c0dc…`.
  * The five V2 worlds are those of the first V2 candidate.
* **What differs from `e2d28887…`:** the six step-2 files only (§10).
* **Next:** the 5 V2 flights, which need their own authorization ("authorize P9 V2 2937b0da… running 5 flights";
  about 25 minutes). Then the evaluation and the V2 record r2. The host is kept quiet during the flights (G1, §11).

## 13. The V2 flights with F1 and the V2 record r2 (2026-12-05)

**The 5 V2 flights were flown on 2026-12-05 ("Authorize V2 flights"), and all are valid. The V2 record r2 did NOT
pass: E-10 (V2-5) is unmet in all five flights, so M3 stopped again (P9-C9). The operator decides.**

**The flights**
* **The pre-check (read-only).** It found:
  * the manifest verified as `2937b0da…` and the MC-trace build selected as frozen;
  * no V2 result or marker, no live lock, and drift [];
  * the host check passed.
* **The authorization** was given with the exact phrase: `state/p9-authorization-p9-v2-5-2937b0da343d.json`
  (`bddda4dc…`).
* **The run.** Launched at 13:14:14Z, it ended at 13:39:24Z (24.5 min). Each flight took one attempt, with no
  replacement and no stop. At the end the candidate was unchanged and drift was [].
  * During the flights this session ran only the sequencer's PID check every 20 s.
* **The outputs:** the result `state/p9-p9-v2-5-2937b0da….result.json` (`fc56a2d8…`) and the ledger (`3a8f81ea…`).
* **F1 was applied in every flight.** The readback after PX4's boot shows `EKF2_DECL_TYPE` 0 and `EKF2_MAG_DECL`
  −2.564 (`summary.p9.px4_params.applied` true).

**The record**
* It is `docs/evidence/v3_sim_p9_v2_record_r2.json` (`b632c787…`), revision r2, naming r1 (`ff4992d6…`), under
  evaluator contract `p9-v2-evaluation-v2`.
* It was compiled once, 13:39:58Z–13:41:47Z, and exited 3 (not passed).
* Its sequence is OK, with no problems, and it sets `p9_c9_stop`.

| | D1 | D2 | D3 | D4 | D5 | Met |
|---|---|---|---|---|---|---|
| V2-0 flight state | valid, goal_success | valid | valid | valid, **integrity event** | valid | **no (D4, F-V2-6)** |
| V2-1 truth vs formula (≤ 1 mm) | 0.0 mm | 0.0 | 0.0 | 0.0 | 0.0 / 0.0 | yes |
| V2-2 truth interval (≤ 0.05 s) | 0.04 s | 0.04 | 0.04 | 0.04 | 0.04 | yes |
| V2-3 lidar beams within 2 cm (≥ 99 %) | 99.48 % | 100 % | 99.50 % | 99.27 % | 99.40 / 100 % | yes |
| V2-4 depth frames within 5 cm (≥ 95 %) | 100 % | 100 % | 100 % | 100 % | 99.9 / 100 % | yes |
| V2-5 E-10 position p95 (≤ 0.15 m) | 0.790 m | 0.812 | 0.807 | 0.909 | 0.951 | **no (F-V2-5)** |
| V2-5 velocity / radius p95 | 0.029 / 0.006 | 0.033 / 0.011 | 0.034 / 0.007 | 0.037 / 0.011 | 0.036 / 0.007 | (within) |
| V2-5 missed confirmations | 0 | 0 | 0 | 0 | 1 (o1, 102.9–129.4 s) | **no (D5)** |
| V2-6 E-11, 3 probe stops each | met | met | met | met | met | yes: 15 events, t_stop ≤ 2.064 s, d_stop ≤ 0.268 m |
| V2-7 RTF (≥ 0.95) | **0.9349** | 0.972 | 0.977 | 0.980 | 0.977 | **no (D1, F-V2-7)** |
| heading vs truth, mean (sd), rad (descriptive) | −0.0553 (0.0060) | −0.0598 (0.0132) | −0.0610 (0.0135) | −0.0589 (0.0134) | −0.0659 (0.0114) | |
| the same before F1 (r1 flights, §10) | −0.1001 | −0.0999 | −0.0992 | −0.0992 | −0.0993 | |

**Findings.** They are read from the record, the evaluations and the runs' own summaries. Nothing else was analysed,
and nothing was changed.
* **F-V2-5 (E-10): F1 removed only part of the heading offset.**
  * **The residual.** Both parameters were in effect, yet the stack's heading is still −0.055 to −0.066 rad (3.2–3.8°)
    off truth, against −0.100 rad before. The expected residual was about 0 (findings §5: +0.015°).
  * **Spread.** Within a flight the sd grew from ≤ 0.003 to 0.006–0.013 rad.
  * **A coincidence or not.** The residual is close to the size of PX4's own table declination (3.41° = 0.0594 rad).
    Whether that is a coincidence is not established.
  * **Not investigated:** why the residual remains.
  * **E-10's error.** Its position p95 fell only slightly (0.790–0.951 m, against 0.908–0.959 m before). Whether the
    remaining rotation accounts for the remaining error has not been measured.
  * **Within limits:** velocity and radius.
* **F-V2-6 (V2-0, D4): an integrity event at cleanup.**
  * **What happened.** The flight succeeded: goal_success, the V2 script OK, the ledger closed. At cleanup, Gazebo did
    not exit within its grace period and was force-killed (`cleanup:gazebo:forced_kill_after_grace`).
  * **How it counted.** It is the only failure in D4's flight evaluation, and V2-0 counts integrity events.
  * **Not checked:** whether it happened in earlier phases.
* **F-V2-7 (V2-7, D1): RTF 0.9349, below 0.95.**
  * **The loss.** D1 took 232.3 s of wall time, against 221.4–223.3 s for the others.
  * **The host.** Whether the Windows host stayed quiet is not known.
  * **Not run.** §11's method could tell a host slowdown apart, but it has not been run on this flight. Under G1, a
    repeat miss returns to the operator.

**What it means**
* **No V2 record has passed,** so no candidate for V3 can be frozen (H11). E-10 is a P9-C9 item, so M3 stays stopped
  and the operator decides.
* **What stays as written:** the candidate `2937b0da…`, its result and ledger, and the record r2. Nothing is retried
  automatically.
* **What could follow, each only on the operator's authorization** (none is started):
  * why a heading residual remains with F1. The five flights' PX4 logs record EKF2's state, and the heading study's
    method can measure the ground and airborne offsets per flight;
  * whether the residual rotation accounts for E-10's error;
  * D1's RTF, with §11's method;
  * D4's Gazebo cleanup.

**F-V2-5 investigated (2026-12-05, "Investigate the residual"; [findings](v3_sim_p9_heading_offset_findings.md) §8).**
It was read-only. The study tool is `diagnostics/p9/p9_heading_residual_study.py`; its record is `f36cb696…`.
* **F1 did not take effect as intended.**
  * In PX4 v1.17.0, `EKF2_MAG_DECL` is used only with bit 1 of `EKF2_DECL_TYPE`; with `DECL_TYPE` 0 the declination
    is 0.
  * EKF2 sets its earth-field state from its own table (+3.41°) whenever GPS is available, including at the in-flight
    alignment.
  * So r2's heading was about 3.0° off truth on the ground, and 3.4–4.6° off after the in-flight alignment.
* **E-10's failure is the rotation alone.** With the tracks turned back by the stack's heading error, all ten V2
  flights meet E-10 (position p95 0.044–0.062 m, no missed confirmation). This is diagnostic and credits nothing.
* **Options H1–H4.** H1 is recommended: `EKF2_DECL_TYPE` 2, `EKF2_MAG_DECL` −2.564, `EKF2_MAG_TYPE` 6 (Init), a
  prediction from the code that is not yet measured. The operator decides, and M3 stays stopped.

## 14. The heading change H1, chosen 2026-12-05

**Decision: H1 CHOSEN by the operator on 2026-12-05 ("Choose H1")**, in answer to "Which option should P9 take for
the heading?" ([findings](v3_sim_p9_heading_offset_findings.md) §8). H1 replaces F1 (§10).
* The choice authorizes nothing further. The code below, the new V2 candidate and the V2 flights each need their own
  explicit authorization.
* M3 stays stopped (P9-C9) until V2 is flown again.

**What H1 changes in P9's flights.** PX4's environment gets three values instead of F1's two:

| Parameter | F1 (r2 flights) | H1 |
|---|---|---|
| `EKF2_DECL_TYPE` | 0 | **2** (bit 1 only: EKF2 uses `EKF2_MAG_DECL`, not its table) |
| `EKF2_MAG_DECL` | −2.564 | −2.564 (unchanged) |
| `EKF2_MAG_TYPE` | (default 0, Auto) | **6** (Init: the magnetometer sets only the initial heading) |

* **What the code predicts** (findings §8; not yet measured):
  * the initial heading is set with −2.564°, so it is within the study's ground residual of truth;
  * after that, magnetometer fusion moves only EKF2's field states, and no in-flight alignment runs, so PX4's table
    (+3.41°) no longer turns the heading;
  * the heading then comes from the gyros and GNSS.
* **The risk** is heading drift without a magnetometer over the 210 s flight, with its 360° hover turn. The V2
  flights measure it: the evaluation's `heading_vs_truth`, and the residual study's method on the PX4 logs.
* **Where it applies.** It applies to every P9 flight from the next V2 candidate on: V2, the V3 dry run and the V4
  blocks. It does not apply to P8's flights (B1).

**Code for step 2** (offline, with tests; to be authorized separately):

| Where | Change |
|---|---|
| `scripts/p9_runner.py` | `P9_PX4_PARAMS` = {`EKF2_DECL_TYPE`: 2, `EKF2_MAG_DECL`: −2.564, `EKF2_MAG_TYPE`: 6}. The readback after PX4's boot (`check_px4_params`) then reads all three, and the flight aborts if any differs, as now. The docstrings name H1. |
| `v1/p9_v2_record.py`, `scripts/p9_manifest.py` | V2 record revision r3: `docs/evidence/v3_sim_p9_v2_record_r3.json`, naming r2 (`b632c787…`, NOT PASSED). `OFFLINE_RECORDS["V2"]` → r3. Written once. |
| tests | PX4's launch alone gets the three values. −2.564 stays tied to the gz-sim 8 value at the world. The chosen bits are those the code reads (bit 1 set, bit 0 clear, Init mode). The readback refuses a wrong or missing value of each. The record revision path and its refusal to overwrite. |

* **What does not change:**
  * the V2 evaluator (contract `p9-v2-evaluation-v2`);
  * the 17-file package (`60761030…`), and therefore the V1 record r3 (`ee8d6f40…`);
  * the build receipt, the worlds, the parameter files, and every P2–P8 file.
* **What stays as written:** the V2 candidates `e2d28887…` and `2937b0da…` and their records r1 and r2.
* **Next (each separately authorized):**
  1. step 2 (the code above);
  2. a new V2 candidate under a new development-only Policy A approval;
  3. the 5 V2 flights, and the V2 record r3.

**Step 2 implemented (offline, 2026-12-06, "Authorize step 2").** Nothing was launched, built or frozen.
* **`scripts/p9_runner.py`.** `P9_PX4_PARAMS` = {`EKF2_DECL_TYPE`: 2, `EKF2_MAG_DECL`: −2.564, `EKF2_MAG_TYPE`: 6}.
  * `check_px4_params` is unchanged. It now reads three values into `console-param_show_EKF2_*.txt` and
    `summary.p9.px4_params`.
  * The abort reason is unchanged: `p9_px4_declination_parameters_not_applied`.
  * The docstring and comment name H1 and the reason.
* **`v1/p9_v2_record.py`.** `REVISION` is r3, and `PREVIOUS` is r2 (`docs/evidence/v3_sim_p9_v2_record_r2.json`). The
  docstring lists r2 as NOT PASSED and adds r3.
* **`scripts/p9_manifest.py`.** `OFFLINE_RECORDS["V2"]` points to `…_v2_record_r3.json`.
* **Tests.** 197 pass in `validation/` and `diagnostics/p9/` (one new). The node and specs checks are unchanged
  (specs `83037c29…`, no difference).
  * PX4's launch alone gets the three values, and −2.564 stays tied to the gz-sim 8 value.
  * A new test ties the values to the residual study's record: bit 1 set, bit 0 clear, Init mode, and the four code
    passages it rests on found.
  * The readback refuses PX4's default type, F1's type 0, PX4's table declination, Auto mode, and a missing value.
  * The record test checks r3, r2 bound as the previous record, and the r3 path.
* **What did not change:**
  * the package hash, still `60761030…` (= the build receipt), so the V1 record r3 stands;
  * the V2 evaluator (`p9-v2-evaluation-v2`).
* **Next (each separately authorized):** a new V2 candidate under a new development-only Policy A approval, then the
  5 V2 flights and the V2 record r3.

## 15. The V2 candidate with H1 (2026-12-06)

**The V2 candidate with H1 was FROZEN on 2026-12-06 ("Authorize V2 candidate")**, in answer to "Authorize the new V2
candidate freeze (with H1)?". It is development only.
* **The approval** is development only: `state/p9-policy-A-approval-v2r3-dev.json` (`9e8e0a2a…`).
  * It approves Policy A `bf1ef9b1…`, the same native-command content as P3–P8 and the earlier V2 candidates.
  * It names commit `5928bd4`, the 81 P9 source and test files (digest `5ac79a58…`), and the 5 V2 flights only, with
    at most 7 live runs.
* **The manifest** is `state/p9-candidate-v2-dev-5928bd4.json`, sha256
  **`95ccfc5432d61017653fcdeaa4f45972824db7dc20b8d633ed2550ec31e40d27`** (file `124559ea…`).
  * It was verified from /tmp, with drift [].
  * It is stage V2, scope `p9-v2-5`, with no credit and a replacement cap of 2.
  * It binds P8 `fe2a0c6e…`, specs `83037c29…`, the V1 record r3 `ee8d6f40…`, package `60761030…` and build receipt
    `6b62c0dc…`.
  * Its five V2 worlds are those of the earlier V2 candidates (base world `457a363a22c4`).
* **The read-only readiness check** before the freeze found HEAD `5928bd4`, nothing uncommitted under P9, no live lock,
  and no V2 record r3.
* **What differs from `2937b0da…`:** the five step-2 files only (§14).
* **Next.** The 5 V2 flights need their own authorization ("authorize P9 V2 95ccfc54… running 5 flights"; about 25
  minutes). After them come the evaluation and the V2 record r3. The host is kept quiet during the flights.

## 16. The V2 flights with H1, and the V2 record r3 (2026-12-06): STOPPED after the first flight, NOT PASSED

**The flights were authorized on 2026-12-06 ("Authorize V2 flights")** on the candidate `95ccfc54…`. The sequence
ran from 00:41:14Z to 00:43:07Z (2.1 min). It **STOPPED after V2-D1** under §4: a safety-unverified flight stops V2
at once. Nothing was retried. The host was kept quiet, and only the PID watcher ran.
* **The result** is `state/p9-p9-v2-5-95ccfc54….result.json` (`01fe4317…`). It records:
  * stop reason `stop_rule:safety_unverified:fc5_decision_ledger`;
  * 1 flown and 4 not flown (V2-D2..D5), with no replacements;
  * the candidate unchanged at the end (drift []).
* **The V2 record r3** is `docs/evidence/v3_sim_p9_v2_record_r3.json` (`387f82cf…`), compiled once at 00:44:12Z. It
  names r2 (`b632c787…`) as the previous record. It is **NOT PASSED**: no criterion is met over the sequence, and
  P9-C9 applies.
  * Its `governed_by` text still names "§10: F1". The compiler's string was not updated in step 2 (§14). The record is
    not rewritten; this section is the correction.

**V2-D1** (`20261206T004114Z-p9v2-V2-D1-a5904d57`) was valid but failed.
* **H1 was applied.** The readback found `EKF2_DECL_TYPE` 2, `EKF2_MAG_DECL` −2.564 and `EKF2_MAG_TYPE` 6, and the PX4
  log shows the same values from start to end.
* **What happened.** The vehicle took off and climbed. The controller entered STABILIZE_REFERENCE at 23.9 s and timed
  out there at 69.0 s (`state_transition_timeout:STABILIZE_REFERENCE`). It then went to RECOVERY, and PX4 landed and
  disarmed. The mission never started.
* **Why** (the PX4 log and the frozen P2 controller, `gwm_px4_control/estimator_reference.py`):
  * The P2 estimator reference (`p2-estimator-reference-v3`) is stable only with `cs_mag_3d`,
    `cs_mag_aligned_in_flight`, `cs_in_air` and a good heading. It is ready only with an alignment at preparation
    (which also needs `cs_mag_3d`) or an accepted in-flight-alignment heading reset.
  * In Init mode EKF2 never set `cs_mag_hdg`, `cs_mag_3d` or `cs_mag_aligned_in_flight` in this flight. So the
    controller logged `aligned_at_preparation` false, no accepted reset, and `stable_since_sim_s` null.
* **The heading was not corrected either.**
  * At the initial yaw alignment (6.3–6.4 s) EKF2 set its earth-field state from PX4's table (+3.41°).
  * The heading was 5.93–5.97° off truth on the ground, and 4.4–7.1° (window means 4.90–6.14°) in the air.
  * That is the r1 offset without any fix (5.99° on the ground). `EKF2_MAG_DECL` had no visible effect.
  * Why the parameter did not act was **investigated afterwards** (findings §9, F-V2-6): bit 1 makes PX4
    overwrite `EKF2_MAG_DECL` with its table (+3.41°) before magnetometer fusion starts.
* **The evaluation** (`p9/v2-evaluation.json`, `7a12f45e…`):
  * V2-1, V2-2 and V2-3 are met for obstacle o1, and V2-7 is met (RTF 0.951).
  * V2-0 is unmet: the runtime abort, a nonzero controller exit, a missing RGB snapshot at the window end, the P2
    timing and integrity checks (`vehicle_health_invalid`), and the FC-5 stop.
  * V2-4, V2-5 and V2-6 are unmet with no data: no frame was checked and the tracker gave no output, because the
    mission never started.
  * No safety event was recorded, and the E-11 list is empty.

**My errors.** Both are in my assessments, not in the code or the flights.
* **H1's assessment (findings §8) missed the frozen P2 controller.** Its reference lock needs 3-axis magnetometer
  fusion and an alignment, which Init mode never provides. Reading `estimator_reference.py` before recommending H1
  would have shown this.
* **H1's prediction for the initial heading was also wrong.** The flight shows the table's field and the full offset
  from the first alignment on.
* Together with F1 (findings §5), two parameter-only routes have now failed on predictions from PX4's code and
  documentation.

**What stays as written:**
* the candidate `95ccfc54…` and its approval;
* the records r1 and r2, the package `60761030…`, the V1 record r3, and every P2–P8 file;
* the evaluator, the thresholds and the stop rules.

**M3 stays stopped (P9-C9).** The operator decides. The next V2 record revision would be r4. Nothing further is
authorized.

**F-V2-6 investigated (2026-12-06, "Investigate code path"; findings §9).** In PX4 v1.17 with GNSS, EKF2's declination
is PX4's table or 0, whatever `EKF2_DECL_TYPE` and `EKF2_MAG_DECL` say: bit 1 overwrites the parameter with the table.
The P2 lock needs the Auto mode, whose in-flight alignment takes the table's field in every case. So no EKF2 parameter
setting gives both. H2 is withdrawn, and F2 stays rejected (PX4's simulated magnetometer has the gz magnetometer's
device ID). What remains is H3 (F3, F5, F6) or H4. The operator decides.

**H3 assessed (2026-12-06, "Assess H3 options"; findings §10).** E-10 needs PX4's heading within about 0.35–0.5° of
truth (diagnostic, on the recorded flights).
* F6 alone and F3 alone cannot work.
* F3 + F6 (PX4 main's fix) still leaves the 0.84° gap between gz's table and PX4's, and E-10 is predicted unmet.
* **F5 is recommended:** generate P9's worlds at 47.397971° N, 1.604092° W, where the mirrored gz declination equals
  PX4's table (0.60°). PX4 then runs with its defaults.
* F2b (PX4's simulated magnetometer, the gz one removed from a P9 vehicle copy) is the fallback.
* The operator decides.

## 17. F2b chosen: one magnetometer, from PX4's own table (2026-12-06)

**Decision: F2b CHOSEN by the operator on 2026-12-06 ("Choose F2b").** It replaces H1 (§14). The choice authorizes
nothing further: the step-2 code, a new V2 candidate and the V2 flights each need their own authorization.
* **Why F2b** (findings §10): EKF2 always uses PX4's table (§16, findings §9). F2b makes the sensed field come from
  that same table, at any location.
  * F5 cancels two defects at one location.
  * F3 + F6 would leave the 0.84° gap between gz's and PX4's tables.

**What F2b changes in P9's flights.**
* **PX4's simulated magnetometer is the only magnetometer.**
  * `SENS_EN_MAGSIM` 1 starts `sensor_mag_sim` (`px4-rc.gzsim`).
  * It builds the field from PX4's table at the ground-truth position, turned by the ground-truth attitude, both
    published by the gz bridge.
* **The gz magnetometer is silenced without touching the vehicle.**
  * gz-sim creates magnetometer sensors only in its Magnetometer *system*. P9's flights therefore get a run-local
    server.config: the pinned file with that one system left out.
  * The `magnetometer_sensor` element in `x500_base` then publishes nothing. The vehicle model and the V0b C3
    identity stay as they are.
  * This is smaller than the model copy that findings §10 assumed. It was found while writing this specification.
* **EKF2 runs on PX4's defaults** (`EKF2_DECL_TYPE` 3, `EKF2_MAG_TYPE` 0 Auto), as in P3–P8. The H1 values are
  removed. The P2 reference lock then sees the same flags as in P3–P8 (3-axis fusion after the in-flight alignment).
* **The prediction.** The field and EKF2's table agree by construction, so nothing turns the heading away from truth.
  * The offline model gives an offset of 0 at every heading.
  * **Risks (unmeasured):**
    * `sensor_mag_sim` adds 0.02–0.03 G of noise per axis. That is hard-coded, and far above the gz sensor's.
    * E-10 tolerates only about 0.35° of heading error (findings §10).
  * The V2 flights measure both: the evaluation's `heading_vs_truth`, and PX4's logs.

**Code for step 2** (offline, with tests; to be authorized separately):

| Where | Change |
|---|---|
| `scripts/p9_flight_assets.py` | `server_config(pinned_text)`: the pinned server.config without its single Magnetometer-system line. It refuses if there is not exactly one, and every other line is kept. `gz_env()` points `PX4_GZ_SERVER_CONFIG` at the run's copy. |
| `scripts/p9_runner.py` | It writes the copy into the run and records its SHA-256. `P9_PX4_PARAMS` = {`SENS_EN_MAGSIM`: 1}. The boot readback also requires PX4's defaults for `EKF2_DECL_TYPE` (3), `EKF2_MAG_DECL` (0) and `EKF2_MAG_TYPE` (0). A boot check requires `sensor_mag_sim` running and exactly one magnetometer publishing. On failure it aborts with `p9_px4_magnetometer_setup_not_applied`. The docstrings name F2b. |
| `scripts/p9_manifest.py` | The candidate binds the derived server.config's SHA-256 (from the hash-checked pinned file). `OFFLINE_RECORDS["V2"]` → r4. |
| `v1/p9_v2_record.py` | `REVISION` r4, `PREVIOUS` r3 (`387f82cf…`, NOT PASSED). `governed_by` names this section (r3's text still said "§10: F1", §16). |
| tests | See the list below. |

The tests check that:
* the copy drops exactly the Magnetometer system and keeps the rest;
* `gz_env.sh` points at the copy;
* PX4's launch alone gets `SENS_EN_MAGSIM` 1, and no EKF2 override;
* the readback refuses `SENS_EN_MAGSIM` missing or 0, and any non-default EKF2 value;
* in the study's field model, a field from PX4's table turned by the true heading shows PX4's declination at every
  heading (offset 0);
* when the pinned tree is present, `SensorMagSim.cpp` (`edf78345…`), its header (`0581ec7a…`), `px4-rc.gzsim`
  (`dba9b8e3…`) and server.config (`60871c73…`) are the files read here;
* record r4 binds r3, and its path is right.

**What does not change:**
* the 17-file package (`60761030…`), and therefore the V1 record r3 (`ee8d6f40…`);
* the V2 evaluator (`p9-v2-evaluation-v2`) and every threshold;
* the specs (`83037c29…`) and the worlds;
* the vehicle model, the PX4 build, gz, and every P2–P8 file (B1).

**Not part of F2b:** a gating check of PX4's estimate against truth (findings §10). It would be a new criterion and
needs its own decision. Until then `heading_vs_truth` stays descriptive.

**Next (each separately authorized):**
1. step 2 (the code above);
2. a new V2 candidate under a new development-only Policy A approval;
3. the 5 V2 flights, and the V2 record r4.

### Step 2 written (2026-12-06, "Authorize step 2")

The code and tests above are written, offline. Nothing was launched, built or frozen.
* **`p9_flight_assets.py`:**
  * `server_config()` drops the one Magnetometer-system line. It refuses if the system is declared zero or two times,
    only in a comment, or over several lines. It also refuses if any other system changes.
  * `gz_env()` now needs the run's copy (`server_config=`). It writes `PX4_GZ_SERVER_CONFIG`, and it refuses unless
    `GZ_SIM_SERVER_CONFIG_PATH` follows it, as in PX4's file.
* **`p9_runner.py`:**
  * `prepare_world` writes `p9_gz_server.config` into the run and requires the hash the candidate binds.
    `point_px4_at_world` records it.
  * PX4's launch alone gets `PX4_PARAM_SENS_EN_MAGSIM` 1, and no EKF2 parameter.
  * At the clock bridge, before any ROS process, `check_px4_magnetometer` checks three things:
    * the read-back parameters;
    * `sensor_mag_sim status` says `running`;
    * `listener sensor_mag -n 1` shows exactly one instance with device ID 197388, in two readings in a row
      0.5 s apart, the second newer.
      * A uORB instance appears only at its publisher's first message, and the gz bridge's magnetometer has the
        same device ID. One reading alone could therefore see the gz magnetometer before `sensor_mag_sim` had
        published; the second reading closes that window.
      * The check reads at most 10 times, and stops at once on a second instance.
  * Every console reply is saved in the run. On any failure the flight stops with
    `p9_px4_magnetometer_setup_not_applied`.
* **One refinement of the readback above.** `EKF2_MAG_DECL` may read 0 (PX4's default) or 3.4058.
  * Under PX4's default `EKF2_DECL_TYPE` 3, PX4 writes its own table's value (3.4058 here) into that parameter as soon
    as the table exists (findings §9).
  * Only these two values pass, so a GNSS fix before the readback cannot stop a valid flight.
  * `EKF2_DECL_TYPE` must be 3 and `EKF2_MAG_TYPE` 0. Every H1 value fails, and so does F1's `DECL_TYPE` 0.
* **`p9_manifest.py`:** `worlds_identity` binds `server_config_sha256`: the derived file, from the V0b-pinned
  `server.config` (`60871c73…`), which the same call hash-checks. From the pinned tree this is **`dbb151d3…`**; 12
  of 13 systems are kept. `OFFLINE_RECORDS["V2"]` points to r4.
* **`v1/p9_v2_record.py`:** `REVISION` r4, `PREVIOUS` r3 (`387f82cf…`). `governed_by` names "§17: F2b".
* **Tests: 209 pass** (197 before; the three H1 tests are replaced, and 15 are new). They cover the drop and its
  refusals, `gz_env`, the binding, the environment, the readback and boot check (14 refusals), the console parsing,
  the field model at 7 headings, and the pinned files.
  * **Field model:** offset 0 within 0.0015°, with r1's 5.97° as the contrast.
  * **Pinned files:** the four hashes of the table above, what F2b relies on in each, and the build's defaults
    (`SENS_EN_MAGSIM` 0, `EKF2_DECL_TYPE` 3, `EKF2_MAG_DECL` 0, `EKF2_MAG_TYPE` 0).
  * `p9_nodes.py check` and `p9_specs.py check` pass (specs `83037c29…`, no differences).
* **Unchanged:** the package is still `60761030…`, so the V1 record r3 (`ee8d6f40…`) still binds it. The V2
  evaluator, every threshold, the worlds, the vehicle model and every P2–P8 file are also unchanged.
* **Not covered offline:** whether gz-sim really leaves the magnetometer silent without its system, and whether PX4
  boots with `sensor_mag_sim` as its only magnetometer. The boot check stops the flight if either fails. The noise
  risk above is measured only by the V2 flights.

## 18. The V2 candidate with F2b (2026-12-06)

**The V2 candidate with F2b was FROZEN on 2026-12-06 ("Authorize V2 candidate")**, in answer to "Authorize the new V2
candidate with F2b?". It is development only.
* **The approval** is development only: `state/p9-policy-A-approval-v2r4-dev.json` (`f833a810…`).
  * It approves Policy A `bf1ef9b1…`, the same native-command content as P3–P8 and the earlier V2 candidates.
  * It names commit `75c1cdf`, the 81 P9 source and test files (digest `424a9ae2…`), and the 5 V2 flights only, with
    at most 7 live runs.
* **The manifest** is `state/p9-candidate-v2-dev-75c1cdf.json`, sha256
  **`7e51333ee61fdd3089e3da2ba83f181d9a32aedea8e87ce5573aa2c24b59ffa8`** (file `0ecba591…`).
  * It was frozen with the absolute approval path and verified from /tmp, with drift [].
  * It is stage V2, scope `p9-v2-5`, with no credit and a replacement cap of 2.
  * It binds P8 `fe2a0c6e…`, specs `83037c29…`, the V1 record r3 `ee8d6f40…`, package `60761030…` and build receipt
    `6b62c0dc…`.
  * Its five V2 worlds and its vehicle are those of the earlier V2 candidates (base world `457a363a22c4`). It also binds
    F2b's server configuration, `dbb151d3…` (§17).
* **The read-only readiness check** before the freeze found:
  * HEAD `75c1cdf`, with nothing uncommitted;
  * no live lock, no V2 record r4, and no simulator process running.
* **What differs from `95ccfc54…`:**
  * the six step-2 files (§17);
  * the approval;
  * the new `server_config_sha256` binding.
* **Next.** The 5 V2 flights need their own authorization ("authorize P9 V2 7e51333e… running 5 flights"; about 25
  minutes). After them come the evaluation and the V2 record r4. The host is kept quiet during the flights.
  * Each flight first passes F2b's boot check (§17), or it stops before any ROS process starts.

## 19. The V2 flights with F2b, and the V2 record r4 (2026-12-06): E-10 and E-11 MET, NOT PASSED (V2-7, V2-0)

**The flights were authorized on 2026-12-06 ("Authorize V2 flights")** on the candidate `7e51333e…`.
* **The authorization** is `state/p9-authorization-p9-v2-5-7e51333ee61f.json` (`d39f288b…`).
* **The sequence** ran from 02:50:26Z to 03:16:41Z (25.4 min) without a stop. The host check passed before the
  launch. The host was kept quiet, and only the PID watcher ran.
* **The result** is `state/p9-p9-v2-5-7e51333e….result.json` (`36b57132…`; ledger `a8805bc8…`). All 5 flights were
  flown and valid, with goal_success. There were no replacements, and the candidate was unchanged at the end
  (drift []).
* **F2b's boot check passed in every flight:**
  * the readback found `SENS_EN_MAGSIM` 1 and EKF2 on its defaults (`EKF2_MAG_DECL` read 0);
  * `sensor_mag_sim` was running;
  * one `sensor_mag` instance (device 197388) was read twice, at 3.4–4.1 s sim time, with an advancing timestamp;
  * the run's server.config was the bound `dbb151d3…`.
* **The V2 record r4** is `docs/evidence/v3_sim_p9_v2_record_r4.json` (`5f15b724…`), compiled once (03:17:00Z to
  03:18:51Z). It names r3 (`387f82cf…`) as the previous record. It is **NOT PASSED**, and P9-C9 does not apply
  (`p9_c9_stop` false).

| | V2-D1 | V2-D2 | V2-D3 | V2-D4 | V2-D5 (o1 / o2) | Met |
|---|---|---|---|---|---|---|
| V2-0 flight state | valid, goal_success | valid | valid | valid, **integrity event** | valid | **no (D4)** |
| V2-1 truth vs formula (≤ 1 mm) | 0.0 mm | 0.0 | 0.0 | 0.0 | 0.0 / 0.0 | yes |
| V2-2 truth interval (≤ 0.05 s) | 0.04 s | 0.04 | 0.04 | 0.04 | 0.04 | yes |
| V2-3 lidar beams within 2 cm (≥ 99 %) | 99.58 % | 100 % | 99.50 % | 99.53 % | 99.54 / 100 % | yes |
| V2-4 depth frames within 5 cm (≥ 95 %) | 100 % | 100 % | 100 % | 99.93 % | 100 / 100 % | yes |
| **V2-5 E-10 position p95 (≤ 0.15 m)** | **0.056 m** | **0.063** | **0.067** | **0.085** | **0.079** | **yes** |
| V2-5 velocity / radius p95 | 0.014 / 0.007 | 0.022 / 0.014 | 0.019 / 0.010 | 0.012 / 0.010 | 0.011 / 0.008 | (within) |
| V2-5 missed confirmations | 0 | 0 | 0 | 0 | 0 | yes |
| V2-6 E-11, 3 probe stops each | met | met | met | met | met | yes: 15 events, t_stop ≤ 1.772 s, d_stop ≤ 0.256 m |
| **V2-7 RTF (≥ 0.95)** | **0.914** | **0.939** | **0.939** | **0.945** | **0.945** | **no** |
| wall s for about 216 sim s | 236.2 | 230.3 | 229.8 | 228.8 | 228.6 | |
| heading vs truth, mean (sd), rad (descriptive) | −0.0046 (0.0025) | +0.0014 (0.0032) | −0.0020 (0.0025) | +0.0011 (0.0015) | +0.0059 (0.0019) | |
| the same with F1 (r2 flights, §13) | −0.0553 | −0.0598 | −0.0610 | −0.0589 | −0.0659 | |

**Findings.** They are read from the record, the evaluations and the runs' summaries. Nothing else was analysed, and
nothing was changed.
* **F2b works as predicted (E-10, E-11).**
  * The stack's heading is within −0.26° to +0.34° of truth on average, and within 0.58° at worst. With F1 it was
    3.2–3.8° off (r2), and before any fix 5.7° (r1).
  * E-10 is met in all five flights with a wide margin: position p95 0.056–0.085 m against 0.15 m, and no missed
    confirmation. The figures are close to the residual study's diagnostic with the heading turned back (0.044–0.062
    m, findings §8).
  * The noise of `sensor_mag_sim` (§17's risk) left the heading's sd at 0.0015–0.0032 rad. That is below F1's
    0.006–0.013 rad.
  * E-11 is met as before (15 probe stops).
* **F-V2-8 (V2-7): RTF 0.914–0.945, under 0.95 in all five flights.**
  * **The loss.** Each flight took 228.6–236.2 s of wall time for about 216 s of sim time. In r1 and r2, 8 of the 10
    flights ran at RTF 0.970–0.980 (r2: 221.4–223.3 s). H1's V2-D1 ran at 0.951.
  * **A common cause is likely.** A shift across all five flights points to something they share, but the cause is
    not investigated. F2b adds `sensor_mag_sim` (50 Hz in PX4's work queue) and removes gz's Magnetometer system.
    Both look small, but neither cost is measured. Whether the Windows host stayed quiet is not known; the host check
    passed before the launch.
  * **Not run:** §11's method, which can tell a host slowdown from a stack cost.
* **V2-0, V2-D4: `cleanup:gazebo:forced_kill_after_grace` again.** Gazebo did not exit within its grace period after
  the flight and was force-killed. It is the same event as in r2's V2-D4 (§13), and V2-D4 is the only world with it in
  both sequences. The flight is valid and reached its goal; the event is the only failure in its flight evaluation.
  The cause is not investigated.

**What it means**
* **No V2 record has passed,** so no candidate for V3 can be frozen (H11). V2-7 and V2-0 are not P9-C9 items, so this
  is not a P9-C9 stop: the miss returns to the operator.
* **What stays as written:**
  * the candidate `7e51333e…`, its approval, result and ledger, and the record r4;
  * the records r1–r3, the package `60761030…`, the V1 record r3, and every P2–P8 file;
  * the evaluator, the thresholds and the stop rules.
* **Nothing is retried automatically.** What could follow, each only on the operator's authorization (none is started):
  * the RTF loss, with §11's method on these five flights. It would tell a host slowdown from a cost of F2b;
  * V2-D4's Gazebo cleanup, which has now happened twice in the same world;
  * a re-fly, which would need a new candidate and a V2 record r5.

## 20. F-V2-8 investigated: the F2b flights' RTF (2026-12-06)

Investigated at the operator's request ("Investigate RTF"). It was read-only: nothing was launched, re-run or changed,
and no threshold was touched.

**Finding: the host, not F2b, slowed the five F2b flights.** For the whole sequence (02:50Z to 03:17Z) every fixed
unit of work took about 23 % longer than in r1, r2 and H1. At that host speed, the stack before F2b would also have
run at about 0.93–0.94.

* **The record.** The study tool is `diagnostics/p9/p9_rtf_f2b_study.py`, with 3 tests. It uses §11's tool
  (`p9_rtf_study.py`) unchanged. Its record is `docs/evidence/v3_sim_p9_rtf_study_f2b.json` (`10165cb5…`); every file
  it read was unchanged.
* **The method** is §11's, on four V2 sequences: r1, r2, H1 (one flight) and F2b.
  * **The host-speed index** is the P2 controller's median time to serialize one `/clock` message. It does not depend
    on the stack's load.
  * **The line** is window RTF against the index, fitted on r1 and r2 only: 200 windows, r = −0.84, RTF =
    1.1516 − 0.00784 × index (µs). That is the stack before F2b; F1 changed two EKF2 parameters, not the processes.
  * **Per process,** the CPU per *simulated* second over 60–140 s, compared between F2b and r1 + r2.

| | r1 (5) | r2 (5) | H1 (1) | F2b (5) |
|---|---|---|---|---|
| RTF | 0.941–0.978 | 0.935–0.980 | 0.951 | **0.914–0.945** |
| index, median (µs) | 22.4 | 22.5 | 23.4 | **27.7** |
| RTF the line predicts from each flight's index | 0.958–0.985 | 0.966–0.977 | 0.968 | **0.930–0.939** |
| mean residual against the line, per flight | −0.006 to +0.005 | −0.009 to +0.005 | −0.011 | −0.015 to +0.016 (mean **+0.006**) |

**Why it is the host:**
1. **The index rose in every F2b flight,** by 23.5 % over r1 and r2 (27.1–28.3 µs, against 21.2–24.7 µs). It
   was 23.4 µs in H1's flight two hours earlier.
2. **F2b's flights lie on the line, slightly above it.** At the same index, a cost of F2b would have put them below.
3. **Every process used more CPU per simulated second,** including those F2b does not touch:
   * the clock bridge +14.6 %, the source probe +14.4 %, the DDS agent +12.7 %, the controller +10.9 %;
   * PX4 and Gazebo +7.5 % each, below the median of the untouched processes (+10.7 %).
   * F2b's only changes are in PX4 (`sensor_mag_sim`) and Gazebo (no Magnetometer system).
4. **The VM was not short of cores.** It has 24 logical CPUs and the owned processes used about 3.4–3.6 cores.

**What is not known: the cause on the host.**
* The Windows host is a laptop (i7-13700HX: 8 performance and 8 efficiency cores) on AC power, with the Balanced power
  plan.
* No System event was logged from 02:40Z to 03:25Z. The last Defender scan was on 2026-12-05.
* One possibility, **not verified:** Windows ran the VM's threads on the efficiency cores, or at lower clocks. Such
  scheduling can follow the power plan and whether the app is in the foreground.
* The same kind of slowdown hit part of r1's V2-D5 (§11).

**Also seen:**
* **Each sequence's first flight (V2-D1)** has the largest start-up stall: 2.26 s in r2 and 2.36 s in F2b, against
  1.64–2.10 s for the others. It also lies below the line in every sequence (r1 −0.005, r2 −0.009, H1 −0.011, F2b
  −0.015), the lowest of its sequence in r2 and F2b. That points to a cold start; it is small.
* **V2-D4's Gazebo cleanup kill** happened in 2 of its 3 flights (r2 and F2b, not r1), and in no other world. If it
  recurs, V2-0 fails whatever the RTF. Its cause is not investigated.

**What it means**
* **F2b costs nothing visible.** V2-7's miss is the host's. On a host as fast as in r1 and r2 (index about 22.5 µs)
  the line predicts about 0.975.
* **The margin stays small (RR-P9-5).** By the line, V2-7 needs an index of at most about 25.7 µs. A host about 14 %
  slower than in r1 and r2 already misses it. The same holds for the V4 blocks.

**Options (the operator decides):**

| | Option | Assessment |
|---|---|---|
| **K1** | **Re-fly F2b unchanged on a prepared host.** Set Windows to the best-performance power mode, keep the laptop on AC, run no other heavy work, and keep this session idle except for the PID watcher. It needs, each separately authorized: the record compiler's revision r5 (a small offline step: `REVISION` r5, `PREVIOUS` r4, `OFFLINE_RECORDS` → r5), a new candidate under a new development-only approval, and the 5 flights. | **Recommended, after K3.** F2b met E-10 and E-11, and its cost is unchanged. |
| **K3** | **Investigate V2-D4's Gazebo cleanup kill first** (read-only: both runs' shutdown logs and process records). | **Recommended before K1.** A third kill would fail V2-0 again, whatever the RTF. |
| K2 | K1 plus a host-speed gate before each flight. | Optional. The index exists only during a flight, so a gate needs a pre-flight benchmark and a calibration. New sequencer code with its own design. |
| G4 | Amend V2-7 (a lower limit, or excluding host slowdowns). | Not recommended: it relaxes a limit. |

**The test suite after the investigation: 211 passed, 1 failed.**
* `test_the_v2_record_binds_the_flights_and_passes_only_on_all_five` fails on a line added in §17 step 2: it asserts
  that record r4 does not exist yet. That held until r4 was compiled after the flights (§19).
* The test file is in the P9 tree that candidate `7e51333e` binds file by file, so this read-only investigation leaves
  it unchanged.
* K1's revision r5 step rewrites that line anyway, with the r5 path.
* The study's own 3 tests pass. The nodes check passes, specs are `83037c29…` with no differences, and the package is
  unchanged (`60761030…`).

**M3 stays stopped** until a V2 record passes (H11). Nothing further is authorized.

## 21. K3: V2-D4's Gazebo cleanup kill investigated (2026-12-06)

**"Investigate D4 cleanup."** The investigation was read-only.
* **Tool:** `diagnostics/p9/p9_gz_shutdown_study.py`, with 4 tests.
* **Record:** `docs/evidence/v3_sim_p9_gz_shutdown_study.json` (`aad6ae6f…`, written once).
* **Upstream source read:** gz-sim 8.15.0 and gz-common 5.9.0, the installed versions, at their release tags.

**What the runner does** (the P3 runner, unchanged since P3):
* After PX4 and the DDS agent stop, it pauses the world and sends SIGINT to Gazebo.
* If Gazebo has not exited after 15 s, it kills it and records `forced`.
* P3's classification counts that as `cleanup:gazebo:forced_kill_after_grace`, an integrity event. V2-0 accepts none.

**Findings**
1. **The kill is not specific to D4, F2b or P9.**
   * 7 of the 414 runs with a Gazebo record were force-killed (1.7 %):
     * P6 dry run C-4;
     * one in P7 and one in P7-E;
     * two in P8;
     * the two V2-D4 flights (r2 and r4).
   * The five earlier kills were in other worlds and stacks.
   * Suppose each of the 16 V2 flights were equally likely to have the kill. Then both kills land in the same world
     with a 15 % chance, and both in D4 with 2.5 %. So D4 is not shown to be special.
2. **Gazebo's own console log records the shutdown order.**
   * The log is `~/.gz/sim/log/<start>/server_console.log`, outside the run directories. P6 had noted that no
     Gazebo-side log recorded the cause, but it had not read these.
   * **All 406 runs where Gazebo stopped on its own** follow one order:
     1. signal;
     2. Sensors stop;
     3. render thread stopped;
     4. main loop returned;
     5. PostUpdate workers exit;
     6. Sensors stop.
   * **5 kills** (P7, P7-E, both P8, and r4's V2-D4) follow another:
     1. signal;
     2. Sensors stop;
     3. main loop returned (1.3 ms after the Sensors stop in r4's D4);
     4. Sensors stop;
     5. render thread stopped.

     After that, nothing more is logged: the workers never exit.
   * **r2's V2-D4:** signal, then Sensors stop, then nothing. The render thread never finished.
   * **P6's C-4:** nothing after the signal, not even the "Received signal" line.
   * The one other run without the order, P6 dry run A-1, never had Gazebo stopped by the runner.
3. **How Gazebo handles SIGINT** (from the source):
   * gz-common installs its handler with `std::signal`.
   * The handler takes two mutexes, writes a log line, and calls gz-sim's stop callbacks inside the OS signal handler.
     It runs on whatever thread the kernel delivers the signal to.
   * The callbacks emit gz-sim's Stop event. Its handlers run in the order they were connected:
     * first the simulation runner's, connected when the runner is built, which ends the main loop;
     * then the Sensors system's, which joins its render thread. That thread's teardown destroys the sensors.
   * None of this is safe inside a signal handler: the mutexes, the logging and the thread join.
4. **What the order shows.** This is inferred from the logs and the code, not from a stack trace.
   * **The graceful stops:** the main loop returned only after the render thread stopped. So the signal ran on the
     main loop's thread, which stayed inside the handler until the join ended.
   * **The 5 kills:** the main loop returned while the handler was still joining the render thread. So the signal ran
     on another thread, and Gazebo's teardown overlapped the handler's stop. Where it then blocked is not recorded.
   * **r2's D4 and P6's C-4** blocked inside the handler: in the Sensors stop, and before its first log line.
   * **Upstream:** an open report, gazebosim/gz-sim#4173 (2026-11-04, no fix), describes a SIGINT hang on this path.
     The handler, on the main thread inside an interrupted gz-transport publish, waits for the render thread. The
     render thread waits in the GPU lidar's teardown for gz-transport. That matches r2's shape. The GPU lidar is P9's
     (V0b C3); the earlier kills had only the cameras.
5. **Consequences**
   * The kill is random, about 1.7 % per flight. A 5-flight V2 sequence meets at least one with about 8 % chance.
     The rate comes from 7 kills in 414 runs, so its uncertainty is wide.
   * It is independent of the host slowdown (§20) and of F2b. A re-fly (K1) carries the same risk.

**Options (the operator decides):**

| | Option | Assessment |
|---|---|---|
| **N2** | **Record the hang the next time it happens.** With K1's revision r5 step, the P9 runner would, when Gazebo outlives its grace and before the kill, record each Gazebo thread's state and, where it can attach, a backtrace of every thread (gdb is installed). It would also copy Gazebo's console log into the run. The classification is unchanged. | **Recommended, with K1.** It changes no outcome, and the next kill would show where Gazebo blocks. The design must settle whether the runner may attach: `ptrace_scope` is 1, which allows only an ancestor, and Gazebo is reparented to the namespace's PID 1 after PX4 exits. |
| N1 | K1 alone, unchanged. | Accepts the roughly 8 % chance that V2-0 fails again from this alone, without learning more. |
| N4 | Send the SIGINT to Gazebo's main thread (thread-directed) instead of the process. | If the inference holds, every stop would follow the graceful order. It does not address r2's or P6's shape (2 of the 7). Unverified; it needs its own design and evidence, and it changes the stop path P3 defined, through a P9 override. |
| N3 | Stop Gazebo through its server-control service instead of SIGINT, so the stop runs outside a signal handler. | Not recommended now: the stop would then always run off the main loop's thread, the shape of 5 of the 7 kills. |
| G5 | Exempt the cleanup kill from V2-0. | Not recommended: it relaxes a criterion. |

**M3 stays stopped** until a V2 record passes (H11). Nothing further is authorized.

## 22. K1 with N2 chosen: record revision r5 and recording a Gazebo hang (2026-12-06)

**"Authorize r5 with N2."**
* **The plan:** K1 (§20), with N2 (§21). F2b is flown again unchanged, on a prepared host. The P9 runner records a
  Gazebo shutdown hang if one happens.
* **This step is offline:** code and tests only. Each of the following needs its own authorization:
  * a new V2 candidate, under a new development-only approval;
  * its 5 V2 flights;
  * record r5.

**Record revision r5**
* `v1/p9_v2_record.py`: `REVISION` r5, `PREVIOUS` r4 (`5f15b724…`). `governed_by` ends "§17: F2b, §22: N2".
* `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r5.json`.
* The stale test line (§20) is replaced. The test no longer asserts that the record is absent, which held only before
  a revision's flights. The compile-once refusal is still tested.

**N2: the P9 runner's stop of Gazebo** (`stop_gazebo`, called by P3's shutdown through `stop("gazebo")`):
1. **Before the SIGINT,** while Gazebo runs, its console log is located:
   * first, the `server_console.log` it holds open (`/proc/<pid>/fd`);
   * otherwise, the first log under `~/.gz/sim/log` that started within 240 s of the run's start, as in the study
     (§21).
2. **The SIGINT and the 15 s grace,** as in P3.
3. **If Gazebo still runs after the grace,** before the kill:
   * **a. Thread states** → `gz-hang-threads.json`. For each Gazebo thread: id, name, state, wait channel, the
     blocked and pending signal masks, and the system call where the kernel allows it to be read. The process's shared
     pending, caught and ignored masks are also recorded.
     * A thread inside the SIGINT handler has SIGINT in its blocked mask, because `std::signal` blocks the signal
       while its handler runs.
     * So the record names the thread that took the signal. The list of such threads goes into the summary.
   * **b. A backtrace of every thread** → `gz-hang-gdb.txt`, with its exit code.
     * The command is `gdb -nx -batch -p <pid>` with `thread apply all bt`, and at most 60 s.
     * debuginfod is off (`set debuginfod enabled off`, `DEBUGINFOD_URLS` empty), so nothing is fetched from the
       network.
     * **Checked offline** (no SITL), with `ptrace_scope` 1:
       * Outside a namespace, gdb could not attach to a sibling process. It printed "Could not attach to process"
         and still exited 0.
       * In a namespace made as the runner's (`unshare --user --map-current-user --keep-caps --mount --pid --fork
         --mount-proc`), the ambient capabilities were full. gdb attached to a sibling, printed its backtrace and
         detached.
     * gdb's lines are recorded: `attached` (gdb's "detached" line) and `attach_refused`. The exit code alone does
       not tell.
   * **c. The kill,** as in P3.
   * An error in a or b is recorded and never prevents the kill.
4. **After Gazebo has exited or been killed,** its console log is copied into the run as `gz-server-console.log`. Its
   shutdown order is recorded, with the six lines of §21.
5. **The summary's `p9.gazebo_shutdown`:**
   * `console_log`: source, how it was found, the hash, the order, and whether it is the normal order;
   * `hang`: null, or the thread record, the threads with SIGINT blocked, and the gdb result.

**What does not change**
* The stop signal, the grace, the kill and the process record P3 classifies. A hang stays
  `cleanup:gazebo:forced_kill_after_grace`.
* **Time:** the record adds at most about 60 s to the cleanup, and only when Gazebo hangs.
* **One edge case:** if Gazebo exits during the record, it is not killed. P3 then classifies the late exit as
  `graceful_deadline_exceeded`, which is still a failure.

**The flights (K1): the operator prepares the host**
* Windows power mode set to best performance.
* The laptop on AC power, with no other heavy work.
* This session idle during the flights, except for the PID watcher.

§20's host-speed index can then be read from each flight afterwards.

**Step done (2026-12-06):**
* **Code:** `p9_runner.py` has `stop_gazebo` and its helpers; `p9_manifest.py` and `v1/p9_v2_record.py` carry r5.
* **Tests:** 6 new runtime tests, and the §20 stale line is replaced. 222 tests pass, with no failure. The nodes
  check passes, specs are `83037c29…` with no differences, and the package is unchanged (`60761030…`).
* **Not done:** no candidate is frozen and nothing is flown. The next step is a new V2 candidate under a new
  development-only approval; it needs its own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 23. The V2 candidate for r5 frozen (2026-12-06)

**"Authorize V2 candidate"** (answering "Authorize the V2 candidate for r5?").

**The candidate: `c6a8964c05929572a33bdf672ea05ab9272b4bd21003816643755f10a075d6eb`**
* File: `state/p9-candidate-v2-dev-3b643c4.json` (`f1d44fa4…`).
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].

**The approval:** `state/p9-policy-A-approval-v2r5-dev.json` (`02c345eb…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 81 P9 files with digest `0d5d0eed…` at commit `3b643c4`.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r4 approval.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `7e51333e`, and the derived server configuration
  `dbb151d3…`.

**Against `7e51333e`, only these differ:**
* 5 P9 files, those of §22: `p9_runner.py`, `p9_manifest.py`, `v1/p9_v2_record.py`, and the two test files;
* the approval inside `runtime`;
* the frozen head and time.

**Next:** the 5 V2 flights and record r5 need their own authorization.
* The operator prepares the host first: best-performance power mode, AC power, and no other heavy work.
* During the flights, this session runs only the PID watcher.
* The sequence took about 26 min last time.

## 24. The V2 flights for r5, and the V2 record r5 (2026-12-06): E-11 UNMET in V2-D1 and V2-D2 (P9-C9 stop)

**"Authorize V2 flights."**

**The host before the launch**
* AC power, the best-performance power overlay, host CPU about 1 %.
* The P7 host check requires that overlay. It recorded the same overlay and AC power in r2's and r4's sequences too, so
  K1's preparation changed nothing on power. The only difference was an idle host.

**The sequence**
* Authorization `state/p9-authorization-p9-v2-5-c6a8964c0592.json` (`94595a90…`).
* Flown 04:38:49–05:01:24Z (21.9 min). Result `316ccb0b…`, ledger `603d1f26…`.
* 5 of 5 valid, with no replacement and no stop. The candidate was unchanged at the end, with drift [].

| Flight | Outcome | Wall (s) | RTF | Position p95 (m) | E-11 stops: n, t_stop max (s), d_stop max (m) | Heading vs truth, mean |
|---|---|---|---|---|---|---|
| V2-D1 | failure (`observation_gap` at 177.06 s) | 223.3 | 0.9766 | 0.112 | 2, 1.44, 0.196 | +0.15° |
| V2-D2 | failure (`observation_gap` at 143.26 s) | 188.4 | 0.9772 | 0.081 | 0 | −0.19° |
| V2-D3 | goal_success | 257.7 | 0.9779 | 0.067 | 3, 1.64, 0.235 | +0.12° |
| V2-D4 | goal_success | 257.7 | 0.9785 | 0.056 | 3, 1.72, 0.285 | −0.16° |
| V2-D5 | goal_success | 258.7 | 0.9745 | 0.059 | 3, 1.66, 0.241 | −0.02° |

**Record r5:** `docs/evidence/v3_sim_p9_v2_record_r5.json` (`34eec40c…`) is **NOT PASSED**.
* V2-0 and V2-6 are unmet, in V2-D1 and V2-D2.
* V2-1..V2-5 and V2-7 are met in all five flights.
* `p9_c9_stop` is true: E-11 (V2-6) is unmet.

**Findings**
1. **RTF recovered:** 0.974–0.979 in every flight, against 0.914–0.945 in r4, so V2-7 is met. This fits §20: the
   slowdown was the host's, and it was transient.
2. **F2b holds:** E-10 is met in all five flights, and the heading is within 0.19° of truth on average.
3. **N2 worked:**
   * every flight kept Gazebo's console log, found as its open file;
   * every shutdown followed the normal order;
   * no hang occurred, so no thread record was made, and V2-D4 stopped cleanly.
4. **F-V2-9: V2-D1 and V2-D2 ended early.**
   * **What happened.** The P2 controller aborted on `observation_gap` and entered RECOVERY: D1 at 177.06 s
     simulated, D2 at 143.26 s. The P2 integrity error is `stale_state:vehicle_local_position`.
   * **Why E-11 is unmet.** E-11's scripted stops come at about 150, 166 and 182 s, so the flights were cut short
     before all of them. D1's two measured stops met E-11 (t_stop ≤ 1.44 s, d_stop ≤ 0.196 m). D2 had none.
   * **Why V2-0 is unmet.** The abort and the integrity items with it.
     * In both flights: `p2:timing`, depth state association, the RGB-absence snapshot, `mc_causal_yaw:p2_integrity_missing`.
     * In D1 also: depth delivery loss, depth receipts missing from the native ledger, and an RGB-absence monitor
       gap.
   * **Safety.** Neither flight had a safety event or a safety-unverified item.
   * **Whole-flight RTF** was 0.977 in both. Whether the stack stalled briefly, and why `vehicle_local_position` went
     stale, are **not investigated**.
   * **Not new.** An `observation_gap` abort also happened once in P7's M5 pilot (40 flights).

**What it means**
* **P9-C9:** E-11 is unmet, so M3 stops, and the operator decides.
* **What stays as written:** the candidate `c6a8964c…`, its result and ledger, and record r5. Nothing is retried
  automatically.
* **What could follow, only on the operator's authorization:** a read-only investigation of F-V2-9.
  * Which observation went stale, and for how long.
  * What the host and the stack did at that moment, from the timing trace and the resource samples.
  * Whether P7's earlier case looks the same.

## 25. F-V2-9 investigated: the `observation_gap` aborts in V2-D1 and V2-D2 (2026-12-06)

**"Investigate F-V2-9."** The investigation was read-only.
* **Tool:** `diagnostics/p9/p9_observation_gap_study.py`, with 3 tests.
* **Record:** `docs/evidence/v3_sim_p9_observation_gap_study.json` (`bfc96849…`, written once). It reads the
  controller's timing trace in all 398 runs that still have one (P2–P9).
* **Checked by hand, not in the record:**
  * the kernel log and Windows' event logs at both moments;
  * the rosbag writer's settings and a write probe;
  * a write-stall probe on WSL's disk, run for 5 seconds and then 5 minutes (finding 7).

  These used scratch files only; no SITL was run.

**The rule that fired.** The P2 rule is unchanged; in P9 it runs through P4's mission in the controller.
* Each control tick takes the latest PX4 `vehicle_local_position` sample.
* If that sample's PX4 timestamp is more than `max_sample_gap_sim_s` (0.2 s) after the previous tick's sample, the
  controller aborts with `observation_gap` and enters RECOVERY, which sends LAND.
* The evaluator's `p2_integrity_error: stale_state:vehicle_local_position` fits the same event. The first records
  after the stall carry a new ROS time (177.028 s in D1) but an old PX4 time (176.544 s). They are 0.48 s apart, over
  the 0.25 s freshness limit.

**Findings**
1. **The controller stopped inside one write of its own evidence: 0.553 s in D1 and 0.296 s in D2.**
   * The controller node runs on one thread. It writes every received message to its rosbag (sqlite3) and its event
     log before it handles the next message.
   * Both stalls are a single `bag_write:/clock` call inside the `/clock` callback, at 176.54 s and 142.96 s
     simulated. Nothing else ran meanwhile.
   * In each of the two flights, this is the only span over 50 ms.
   * Afterwards the first tick still used the old sample. The queued messages then drained within about 10 ms, and
     the following tick took a sample 0.552 s (D1) and 0.304 s (D2) newer than the previous tick's.
   * That is over 0.2 s, so the controller aborted with `observation_gap`, 49 ms (D1) and 20 ms (D2) after the stall
     ended.
2. **PX4 and the simulator did not stop.**
   * PX4's timestamps continued in 16–32 ms steps across the stall.
   * ROS time advanced 0.508 s in D1 (in 0.583 s) and 0.296 s in D2 (in 0.311 s).
   * The `/clock` bridge kept publishing. The controller's queue held only the last 50 messages (0.2 s). So the first
     `/clock` message it handled after the stall was newer than the last one before it by 0.300 s in D1, and by
     0.088 s in D2.
3. **Every process that writes a record per message stopped at the same moment, and all resumed together.**
   * Eight files of five other processes, in each flight:
     * the sensor adapter's two files;
     * the source probe's three files;
     * the truth observer's file;
     * the lidar recorder's file;
     * the MAVLink packet log.

     The controller's own P4 decision log is a ninth file. Each file's receipt gap covers most of the stall, and it
     ends within about 15 ms of the stall's end.
   * In D1 the resource sampler was late: its interval was 1.448 s instead of 1.0 s. The 1-minute load rose from 4.88
     to 5.29. Linux counts tasks waiting on I/O in that load.
   * The processes that write nothing per message kept running: Gazebo, PX4 and the clock bridge.
   * **So the stall was in the file system.** Writes to WSL's virtual disk (ext4) blocked for every writer at once.
     Its cause inside the kernel or on Windows is **not recorded**:
     * no kernel message near either moment (only the usual GPU `dxg` lines);
     * no event in Windows' System, Application, Defender or Hyper-V logs in either minute;
     * no write burst: disk allocation was steady at 7–11 MB/s across both stalls;
     * no memory pressure: 6.7 GB was available.
   * The rosbag writer has no cache (`max_cache_size` 0) and does not sync per message. A probe measured about 14 µs
     per write, with no journal file. So these were ordinary writes that blocked; one probe write also took 67 ms.
4. **P7's two `observation_gap` aborts were the same event.** Both were in the M5 pilot (2026-11-21): `p7p-5000016`
   and `p7p-5000010`.
   * Their stalls were 0.292 s and 0.253 s, in the same `bag_write:/clock`.
   * The writers present blocked with them: 7 of 7 in `p7p-5000016`. In `p7p-5000010` it was 6 of 7; the MAVLink log
     paused only for the stall's last 0.16 s.
   * PX4 time was continuous, and the sample jumps were 0.32 s and 0.28 s.
   * **A correction to P7's reading.** The P7 pilot record took a minimum interval RTF of 0.013 to mean that the
     simulator "briefly almost stalled". The simulator ran: ROS time advanced 0.308 s in 0.309 s. A recorder that was
     itself blocked receives a queued `/clock` message late, and that gives such a reading. In D1, the source probe's
     `/clock` records give 0.042 across the stall. The P7 record stays as written.
5. **How often, across 398 runs with the controller's trace (P2–P9):**
   * 376 runs had no span over 50 ms. 15 had a largest stall of 0.05–0.2 s, and none of the stalls over 0.1 s
     (0.198, 0.131 and 0.114 s) caused an abort.
   * **7 runs had a stall of 0.2 s or more, and all 7 ended in a controller failure:**
     * **4 are this event,** the shared file-system stall in `bag_write:/clock`: P7's two, and r5's D1 and D2. All 4
       ended in `observation_gap`.
     * 1 in P8 (`p8h-6000033`): 0.787 s, while rewriting `ros-graph.json`. It ended in `stale_action`, raised at the
       end of the same callback, so the record has no detail for it. Checked by hand with the tool's functions, only
       the controller stalled.
     * 2 in P2's ground runs of 2026-09-12 (`publish:offboard_control_mode`): the shared-memory wait that P2-R3 fixed.
   * **The rate of the shared stall:** 4 in the 196 runs since P7, about 2 %. The stalls come in clusters:
     * P7's two came 20 minutes apart in one block;
     * r5's two came 3.5 minutes apart;
     * r1–r4's 16 V2 flights had none.
   * **What the rate means for a re-fly.** At 2 % per flight, a 5-flight sequence meets at least one stall with about
     10 % chance. Two in five, as in r5, has a chance under 0.5 % at that rate, so the rate that morning was higher.
     Together with the Gazebo cleanup kill (§21, about 8 %), an unchanged re-fly fails from these two causes alone
     with about 17 % chance.
6. **P6's prediction does not hold.** P6's M3 offline report (§3 item 1, fault F5.02, a 0.3 s controller stall)
   concluded from the source that a stall below `COM_OF_LOSS_T` "most likely goes undetected in flight". Its reason:
   the queues drain one message per subscription per pass, so consecutive ticks would see small steps.
   * The first tick after the stall does see the old sample, as P6 said. But the queues then drain within about
     10 ms, before the following tick, and that tick sees the whole jump. So any stall longer than 0.2 s simulated
     ends in an abort.
   * The characterization flight X-F5.02 was never flown. P6's records stay as written.
7. **The host's disk, probed now.**
   * **The probe:** scratch files on WSL's ext4, with no SITL running.
     * Six writers each appended 250 lines a second, and one bulk writer wrote about 9 MB a second, about the
       flights' rate.
     * I/O pressure and dirty pages were sampled every 50 ms.
   * **In a 5-second trial, all seven writers blocked together for 0.204–0.208 s.**
     * Linux's I/O pressure counter recorded 208 ms of "full" stall in that window: every running task was waiting
       on I/O.
     * Only 6 MB of data was dirty.
     * So the stall is below the page cache: in the virtual disk, or in ext4's journal waiting on it.
   * **In the 5-minute trial that followed,** no write took over 12 ms, though dirty data reached 300 MB.
   * **So the host reproduces the event, but rarely and not on demand.**
   * **The disk:** WSL's disk is a 380 GB file on D:, an NVMe SSD with 1.08 of 1.9 TB used. Windows Defender's
     real-time scanning is on, and reading its exclusions needs an administrator.
   * **One more observation:** during the 5-minute trial, new WSL connections timed out for a while
     (`Wsl/Service/WSAETIMEDOUT`). The trial's writers ran normally meanwhile.

**What it means**
* **P2's freshness rule worked as designed.** It failed closed when the controller had not seen PX4 for more than
  0.2 s, and both flights landed and disarmed. No safety event occurred.
* **The cause is outside P9.**
  * The frozen P2 controller writes its evidence on its control thread.
  * WSL's disk sometimes blocks all writers for 0.25–0.55 s.
* **Neither can be changed under the contract.** The 0.2 s rule is a frozen threshold, and the P2 node is frozen
  source.

**Options (the operator decides):**

| | Option | Assessment |
|---|---|---|
| **W1** | **Re-fly unchanged, as record r6, on a prepared host.** The r6 step is only the revision, then a candidate, then the flights. Each needs its own authorization. | **Recommended, with W4 if the operator wishes.** The stall is random and rare. An unchanged re-fly fails from it with about 10 % chance, and about 17 % together with the Gazebo kill (§21). The stalls came in clusters, so a stall early in the sequence may mean a bad episode. |
| W4 | **Host checks by the operator before the flights:** exclude WSL's disk file (`D:\WSL\Ubuntu-24.04\ext4.vhdx`) from Defender's real-time scanning; run no backup, sync or indexing on D: during the flights; keep space free on D:. | These are the operator's security settings; this investigation can neither read nor change them. It is not shown that any of them causes the stall. Goes with W1. |
| W3 | **Keep the run's files in memory during the flight:** a tmpfs run directory, copied to WSL's disk after the run. | The only option that removes the cause without touching the frozen P2 node or its threshold: no writer would wait on the disk. But it changes where P3's runner writes, and needs 1.3–2.0 GB of memory per flight (6.7 GB was available). The evidence is lost if the host fails mid-flight. It needs its own design, tests and verification. Worth it if the stall recurs. |
| W2 | **Record the I/O state during the flights,** with W1: I/O pressure, dirty and writeback pages, and the disk's counters, every 50 ms. | Record-only. The probe already places the stall at the disk, so this would mostly confirm it. Optional. |
| — | Relax `max_sample_gap_sim_s`, exempt `observation_gap`, or make P2's node write in the background. | Not allowed: the first two relax a frozen threshold, and the third changes frozen P2 source. |

### W1 chosen (2026-12-06, "Choose W1")

The operator chose W1: the next re-fly is unchanged, and it becomes V2 record **r6** (the previous record is r5,
`34eec40c…`). Choosing W1 authorizes nothing yet.

**The r6 step** is offline, and it needs its own authorization:
* `v1/p9_v2_record.py`:
  * `REVISION = "r6"`;
  * `PREVIOUS` is record r5;
  * `governed_by` gains "§25: W1".
* `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r6.json`.
* The V2 tests assert r6, and r5's hash as the previous record.
* Nothing else changes. The runner, N2's records, the controller and the package (`60761030…`) stay as they are.

**After the step:**
* A new V2 candidate, then the 5 V2 flights. Each needs its own authorization.
* The flights are flown on a host the operator has prepared, as for K1:
  * AC power and the best-performance power mode;
  * no other heavy work;
  * this session idle during the flights, except for the PID watcher.
* W4's host checks are the operator's to make or to skip.
* **The two random risks remain:**
  * the disk stall, about 10 % per 5-flight sequence;
  * the Gazebo cleanup kill, about 8 % (§21), which N2 still records if it happens.

**Step done (2026-12-06, "Authorize r6 step"):**
* **Code:**
  * `v1/p9_v2_record.py`: `REVISION = "r6"`, `PREVIOUS` is record r5 (`34eec40c…`), and `governed_by` ends
    "§22: N2, §25: W1". The revisions list records r5 as not passed and names r6.
  * `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r6.json`.
* **Tests:** the V2 record test asserts r6, r5's path and hash, and the new `governed_by`. The compile-once refusal
  is still tested.
* **Checks:**
  * 225 tests pass with no failure: the 222 of §22 and the 3 of the observation-gap study.
  * The nodes check passes.
  * The specs are `83037c29…`, with no differences.
  * The package is unchanged (`60761030…`).
* **Not done:** no candidate is frozen and nothing is flown. The next step is a new V2 candidate under a new
  development-only approval, and it needs its own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 26. The V2 candidate for r6 frozen (2026-12-06)

**"Authorize V2 candidate"** (answering "Authorize the V2 candidate for r6?").

**The candidate: `ab38d1e6b83d096a7ec5019a49f69c2c245dc13ffc6862401f040d279ec451ba`**
* File: `state/p9-candidate-v2-dev-b65ba0c.json` (`571a383f…`).
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].

**The approval:** `state/p9-policy-A-approval-v2r6-dev.json` (`4c434b0c…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 81 P9 files with digest `9bf3a124…` at commit `b65ba0c`.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r5 approval (`02c345eb…`). Only the channel, the time, the digest, the commit, the phase
  and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `c6a8964c`, and the derived server configuration
  `dbb151d3…`.

**Against `c6a8964c`, only these differ:**
* the 3 P9 files of the r6 step (§25): `p9_manifest.py`, `v1/p9_v2_record.py` and `validation/test_p9_v2.py`;
* the approval inside `runtime`;
* the frozen head and time.

**Next:** the 5 V2 flights and record r6 need their own authorization.
* The operator prepares the host first: AC power, the best-performance power mode, and no other heavy work. W4's
  checks are the operator's to make or to skip.
* During the flights, this session runs only the PID watcher.
* The r5 sequence took about 22 min.

**M3 stays stopped** until a V2 record passes (H11).

## 27. The V2 flights for r6, and the V2 record r6 (2026-12-06): STOPPED after V2-D3 on a safety event, NOT PASSED

**"Authorize V2 flights."**

**The host before the launch:** the P7 host check passed: AC power, the best-performance power overlay, host CPU,
no simulator process, the workspace lock free, and the disk floor. During the flights this session ran only the PID
watcher.

**The sequence**
* Authorization `state/p9-authorization-p9-v2-5-ab38d1e6b83d.json` (`bb1463a8…`).
* Flown 06:36:56–06:53:10Z (15.6 min). Result `83cbcfde…`, ledger `01114675…`.
* **STOPPED after V2-D3** by the stop rule, on V2-D3's safety events: `p2:command_sequence`,
  `native_commands:vehicle_self_command_on_gcs_link`, `p2_ulog:command_sequence` and `p2_ulog:failsafe_observed`.
* 3 flights flown, all valid. V2-D4 and V2-D5 were not flown. There was no replacement. The candidate was unchanged at
  the end, with drift [].

| Flight | Outcome | Wall (s) | RTF | Position p95 (m) | E-11 stops: n, t_stop max (s), d_stop max (m) | Heading vs truth, mean |
|---|---|---|---|---|---|---|
| V2-D1 | failure (`observation_gap` at 202.66 s, in GOAL_HOVER) | 275.7 | 0.8901 | 0.098 | 3, 1.80, 0.280 | +0.09° |
| V2-D2 | goal_success | 275.7 | 0.9164 | 0.077 | 3, 1.96, 0.295 | −0.06° |
| V2-D3 | failure (`stale_state:vehicle_local_position` at 199.59 s, at the goal in TRANSIT), safety events | 270.6 | 0.9498 | 0.067 | 3, 1.69, 0.229 | +0.09° |

**Record r6:** `docs/evidence/v3_sim_p9_v2_record_r6.json` (`0f1a3b57…`) is **NOT PASSED**. It was compiled once
(log `logs/p9-v2-record-ab38d1e6b83d.log`); its previous record is r5 (`34eec40c…`).
* The sequence is incomplete (`sequence_ok` false), so no criterion is met at the record level, and `p9_c9_stop` is
  true.
* Per flight:
  * V2-1..V2-6 are met in all three flights.
  * V2-0 is unmet in V2-D1 and V2-D3.
  * V2-7 is unmet in all three.

**Findings**
1. **E-10 and E-11 held in every flight flown.**
   * Position p95 was at most 0.098 m, and the heading was within 0.09° of truth on average.
   * All 9 scripted stops met E-11.
2. **RTF fell again: 0.890, 0.916 and 0.950,** all under V2-7's 0.95 (V2-D3 by 0.0002).
   * r5 reached 0.974–0.979 with the same flight content, and the host check passed before this launch.
   * As in r4 (§20), the loss is in the host's speed, not the candidate's. Its cause this time is not investigated.
3. **F-V2-9 recurred in V2-D1 and V2-D3.** Each time, the P2 controller stopped inside one write of its own rosbag
   (the observation-gap study's functions, run read-only on the three runs).
   * **V2-D1:** 0.350 s, in `subscription_callback:vehicle_local_position > bag_write:…/vehicle_local_position_v1`,
     at 202.36 s simulated.
     * Six of the other eight writers resumed within 6 ms of the controller, after gaps of 0.08–0.29 s. So they were
       blocked only for the stall's last part. By the study's rule (a gap covering 80 % of the stall), only
       `source/poses.jsonl` (0.286 s) was blocked with it.
     * The sample jumped 0.304 s, and P2 aborted on `observation_gap` 28 ms after the stall.
     * The sample was still valid at the abort, so P2 sent LAND (commands `[176, 400, 21]`). The vehicle landed and
       disarmed, with no safety event.
   * **V2-D3:** 0.405 s, in `subscription_callback:vehicle_attitude > bag_write:…/vehicle_attitude`, at 199.17 s.
     All 9 per-message writers were blocked with it: the same shared stall as r5's.
   * V2-D2 had no controller stall of 0.05 s or more.
4. **New in V2-D3: the stall ended on P2's freshness rule, not its gap rule, so P2 left the vehicle to PX4's
   failsafe.**
   * **The abort.** After the stall, the first tick ran before a new `vehicle_local_position` arrived.
     * The cached position was at PX4 time 199.144 s, with the clock at 199.584 s: 0.44 s old, over
       `position_fresh_sim_s` (0.25 s).
     * So P2 aborted with `stale_state:vehicle_local_position`, 34 ms after the stall.
   * **No LAND.** P2's abort reads the same cache again. It was still stale, so P2 sent no LAND. This is the frozen
     P2 design: a healthy Offboard vehicle "may receive one normal LAND command; otherwise observe the existing PX4
     fallback".
   * **PX4's fallback:**
     1. The setpoints stopped, so PX4 set `offboard_control_signal_lost` at 200.20 s (`COM_OF_LOSS_T` 1.0 s).
     2. At 200.21 s PX4 entered RTL (nav_state 5) and set `failsafe`.
     3. RTL (`RTL_TYPE` 0, cone 45°) climbed from 1.9 m to 7.8 m and flew 8 m back to home.
     4. The vehicle landed there, 0.07 m and 0.06 m from the origin, and PX4 disarmed it by landing at 222.16 s.
   * **Safety:**
     * no contact (H1 0);
     * dynamic clearance at least 4.18 m, with the truth checks complete;
     * landed and disarmed.
   * **Why it is a safety event.** The frozen classification (P7's D15, reused by P9) counts three things.
     * The controller's command sequence `[176, 400]`, without LAND: `p2:command_sequence`, and the same from the
       ULog.
     * PX4's failsafe: `p2_ulog:failsafe_observed`.
     * 10 command frames that PX4 sent to itself on the GCS link:
       * 6 are Policy A's landing gimbal-neutral frames (MAV_CMD 1001 and 1000, byte-exact rows a/b/c), sent at the
         start of the RTL. The policy allows them only inside the controller's landing window, which never opened.
       * 4 are MAV_CMD 0 frames near touchdown.
   * **The stop rule fired as written.**
   * **New in flight.**
     * Before V2-D3, every in-flight stall of 0.2 s or more that met P2's sample rules ended on `observation_gap`,
       with LAND (P7 ×2, r5 ×2).
     * The census's only `stale_state` from a stall was on the ground, in P2 (`stale_state:vehicle_attitude`).
     * Which rule fires depends on which callback the executor runs first after the stall. So any such stall can
       also end in PX4's failsafe and a safety-event stop.
5. **The host is in a bad episode.**
   * Shared disk stalls hit 4 of the last 8 flights (r5 D1 and D2, r6 D1 and D3), against 2 in the 393 runs before
     them (§25).
   * V2-7's RTF was unmet in 8 of the last 13 flights (all of r4 and r6).
6. **Windows' logs and disks:**
   * No System or Defender event during the flights.
   * The storage optimizer's routine analysis of C: and D: finished at 06:37:43Z and 06:38:11Z. That was before
     V2-D1's flight and minutes before either stall. The same analysis also ran at 00:37Z and 02:38Z.
   * Both NVMe disks report healthy, and D: has 880 GB free.

**What it means**
* **Record r6 is NOT PASSED, and M3 stays stopped (P9-C9).** The sequence was stopped on a safety event, and the
  record cannot meet E-10 or E-11. The operator decides.
* **What stays as written:** the candidate `ab38d1e6…`, its result and ledger, and record r6. Nothing is retried
  automatically.
* **What the safety event was.** A host disk stall made the frozen P2 controller fail closed without LAND, and
  PX4's designed failsafe flew the vehicle home and landed it, with no contact.
* **What is not relaxed:** the classification and the stop rule are frozen, and stay as written.
* **P9's own measurements held:** E-10 and E-11 were met in every flight flown.

**Options (the operator decides; choosing one authorizes nothing by itself):**

| | Option | Assessment |
|---|---|---|
| **Y1** | **End the host's episode, then re-fly unchanged as r7.** The operator makes W4's checks (§25) and restarts Windows and WSL. Before the flights, a short read-only check confirms a quiet host: the P7 host check, plus Windows' disk latency on D: and CPU performance counters for a few minutes. Then the r7 step (revision only), a candidate and the flights, each authorized. | **Recommended.** Both of today's failures, the stalls and the RTF, come from the host, and r5 shows the same content meets RTF on a good host. A restart is the cheapest way to end a degraded episode. A stall can still come (§25 put it at about 2 % per run since P7, before today), and it may now end in a safety stop (finding 4). |
| Y2 | **Investigate the host's episode first (read-only):** Windows' disk latency, CPU performance and the busiest processes while the write probe runs. | It could find the cause before the next choice. But the probe has reproduced a stall only once (§25), so it may find nothing. |
| W3 | **A tmpfs run directory** (§25). | It removes the disk from the controller's path without touching frozen P2. It does not address RTF, and it needs its own design, tests and verification. |
| W1 | **Re-fly unchanged now.** | **Not recommended:** stalls hit 4 of the last 8 flights, and RTF was under 0.95 in 8 of the last 13. |
| — | Relax a threshold, exempt the safety classification, or change P2. | Not allowed. |

### Y1 chosen (2026-12-06, "Choose Y1")

The operator chose Y1. The host's episode is ended first, and the next re-fly is unchanged, as V2 record **r7** (the
previous record is r6, `0f1a3b57…`). Choosing Y1 authorizes nothing yet.

**The r7 step** is offline, and it needs its own authorization:
* `v1/p9_v2_record.py`:
  * `REVISION = "r7"`;
  * `PREVIOUS` is record r6;
  * `governed_by` gains "§27: Y1".
* `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r7.json`.
* The V2 tests assert r7, and r6's hash as the previous record.
* Nothing else changes. The runner, N2's records, the controller and the package (`60761030…`) stay as they are.

**The host, prepared by the operator.** These are the operator's actions; this session neither reads nor changes the
security settings.
* W4 (§25):
  * exclude WSL's disk file `D:\WSL\Ubuntu-24.04\ext4.vhdx` from Defender's real-time scanning;
  * run no backup, sync or indexing on D: during the flights.
* Restart Windows, which restarts WSL. Let the activity after the boot settle before the flights.
* As before: AC power, the best-performance power mode, and no other heavy work.

**The quiet-host check.** It is read-only, and it runs after the operator reports the host ready, before the flights.
* The P7 host check, as before every sequence.
* Three minutes of Windows' counters, with no simulation running:
  * D:'s write latency (`\PhysicalDisk(*)\Avg. Disk sec/Write`);
  * the CPU's performance (`\Processor Information(_Total)\% Processor Performance`);
  * the busiest processes.
* The readings are reported, not judged against a new threshold. The operator decides whether to fly.

**The order:**
1. The r7 step.
2. A new V2 candidate under a new development-only approval.
3. The operator prepares the host, and the quiet-host check runs.
4. The 5 V2 flights and record r7.

Steps 1, 2 and 4 each need their own authorization. Steps 1 and 2 can come before the restart.

**The risks that remain:**
* A disk stall can still come, and since V2-D3 it can end in PX4's failsafe and a safety-event stop (finding 4).
* The Gazebo cleanup kill, about 8 % per sequence (§21). N2 still records it if it happens.

**Step done (2026-12-06, "Authorize r7 step"):**
* **Code:**
  * `v1/p9_v2_record.py`: `REVISION = "r7"`, `PREVIOUS` is record r6 (`0f1a3b57…`), and `governed_by` ends
    "§25: W1, §27: Y1". The revisions list records r6 as not passed and names r7.
  * `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r7.json`.
* **Tests:** the V2 record test asserts r7, r6's path and hash, and the new `governed_by`. The compile-once refusal
  is still tested.
* **Checks:**
  * 225 tests pass with no failure.
  * The nodes check passes.
  * The specs are `83037c29…`, with no differences.
  * The package is unchanged (`60761030…`).
* **Not done:** no candidate is frozen, the host is not prepared, and nothing is flown. The next step is a new V2
  candidate under a new development-only approval, and it needs its own authorization. It can come before the
  restart.

**M3 stays stopped** until a V2 record passes (H11).

## 28. The V2 candidate for r7 frozen (2026-12-06)

**"Authorize V2 candidate"** (answering "Authorize the V2 candidate for r7?").

**The candidate: `7bcd47835ce1186dbe6f3ac945c313ae92c920070dde76ab75dfa836b764eecc`**
* File: `state/p9-candidate-v2-dev-d980208.json` (`62033cb7…`).
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].

**The approval:** `state/p9-policy-A-approval-v2r7-dev.json` (`6d55d85a…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 81 P9 files with digest `33fd2eef…` at commit `d980208`.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r6 approval (`4c434b0c…`). Only the channel, the time, the digest, the commit, the phase
  and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `ab38d1e6`, and the derived server configuration
  `dbb151d3…`.

**Against `ab38d1e6`, only these differ:**
* the 3 P9 files of the r7 step (§27): `p9_manifest.py`, `v1/p9_v2_record.py` and `validation/test_p9_v2.py`;
* the approval inside `runtime`;
* the frozen head and time.

**Next (Y1, §27):**
1. The operator prepares the host: W4's checks, then a restart of Windows and WSL. Let the activity after the boot
   settle.
2. Once the operator reports the host ready, the read-only quiet-host check runs: the P7 host check, and three
   minutes of Windows' counters (D:'s write latency, the CPU's performance, the busiest processes). The readings are
   reported, and the operator decides whether to fly.
3. The 5 V2 flights and record r7, which need their own authorization. During the flights this session runs only
   the PID watcher. The r5 sequence took about 22 min.

**M3 stays stopped** until a V2 record passes (H11).

## 29. The host diagnosed before the r7 flights (2026-12-06, read-only)

**Asked by the operator before any Windows security change or restart:**
* attribute the disk stalls only on measured evidence;
* separate CPU scheduling, memory pressure, storage latency and antivirus overhead;
* say whether `wsl --shutdown` is enough instead of restarting Windows;
* change no Defender setting, no P9 file, no threshold, no manifest and no evidence. The candidate `7bcd4783…` is
  unchanged.

**What was done:**
* An inventory of Defender, services and processes, and of the WSL VM.
* Windows' event logs, all 128 with records, from 15 s before to 75 s after each of the four V2 stalls (r5 D1 and D2,
  r6 D1 and D3).
* Docker Desktop's own logs.
* A measured session with no SITL, 08:01–08:16Z:
  * Windows' counters every second: the D: disk, the CPU and its frequency, the thermal limit, the hypervisor's vCPU
    wait, memory, and per-process CPU (Defender, Search, the VM, Memory Compression).
  * The guest every 50 ms: pressure stall information (PSI), reclaim and compaction, CPU steal, and each virtual
    disk's writes, flushes and in-flight requests.
* The session's phases:
  * 3 minutes idle;
  * 5 minutes of the flight-like write probe (§25);
  * six 5-second probes;
  * 2 more idle minutes for the flush latency.
* **Not available:**
  * Defender's Performance Analyzer (`New-MpPerformanceRecording`) and Defender's exclusions need an
    administrator. This session is not elevated.
  * The Hyper-V per-VHDX latency counters returned no data without elevation.

**Findings**
1. **The past stalls cannot be attributed to any Windows process from the existing evidence.**
   * No event in any Windows log at any of the four stalls: no Defender, Search, backup, scheduled-task, storage or
     kernel event.
   * The runs record nothing on the Windows side.
   * The guest's available memory at the stalls was 6.7–7.1 GB, as in every phase since P3.
2. **Defender: no measurable involvement.**
   * Real-time protection is on, with tamper protection.
   * `MsMpEng` used 0.3–0.7 % of one core on average.
   * Its CPU did not rise with 9 MB/s of WSL writes (idle 0.67 %, probe 0.34 %).
   * It was at 0 in every second with a latency event below.
   * Its scans (2026-12-05 03:32Z, finished; 2026-12-06 03:23Z, stopped) are far from every stall.
   * In these measurements, Defender's activity did not follow the VM's writes to its VHDX.
3. **Windows Search, backup and sync: idle.**
   * `SearchIndexer` was at 0 % CPU, with about 0 KB/s of I/O.
   * No backup software is installed. File History and Windows Backup are stopped, and OneDrive's sync service used
     no measurable CPU.
   * The storage optimizer's analysis runs about every 2 hours, at none of the stalls.
4. **CPU scheduling: no delay at this load.**
   * The host's CPU utility was 8–10 %, and its frequency 99–162 % of nominal.
   * No thermal throttling: passive limit 100 %, throttle reasons 0, at most 90 °C.
   * The hypervisor's vCPU wait per dispatch was about 2.6 µs (worst vCPU at most 24 µs), and the guest's steal
     was 0.
   * The flights' own CPU load (about 5 cores) was not reproduced, because no SITL was launched.
5. **Memory: pressure on both sides.**
   * **The host:**
     * 31.7 GB of RAM, with 49.4 of 70.8 GB committed and about 7 GB available.
     * Memory Compression held 5.8–7.0 GB.
     * WSL's VM (`vmmemWSL`) has 16.2 GB committed but only 3.7–5.4 GB resident.
     * Under the probe, the VM's page faults reached 29,000/s and the host's page reads 4,150/s. Memory
       Compression's CPU reached 41 %.
   * **The guest:** under the probe it had 1,566 compaction stalls and direct reclaim, and memory PSI "full" for
     1.75 s in 5 minutes.
   * **Not shown to stall a write:** no probe write took over 8 ms.
6. **A second workload shares the VM and the disk: Docker Desktop's Kubernetes.**
   * Running since 2026-12-04T16:12:03Z, so through all of r1–r6. Whether it ran on 2026-11-21 (P7's two stalls)
     cannot be told: those logs have rotated away.
   * It holds 7.5 GB of the VM's 15.85 GB and uses about 0.2 cores around the clock.
   * It writes about 12 times and flushes about 4.5 times a second, to `docker_data.vhdx`. That file is on D:, the
     same NVMe drive as Ubuntu's `ext4.vhdx`.
   * At idle it accounts for nearly all of the guest's I/O "full" pressure: 2.65 s in 3 minutes.
7. **Storage: rare latency events on D:, one of them in the host's flush or virtual-disk path.**
   * **Usually fast:** D:'s write latency averaged 1.6–1.9 ms (at most 9 ms in a second) at idle and under the
     probe. In 2 idle minutes, 538 flushes from Docker's disk and 10 from Ubuntu's took at most 5 ms each.
   * **Three events in 15 minutes:**
     * 08:08:31Z: two Ubuntu writes took 67 ms each while D: wrote nothing in that second. The delay was in the
       host's flush or virtual-disk path, not in the drive's writes.
     * 08:09:01Z: Docker's writes took 16 ms each.
     * 08:10:13–17Z: Docker's writes took 39–61 ms each, and D:'s average write latency reached 91 ms in one
       second. The guest's I/O was fully stalled for 193 ms and 284 ms in two of those seconds. This came 8–12 s
       after the probe deleted a 1.5 GB file. Ubuntu's ext4 is mounted with online `discard`, so the deletion was
       passed to the VHDX as TRIM.
   * **No stall of 0.2 s or more was reproduced** in any probe writer.
   * **What this supports.** The flights' stalls (0.25–0.55 s, every writer blocked below the page cache, §25) fit
     this path, the shared D: virtual-disk and flush path, but are larger and rarer than anything measured here.
     That fit is consistent with the evidence, not proven.
8. **Not a cause, but noted:** the guest's monotonic clock (clocksource `tsc`) runs about 3 % slower than real time,
   and its real-time clock is corrected periodically.
   * The guest drifted 5.66 s in 185 s and 9.48 s in 310 s.
   * V2-7's RTF is measured on that monotonic clock (P3's `native_rtf`).
   * Its relation to Gazebo's pacing is not investigated.

**`wsl --shutdown` or a Windows restart:**
* `wsl --shutdown` resets everything measured as degraded:
  * the VM's memory (Kubernetes' 7.5 GB, its page cache and fragmentation);
  * the 16.2 GB the VM holds in host commit and compression;
  * the virtual-disk path.
* Nothing measured on the host itself needs a restart: the CPU, the thermal limit, the drive, Defender and Search
  were all normal. Windows has been up since 2026-11-13.
* **`wsl --shutdown` alone is not enough while Docker Desktop runs.** It starts its distro and Kubernetes again in
  the same VM. So Docker Desktop must be quit first.

**The minimum host preparation recommended before the five V2 flights** (it replaces §27's W4 checks and Windows
restart, if the operator agrees):
1. **Quit Docker Desktop**, or at least turn off its Kubernetes, before the flights and until they end.
   * It is the only measured, removable contributor: 7.5 GB of the VM, and constant writes and flushes on the same
     drive, with latency events on its disk path.
   * Security: no setting changes. The operator's own containers and Kubernetes workloads stop meanwhile.
2. **Then `wsl --shutdown`, and start Ubuntu again.** This frees the VM's committed memory and resets its memory and
   disk state.
3. **Optional:** close large host applications not needed during the flights (browsers, game launchers), to lower
   the host's commit and compression.
4. As before: AC power, the best-performance mode, and no other heavy work.
5. Then the read-only quiet-host check (§27): the P7 host check, Windows' counters for three minutes, and confirmation
   that only Ubuntu runs in WSL.

**Not recommended:**
* **A Defender exclusion.** No benefit was measured: Defender was idle at every event and did not follow WSL's
  writes.
  * If the operator wants proof, run in an elevated PowerShell during a probe:
    `New-MpPerformanceRecording -RecordTo <file>.etl`, then `Get-MpPerformanceReport -Path <file>.etl -TopFiles 20
    -TopProcesses 10`.
  * An exclusion would be justified only if that report shows `ext4.vhdx` or the VM's process with significant scan
    time.
* **Excluding all of D:, or turning real-time protection off.** Not allowed (the operator's instruction), and not
  supported by evidence.
* **A Windows restart.** Optional only; nothing measured needs it.
* **Persistent changes:** turning off online `discard`, or changing `.wslconfig`. Changing them is the operator's
  call, and they are worth considering only if a stall recurs after the steps above.

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence. The flights
still need their own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 30. The host prepared and checked before the r7 flights (2026-12-11): NOT QUIET

**The operator chose the recommended preparation of §29** (2026-12-11, "Quit Docker + wsl shutdown"): quit Docker
Desktop, then `wsl --shutdown`, then the read-only quiet-host check. It replaces §27's W4 checks and Windows restart.

**State found at 13:25Z:**
* Docker Desktop was already quit. Its last log line is "engine stopping" at 2026-12-06T11:15:39Z, with Kubernetes
  off, and no Docker process ran.
* All three WSL distros were stopped. Windows had not been restarted (up since 2026-11-13).

**Done:**
* `wsl --shutdown` at about 13:25:30Z (exit 0). The VM process was gone afterwards.
* Ubuntu was started at 13:26:21Z on a fresh VM.
* The read-only pre-check:
  * the candidate verifies as `7bcd4783…`, unchanged;
  * the selected MC-trace build is the frozen one;
  * the V2 items are `V2-D1`..`V2-D5`;
  * there is no result and no marker for it, no live lock and no source drift;
  * the P7 host check passed (AC power online, the power overlay, host CPU, no simulator process, the workspace lock
    free, the disk floor);
  * HEAD is `d980208`.
* **Measured 13:27:30–13:30:30Z, with no SITL:** Windows' counters every second (§29's set) and the guest every 50 ms.

**Findings**
1. **Docker Desktop started again at 13:28:03Z, 33 s into the check.**
   * It was launched by a short-lived process (PID 8160, already gone when looked up), not by this session.
   * Its distro started, and its 256 GB data disk was attached at 13:28:04Z.
   * Its Kubernetes (kind, one node) was running at 13:28:41Z.
   * Docker Desktop is also set to start at sign-in, so a Windows restart would start it again too.
2. **Before that, the host was quiet.** In the first 33 s, the guest's I/O was fully stalled for 0–33 ms per 10 s,
   and D: wrote at most 34 times a second, at most 7.7 ms per write.
3. **After Docker started, the VM and the host were under heavy pressure:**
   * The VM grew from 3.5 to 10.9 GB resident.
   * The host's available memory fell from about 4 GB to 14 MB (13:29:10Z). Its page reads reached 98,000/s.
   * Docker's disk took 39,130 writes in 2.5 minutes, with up to 2,155 in flight, 8.2 ms on average and 65 ms at
     worst in a 50 ms interval.
   * The guest's I/O was fully stalled for 2.4–6.2 s of every 10 s from 13:28:00 to 13:28:50Z, and for 24.3 s in all
     180 s. §29 measured 2.65 s in its 3 idle minutes.
   * Ubuntu's own disk stayed fast (551 writes, 2.7 ms on average).
4. **Other host activity during the check:**
   * a code-editor update installing, from 13:27:16Z;
   * Windows' compatibility appraiser (`CompatTelRunner`), at up to 6.6 cores;
   * System Restore's tasks (`SrTasks`);
   * Defender at up to 1.6 cores (0.12 on average) while these ran.
5. **The host's memory before Docker started:** about 4 GB available, with 44 GB committed. §29 measured about 7 GB
   available. The host's applications held most of it.
6. **The guest's monotonic clock now keeps time.** It drifted −0.04 s in 180 s on the fresh VM, against +5.66 s in 185 s
   in §29. So §29's 3 % slowdown belonged to the long-running VM, and the VM restart removed it.
7. **CPU:** no thermal limit (passive limit 100 % throughout). The temperature averaged 81 °C, at most 91 °C.

**Result: the host was not quiet.** The check has no threshold and is reported only. Docker Desktop and its Kubernetes
run again, so the chosen preparation is undone.

**What remains before the flights** (the operator's):
1. Quit Docker Desktop again, and keep it closed until the five flights end. If it starts again, find what launches it.
2. Let the editor update and Windows' maintenance tasks finish.
3. Optional (§29 step 3): close large applications. The host had only about 4 GB available before Docker started.
4. Then `wsl --shutdown`, and the quiet-host check again.

### The recheck (2026-12-11, "Yes, quit and recheck"): QUIET

**Between the two checks, Windows Update installed WSL 3.0.5.0** (13:41:09–13:44:10Z). This changed the WSL kernel
from 6.18.54.1 to 6.18.58.1, and it ended the VM of the first check.
* The previous WSL version was installed more than 40 days earlier: no install of it is in the logs. So every
  earlier P9 flight ran on that version.
* No P9 run records the kernel, and nothing in the contract binds it. **The r7 flights would be the first on the new
  WSL.** This is the operator's to weigh.

**Done:**
* A read-only process watcher ran from 13:47:52 to 13:53:58Z. It recorded each new process with its parent, to catch
  a relaunch of Docker Desktop.
* Docker Desktop was stopped with `docker desktop stop` (13:47:57–13:48:14Z).
  * No Docker process remained, its service was stopped, and its distro was stopped.
  * One container of the operator's stopped with it.
* `wsl --shutdown` at 13:48:26Z (exit 0). The host then had 15.9 of 31.7 GB free.
* Ubuntu was started at 13:48:35Z, on kernel 6.18.58.1.
* The pre-check was as in the first check: the candidate verifies as `7bcd4783…`, with no result, marker, lock or
  drift. The P7 host check passed.
* **Measured 13:50:04–13:53:04Z, with no SITL,** as in the first check.

**Findings**
1. **Docker Desktop did not start again.**
   * Only Ubuntu ran in WSL, before and after the measurement.
   * The code editor's container extension ran the `docker` command-line tool six times (13:51:15–13:51:26Z). Each
     ran and exited without starting Docker Desktop.
   * The first check's relaunch (13:28:03Z) came 47 s after the editor's update began, from a process that exited at
     once. The editor is the likely launcher, but that is not shown.
2. **The guest was quiet:**
   * Its I/O was fully stalled for 268 ms in 180 s, at most 36 ms in any 50 ms interval and at most 70 ms in any
     10 s. This compares with 2.65 s in §29's idle minutes and 24.3 s in the first check.
   * Ubuntu's disk took 170 writes. They came in batches of up to 95 every 30 s or so (its periodic writeback), and
     each batch finished within about 30 ms.
   * No memory pressure, no reclaim, no swap and no CPU steal. The VM used 0.014 cores.
   * The sampler's longest gap was 58 ms, and the monotonic clock did not drift.
3. **The host:**
   * 12.5–14.8 GB available, with 30–33 GB committed. In the first check it had about 4 GB available, with 44 GB
     committed. Memory Compression held 0.3 GB.
   * CPU 1.6 % on average, with no thermal limit (passive limit 100 %). The temperature averaged 43 °C.
   * D: wrote 5 times a second on average. Its worst second was 29 ms (5 seconds over 20 ms, none over 50 ms).
   * The VM held 1.2–3.6 GB.
4. **Background activity during the measurement:**
   * A game launcher updated itself from 13:52:31Z, through an installer. Defender scanned it at up to 3 cores
     (6 % of one core on average), with page reads up to 18,000/s.
   * Windows Search used at most 37 % of one core.
   * Guest I/O was not affected by either: the update's seconds show no guest I/O stall.

**Result: the host was quiet.** The check has no threshold and is reported only.

**Before the flights (the operator's):**
* Keep Docker Desktop closed until the five flights end. It also starts at sign-in.
* Optionally close the code editor, or its container extension, so nothing can start Docker Desktop.
* Avoid application updates during the flights.
* Weigh the WSL update.

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence. The flights
still need their own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 31. The V2 flights for r7, and the V2 record r7 (2026-12-11): E-10 and E-11 MET, NOT PASSED (V2-7, V2-0)

**"Authorize V2 flights."** The operator authorized the flights on the rechecked host (§30), on the new WSL.

**The host before the launch:**
* A code-editor update was installing. The launch waited until it ended (14:02:46Z).
* 75 s later, Docker Desktop was still not running, and only Ubuntu ran in WSL.
* The pre-check passed again: the candidate verifies as `7bcd4783…`, with no result, marker, lock or drift. The P7
  host check passed. HEAD was `d980208`, on kernel 6.18.58.1.
* During the flights, this session ran only the PID watcher.
* Afterwards: Docker Desktop did not start during the flights. Windows' logs show no installation and no power, disk
  or update event between 14:05 and 14:31Z.

**The sequence**
* Authorization `state/p9-authorization-p9-v2-5-7bcd47835ce1.json` (`d3899490…`).
* Launched at 14:05:22Z, ended at 14:30:48Z (24.7 min). Result `5eb30c38…`, ledger `84a2e467…`.
* **Complete:** 5 flights flown, all valid, with no stop, no replacement and no missing pair. The candidate was
  unchanged at the end, with drift [].

| Flight | Outcome | Wall (s) | RTF | Position p95 (m) | E-11 stops: n, t_stop max (s), d_stop max (m) | Heading vs truth, mean |
|---|---|---|---|---|---|---|
| V2-D1 | goal_success | 266.4 | 0.9427 | 0.079 | 3, 1.64, 0.240 | −0.05° |
| V2-D2 | goal_success | 268.8 | 0.9364 | 0.070 | 3, 1.62, 0.226 | −0.16° |
| V2-D3 | goal_success, integrity event `performance:compute_max` | 271.1 | 0.9186 | 0.144 | 3, 1.48, 0.229 | −0.14° |
| V2-D4 | goal_success | 270.1 | 0.9311 | 0.049 | 3, 1.69, 0.253 | +0.05° |
| V2-D5 | goal_success | 271.3 | 0.9253 | 0.105 | 3, 1.61, 0.211 | +0.10° |

**Record r7:** `docs/evidence/v3_sim_p9_v2_record_r7.json` (`0a909974…`) is **NOT PASSED**. It was compiled once
(log `logs/p9-v2-record-7bcd47835ce1.log`). Its previous record is r6 (`0f1a3b57…`).
* The sequence is complete (`sequence_ok` true), with no problems.
* V2-1..V2-6 are met in all five flights, so **`p9_c9_stop` is false.**
* **V2-7 is unmet in all five.**
* **V2-0 is unmet in V2-D3.**

**Findings**
1. **E-10 and E-11 held in every flight.**
   * Position p95 was 0.049–0.144 m (limit 0.15), radius p95 at most 0.011 m and velocity p95 at most 0.025 m/s.
     Every interval was confirmed at once, and none was missed.
   * The heading was within 0.16° of truth on average.
   * All 15 scripted stops met E-11: t_stop 1.24–1.69 s (limit 2.5) and d_stop 0.173–0.253 m (limit 0.30).
2. **F-V2-9 did not recur.** No flight had a stall of 0.05 s or more (the observation-gap study's functions, run
   read-only). No controller failed, and every flight completed its landing.
3. **F-V2-10 (V2-7): RTF was 0.919–0.943, under 0.95 in all five flights, though the host was faster than ever.**
   * Measured with the RTF studies' functions, read-only (§11, §20).
   * **The host-speed index was the fastest of any V2 sequence:** a median of 20.2 µs, against 22.4 µs for r1 and r2
     (ratio 0.897). r5 was 22.7 µs, and r4 and r6 27.7–27.9 µs.
   * **Every process used less CPU per simulated second** than in r1 and r2 (ratios 0.88–1.00). r5's were 0.96–1.01.
   * **So RTF fell below the line fitted on r1 and r2 by 0.054–0.065.** The line predicts 0.991–0.999 at r7's index.
     r4's and r5's flights were within ±0.016 of it.
   * **The loss is throughout each flight, not in dips.** The median 10 s window was 0.930–0.949, against
     0.979–0.982 in r5. The start-up stall was as before (1.7–2.1 s).
   * **The guest's clock does not explain it.** Each run pairs real time with the monotonic clock at its start.
     Between consecutive runs, real time advanced 1.000 (±0.005) times the monotonic clock in r7, and 0.998–1.005
     in r1, r2, r4 and r5. So V2-7 read r7 on the same clock basis as r5.
   * Gazebo used the same renderer as in r5: Mesa 25.2.8's software device.
   * **The cause is not determined.** Wall time grew while CPU per simulated second fell, so the stack waited more
     rather than computed more. The one known change since r5 is the WSL update (§30: WSL 3.0.5.0, kernel 6.18.58.1),
     but no measurement links it to the loss.
   * **Noted:** in r6 the monotonic clock ran 2.7–2.9 % slow against real time. So r6's RTF readings (0.890–0.950)
     overstate its real-time rate by that much.
4. **F-V2-11 (V2-0, V2-D3): one perception frame took 0.116 s, over P4's inherited limit of 0.090 s.**
   * The frame was acquired at 150.62 s simulated, 0.6 s after V2-D3's first scripted stop. Its compute thread used
     0.126 s of CPU, with no involuntary context switch. So the frame computed for that long; it was not preempted.
   * In V2-D3, the p99 was 0.022 s. Across all 29 V2 flights since r1, the next-largest maximum is 0.069 s.
   * The cause is not investigated.
5. **No safety event** in any flight.

**Options (the operator decides; M3 stays stopped)**
* **Z1 (recommended): investigate F-V2-10 read-only, before any re-fly.** From the five r7 runs and the earlier
  sequences, find where the extra wall time goes: the processes' waiting against running, and Gazebo's step and
  render timing. F-V2-11's frame would be included. No SITL, no change to P9, no threshold.
* **Z2: re-fly unchanged, as V2 record r8.** Not recommended: the cause is unknown, and the same host would likely
  repeat it.
* **Z3: return WSL to its previous version, then re-fly.** A system change, and the operator's call. Not recommended
  until evidence links the update to the loss.
* Amending V2-7 is not offered: it would relax a limit (§11 and §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence.

**M3 stays stopped** until a V2 record passes (H11).

### Z1 chosen (2026-12-11, "Choose Z1")

The operator chose Z1: a read-only investigation of F-V2-10, with F-V2-11's frame included. No SITL, no change to P9,
no threshold. Its results are §32.

## 32. F-V2-10 investigated: the RTF is lost waiting for the lidar's render (2026-12-11)

**Correction (2026-12-11, §33).** The first version of this section (commit `77754e4`) said that the lidar was the
vehicle's only rendered sensor and that Gazebo rendered it on Mesa's software device; finding 6 reasoned from that.
Both statements were wrong:
* every flight recorded its renderer as D3D12 on the host's NVIDIA RTX 4060 Laptop GPU (P3's pinned D3D12 profile,
  `renderer.software: false`);
* the depth camera renders on the same steps as the lidar.

The measurements, the study and its record are unchanged. The text below is corrected, and §33 adds what the
depth-only flights of P6–P8 show.

**Study:** `diagnostics/p9/p9_render_wait_study.py` (5 tests), record
`docs/evidence/v3_sim_p9_render_wait_study.json` (`ec50f097…`), written once.
* Offline and read-only, over the six V2 sequences with flights (r1, r2, r4, r5, r6, r7; 28 flights), 60–140 s
  simulated. Every file read was unchanged afterwards.
* It uses the first RTF study's functions unchanged (§11).

**How a step is timed.**
* Gazebo steps physics every 4 ms (250 Hz) and holds RTF at most 1.0.
* The P2 controller serializes every `/clock` message (`cdr_serialize:/clock`), so the wall time between consecutive
  records is one step's duration as delivered.
* Two sensors on the vehicle render, both at 30 Hz and on the same steps (every 8 or 9 steps; §33):
  * the depth camera (640 × 480, since P3);
  * the lidar (`gpu_lidar`, 1080 samples, since P9).
* Gazebo renders them through Mesa's D3D12 driver on the host's GPU, as P3 pinned. Each scan is stamped with the step
  it was rendered for. (Corrected, §33.)
* The study calls the step right after a scan's step the *render-wait step*, and compares it with every other step.

**Findings**
1. **The long steps come from Gazebo, not from delivery.** In r4, r5 and r7, the truth observer's pose receipts
   (another consumer, on another path) that came over 5 ms late fell on one of the controller's long steps (over
   5 ms): 2,806 of 2,807, 1,013 of 1,013 and 3,220 of 3,220. This was a read-only check made alongside the study, over
   the same window; its counts are not in the study's record.
2. **All other steps took the same time in every flight:** 3.92–3.98 ms on average (sequence medians 3.93–3.97).
3. **The lost time sits in the render-wait steps.**
   * In r7 (flight medians), 42 % of them were over 5 ms, with a mean of 6.6 ms. They held 73 % of the window's
     excess over 4 ms.
   * In r5: 21 %, a mean of 4.9 ms, and 52 %.
4. **The render wait explains the RTF across every flight.**
   * Excess per simulated second, by sequence (median): r1 32, r2 30, r5 31, r4 71, r7 81, r6 110 ms.
   * The window RTF against that excess, over all 28 flights: r = −0.998, intercept 1.004, slope −0.00083 per ms.
   * The earlier single-flight misses lie on the same line: r1 V2-D5 (F-V2-4) at 120 ms, and r2 V2-D1 (F-V2-7) at
     57 ms.
   * A scan's latency, from its step's clock to its receipt (90th percentile), followed the same order: 43.7–44.1 ms
     in r1, r2 and r5; 49.4 in r4; 50.8 in r7; 51.4 in r6.
5. **What differs in r7 is how the render waits, not how much CPU it has.**

   | Sequence | Render-wait excess (ms per sim s) | Host-speed index (µs) | Gazebo CPU (cores per wall s) |
   |---|---|---|---|
   | r5 | 31 | 22.9 | 1.13 |
   | r4 | 71 | 27.5 | 1.20 |
   | r6 | 110 | 28.4 | 1.24 |
   | r7 | 81 | 20.3 | 1.06 |

   * In r4 and r6, the render was slow on a slow host. The index was slow, and Gazebo used more CPU.
   * In r7, the render was as slow on the fastest host, and Gazebo used the least CPU. So the render waited more
     without computing more.
6. **What the runs cannot show is why the render waited.** (Corrected, §33.)
   * The render runs on the host's GPU, reached through WSL's GPU paravirtualization. Gazebo waits until each render
     step's results are back.
   * How quickly they come back depends on the GPU and the path to it: its power and clock state, Windows' GPU
     scheduling, and other work on the GPU. The runs record none of these.
   * A render that waits on the GPU fits a slower render with less Gazebo CPU.
   * So the cause is not determined.
7. **The WSL update is not needed for slow renders.** r4 and r6 had them on the previous WSL.
8. **The guest clock is ruled out again.** Real time over monotonic time, between consecutive runs:
   * r1 0.998, r2 1.001, r4 1.004, r5 1.005, r7 0.995–1.001;
   * r6 1.027–1.029: its RTF readings overstate its real-time rate by about 2.8 % (§31).
9. **F-V2-11 is a one-off cost in the perception process, unrelated to the render.**
   * The frame acquired at 150.616 s took 0.116 s, with 0.126 s of thread CPU and no involuntary switch.
   * Its neighbours took 0.013–0.020 s on the same input: a 145 × 100 grid, one track, and nearly the same cell
     counts.
   * The flight's next-slowest frame of 2,128 took 0.033 s.
   * So the thread computed for that long, on no larger input. What it computed is not recorded, so the cause is not
     determined.

**What this means for V2-7.** RTF in these flights is about 1.0 minus the lidar's render wait. Whether V2-7 is met
depends on how quickly the host completes the render's work, which varied from flight to flight on this host and is
not controlled by P9.

(Q1 below, as first offered, assumed the software renderer; §33 revises it.)

**Options (the operator decides; M3 stays stopped)**
* **Q1 (recommended): a short diagnostic measurement of the render wait.**
  * Gazebo alone (headless, the V2-D1 world and the flown vehicle model, no PX4 or ROS), about 2 minutes per setting.
    It reads the render-wait step and RTF from Gazebo's own clock.
  * Settings:
    * as flown;
    * the renderer's worker threads limited (Mesa's `LP_NUM_THREADS`, for example 8 and 4);
    * each with a light CPU load on the host.
  * This would show whether the render waits on its thread fan-out or on the host's scheduling.
  * It launches Gazebo, so it needs its own authorization. It creates no candidate and no V2 record, and changes no
    P9 file.
  * Any remedy it suggests, such as setting the renderer's thread count, would change the stack's environment, and
    would be a separate decision.
* **Q2: re-fly unchanged, as V2 record r8.** Not recommended: the render wait is not controlled, and r7's host state
  would likely repeat it.
* **Q3: return WSL to its previous version.** Not recommended: r4 and r6 had slow renders on it.
* Amending V2-7 is not offered (§11 and §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence.

**M3 stays stopped** until a V2 record passes (H11).

## 33. Q1 chosen; the flights render on the GPU, and the lidar's render is what waits (2026-12-11)

### Q1 chosen (2026-12-11, "Choose Q1")

The operator chose Q1. Before designing it, a read-only look at how the flights launched Gazebo found that §32 had the
renderer wrong (corrected there).
* The flights rendered on the host's GPU through Mesa's D3D12 driver, as P3's D3D12 profile pins
  (`configs/p3_d3d12_profile.json`: `GALLIUM_DRIVER=d3d12`, the NVIDIA adapter). They did not use Mesa's software
  renderer.
* Q1's settings, Mesa's `LP_NUM_THREADS` and a CPU load, apply only to the software renderer. Q1 as written would not
  test the cause.
* Nothing was launched. A read-only study then checked which render makes Gazebo wait.

### What the render-source study found

**Study:** `diagnostics/p9/p9_render_source_study.py` (4 tests), record
`docs/evidence/v3_sim_p9_render_source_study.json` (`3349c02a…`), written once.
* Offline and read-only, over 20–100 s simulated. It uses the render-wait study's functions unchanged.
* Flights:
  * the 28 V2 flights;
  * the retained depth-only flights: 12 of P6's accepted blocks, 63 of P7-E and 59 of P8.
  * 12 retained runs with under 40 s in the window were skipped; the record lists them.
* Every timing trace was unchanged afterwards (by size and time). The smaller files are hashed in the record.

**Findings**
1. **Every flight rendered on the GPU.** All 162 recorded `D3D12 (NVIDIA GeForce RTX 4060 Laptop GPU)`, not
   software.
2. **The depth camera and the lidar render on the same steps.** In the 28 V2 flights, 67,900 of 67,900 lidar scans
   fall on a depth frame's step.
3. **The depth camera alone makes Gazebo wait for nothing.** The depth-only flights rendered the same camera on the
   same GPU, with no lidar.

   | Flights | Count | Step after a render (median of flights) | Excess (ms per sim s, median; max) | RTF (median; min) |
   |---|---|---|---|---|
   | P6 | 12 | 4.00 ms | 6.0; 17.2 | 0.9996; 0.978 |
   | P7-E | 63 | 4.01 ms | 6.7; 14.6 | 0.9998; 0.996 |
   | P8 | 59 | 4.00 ms | 6.4; 8.9 | 0.9999; 0.997 |
   | V2 r5 | 5 | 4.83 ms | 27.8; 29.3 | 0.983; 0.981 |
   | V2 r1, r2 | 10 | 4.97–5.08 ms | 32–35; 96 | 0.976–0.978; 0.923 |
   | V2 r4, r7 | 10 | 6.27–6.44 ms | 71–76; 122 | 0.943; 0.905 |
   | V2 r6 | 3 | 8.16 ms | 127; 128 | 0.902; 0.901 |

4. **So the wait is the lidar's render.**
   * The same steps cost nothing extra before the lidar was added (P6–P8). They cost 28–127 ms per simulated second
     once it was (P9).
   * P9 also added other processes (the lidar bridge and recorder, the obstacle system). But the long steps fall
     only on the render steps, and every other step is unchanged (3.93–4.00 ms).
5. **How long the lidar's render waits varied on the same code and GPU.** It was about 30 ms per simulated second in
   r1, r2 and r5, about 75 in r4 and r7, and about 127 in r6. The GPU's state at the time is not recorded.
   * Read now, the GPU is idle in its lowest power state (P8, 210 MHz of 3,105) on AC power, with Windows'
     hardware GPU scheduling setting at its default. This says nothing about flight time.

**What this means.** V2-7 depends on how quickly the host's GPU path returns the lidar's render, about 30 times a
second, through WSL. P3–P8 never rendered a lidar; P9 is the first phase to put one on this path.

### Options (the operator decides; M3 stays stopped)

* **Q1′ (recommended): Q1 revised for the GPU renderer, as a short diagnostic measurement.**
  * Gazebo alone: headless, the V2-D1 world and the flown vehicle model, no PX4 or ROS, the flown D3D12 renderer.
  * About 2 minutes per setting. It reads the render-wait step and RTF from Gazebo's own clock. It subscribes to the
    depth and lidar topics as the flights' bridges did, because Gazebo may skip a sensor with no subscriber.
  * The GPU's power state, clock and load are sampled throughout with `nvidia-smi`, read-only.
  * Settings:
    * as flown;
    * depth camera only (a diagnostic copy of the model without the lidar);
    * lidar only (a diagnostic copy without the camera);
    * as flown on Mesa's software renderer (`GALLIUM_DRIVER=llvmpipe`), as a reference;
    * as flown again, last.
  * This would show:
    * whether Gazebo alone reproduces the flights' wait;
    * whether the lidar alone waits;
    * whether the wait follows the GPU's clock state;
    * whether the wait belongs to the D3D12 path.
  * It launches Gazebo, so it needs its own authorization. It creates no candidate and no V2 record, and changes no P9
    file.
  * Any remedy it suggests would be a separate decision: for example, the lidar's rendering settings (part of P9's
    frozen vehicle model), or the GPU's power settings on Windows.
* **Q2: re-fly unchanged, as V2 record r8.** Not recommended: the lidar's render wait is not controlled.
* **Q3: return WSL to its previous version.** Not recommended: r4 and r6 had slow renders on it.
* Amending V2-7 is not offered (§11 and §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence, including the
render-wait study's record `ec50f097…`.

**M3 stays stopped** until a V2 record passes (H11).

## 34. Q1′ chosen, and its measurement written (2026-12-11)

### Q1′ chosen (2026-12-11, "Choose Q1′")

The operator chose Q1′. Its harness and analysis are written and tested offline. **Nothing has been launched.** Running
the measurement needs its own authorization.

### The measurement

**Code:**
* `diagnostics/p9/p9_q1_render_probe.py` (8 tests): the harness, which launches Gazebo.
* `diagnostics/p9/p9_q1_render_analysis.py` (3 tests): the offline analysis.

The tests launch nothing.

**Settings.** Five, one after another, each in a fresh Gazebo with its own `GZ_PARTITION` on loopback:

| Setting | Vehicle model | Renderer |
|---|---|---|
| `as_flown` | as flown (depth camera and lidar) | D3D12, P3's pinned profile |
| `depth_only` | a copy without the lidar's sensor (its link stays) | D3D12 |
| `lidar_only` | a copy without the OakD-Lite camera and its joint | D3D12 |
| `software_reference` | as flown | Mesa's software renderer (`GALLIUM_DRIVER=llvmpipe`) |
| `as_flown_again` | as flown | D3D12 |

**How each setting runs.**
* **Start.** Gazebo starts as PX4's `px4-rc.gzsim` starts it: `gz sim --verbose=1 -r -s`, on copies of r7 V2-D1's
  world (with its obstacle system), server configuration (F2b) and vehicle model.
  * The environment is the flights' `gz_env.sh`, with P3's D3D12 profile: `libd3d12core.so` is preloaded only into
    `gz sim`.
  * The source run is only read.
* **Spawn.** The vehicle is spawned as `x500_depth_71` through `/world/default/create`, as PX4 does.
* **Listener.** A separate listener process subscribes to the world clock, the depth image, the camera info and the
  lidar scan, as the flights' bridges did. It records each message's stamp and its monotonic receipt.
* **Timing.**
  * Once both sensors are publishing: 20 s of warm-up, then 120 s of measurement, in wall time.
  * Then the listener stops, and Gazebo gets SIGINT, then SIGKILL after 20 s. A kill is recorded.
* **Pause.** There are 10 s between settings.
* **Duration.** About 15 minutes in all.

**Recording.**
* The GPU's power state, clocks, load and power come from `nvidia-smi` every 100 ms. This only reads the GPU.
* The host's CPU counters, load and Gazebo's CPU are sampled every second.
* Each setting keeps Gazebo's `ogre2.log`, which shows the renderer actually used.
* Everything goes under a new directory, `~/uav_autonomy/diagnostics/p9-q1-<UTC>/`, which is never reused.

**Refusals and stops.**
* The harness refuses to start while any simulator process is running (the P9 plans' process pattern).
* It needs the authorization text on its command line, and records it.
* The sequence stops at the first setting that fails or leaves a process running. Nothing is retried automatically.

**What the analysis reports,** per setting, inside its 120 s window:
* the step right after each render, against all other steps;
* RTF;
* depth frames and lidar scans per simulated second;
* the GPU's power states and clock;
* Gazebo's CPU and the VM's stolen CPU;
* the renderer.

In each D3D12 setting, and pooled over those that render the lidar, 5 s windows pair the render-wait excess with the
GPU's clock. The record is `docs/evidence/v3_sim_p9_q1_render_measurement.json`, written once.

**How it differs from a flight.**
* There is no PX4: the vehicle stands on the ground with its motors idle.
* There are no ROS bridges or stack processes: the listener stands in for the bridges.
* So it measures the render's wait in Gazebo alone. Whether that reproduces the flights' wait is its first result.

**Read-only checks done.**
* The five D3D12 libraries pinned in P3's profile still match their hashes; the WSL update did not change them.
* The model variants are made from the flown model file.
* The wire decoding agrees with Gazebo's own message classes.
* No simulator process is running now.

**Host.** No preparation is required. Like r7, it would best run with Docker Desktop not running and no other
GPU-heavy application open. The GPU's state is recorded either way.

**What it changes:** nothing in P9. No candidate, no V2 record, no change to any P9 file, threshold or evidence.

**Next:** running the measurement, separately authorized ("Authorize Q1′ measurement"). Then the offline analysis and
its findings are reported to the operator.

**M3 stays stopped** until a V2 record passes (H11).

## 35. The Q1′ measurement: the lidar and the depth camera together wait on the GPU's lowest power state (2026-12-11)

### Run (2026-12-11, "Authorize Q1′ measurement")

The operator authorized the measurement.
* **Host before the run:** Docker Desktop not running, GPU idle (P8, 210 MHz), AC power, CPU about 1 %.
* **First attempt:** the launch script stopped while loading the ROS environment, before anything started (a shell
  setting, `set -u`, that ROS's setup file does not allow). Nothing was launched or created. With that setting
  removed, the same authorized run started.
* **Run:** 15:42–15:58Z, all five settings completed.
  * Gazebo stopped on SIGINT each time (no kill), and no process was left running.
  * The listener had no errors, and no CPU was stolen from the VM.
  * The five D3D12 libraries matched P3's profile.
  * Each setting's `ogre2.log` named the renderer it was meant to use.
* **Data:** under `~/uav_autonomy/diagnostics/p9-q1-20261211T154217Z/` (the record hashes its meta, GPU and host
  files).

**Record:** `docs/evidence/v3_sim_p9_q1_render_measurement.json` (`db2be451…`), written once by the analysis.

**Two analysis additions, made after a preview and before the record was written.**
* **The GPU power state of each render-wait step.** Each step is grouped by the GPU's power state at the nearest
  sample, because the power state separated the steps more clearly than the clock.
* **The pooled fit over the two as-flown settings only.** The pooled excess-on-clock fit now takes only the settings
  that render both sensors. The first version also pooled the lidar-only setting, which never waits; that gave a
  positive slope that meant nothing.

### Findings

| Setting | Renderer | RTF | Excess (ms per sim s) | GPU in P8 / P5 | Step after a render in P5 | Step after a render in P8 |
|---|---|---|---|---|---|---|
| as flown | D3D12 | 0.930 | 88.0 | 63 % / 37 % | 3.98 ms, 1 % long | 8.73 ms, 84 % long |
| depth camera only | D3D12 | 1.000 | 1.2 | 100 % / 0 | — | 3.89 ms, 0 % long |
| lidar only | D3D12 | 1.000 | 1.2 | 100 % / 0 | — | 3.90 ms, 0.1 % long |
| software reference | llvmpipe | 0.685 | 456 | (GPU unused) | — | 19.1 ms, 100 % long |
| as flown again | D3D12 | 0.963 | 46.7 | 35 % / 65 % | 3.99 ms, 1 % long | 8.39 ms, 80 % long |

"Long" means over 5 ms. Gazebo alone used 0.67–0.92 cores on D3D12 and 2.06 on llvmpipe. The GPU's graphics clock
never had a 90th percentile above 435 MHz in any setting, out of a 3,105 MHz maximum.

1. **Gazebo alone reproduces the flights' wait.** As flown, RTF was 0.930 with 88 ms of excess per simulated second.
   r7's flights had 64–87 ms (§32), and no PX4, ROS or stack process was running here.
2. **Neither sensor alone makes Gazebo wait.** With only the depth camera, or only the lidar, RTF was 1.000. The GPU
   stayed in its lowest power state (P8, 210 MHz) and still kept up.
3. **Together, the wait follows the GPU's power state.**
   * When the GPU was in P5, the step after a render took 3.98–3.99 ms.
   * When it was in P8, the step took 8.4–8.7 ms, and 80–84 % of those steps were long.
   * The two as-flown settings differed only in how long the GPU sat in P8: 63 % with 88 ms of excess, then 35 %
     with 47 ms, six minutes apart.
   * Over 5 s windows the excess fell as the GPU clock rose: r = −0.82 and −0.75 within the two settings, and −0.876
     pooled over 48 windows.
4. **Software rendering is no way out.** On llvmpipe every render step was long (19 ms), and RTF was 0.685.

**What this means.**
* The flights' RTF loss comes from the GPU's power management.
  * The depth camera and the lidar render together on the same step 30 times a second, in short bursts.
  * Between bursts the NVIDIA driver on Windows lets the GPU drop to P8. There, the two renders together do not
    finish within a 4 ms step. In P5 they do.
* How much of a flight the GPU spends in P8 is decided by the driver, not by P9. It varied twofold within minutes.
* This explains the flight-to-flight variation (§32) and why r7 could lose RTF on a fast host.
* That a quieter host leaves the GPU in P8 more often would fit r7, but it is not measured for the flights.

### Options (the operator decides; M3 stays stopped)

* **R1 (recommended): keep the GPU out of its lowest power state while P9 flies, through the NVIDIA driver's own
  setting, then check it with a short measurement before any re-fly.**
  * **The setting.** "Power management mode: Prefer maximum performance", as the global setting in the NVIDIA Control
    Panel.
  * **Who changes it.** The operator changes it, because it is a Windows driver setting. It is set back by choosing
    "Normal" (or the previous value).
  * **Cost.** The GPU idles at a higher power while the setting is on.
  * **The check.** Whether the setting reaches the GPU work that WSL sends is not known. The check is a short re-run
    of the Q1′ harness's as-flown setting (about 6 minutes), separately authorized. It would show the GPU's power
    state and whether the wait is gone.
  * **If the check confirms it.** A V2 re-fly would then run with the setting as part of the host's preparation, as
    quitting Docker was for r7. The stack, the candidate's files and every threshold stay as they are. The re-fly
    would be separately authorized, as record r8.
* **R2: change P9's sensor schedule so that the two sensors do not render on the same step.** For example, a lidar
  rate whose steps do not coincide with the camera's. Each sensor alone does not wait. But this changes the approved
  specs' vehicle model (`…lidar_30hz…`, specs `83037c29…`). Not recommended before R1 is tried.
  * *Correction (2026-12-12, §38): this option left out V0's 10 Hz lidar, whose renders fell off the camera's
    steps and which lost the most RTF of any configuration measured; and no lidar rate keeps the two apart. R2 is
    withdrawn.*
* **Q2: re-fly unchanged, as V2 record r8.** Not recommended: the GPU's P8 share is not controlled.
* Amending V2-7 is not offered (§11 and §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence.

**M3 stays stopped** until a V2 record passes (H11).

## 36. R1 chosen: the GPU kept out of its lowest power state, checked before any re-fly (2026-12-12)

The operator chose R1 (§35).

### The setting (the operator changes it)

**Where.**
* NVIDIA Control Panel (installed, 8.1.969.0) → Manage 3D settings → Global Settings → Power management mode →
  **Prefer maximum performance** → Apply.
* The NVIDIA App (11.0.6.383) has the same global setting under Graphics.
* Driver: 571.96, RTX 4060 Laptop GPU.

**The operator, not the session, changes it.** It is a Windows driver setting. The operator notes the previous value
(normally "Normal") before changing it.

**Restoring it.** Set the previous value back the same way, once P9's flights no longer need it.

**What it costs.** While it is set, 3D applications keep the GPU at higher clocks, so the laptop draws more power and
runs warmer. The setting changes nothing in the repository, the WSL guest or any P9 file.

**Unknown until measured.** Whether this setting reaches GPU work that comes from WSL is not known. That work is
submitted through the D3D12 user-mode driver inside the guest, not from a Windows program the driver's profiles name.
The check measures it.

### The check (separately authorized; nothing launched yet)

**What runs.** The Q1′ harness, unchanged except for a new `--settings` option. It runs only the two as-flown
settings, `as_flown` and `as_flown_again`, with the setting on.
* Each setting: a fresh Gazebo, 20 s of warm-up and 120 s of measurement, the GPU sampled every 100 ms. About 6
  minutes in all.
* The same refusals and stops apply: it does not start if any simulator process runs, and it stops at the first setting
  that fails.
* Output: a new directory under `~/uav_autonomy/diagnostics/`.

**The analysis.** `p9_q1_render_analysis.py`, unchanged, writes a new record once,
`docs/evidence/v3_sim_p9_r1_check.json`. Settings not run are recorded as absent.

**Host preparation.** As for Q1′: Docker Desktop not running, AC power, nothing else using the GPU. During the run,
nothing else runs.

**Reading rule (stated before the run).** This is a diagnostic rule for this check, not an acceptance threshold.
V2-7 is unchanged.
* **The setting reaches the GPU** if the GPU is never sampled in P8 while either setting measures. In Q1′ it was in
  P8 63 % and 35 % of the time.
* **The setting removes the wait** if, in both settings, the render-wait excess is at most 17.2 ms per simulated
  second. That is the largest excess of the 134 depth-only flights of P6, P7-E and P8 (§33), in which V2-7 was never at
  risk. In Q1′, P5 steps averaged 3.98 ms and the as-flown settings had 88 and 47 ms of excess.

**What follows each outcome.**
* **Both hold:** the recommended next step is the V2 re-fly as record r8. Its preparation adds this setting to
  r7's host preparation (Docker Desktop quit, `wsl --shutdown`, the quiet-host check). The stack, the candidate's files
  and every threshold stay as they are. The r8 step is written and authorized as r7's was.
* **P8 still appears:** the setting does not reach WSL's GPU work. The results are reported, and the operator chooses
  among R2 or another host-side means, without a re-fly.
* **No P8, but the excess stays above 17.2 ms:** the results are reported, and the operator decides.

### Done offline for this step

* `p9_q1_render_probe.py` gained `--settings`. Without it, all five settings run, as before. The names are checked
  before anything is made, and `meta.json` records the settings chosen.
* Two tests: the choice of settings, and an analysis over chosen settings.
* 71 diagnostics tests pass.
* Nothing was launched. No candidate, V2 record, P9 file, threshold or evidence changed.

**M3 stays stopped** until a V2 record passes (H11).

## 37. The R1 check: the GPU still drops to P8, so the setting does not meet the rule (2026-12-12)

### Run (2026-12-12, "Authorize R1 check")

**Host before the run** (16:06Z):
* Docker Desktop not running, AC power, CPU about 2 %, GPU idle in P8.
* The driver's profile database (`nvdrsdb0.bin`) was last written at 16:01:53Z, after Q1′. That fits the operator's
  change, but the session cannot read the setting's value.
* The Epic Games Launcher and its overlay renderer were registered as GPU clients. They had been running since 13:53Z,
  before Q1′ (15:42Z), so they were present in both measurements and the two compare under the same conditions.

**The run:** 16:06–16:13Z, `--settings as_flown as_flown_again`, both completed.
* Gazebo stopped on SIGINT each time (no kill), and no process was left running.
* The listener had no errors, and the D3D12 libraries matched P3's profile.

**Data:** `~/uav_autonomy/diagnostics/p9-r1-20261211T160651Z/`.

**Record:** `docs/evidence/v3_sim_p9_r1_check.json` (`5ca7b4a4…`), written once by the analysis as committed (no
change after the run).

### Findings

| Setting | RTF | Excess (ms per sim s) | GPU in P8 / P5 | Step after a render in P5 | Step after a render in P8 |
|---|---|---|---|---|---|
| Q1′ as flown (no setting) | 0.930 | 88.0 | 63 % / 37 % | 3.98 ms, 1 % long | 8.73 ms, 84 % long |
| Q1′ as flown again (no setting) | 0.963 | 46.7 | 35 % / 65 % | 3.99 ms, 1 % long | 8.39 ms, 80 % long |
| R1 as flown | 0.980 | 27.8 | 27.5 % / 72.5 % | 3.95 ms, 1 % long | 7.18 ms, 66 % long |
| R1 as flown again | 0.982 | 25.1 | 27.0 % / 73.0 % | 3.93 ms, 1 % long | 6.91 ms, 64 % long |

**Against the rule stated in §36:**
* **The setting reaches the GPU: not met.** The GPU was sampled in P8 in both measurements, 27.5 % and 27.0 % of the
  time.
* **The setting removes the wait: not met.** The excess was 27.8 and 25.1 ms per simulated second, above 17.2.

**What is not concluded.**
* Whether the setting had any partial effect cannot be told.
  * The P8 share (27 %) and the excess were lower and steadier than in Q1′.
  * But Q1′ alone, with no setting, varied between 63 % and 35 % within six minutes.
  * The two measurements were not paired back to back.
* The mechanism of §35 held again. About 95 % of the long render-wait steps fell in P8 (625 of 657 and 598 of 627,
  from the record's grouping), and steps in P5 averaged 3.93–3.95 ms.
* The excess no longer followed the GPU's median clock (r +0.17 to +0.19). In this run, as in Q1′, the P8 samples
  during rendering carried clocks of 300–499 MHz, the same range as P5's. So the power state, not the clock,
  separated the steps (a read-only grouping outside the record, as in §35).

**What follows (as §36 stated).** No re-fly. The operator chooses the next means.

### Options (the operator decides; M3 stays stopped)

* **The R1 setting itself.** It showed no measured effect under the rule, so the operator may set "Power management
  mode" back to the value noted before. That would also keep any next check free of it. Leaving it on changes nothing
  in P9.
* **R3 (recommended): lock the GPU's graphics clocks for P9's runs, then run the same 6-minute check.**
  * **What the operator runs.** In an administrator PowerShell on Windows, `nvidia-smi --lock-gpu-clocks=<min>,<max>`.
    Locking the minimum above P8's clocks keeps the driver from dropping the GPU there.
    * One possible minimum is 1500 MHz with the maximum at 3105. The values are the operator's choice; P5's samples
      ran at 345–435 MHz, so any minimum well above P8's range would serve.
  * **Undo.** `nvidia-smi --reset-gpu-clocks`. A reboot or driver reload also clears it.
  * **The check.** The same check as §36, under the same rule, separately authorized, with the clocks locked.
  * **Cost.** The GPU runs at higher clocks and power while locked. The driver's thermal and power limits still apply.
  * **Unknown until tried.**
    * Whether this laptop GPU, under Windows' display driver model, accepts the lock. If it is refused, nothing
      changes.
    * Whether the lock also holds for GPU work coming from WSL.
* **R2: de-phase the two sensors in P9's model so that they never render on the same step.** Each sensor alone never
  waited, even in P8.
  * This removes the dependence on the host's power management. It is the robust choice for the V2 re-fly and for the
    two V4 blocks.
  * But it changes the vehicle model of the approved specs (both sensors at 30 Hz, `83037c29…`). Gazebo has no phase
    setting for a sensor, so it would need a design (for example, the lidar's rate). It would also need a specs
    amendment and its own measurement.
  * *Correction (2026-12-12, §38): this option left out V0's 10 Hz lidar, whose renders fell off the camera's
    steps and which lost the most RTF of any configuration measured; and no lidar rate keeps the two apart. R2 is
    withdrawn.*
* **Q2: re-fly unchanged.** Not recommended. Gazebo alone now reached RTF 0.98, but the P8 share is still not
  controlled, and §36 rules out a re-fly on this outcome.
* Amending V2-7 is not offered (§11, §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence.

**M3 stays stopped** until a V2 record passes (H11).

## 38. R2 chosen, then withdrawn before any change: no lidar rate keeps the renders apart (2026-12-12)

The operator chose R2 (§37): de-phase the depth camera and the lidar so that they never render on the same step.
Before designing it, a read-only check of how Gazebo schedules sensors, and of V0's data, showed that R2 cannot work
as a change to P9's model. Its premise was also contradicted by a measurement that §35 and §37 left out. Nothing was
changed.

### What was checked (read-only; scratch scripts, outside any record)

**1. Gazebo schedules each sensor from simulation time 0, not from when the vehicle appears.**
* In V0 run C2 (`20261129T053511Z-p9v0-C2-02-558eaaa7`), both sensors first rendered at 8 ms.
  * The depth camera rendered next at 36 ms: the first step after 33 ms, not after 8 + 33 = 41 ms.
  * The 10 Hz lidar rendered next at 100 ms, then at every multiple of 100 ms (1,907 of 1,908 scans).
* In Q1′'s as-flown setting, the vehicle was spawned about 6 s after Gazebo started. Every later depth and lidar render
  (3,974 of 3,975 each) still fell on the first 4 ms step after a multiple of 33 ms from time 0.
* The 33 ms is 1/30 s cut to whole milliseconds, which gives the 30.3 Hz that every run delivered.

**2. Consequences for any change of rate.**
* **Two sensors with the same period render on the same steps,** whatever their order or spawn time. This is the
  67,900 of 67,900 of §33.
* **A lidar period that is a multiple of 33 ms** (66 ms, which 15 Hz gives once cut to whole milliseconds; 99 ms;
  …) falls on the camera's steps every time, as V0b's 15 Hz did (2,728 of 2,728).
* **Any other period shifts against the camera's** from one scan to the next. Both schedules start at time 0, so
  the two meet on the same step again at least at every common multiple of the periods. In between, the lidar
  renders at other offsets from the camera; V0's 100 ms took every offset of 0–7 steps.
* **There is no setting in the model for a sensor's phase.** Keeping the two renders apart at a fixed offset would need
  a change to Gazebo's sensor scheduling. That is the pinned simulator, outside P9.

**3. V0 measured exactly this case, and it was the worst.**
* In V0's C2, the 10 Hz lidar rendered 0 to 7 steps after the latest depth render, about evenly: 290 scans on the
  camera's step and 228–232 at each later step, over 1,908 scans.
* Its mean RTF was 0.912, against 0.974 for the in-phase 30 Hz lidar (C1) and 1.000 for the depth camera alone (C0)
  (V0 §12, three interleaved runs each).
* That is about 70 ms more excess per simulated second than C1, with 8.5 more render cycles per second (38.8 against
  30.3) and less Gazebo CPU.

**4. What §35 and §37 got wrong.**
* They offered R2 on Q1′'s finding that each sensor alone never waited. But in Q1′ the other sensor was removed from
  the vehicle, so there were only 30 render cycles per second.
* They did not weigh V0's C2.
* V0 recorded no GPU power state, ran on an earlier WSL kernel and used a different world. So why its off-step lidar
  renders cost so much is not known. Overlapping work on the GPU is plausible, but not measured.
* Still, it is the only measurement of de-phased renders, and it rules out R2's expected benefit.

### Result

* R2 is withdrawn.
* Nothing was proposed or changed: no specs amendment, no model variant, no harness setting, no file.
* The options of §37 that remain:
  * **R3 (recommended): the operator locks the GPU's graphics clocks with `nvidia-smi --lock-gpu-clocks`.** It is run
    in an administrator PowerShell and undone with `--reset-gpu-clocks` or a reboot. Then the same 6-minute check runs
    under the same rule (§36), separately authorized. Restoring the R1 setting first is the operator's choice; the
    rule's outcome does not depend on it.
  * **Q2: re-fly unchanged.** Still not recommended, for the reasons in §37.
* Amending V2-7 is not offered (§11, §20, G4).

**What stays as written:** the candidate `7bcd4783…`, every P9 file, the thresholds and the evidence.

**M3 stays stopped** until a V2 record passes (H11).

## 39. The R3 check: with the GPU's clocks locked, the render wait is gone (2026-12-12)

### The operator's steps (as the operator reported them)

* **The lock.** About 11:25 Taipei (03:25Z), in an administrator PowerShell on Windows, the operator ran
  `nvidia-smi --lock-gpu-clocks=1500,3105`. The reply was: GPU clocks set to (gpuClkMin 1500, gpuClkMax 3105) for GPU
  00000000:01:00.0; All done.
* **The GPU.** RTX 4060 Laptop GPU, driver 571.96, maximum graphics clock 3,105 MHz.
* **Idle, before the lock:** P8, graphics 210 MHz, memory 405 MHz, PCIe Gen1.
* **Idle, after the lock:** about 39 one-second samples, all P5, graphics 1,500 MHz, memory 810 MHz, PCIe Gen2.
* **Other settings.** The R1 setting ("Prefer maximum performance") was set back to its previous value. The laptop
  stayed on AC power, and the vendor's performance mode was not switched during the check.

**The authorization** was for one check: the procedure of R1 (§36), the same tool and §36's rule, run once, with no
retry and no data excluded. It also asked for:
* a read-only pre-check before it was used;
* the GPU's power state, clocks and PCIe generation, and if possible the power source, recorded during the run.
The lock is the operator's to undo.

### Before the run

* **The sampler gained two fields.** Q1′ and R1 had recorded the GPU's power state and graphics and memory clocks,
  but not the PCIe generation.
  * GPU samples: `pcie.link.gen.gpucurrent`, in the same `nvidia-smi` query every 100 ms.
  * Host samples: the power source WSL exposes (`/sys/class/power_supply`: `AC1.online`, `BAT1.status`), every
    second, read-only.
  * Nothing else in the harness changed, and the analysis is unchanged since R1. 71 tests pass.
* **First pre-check, 03:33Z.**
  * The GPU met the condition: 94 samples over 10 s, all P5, graphics 1,500 MHz, memory 810 MHz, PCIe generation 4.
    AC power was online, and no simulator process ran.
  * But Docker Desktop was running (since 00:13Z), with its `docker-desktop` WSL distribution. R1's procedure has
    Docker Desktop not running (§36).
  * So the run was held and the authorization not used.
* **The operator quit Docker Desktop.** Its processes were still exiting at the first look. Twenty seconds later none
  ran, and `docker-desktop` was stopped.
* **Second pre-check, 03:35:43Z: met.** 92 samples, all P5, 1,500 MHz, memory 810 MHz, PCIe generation 4. AC power
  was online, and no simulator process ran.
* **PCIe generation.** The operator's Windows reading showed Gen2, while WSL's `pcie.link.gen.gpucurrent` read 4 at
  idle and throughout. The two readings were not reconciled; the rule does not use the PCIe generation.

### The run (03:35:58–03:41:07Z)

* **Settings:** `--settings as_flown as_flown_again`, both completed.
* **Clean stop:** Gazebo stopped on SIGINT each time (no kill), and no process was left running.
* **Listener:** no errors; 4,245 and 4,256 depth frames, each with its lidar scan.
* **D3D12:** the libraries matched P3's profile, and both settings rendered on the RTX 4060 through D3D12.
* **During measurement:**
  * Every GPU sample (1,132 and 1,131) showed graphics at 1,500 MHz and PCIe generation 4.
  * Every host sample (120 and 120) showed AC power online, battery charging.
* **Data:** `~/uav_autonomy/diagnostics/p9-r3-20261212T033557Z/`.
* **Record:** `docs/evidence/v3_sim_p9_r3_check.json` (`61ee358f…`), written once by the unchanged analysis.

### Findings

| Setting | RTF | Excess (ms per sim s) | GPU power states | Step after a render | Long (> 5 ms) |
|---|---|---|---|---|---|
| Q1′ as flown (unlocked) | 0.930 | 88.0 | P8 63 %, P5 37 % | 6.85 ms mean | 51 % |
| R1 as flown (unlocked, R1 setting) | 0.980 | 27.8 | P8 27.5 %, P5 72.5 % | 4.81 ms mean | 18 % |
| **R3 as flown (locked)** | **0.9999** | **0.53** | P5 57 %, P0 18 %, P3 13 %, P4 13 %; **no P8** | 3.91 ms mean | 0.17 % |
| **R3 as flown again (locked)** | **0.9999** | **0.38** | P5 58 %, P3 35 %, P0 7 %, P4 1 %; **no P8** | 3.91 ms mean | 0.08 % |

* **Against §36's rule:**
  * The setting reaches the GPU: **met.** No P8 sample fell in either measurement.
  * It removes the wait: **met.** The excess was 0.53 and 0.38 ms per simulated second, against at most 17.2.
* **The graphics clock stayed at the lock's minimum, 1,500 MHz, in every sample.** The power state still moved among
  P0, P3, P4 and P5, with the memory clock at 810–8,000 MHz.
  * In every state the step after a render averaged 3.90–3.94 ms, no longer than the other steps (4.01 ms).
  * The excess is lower than in Q1′'s single-sensor settings (1.2).
* **Cost:**
  * The GPU drew about 10.9 W (median) while measuring, against 6.6–8.1 W in Q1′ and R1.
  * Gazebo used 0.80–0.81 cores, against 0.89–0.92 in Q1′ and R1.

**What this shows and does not.**
* **It shows** that with the GPU kept out of P8, Gazebo alone renders both sensors on the flights' model without
  waiting, which locates §35's mechanism. This is consistent with the flights, where the render-wait excess explained
  the window RTF (r −0.998, §32).
* **It does not show** that a flight meets V2-7. A flight adds PX4, ROS and the P9 stack, and no flight has run with
  the lock.
* **It is not an acceptance result.** V2-7 and every other threshold are unchanged.

### What stays as written

* The lock stays as the operator set it. The session does not undo it.
* No re-fly is started, and no candidate, V2 record, P9 file, threshold or other evidence changed.
* The runner and the contract are unchanged.

**M3 stays stopped** until a V2 record passes (H11).

## 40. R3 adopted: the r8 step written (2026-12-12)

**"Write r8 step"** (after the R3 check, §39, whose report gave three drafts: a pre-flight check, a per-flight GPU
record and a host baseline revision).

**What r8 is.** The next V2 re-fly, as V2 record r8, on R3's host baseline: the GPU's clocks locked by the operator,
checked before the sequence and before each flight, and recorded through each flight. The flight content, the
controller, the evaluator, the package and every threshold are as in r7.

### The code

* **`scripts/p9_host_gpu.py` (new; read-only).** Nothing in it changes a GPU, driver, Windows or WSL setting.
  * **`check()`** (contract `p9-host-gpu-check-v1`) is met only if all three parts hold. Any error fails it.
    * **GPU.** About 10 s of `nvidia-smi` samples every 100 ms, with the fields of Q1′'s harness since R3: power state,
      graphics and memory clocks, utilization, power, temperature, PCIe generation. At least half the expected
      samples must arrive. No sample may be in P8, and every graphics clock must be at least 1,500 MHz
      (`LOCK_MIN_MHZ`, the lock's minimum). This value is the operator's host preparation, not an acceptance
      threshold.
    * **Power.** A mains supply is online (`/sys/class/power_supply`).
    * **Docker Desktop.** `tasklist.exe` shows none of `Docker Desktop.exe`, `com.docker.backend.exe` and
      `com.docker.build.exe`. The `docker-desktop` WSL distribution is not running (`wsl.exe -l -v`). The `docker.exe`
      command-line client is not counted.
  * **`GpuRecorder`** (contract `p9-gpu-record-v1`).
    * It runs the same query every 100 ms and reads the power source once a second. Each row carries monotonic and
      wall times.
    * It writes `p9/gpu.jsonl`, which it opens exclusively.
    * Its summary: the power-state shares, P8 samples, the graphics clock's minimum, median and maximum, the samples
      under the lock's minimum, the memory clocks, the PCIe generations and the share of samples on mains power.
* **`scripts/run_p9_block.py`, V2 scope only.**
  * **Before the authorization is consumed,** the check joins the P7-E host check (FC-2). A failure writes the
    not-flown record (`authorization_consumed: false`), as for any failed host check.
  * **Before each V2 flight, the first included,** the check runs again.
    * If it is not met, no runtime starts. The flight's record has `run: null`, `not_started: true`, the check, and
      the stop reason `host_gpu_check_failed`.
    * The accepted rules then stop the sequence (`runtime_did_not_create_evidence`). Nothing is retried.
  * Each V2 flight's record carries its check (`host_gpu_check`).
* **`scripts/p9_runner.py`, V2 flights only.**
  * In `execute`, the recorder starts right after the resource sampler.
  * It stops at the start of `shutdown`, before P3's shutdown lists the namespace's residual processes, so
    `nvidia-smi` is never counted as a residual process.
  * Its record is the summary's `p9.gpu_record`. P3's `finalize` then lists `p9/gpu.jsonl` among the run's artifacts,
    with its SHA-256.
  * If the recorder cannot start or stop, that is recorded and the flight goes on.
  * `nvidia-smi` works inside the flight's namespace. This was checked read-only: it printed P5, 1,500 MHz, PCIe 4.
* **`v1/p9_v2_record.py`.**
  * `REVISION = "r8"`. `PREVIOUS` is record r7 (`0a909974…`). `governed_by` ends "§27: Y1, §40: R3".
  * The revisions list records r7 as not passed and names r8.
  * The record adds three diagnostics:
    * `host_baseline`: the host condition, in words;
    * the pre-sequence check's result;
    * per flight, its pre-flight check's result and its GPU record.
  * None of them enters a criterion, `summary.passed` or `p9_c9_stop`.
* **`p9_manifest.OFFLINE_RECORDS["V2"]`** → `docs/evidence/v3_sim_p9_v2_record_r8.json`.
* **Unchanged:**
  * the evaluator (`validation/p9_v2_evaluate.py`), the controller and the nodes;
  * the worlds, the specs and the package (`60761030…`);
  * V2-0..V2-7 and every threshold.

### Where the code differs from the drafts

1. **A failed check during the sequence.** The draft said a failed check consumes no authorization.
   * That holds before the sequence.
   * During the sequence, the V2 authorization has already been consumed: one authorization covers one sequence, as
     for every V2 sequence. So a failure stops the sequence instead. The flight is not started, its record says why,
     and nothing is retried.
   * That sequence's record would not pass. A new sequence needs a new authorization; the operator decides.
2. **No simulator process, and the D3D12 libraries,** are not checked again by the new check.
   * The P7-E host check already looks for simulator processes before the sequence, and the accepted residual check
     runs after each flight.
   * The D3D12 libraries are part of P3's frozen identity, and each flight records its renderer (`ogre2.log`).
3. **The per-flight report.**
   * The GPU record's summary covers the whole recording, from the run's preparation to the start of its shutdown,
     not only the V2 window.
   * The render-wait excess is not computed in the flight.
   * Both would need the evaluator, which stays unchanged so that V2-0..V2-7 are computed as in r7. The window's
     power-state shares and the render-wait excess can be computed afterwards from the runs, read-only, as §32 did.
4. **The lock's values, and who set them.**
   * `nvidia-smi` in WSL does not show the lock: its application clocks and clock policy read N/A (checked
     read-only).
   * So the record shows what the lock does: no P8, and the graphics clock never under 1,500 MHz.
   * The values, who set them and when are the operator's statement, recorded with the flight authorization.

### The host baseline for r8 (the operator's)

r7's preparation (§29–§30), plus the following:
* **The lock.** In an administrator PowerShell: `nvidia-smi --lock-gpu-clocks=1500,3105`.
  * A reboot or a driver update undoes it, so it is set again after either.
  * Whether `wsl --shutdown` affects it is not known. The pre-flight check finds a lost lock either way.
* **The R1 setting** stays at its previous value.
* **Power:** AC, and no switch of the vendor's performance mode during the flights.
* **The quiet-host check** (§29) runs as in r7: read-only, reported, not judged against a threshold.
* **After the sequence,** the operator decides whether to undo the lock (`nvidia-smi --reset-gpu-clocks`).
* **The record states** that this host condition differs from the flights of P3–P8 and from V2 records r1–r7
  (`host_baseline`).

### Checks

* **New tests.** `validation/test_p9_host_gpu.py` has 12 tests, all offline: every query is faked.
* **The V2 record test** asserts:
  * r8, r7's path and hash, and the new `governed_by`;
  * the diagnostics, both absent and present;
  * that `summary.passed` does not change with them.
* **The suite** (P9 validation and `diagnostics/p9`, 260 tests).
  * In the last full run, 259 passed. The one failure was the flaky existing test described below.
  * The 12 new tests and the V2 record test passed.
  * The nodes check passes.
  * The specs are `83037c29…`, with no differences.
  * The package is unchanged (`60761030…`).
* **An existing test is flaky.** `test_gazebos_threads_name_the_one_with_sigint_blocked` (r5's step) starts a
  `sleep`, then reads that process's state and expects S or R. It can catch the process in D while the process
  starts.
  * On D: it failed in 4 of the 7 runs that included it, the last full run among them. It passed in the r5–r7 steps'
    runs; WSL has since been updated (§30).
  * In two copies on WSL's own disk, it failed once in 18 runs at HEAD, and once in 18 runs with r8's code. So it
    fails without r8's code too.
  * It is not changed here, and it was not re-run until it passed.
* **Contract.** §13 now records §39 and this step.

### Not done

* No candidate is frozen. Nothing is launched or pushed.
* **The order from here:**
  1. A new V2 candidate under a new development-only approval. It needs its own authorization.
  2. The operator prepares the host, and the quiet-host check runs.
  3. The 5 V2 flights and record r8. They need their own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 41. The V2 candidate for r8 frozen (2026-12-12)

**"Authorize V2 candidate"** (answering "Freeze the V2 candidate for r8?").

**The candidate: `d5667c9a5f1c031ace49c069b32e3e94d4b7a1047241d420a773361bf5052f13`**
* File: `state/p9-candidate-v2-dev-14657f9.json` (`c12c98f7…`), frozen at 04:15:43Z.
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].

**The approval:** `state/p9-policy-A-approval-v2r8-dev.json` (`58d59e7e…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 83 P9 files with digest `1b0a31fb…` at commit `14657f9`.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r7 approval (`6d55d85a…`). Only the channel, the time, the file count, the digest, the
  commit, the phase and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `7bcd4783`, and the derived server configuration
  `dbb151d3…`.

**Against `7bcd4783`, only these differ:**
* the 7 P9 files of the r8 step (§40):
  * new: `scripts/p9_host_gpu.py` and `validation/test_p9_host_gpu.py`;
  * changed: `p9_manifest.py`, `p9_runner.py`, `run_p9_block.py`, `v1/p9_v2_record.py` and
    `validation/test_p9_v2.py`;
* the approval inside `runtime`;
* the frozen head and time.

**Next (§40):**
1. **The operator prepares the host:**
   * r7's preparation: Docker Desktop quit, then `wsl --shutdown`;
   * the GPU lock confirmed, or set again after a reboot or driver update (`nvidia-smi --lock-gpu-clocks=1500,3105`
     in an administrator PowerShell);
   * the R1 setting at its previous value;
   * AC power, and no switch of the vendor's performance mode.
2. **The quiet-host check.** Once the operator reports the host ready, the read-only check runs as in r7. The readings
   are reported, and the operator decides whether to fly.
3. **The 5 V2 flights and record r8.** They need their own authorization, which should state the lock's values, who
   set them and when (§40).
   * The sequencer runs its own pre-flight check before consuming the authorization and before each flight: six
     checks of about 10 s each.
   * During the flights this session runs only the PID watcher.
   * r7's sequence took about 25 min.

**M3 stays stopped** until a V2 record passes (H11).

## 42. The host prepared and checked before the r8 flights (2026-12-12): QUIET

**"Host ready"** (answering whether the operator had prepared the host as §41 lists: Docker Desktop quit,
`wsl --shutdown`, the GPU lock confirmed).

**State found:** WSL had been shut down. Ubuntu started at about 04:18:41Z on a fresh VM, on kernel 6.18.58.1 (its
uptime was 3.85 s at the session's first command). No simulator process ran.

**The read-only pre-check (04:19Z):**
* the candidate verifies as `d5667c9a…`, unchanged;
* the selected MC-trace build is the frozen one;
* the V2 items are `V2-D1`..`V2-D5`;
* there is no result, marker or authorization for it, no live lock and no source drift;
* the P7 host check passed: AC power online, the power overlay, host CPU, no simulator process, the workspace lock
  free, the disk floor;
* **R3's pre-flight check passed.** This is the sequencer's own code (§40):
  * GPU: 93 samples in 10 s, all in P5, graphics 1,500 MHz, memory 810 MHz, PCIe generation 4;
  * power: AC online, battery charging;
  * Docker Desktop: no process, and `docker-desktop` stopped.
* HEAD is `14657f9`.

**Measured 04:20:00–04:23:00Z, with no SITL,** as in §30:
* Windows' counters every second (§29's set), 176 samples;
* the guest every 50 ms, 3,576 samples.

**Findings**

| Reading | r8 (now) | r7's quiet recheck (§30) |
|---|---|---|
| Guest I/O fully stalled in 180 s | 292 ms | 268 ms |
| Largest stall in a 50 ms interval | 33 ms | 36 ms |
| D: write latency, mean / worst second | 2.7 / 29.4 ms | 1.9 / 29.4 ms |
| Seconds with D: writes over 20 ms / over 50 ms | 8 / 0 | 5 / 0 |
| D: writes per second, mean | 2.9 | 5.4 |
| Host CPU busy, mean / max | 1.1 / 4.5 % | 1.6 / 16.3 % |
| Available memory | 12.3–14.4 GB | 12.5–14.8 GB |
| Committed memory | 32–35 GB | 30–33 GB |
| Defender, mean / max | 0.8 / 6.1 % of one core | 6.1 / 308 % of one core |
| WSL VM working set | 1.2–2.5 GB | 1.2–3.6 GB |

1. **The guest was quiet.**
   * Ubuntu's disk took 418 writes, 11.5 ms on average. The slowest 50 ms interval averaged 31 ms a write, and at
     most 46 writes were in flight.
   * No memory pressure, no reclaim, no swap and no CPU steal. The VM used 0.013 cores.
   * The sampler's longest gap was 65 ms, and the monotonic clock did not drift.
2. **The host:**
   * No thermal limit (passive limit 100 % throughout). The temperature averaged 50 °C, at most 91 °C, the same
     maximum as in r7's recheck.
   * Processor performance averaged 115 % of nominal.
3. **The busiest processes**, as % of one core (mean / max):
   * System, 5.5 / 19.7;
   * Chrome, several processes, up to 26;
   * the audio engine (`audiodg`), 1.6 / 18.2;
   * NVIDIA's display container, 1.4 / 7.6;
   * the vendor's PredatorSense, up to 6.1.
   * Chrome and the audio engine were not among the busiest processes in r7's recheck. Defender and Windows Search
     were nearly idle.
4. **Docker Desktop did not run.** The pre-flight check found none before the measurement, and the process list found
   none after it. This check ran no process watcher, unlike r7's recheck.

**Result: the host was quiet.** The check has no threshold and is reported only.

**Before the flights (the operator's):**
* Keep Docker Desktop closed until the five flights end.
* Leave the GPU lock as it is, and do not reboot or update the driver.
* Whether to close Chrome and the audio source is the operator's choice.
* Avoid application updates during the flights.

**What stays as written:** the candidate `d5667c9a…`, every P9 file, the thresholds and the evidence. The flights and
record r8 need their own authorization, which should state the lock's values, who set them and when (§40).

**M3 stays stopped** until a V2 record passes (H11).

## 43. The V2 flights for r8, and the V2 record r8 (2026-12-12): V2-1..V2-7 met, NOT PASSED on V2-0

**"Authorize V2 flights."** The authorization did not restate the lock's values. The values recorded are those of
§39: the operator ran `nvidia-smi --lock-gpu-clocks=1500,3105` at about 03:25Z, and no reset was reported. Every
pre-flight check below confirms that the lock was in effect.

**The sequence**
* Authorization `state/p9-authorization-p9-v2-5-d5667c9a5f1c.json` (`645bf258…`).
* Launched 04:30:09Z. The sequencer ended at 04:55:26Z (24.5 min). Result `933ddc9a…`, ledger `bdcc623a…`.
* **Before the authorization was consumed:**
  * the P7 host check passed;
  * R3's check passed: 93 samples, all in P5, at 1,500 MHz.
* **Before each flight,** R3's check passed: 93–94 samples, all in P5, at 1,500 MHz. AC power was online, and Docker
  Desktop was not running.
* **Outcome:**
  * 5 flights flown, all valid, all reaching the goal;
  * no stop and no replacement;
  * the candidate was unchanged at the end, with drift [].
* During the flights this session ran only the PID watcher.

| Flight | Outcome | Wall (s) | RTF | Position p95 (m) | E-11 stops: n, t_stop max (s), d_stop max (m) | Heading vs truth, mean |
|---|---|---|---|---|---|---|
| V2-D1 | goal_success | 254.8 | 0.9983 | 0.054 | 3, 1.64, 0.245 | +0.00° |
| V2-D2 | goal_success | 254.8 | 0.9981 | 0.071 | 3, 2.09, 0.291 | −0.12° |
| V2-D3 | goal_success | 254.1 | 0.9982 | 0.060 | 3, 1.68, 0.277 | +0.08° |
| V2-D4 | goal_success | 253.9 | 0.9978 | 0.056 | 3, 1.93, 0.254 | +0.24° |
| V2-D5 | goal_success | 254.1 | 0.9983 | 0.127 | 3, 2.02, 0.288 | +0.21° |

**The GPU through each flight** (`p9/gpu.jsonl`; 2,082–2,092 samples, no recorder error):
* no sample was in P8;
* the graphics clock was 1,500–2,250 MHz, with a median of 1,500;
* the memory clock was 810–8,000 MHz, and the PCIe generation was 4;
* on mains power throughout;
* P5 51–55 % of the time, P0 10–35 %, P3 9–34 %, P4 2–14 %.

Gazebo stopped without a hang in all five flights.

**Record r8:** `docs/evidence/v3_sim_p9_v2_record_r8.json` (`657d9291…`) is **NOT PASSED**.
* It was compiled once (log `logs/p9-v2-record-d5667c9a5f1c.log`). Its previous record is r7 (`0a909974…`).
* The sequence is complete (`sequence_ok` true), and `p9_c9_stop` is false.
* **V2-1..V2-7 are met in all five flights,** including V2-7 (RTF at least 0.95). V2-0 is unmet in all five.
* The pre-sequence check and every pre-flight check passed.

**Findings**
1. **With the lock, the flights kept real time.**
   * RTF was 0.9978–0.9983 in all five, against 0.919–0.943 in r7 on the same host.
   * This is the first V2 sequence to meet V2-7 in every flight.
   * It agrees with §39 (Gazebo alone, RTF 0.9999 with the lock). The render-wait excess and the window's power-state
     shares were not computed; a read-only analysis of the runs can do it (§40).
2. **E-10 and E-11 held in every flight.**
   * Position p95 was at most 0.127 m, and the heading was within 0.24° of truth on average.
   * All 15 stops met E-11: at most 2.09 s and 0.291 m, against 2.5 s and 0.30 m.
   * No safety event, and no perception frame over P4's limit (F-V2-11 did not recur).
3. **F-V2-12: V2-0 failed in every flight on one integrity event, `rgb_absence:unowned_process:window_start`.** Its
   cause is the r8 step's own GPU recorder (§40).
   * **The check.** P3's RGB-absence check (contract v1.3) snapshots the flight's namespace at the window's start and
     at its end. Every process must belong to a process group the runner owns. The only exception is the runner's own
     `gz topic` queries.
   * **The process.** In each flight, the window-start snapshot found exactly one unowned process: the recorder's
     `/usr/lib/wsl/lib/nvidia-smi`. The runner starts it inside the namespace, in the runner's own process group.
   * **Why only at the start.** The window-end snapshot lists processes when its topic queries end, about 8.4 s after
     it begins. By then `shutdown` had begun and the recorder was stopped: its last sample came 1.6–1.8 s after that
     snapshot began.
   * **The rest of the check passed.** The camera's topics had no subscriber in either snapshot, and no RGB metadata
     was written. So the event marks the recorder, not an RGB workload. The rule is accepted P3 code and is applied
     as written; the event is not excluded.
   * **Whose error.** It is the r8 step's (§40), not the host's. §40 stopped the recorder before P3's residual-process
     listing at shutdown and tested that, but did not check the RGB-absence snapshots, which list the same process
     set during the flight. None of the 12 tests covered it.

**Not P9-C9:** E-10 and E-11 are met. **M3 stays stopped** until a V2 record passes (H11). The operator decides.

**Options** (none is started):
* **T1 (recommended): move the per-flight GPU record out of the flight's namespace.**
  * The sequencer, which runs outside the namespace, would record `nvidia-smi` around each runtime call.
  * The file would be written to the state folder and bound by its SHA-256 in the flight's record. The V2 record
    would read it from there.
  * The flight's process set would be as in P3–P8, and the pre-flight checks would stay.
  * This is a new step, r9: code and tests, including a test that the runtime's namespace gains no process. Then a
    new candidate, the host preparation, the quiet-host check, and the flights. Each needs its own authorization.
* **T2: drop the per-flight GPU record, and keep the pre-flight checks.**
  * Simpler, but the flight itself leaves no GPU evidence: only the 10 s check before each flight.
  * The same sequence of steps as T1 follows.
* **Not options:**
  * excluding the event;
  * changing P3's check;
  * changing V2-0 or any threshold.

**What stays as written:**
* the candidate `d5667c9a…`, every P9 file, the thresholds and the earlier evidence;
* the lock, as the operator set it.

Nothing was pushed.

## 44. T1 chosen: the r9 step written (2026-12-12)

**"Choose T1"** (§43's options). As for R1 (§36) and Q1′ (§34), the choice covers the offline step: code, tests and
docs. Nothing is frozen or flown.

**What r9 is.** The next V2 re-fly, as V2 record r9, on R3's host baseline as in r8. The per-flight GPU record moves
out of the flight's namespace, so the flight's process set is again exactly r7's.

### The code

* **`scripts/p9_runner.py` is back to its r7 content.** It is byte-identical to the file bound in `7bcd4783`
  (`8db1dd01…`). The runner starts no GPU recorder and writes no `p9.gpu_record`.
* **`scripts/run_p9_block.py`, V2 only.**
  * `fly_one` starts the recorder in the sequencer just before the runtime call. It stops it just after the call
    returns, and also when the call raises.
  * If the recorder cannot start or stop, that is recorded, and the flight goes on.
  * The file sits beside the sequence's result and ledger, as
    `state/p9-p9-v2-5-<candidate>.gpu-<item>-a<attempt>.jsonl`. It is opened exclusively.
  * The flight's record carries `gpu_record`: the file, its SHA-256, what it covers, any errors, and the summary. The
    result and the ledger bind it.
  * The pre-sequence and pre-flight checks are unchanged (§40).
* **`scripts/p9_host_gpu.py`.**
  * The recorder takes its file, and what the file covers, from the caller. Its record gives the file's SHA-256.
  * The record contract is now `p9-gpu-record-v2`.
  * The check is unchanged.
* **`v1/p9_v2_record.py`.**
  * `REVISION = "r9"`. `PREVIOUS` is record r8 (`657d9291…`). `governed_by` ends "§40: R3, §44: T1".
  * The revisions list records r8 as not passed and names r9.
  * Each flight's `gpu_record` now comes from the flight's record in the result, not from the run.
  * `host_baseline` notes that r8 had the lock too.
  * These are diagnostics only, as before.
* **`p9_manifest.OFFLINE_RECORDS["V2"]`** → `docs/evidence/v3_sim_p9_v2_record_r9.json`.
* **Unchanged:**
  * the evaluator, the controller and the nodes;
  * the worlds, the specs and the package (`60761030…`);
  * V2-0..V2-7, every threshold, and P3's RGB-absence check.

### Why outside the namespace is enough

* **The snapshots cannot see it.** The flight runs under `unshare --pid --mount-proc` (`run_p9.sh`). Its `/proc`
  shows only the namespace's processes, and P3's snapshots list processes from that `/proc`. A process of the
  sequencer is not among them.
* **The residual check does not match it.** After each flight, the accepted residual check looks for simulator
  processes by name (`p7_host_check.yaml`). `nvidia-smi` does not match, and the recorder has stopped by then anyway.

### Checks

* **`validation/test_p9_host_gpu.py`** now has 13 tests. The two runner tests are replaced by three:
  * **The sequencer records around the runtime call.** The recorder is running when the runtime starts and stopped
    after it returns. The file's name, SHA-256 and summary are in the flight's record. Outside V2 there is no record.
  * **The recorder never fails the flight and always stops,** also when the runtime raises.
  * **The runtime's namespace gains no process.**
    * Nothing that runs inside it names the recorder or `nvidia-smi`: the runner, `run_p9.sh` and the owner copy.
    * Of the P9 scripts, only the sequencer imports the recorder.
    * This test checks the code, not a live namespace.
* **The V2 record test** asserts:
  * r9, r8's path and hash, and the new `governed_by`;
  * the GPU record taken from the flight's record.
* **The suite.**
  * 261 tests pass with no failure (P9 validation and `diagnostics/p9`). The flaky test of §40 passed in this run.
  * The nodes check passes.
  * The specs are `83037c29…`, with no differences.
  * The package is unchanged (`60761030…`).

### The host baseline

The same as for r8 (§40, §42):
* Docker Desktop quit, then `wsl --shutdown`;
* the GPU lock confirmed;
* the R1 setting at its previous value;
* AC power;
* the quiet-host check.

The lock stays as the operator set it.

### Not done

* No candidate is frozen. Nothing is launched or pushed.
* **The order from here:**
  1. A new V2 candidate under a new development-only approval.
  2. The host preparation and the quiet-host check.
  3. The 5 V2 flights and record r9.
* Each needs its own authorization.

**M3 stays stopped** until a V2 record passes (H11).

## 45. The V2 candidate for r9 frozen (2026-12-12)

**"Authorize V2 candidate"** (answering "Freeze the V2 candidate for r9?").

**The candidate: `435a867f4d7d3df874b07f1f1100e6affb74c957f0e48d8d30dbe38c2f4c2379`**
* File: `state/p9-candidate-v2-dev-bc21dab.json` (`2457e586…`), frozen at 05:13:50Z.
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].
* No result, authorization or lock of this candidate exists yet.

**The approval:** `state/p9-policy-A-approval-v2r9-dev.json` (`06fb0532…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 83 P9 files with digest `fee324e5…` at commit `bc21dab`.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r8 approval (`58d59e7e…`). Only the channel, the time, the digest, the commit, the phase
  and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `d5667c9a`, and the derived server configuration
  `dbb151d3…`.

**Against `d5667c9a` (r8's candidate), only these differ:**
* the 7 P9 files of the r9 step (§44): `p9_host_gpu.py`, `p9_manifest.py`, `p9_runner.py`, `run_p9_block.py`,
  `v1/p9_v2_record.py`, `validation/test_p9_host_gpu.py` and `validation/test_p9_v2.py`;
* the approval inside `runtime`;
* the frozen head and time.

The bound `p9_runner.py` is `8db1dd01…`, the file bound in r7's candidate `7bcd4783`.

**Next (§44):**
1. **The operator prepares the host,** as for r8 (§41):
   * Docker Desktop quit, then `wsl --shutdown`;
   * the GPU lock confirmed, or set again after a reboot or driver update (`nvidia-smi --lock-gpu-clocks=1500,3105`
     in an administrator PowerShell);
   * the R1 setting at its previous value;
   * AC power, and no switch of the vendor's performance mode.
2. **The quiet-host check.** Once the operator reports the host ready, the read-only check runs as in r8 (§42). The
   readings are reported, and the operator decides whether to fly.
3. **The 5 V2 flights and record r9.** They need their own authorization, which should state the lock's values, who
   set them and when (§40).

Nothing was launched or pushed. M3 stays stopped.

## 46. The host prepared and checked before the r9 flights (2026-12-12): QUIET

**"Host ready"** (answering whether the operator had prepared the host as §45 lists: Docker Desktop quit,
`wsl --shutdown`, the GPU lock confirmed).

**State found:**
* Docker Desktop's processes were not running. Every WSL distribution was stopped, including `docker-desktop`.
* Ubuntu started at about 05:16:57Z on a fresh VM, on kernel 6.18.58.1. Its uptime was 3.78 s at the first command.
* No simulator process ran.

**The read-only pre-check (05:17Z):**
* the candidate verifies as `435a867f…`, unchanged (23 s);
* the selected MC-trace build is the frozen one;
* the V2 items are `V2-D1`..`V2-D5`;
* there is no result, marker or authorization for it, no live lock and no source drift;
* the P7 host check passed: AC power online, the power overlay, host CPU, no simulator process, the workspace lock
  free, the disk floor;
* **R3's pre-flight check passed** (the sequencer's own code, §40):
  * GPU: 94 samples in 10 s, all in P5, graphics 1,500 MHz, memory 810 MHz, PCIe generation 4;
  * power: AC online, battery charging;
  * Docker Desktop: no process, and `docker-desktop` stopped.
* HEAD is `bc21dab`.

**Measured 05:17:58–05:20:58Z, with no SITL,** as in §42:
* Windows' counters every second, 175 samples;
* the guest every 50 ms, 3,574 samples.

**Findings**

| Reading | r9 (now) | r8 (§42) | r7's quiet recheck (§30) |
|---|---|---|---|
| Guest I/O fully stalled in 180 s | 274 ms | 292 ms | 268 ms |
| Largest stall in a 50 ms interval | 35 ms | 33 ms | 36 ms |
| D: write latency, mean / worst second | 1.8 / 29.3 ms | 2.7 / 29.4 ms | 1.9 / 29.4 ms |
| Seconds with D: writes over 20 ms / over 50 ms | 4 / 0 | 8 / 0 | 5 / 0 |
| D: writes per second, mean | 1.3 | 2.9 | 5.4 |
| Host CPU busy, mean / max | 0.9 / 2.9 % | 1.1 / 4.5 % | 1.6 / 16.3 % |
| Available memory | 12.7–15.2 GB | 12.3–14.4 GB | 12.5–14.8 GB |
| Committed memory | 33–35 GB | 32–35 GB | 30–33 GB |
| Defender, mean / max | 0.7 / 4.6 % of one core | 0.8 / 6.1 % of one core | 6.1 / 308 % of one core |
| WSL VM working set | 1.2–3.6 GB | 1.2–2.5 GB | 1.2–3.6 GB |

1. **The guest was quiet.**
   * Ubuntu's disk took 177 writes, 11.5 ms on average. The slowest 50 ms interval averaged 30 ms a write, and at
     most 12 writes were in flight.
   * No memory pressure, no reclaim, no swap and no CPU steal. The VM used 0.014 cores.
   * The sampler's longest gap was 72 ms, and the monotonic clock did not drift.
2. **The host:**
   * No thermal limit (passive limit 100 % throughout). The temperature averaged 38 °C, at most 50 °C.
   * Processor performance averaged 94 % of nominal (r8: 115 %), at an idle host.
3. **The busiest processes**, as % of one core (mean / max):
   * System, 5.0 / 15.1;
   * Chrome, several processes, up to 9.1;
   * the audio engine (`audiodg`), 2.0 / 6.1;
   * Memory Compression, 1.2 / 30.4;
   * NVIDIA's display container, 1.2 / 6.1;
   * the vendor's PredatorSense, 1.1 / 6.1.
   * Defender and Windows Search were nearly idle.
4. **Docker Desktop did not run.** No process was found before the measurement, by the pre-flight check, or after it.

**Result: the host was quiet.** The check has no threshold and is reported only.

**Before the flights (the operator's), as for r8:**
* Keep Docker Desktop closed until the five flights end.
* Leave the GPU lock as it is, and do not reboot or update the driver.
* Whether to close Chrome and the audio source is the operator's choice.
* Avoid application updates during the flights.

**What stays as written:** the candidate `435a867f…`, every P9 file, the thresholds and the evidence. The flights and
record r9 need their own authorization, which should state the lock's values, who set them and when (§40).

**M3 stays stopped** until a V2 record passes (H11).

## 47. The V2 flights for r9, and the V2 record r9 (2026-12-12): E-11 UNMET in V2-D3 (P9-C9 stop)

**"Authorize V2 flights"** (answering "Authorize the 5 V2 flights for r9?").
* The authorization gave no new statement of the lock. Its values are as recorded in §39: set by the operator at
  about 03:25Z with `nvidia-smi --lock-gpu-clocks=1500,3105`, and left on since. The checks below confirmed it as far
  as `nvidia-smi` in WSL can: every graphics clock was at least 1,500 MHz.

### The sequence

* **Authorization:** `state/p9-authorization-p9-v2-5-435a867f4d7d.json` (`46d738ef…`), written by
  `p9_manifest.py authorize-v2` with the exact phrase.
* **Launched at 05:39:14Z, ended at 06:01:56Z** (21.9 minutes).
  * WSL had shut itself down while idle after §46's check. The launch started a fresh VM at about 05:39:02Z.
* **Every check passed:**
  * the pre-sequence check: P7's host check, and R3's (93 samples, all in P5 at 1,500 MHz);
  * all five pre-flight checks: 91–94 samples each, all in P5 at 1,500 MHz, mains power, no Docker Desktop.
* **Result and ledger:**
  * result `7cc53329…`, ledger `b3e31a48…`;
  * no stop and no replacement;
  * the candidate was unchanged at the end, with drift [].
* **5/5 valid.** D1, D2, D4 and D5 reached the goal. V2-D3 ended as a failure.
* **The GPU records (T1, §44):**
  * five files beside the result: `…gpu-V2-D1-a1.jsonl` to `…gpu-V2-D5-a1.jsonl` (`b063a1e8…`, `a1a01b1d…`,
    `e5b6c050…`, `10d87721…`, `e06786b9…`);
  * no recorder error;
  * no sample in P8; graphics 1,500–2,250 MHz; mains throughout.

### The four flights that reached the goal (D1, D2, D4, D5)

All of V2-0..V2-7 were met in each.
* **V2-0:** no integrity event. In particular there was no `rgb_absence` event, so the recorder outside the namespace
  removed F-V2-12 (§43).
* **RTF:** 0.9983–0.9986.
* **Position p95:** at most 0.097 m.
* **E-11:** met at all 12 stops, at most 2.16 s and 0.277 m.
* **Heading:** the mean offset from truth was within 0.0023 rad.

### V2-D3: the stall of F-V2-9

* **What happened.**
  * The vehicle entered TRANSIT at sim 74.13 s.
  * At sim 82.8 s the controller stalled for 0.358 s, inside `clock_callback > bag_write:/clock`.
  * The next control tick selected a PX4 sample 0.40 s after the previous one. That is more than P2's 0.2 s limit,
    so P2 aborted on `observation_gap` at sim 83.192 s.
* **Every writer was blocked at once,** as in §25.
  * Eight of the nine per-message writers were blocked through the stall, using the same test as §25's study. The
    ninth, MAVLink, had a 0.28 s gap.
  * **The sequencer was blocked too, outside the flight's namespace.** Its GPU recorder had the largest gap of the
    flight there (0.249 s), and that gap ended within 1 ms of the stall's end.
  * So the stall reached the guest's whole disk, not only the flight's processes.
* **No log entry explains it.**
  * The guest's kernel log has no disk error and no hung-task message for the flights.
  * No disk was attached between the VM's start and 06:03Z.
  * The resource sampler shows only a load average of 5.0–5.4.
* **How it ended.**
  * P2's RECOVERY sent LAND (MAV_CMD 21), and PX4 accepted it.
  * PX4 landed at the current position and disarmed by landing.
  * No failsafe, no contact (`contacts.jsonl` is empty), and no safety event.
  * Unlike r6's V2-D3 (§27), the freshness rule did not stop P2's LAND.
  * The flight is valid with the outcome failure. Under the accepted rules the sequence went on.
* **The criteria in V2-D3:**
  * **V2-5 (E-10) met:** one confirmation, with no latency.
  * **V2-6 (E-11) unmet:** the abort came before the first stop, so there was no stop event.
  * **V2-7 met:** RTF 0.995.
  * **V2-0 unmet:** eight integrity events, all following from the abort:
    * the runtime's status, and the controller's exit code;
    * two depth-delivery events;
    * the RGB-absence snapshot missing at the window's end;
    * P2 timing, and P2 integrity: `stale_state` on `vehicle_local_position`;
    * the MC causal-yaw check, which had no P2 integrity to use.

### The record

**V2 record r9** is `docs/evidence/v3_sim_p9_v2_record_r9.json` (`cdfae388…`; the previous record is r8,
`657d9291…`). It was compiled once, at 06:02:19–06:04:03Z.
* **Not passed.** V2-0 and V2-6 are unmet, in V2-D3 only.
* `sequence_ok` true, with no problems.
* **`p9_c9_stop` true. E-11 is unmet, so M3 is stopped (P9-C9).**

### The stall in context

| V2 record | Flights | Aborted on a stall |
|---|---|---|
| r5 (§24) | 5 | D1, D2 |
| r6 (§27) | 3 (stopped) | D1, D3 |
| r7 (§31) | 5 | none |
| r8 (§43) | 5 | none |
| r9 (now) | 5 | D3 |

* That is 5 of 23 V2 flights.
* Since the host preparation of Y1 (r7 to r9), it is 1 of 15 flights.
* P7's two aborts were the same stall (§25).

### After the flights

* **Docker Desktop started at 06:03:00Z** (by Windows' process start times), and its `docker-desktop` distribution
  runs.
  * In the guest, two virtual disks were attached at about 06:03:17Z.
  * This was after the sequence ended (06:01:56Z), during the record's compilation, which reads only files. It did
    not affect the flights.
  * This session did not start it and left it running.
* The GPU lock stays as the operator set it.

### Options (the operator decides)

| Option | What | Assessment |
|---|---|---|
| **U1** | **Re-fly unchanged, as record r10** (W1 again, §25). The step is only the revision. Then a candidate, the host preparation, the quiet-host check, and the flights, each with its own authorization. | **Recommended.** Since the host preparation, 14 of 15 flights had no stall. At that rate a re-fly of five has about a 29 % chance of another abort. Over all 23 V2 flights the chance is about 71 %. |
| U2 | **A run directory in memory** (W3, §25): the flight's files on tmpfs, copied to disk after the flight. | The only option that takes the disk away from the flight's writers without touching the frozen P2 node or its limit. It needs its own design, tests and verification. It changes where the evidence is written and how durable it is: `fsync` means nothing on tmpfs, and the evidence is lost if the host fails mid-flight. Whether it can be done without changing a frozen P3 file has to be checked first. Each flight needs 1.3–2.0 GB of memory, against 12.7–15.2 GB available in §46. |
| U3 | **Record the guest's I/O state during the flights** (W2, §25), with U1. | Record-only. It would show where the next stall comes from, but would not prevent it. |

**What stays as written:**
* the candidate `435a867f…`, every P9 file, the evaluator, V2-0..V2-7 and every threshold;
* P2's 0.2 s limit;
* the evidence.

**M3 stays stopped.** Nothing was pushed.

## 48. U1 chosen and the r10 step written (2026-12-12, "Choose U1")

The operator chose U1: the next re-fly is unchanged, and it becomes V2 record **r10** (the previous record is r9,
`cdfae388…`, §47). As with T1 (§44), the choice writes the step, offline. Nothing is frozen, launched or pushed.

### The step

* `v1/p9_v2_record.py`:
  * `REVISION = "r10"`;
  * `PREVIOUS` is record r9 (`cdfae388…`);
  * `governed_by` ends "§44: T1, §48: U1";
  * the revisions list records r9 as not passed and names r10;
  * the host baseline's text names r8 and r9 as flown with the lock too. The text is a diagnostic, and no criterion
    reads it.
* `p9_manifest.OFFLINE_RECORDS["V2"]` → `docs/evidence/v3_sim_p9_v2_record_r10.json`.
* The V2 record test asserts r10, r9's path and hash, and the new `governed_by`. The compile-once refusal is still
  tested.
* **Nothing else changes:**
  * the sequencer, with R3's checks (§40) and T1's GPU record (§44);
  * the runner (r7's file, `8db1dd01…`);
  * the evaluator, P3's checks, V2-0..V2-7, P2's 0.2 s limit and every threshold;
  * the package (`60761030…`).

### Checks

* 261 tests pass, with no failure.
* The nodes check passes.
* The specs are `83037c29…`, with no differences.
* The package is unchanged (`60761030…`).

### After the step

* **Three more steps, each with its own authorization:**
  1. a new V2 candidate, under a new development-only approval;
  2. the host preparation and the quiet-host check;
  3. the five V2 flights.
* **The host is prepared as for §46:**
  * The operator quits Docker Desktop, which has run since 06:03:00Z (§47).
  * The operator shuts WSL down.
  * The GPU lock stays as the operator set it (§39), and the host runs on AC.
  * This session stays idle during the flights, except for the PID watcher.
* **The risk that remains is the stall of F-V2-9.**
  * Since Y1's host preparation it hit 1 of 15 flights. At that rate, a five-flight sequence has about a 29 % chance
    of another abort.
  * U3 (an I/O record) is not part of U1.

**M3 stays stopped** until a V2 record passes (H11). Nothing was pushed.

## 49. The V2 candidate for r10 frozen (2026-12-12)

**"Authorize V2 candidate"** (answering "Freeze the V2 candidate for r10?").

**The candidate: `0d0117e7e2f2eb08c811dbbf97dcf562e17dc089a2084aa460ea99c5ad191c5a`**
* File: `state/p9-candidate-v2-dev-7dd517f.json` (`895b2e17…`), frozen at 07:58:54Z.
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].
* No result, authorization or lock of this candidate exists yet.

**The approval:** `state/p9-policy-A-approval-v2r10-dev.json` (`5468346a…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 83 P9 files with digest `b567b7bb…` at commit `7dd517f`. The same computation reproduces r9's
  digest `fee324e5…` from `435a867f`'s files.
* It allows the 5 V2 flights only, at most 7 live runs, simulated flight only.
* Its keys are those of the r9 approval (`06fb0532…`). Only the channel, the time, the digest, the commit, the phase
  and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `435a867f`, and the derived server configuration
  `dbb151d3…`.

**Against `435a867f` (r9's candidate), only these differ:**
* the 3 P9 files of the r10 step (§48): `p9_manifest.py`, `v1/p9_v2_record.py` and `validation/test_p9_v2.py`;
* the approval inside `runtime` (its content and path);
* the frozen head and time.

The bound `p9_runner.py` is still `8db1dd01…`, r7's file.

**Next (§48):**
1. **The operator prepares the host,** as for r9 (§45):
   * Docker Desktop quit (it has run since 06:03:00Z, §47), then `wsl --shutdown`;
   * the GPU lock confirmed, or set again after a reboot or driver update (`nvidia-smi --lock-gpu-clocks=1500,3105`
     in an administrator PowerShell);
   * the R1 setting at its previous value;
   * AC power, and no switch of the vendor's performance mode.
2. **The quiet-host check.** Once the operator reports the host ready, the read-only check runs as in r9 (§46). The
   readings are reported, and the operator decides whether to fly.
3. **The 5 V2 flights and record r10.** They need their own authorization, which should state the lock's values, who
   set them and when (§40).

**M3 stays stopped** until a V2 record passes (H11). Nothing was pushed.

## 50. The host prepared and checked before the r10 flights (2026-12-12): QUIET, with a clock observation

**"Host ready"** (answering whether the operator had prepared the host as §49 lists: Docker Desktop quit,
`wsl --shutdown`, the GPU lock confirmed).

**State found (08:05:59Z):**
* Docker Desktop's processes were not running. Every WSL distribution was stopped, including `docker-desktop`.
* Ubuntu started at about 08:06:10Z on a fresh VM, on kernel 6.18.58.1. Its uptime was 54 s at the snapshot.
* No simulator process ran.

**The read-only pre-check (08:06Z):**
* the candidate verifies as `0d0117e7…`, unchanged (23 s);
* the selected MC-trace build is the frozen one;
* the V2 items are `V2-D1`..`V2-D5`;
* there is no result, marker or authorization for it, no live lock and no source drift;
* the P7 host check passed: AC power online, the power overlay, host CPU, no simulator process, the workspace lock
  free, the disk floor;
* **R3's pre-flight check passed** (the sequencer's own code, §40):
  * GPU: 94 samples in 10 s, all in P5, graphics 1,500 MHz, memory 810 MHz, PCIe generation 4;
  * power: AC online, battery charging;
  * Docker Desktop: no process, and `docker-desktop` stopped.
* HEAD is `7dd517f`.

**Measured 08:07:12–08:10:15Z, with no SITL,** as in §46:
* Windows' counters every second, 178 samples;
* the guest every 50 ms, 3,586 samples.

**Findings**

| Reading | r10 (now) | r9 (§46) | r8 (§42) |
|---|---|---|---|
| Guest I/O fully stalled in 180 s | 286 ms | 274 ms | 292 ms |
| Largest stall in a 50 ms interval | 36 ms | 35 ms | 33 ms |
| D: write latency, mean / worst second | 2.6 / 32.0 ms | 1.8 / 29.3 ms | 2.7 / 29.4 ms |
| Seconds with D: writes over 20 ms / over 50 ms | 9 / 0 | 4 / 0 | 8 / 0 |
| D: writes per second, mean | 1.6 | 1.3 | 2.9 |
| Host CPU busy, mean / max | 0.9 / 2.8 % | 0.9 / 2.9 % | 1.1 / 4.5 % |
| Available memory | 13.0–15.5 GB | 12.7–15.2 GB | 12.3–14.4 GB |
| Committed memory | 33–36 GB | 33–35 GB | 32–35 GB |
| Defender, mean / max | 0.9 / 12.2 % of one core | 0.7 / 4.6 % of one core | 0.8 / 6.1 % of one core |
| WSL VM working set | 1.2–3.6 GB | 1.2–3.6 GB | 1.2–2.5 GB |

1. **The guest was quiet.**
   * Ubuntu's disk took 220 writes, 13.6 ms on average. The slowest 50 ms interval averaged 32 ms a write, and at
     most 14 writes were in flight.
   * No memory pressure, no reclaim, no swap and no CPU steal. The VM used 0.014 cores.
   * CPU pressure was 272 ms in 180 s (r9: 77 ms), with snap's services the busiest processes in the guest a minute
     after boot.
   * The sampler's longest gap was 55 ms.
2. **The host:**
   * No thermal limit (passive limit 100 % throughout). The temperature averaged 43 °C, at most 73 °C.
   * Processor performance averaged 97 % of nominal, at an idle host.
3. **The busiest processes**, as % of one core (mean / max):
   * the vendor's PredatorSense, 3.5 / 10.7;
   * the desktop window manager, 2.6 / 10.6;
   * System, 1.9 / 7.7;
   * NVIDIA's display container, 1.4 / 6.1;
   * the audio engine, 1.2 / 4.6;
   * Defender, 0.9 / 12.2, and Memory Compression, 0.7 / 24.4.
4. **Docker Desktop did not run.** No process was found before the measurement, by the pre-flight check, or after it.

**Result: the host was quiet,** as in r7–r9. The check has no threshold and is reported only.

### A clock observation (new in the report, not new on the host)

The guest's sampler found its wall clock 2.76 s ahead of its monotonic clock at the end of the 3 minutes (r7–r9's
checks: 0.00 s). It was looked into, read-only:

* **What happens:**
  * Ubuntu's `systemd-timesyncd` polls `ntp.ubuntu.com` every 32 s. At each poll it finds the guest about 0.45 s
    behind and steps the wall clock forward. That is six steps of +0.42 to +0.48 s in the 3 minutes.
  * Between the steps the guest's clocks run slow. The kernel's `tick` is 9854 (the default is 10000). Over 15 s
    the monotonic clock advanced 15.000 s while the raw TSC clock advanced 15.326 s. Against NTP the monotonic clock
    ran about 1.5 % slow in the 3 minutes.
  * The Windows clock is about 0.44 s behind NTP (`w32tm /stripchart` against `ntp.ubuntu.com`: +0.442 to
    +0.448 s), and the Windows Time service is not running. Windows logged no time change since 05:00Z.
* **Probable cause (not proven):** two time sources pull the guest apart. The WSL kernel's Hyper-V time sync
  (`hv_utils.timesync_implicit=1`) pulls it towards the host's clock, and `systemd-timesyncd` steps it to NTP. Each
  step equals the host's offset from NTP. Who set `tick` to 9854 was not established.
* **It was already present in earlier flights.** The GPU records hold both the monotonic and the wall time of each
  sample:

  | Flights | Wall-clock steps |
  |---|---|
  | r8 V2-D1, D2, D3 | none |
  | r8 V2-D4, D5 | 7 and 6 |
  | r9 V2-D1 | none |
  | r9 V2-D2, D3, D4, D5 | 5, 4, 8 and 8 |

  * r8's D4 and D5 met V2-1..V2-7. Their V2-0 failure is F-V2-12, which was in all five.
  * r9's D2, D4 and D5 met V2-0..V2-7.
* **It did not cause V2-D3's stall (§47).** P2's operation spans and the stall study use the monotonic clock, which
  the steps do not move. The stall (monotonic 771.40–771.75 s) lies 22 s after one step (749.47 s) and 10 s before
  the next (782.00 s).
* **What it changes:** the steps move only the wall clock. The slower rate moves every clock in the guest together,
  so in-guest durations, the RTF and P2's limits are measured on one consistent clock. The simulation runs about
  1.5 % slower than real time when this happens, which no record sees.
* No setting was changed. Syncing the Windows clock (Settings → Time & language → Date & time → Sync now) would
  probably end it. That is the operator's choice; the flights with it met the criteria above.

**Before the flights (the operator's), as for r9:**
* Keep Docker Desktop closed until the five flights end.
* Leave the GPU lock as it is, and do not reboot or update the driver.
* Whether to sync the Windows clock first is the operator's choice. If it is synced, a read-only recheck of the
  guest's clock (3 minutes) can confirm the steps stopped.
* Avoid application updates during the flights.

**What stays as written:** the candidate `0d0117e7…`, every P9 file, the thresholds and the evidence. The flights and
record r10 need their own authorization, which should state the lock's values, who set them and when (§40).

**M3 stays stopped** until a V2 record passes (H11). Nothing was pushed.

## 51. The V2 flights for r10, and the V2 record r10 (2026-12-12): E-11 UNMET in V2-D3 again (P9-C9 stop)

**"Authorize V2 flights"** (answering "Fly the five r10 V2 flights now?"). The GPU lock is as recorded in §39. The
Windows clock was not synced (§50).

### The sequence

* Authorization `state/p9-authorization-p9-v2-5-0d0117e7e2f2.json` (`fc8b2d3d…`), consumed by the sequencer.
* Launched at 08:25:39Z on a fresh VM; the sequencer ended at 08:48:56Z (22.5 minutes).
* Result `state/p9-p9-v2-5-0d0117e7….result.json` (`507185e5…`), ledger `dedf16be…`.
* The pre-sequence check passed: the P7 host check, and R3's check with 93 samples all in P5 at 1,500 MHz.
* Each pre-flight check passed: 93–94 samples all in P5 at 1,500 MHz, mains power, no Docker Desktop.
* 5/5 valid, with no stop and no replacement. The candidate was unchanged at the end, with no drift.
* The five GPU records sit beside the result (`9d6a1329…`, `8bab9cc7…`, `c917d00f…`, `a747274d…`, `3d95f9ff…`). They
  have no error, no P8 sample, no clock below the lock's minimum, and mains power throughout.

### The four flights that reached the goal (D1, D2, D4, D5)

* Each met V2-0..V2-7, with no integrity event.
* RTF 0.9971–0.9986.
* Position p95 at most 0.078 m.
* E-11 was met at all 12 stops: at most 1.80 s and 0.256 m.
* The mean heading error was at most 0.0035 rad.
* V2-D1 had one stall under P2's limit: 0.178 s in `clock_callback > bag_write:/clock` at sim 82.3 s. P2 went on.

### V2-D3: the stall of F-V2-9 again

* **The stall:**
  * At sim 99.9 s, in TRANSIT (since sim 74.2 s), the controller stalled 0.215 s in
    `clock_callback > bag_write:/clock` (monotonic 785.220–785.434 s).
  * 8 of the 9 writers were blocked with it. MAVLink's gap was 0.163 s.
  * The sequencer's GPU recorder, outside the flight's namespace, had its largest gap (0.180 s) ending at 785.435 s,
    within 1 ms of the stall's end. So the stall reached the guest's whole disk again, as in r9 (§47).
* **The abort:**
  * The PX4 sample selected by P2 jumped 0.256 s (99.912 s to 100.168 s), over P2's 0.2 s limit.
  * P2 aborted on `observation_gap` at sim 100.172 s, 0.051 s after the stall ended, before the first stop.
* **The landing:** P2's RECOVERY sent LAND (command 21), which PX4 accepted. PX4 landed and disarmed. There was no
  failsafe, no contact and no safety event.
* **The criteria:**
  * V2-5 met (position p95 0.066 m, one confirmation within its limit);
  * V2-7 met (RTF 0.9969);
  * V2-6 unmet: no stop event came before the abort;
  * V2-0 unmet, on six events that follow from the abort: the runtime's abort status, the controller's exit code 1,
    the RGB-absence snapshot missing at the window's end, P2's timing, the MC yaw check missing P2's integrity record,
    and P2's estimator-reference check (`final_alignment_lost`).
* The guest's kernel log shows no disk error.

### The record

`docs/evidence/v3_sim_p9_v2_record_r10.json` (`d93589538a778f1067e42154b7e7e542a264b2a16d0df146927c77c26e6b2ed0`;
previous r9 `cdfae388…`) was compiled once (exit 3, not passed):
* `passed` false, `sequence_ok` true, no problems;
* `criteria_met`: V2-0 and V2-6 false, the rest true;
* **`p9_c9_stop` true: M3 is stopped (P9-C9).**

### The guest's clock during the flights

The clock observation of §50 continued and grew:

* Every flight had wall-clock steps: 8, 8, 4, 8 and 7, averaging 0.56–0.76 s each (§50's check: about 0.45 s).
* After the flights the kernel's `tick` was 9775 (§50: 9854), so the guest's clocks ran about 2.3 % slow. The NTP
  offset before a step was +0.75 s.
* Neither stall coincided with a step. D1's stall was 4.0 s from the nearest step, and D3's 2.9 s.
* **Across r8–r10 (15 flights with both clocks recorded):**

  | Flights | Flights | With a stall of 0.05 s or more |
  |---|---|---|
  | With wall-clock steps | 10 | 3 (r9 D3, r10 D1, r10 D3) |
  | Without | 5 | 0 |

  * Three stalls all falling among the ten flights with steps has a 26 % chance even if the two are unrelated. So
    the data neither show nor exclude a link.
* No setting was changed. Docker Desktop did not run after the flights, and no simulator process was left.

### The stall in context

| V2 record | Flights | Aborted on a stall |
|---|---|---|
| r5 (§24) | 5 | D1, D2 |
| r6 (§27) | 3 (stopped) | D1, D3 |
| r7 (§31) | 5 | none |
| r8 (§43) | 5 | none |
| r9 (§47) | 5 | D3 |
| r10 (now) | 5 | D3 |

* That is 6 of 28 V2 flights.
* Since the host preparation of Y1 (r7 to r10), it is 2 of 20. At that rate, a five-flight sequence has about a 41 %
  chance of at least one abort.
* V2-D3 has 3 of the 6 aborts.

### Options (the operator decides)

| Option | What | Assessment |
|---|---|---|
| U1 again | **Re-fly unchanged, as record r11.** | About a 41 % chance of another abort at the post-Y1 rate, and about 70 % at the rate over all V2 flights. It changes nothing about the stall. |
| **U2** | **A run directory in memory** (W3, §25; §47): the flight's files on tmpfs, copied to disk after the flight. The first step is a read-only feasibility study, then a design for approval. | **Recommended.** It is the only option that takes the disk away from the flight's writers, including the controller's own rosbag write where every abort stalled, without touching the frozen P2 node or its limit. The study must establish whether it can be done without changing a frozen P3 file; how the evidence is copied and bound; that `fsync` means nothing on tmpfs, so evidence is lost if the host fails mid-flight; and the memory budget (1.3–2.0 GB a flight against 13.0–15.5 GB available in §50). |
| U4 | **Sync the Windows clock, then re-fly unchanged as r11.** The operator syncs it (Settings → Time & language → Date & time → Sync now). A 3-minute read-only recheck confirms the steps stopped. | Cheap, with no code change. It removes a host anomaly that grew during these flights, but nothing shows that the anomaly causes the stall. Otherwise it carries U1's risk. It can also precede any later flights. |
| U3 | **Record the guest's I/O state during the flights** (W2, §25), with a re-fly. | Record-only. It would show where the next stall comes from, but would not prevent it. |

**What stays as written:**
* the candidate `0d0117e7…`, every P9 file, the evaluator, V2-0..V2-7 and every threshold;
* P2's 0.2 s limit;
* the evidence.

**M3 stays stopped.** Nothing was pushed. The GPU lock stays as the operator set it.

## 52. U2 chosen: the feasibility study and the design (2026-12-12, "選 U2")

The operator chose U2: first a read-only feasibility study, then a design for approval. No program, host setting or
flight during the study. The operator added five items:
1. every write target on the control path;
2. swap;
3. evidence loss, which counts as a failed flight under B6, never excluded or re-flown;
4. a non-acceptance diagnostic run under deliberate disk pressure, with U3's I/O record;
5. the clock: a recheck after the operator's Windows "Sync now", and one long-term time source with a pre-flight
   check.

U2 and the clock must be settled and written into the host baseline before the next V2 attempt, because H11 carries
V2's configuration into V4.

**The study and the design: [v3_sim_p9_u2_design.md](v3_sim_p9_u2_design.md) (DRAFT for approval).**

**In short:**
* **Feasible without frozen code:**
  * Inside the flight's own user and mount namespace, P9's runner can mount a memory file system over the run
    directory at the same path, then copy the files back through a handle to the covered disk folder before the
    namespace ends. This was tested in a throwaway namespace.
  * The P2 package, P3's runner, the QGC-pinned owner and the P4–P8 runners stay unchanged.
* **Write targets:** besides the run (1.94–2.00 GB, mostly the depth recorder), the flight writes `~/.ros/log`,
  `~/.gz/sim/log`, `~/.gz/rendering`, `~/.sdformat` and QGC's telemetry (about 4.2 MB a flight). These go to memory
  too.
* **Swap:** a 4 GB swap partition, `swappiness` 60. tmpfs's `noswap` is refused in the namespace. ramfs mounts and is
  never swapped, so ramfs is recommended, with a 4 GB watchdog. Every flight records the guest's swap counters at
  50 ms; a delta of 0 proves no paging.
* **Evidence:** the copy, the `fsync`s and the hash check against P3's artifact list run before the namespace ends,
  and a receipt beside the run is bound.
  * A missing or mismatched copy is `evidence_lost`: the flight fails, is never replaced or excluded, and the
    sequence stops.
  * FC-5's fsynced ledger is checked on the disk copy.
* **The clock:**
  * The operator's "Sync now" changed Windows by 0 ms. The Windows Time service is stopped, and Windows is 0.49 s
    behind four NTP servers.
  * In 3 minutes on a fresh VM, `tick` fell from 10000 to 9861 with 4 steps of +0.50 to +0.59 s. So the steps did
    not stop.
  * Recommended: C1, the host as the guest's only source (`systemd-timesyncd` masked by the operator), with a clock
    check before each sequence and flight.
* **The diagnostic:**
  * Scope `p9-u2-diag`, world V2-D3, on the same candidate as the next V2 flights.
  * DG-1 runs with U2; DG-2 (optional positive control) runs without it.
  * A disk writer and a sentinel run outside the namespace.
  * The reading rules are stated before the run.

**Next:** the operator's decisions U2-a..U2-g (design §12). Then the code step, the clock change and its recheck,
the candidate, the host check, the diagnostic and the V2 flights, each with its own authorization.

**What stays as written:**
* V2-7, P2's limit and every threshold;
* the frozen P2 and P3 code;
* the evidence.

**M3 stays stopped.** Nothing was pushed.

## 53. U2: the operator's replies, and the design's revision 2 (2026-12-12)

The operator answered the design's decisions (§52). The design is revised and committed for approval
([revision 2](v3_sim_p9_u2_design.md)). Nothing was changed, launched or flown.

* **U2-a was left open** until the free-space readers were checked. They were checked read-only (design §4).
  * PX4's logger refuses to start below 50 MiB free. On ramfs, which reports 0, no flight would have a ULog.
  * PX4's SD-card check would also report the card missing.
  * QGC's free-space reads are not on the flight path. No Gazebo, ROS 2, rosbag2 or SQLite library reads free space.
  * The 20 GiB reserve check, the resource sampler and the disk floor all read `~/uav_autonomy`, which is not under
    any mount.
  * **So ramfs is ruled out, and the design uses tmpfs with caps:** 4 GiB for the run, 256 MiB for each log folder.
  * The swap record is kept. `swap=0` is assessed and not recommended now.
* **U2-b agreed.** `~/.gz/rendering` and `~/.sdformat` hold only logs. The flight's caches stay on disk, unmounted:
  `~/.cache/mesa_shader_cache`, which was only read during r10, and QGC's caches inside the run. Nothing needs to be
  carried into memory.
* **U2-c agreed.**
  * The copy back runs after `finalize` and after every other process of the flight has ended, with its own 300 s
    limit.
  * A timeout is `evidence_lost`.
  * The copy never changes `summary.json`, the cleanup judgment or the exit code.
* **U2-d agreed (C1),** with a rule: host preparation is repeated after any host sleep, hibernation, wake or restart.
  A check reads the guest's `boot_id` and Windows' power events, through WSL interop.
* **U2-e and U2-f agreed.**
* **U2-g:** the reading rules are rewritten as the operator stated.
  * DG-1 is judged on whether the controller stalled while the sentinel recorded a stall of 0.2 s or more.
  * Without such a stall, DG-1 is undetermined, not passed.
  * DG-2 is a valid control only with such a stall.
  * The pressure, its volume (about 14.4 GiB expected) and its location (`~/uav_autonomy/diag/p9-u2/`) are
    stated.
  * A pressure-only calibration, DG-0, is proposed first.
* **FC-5:** moving its durability point from the controller's close to the verified disk copy changes the contract's
  meaning. It is written into the contract as **proposed amendment A-U2** (S9, FC-5, and a new FC-10 for
  `evidence_lost`), not in force until approved.

**Next:** the operator's approval of revision 2: U2-a's tmpfs caps, U2-h (A-U2), U2-i, U2-j, U2-k and the open
values. The code is not written before that.

**What stays as written:**
* V2-7, P2's limit and every threshold;
* the frozen P2 and P3 code.

**M3 stays stopped.** Nothing was pushed.

## 54. U2 approved; the code step (2026-12-12, "Approve as recommended")

The operator approved the design's revision 2 as recommended (§53): U2-a..U2-k, contract amendment A-U2 included. The
code step (design §13 step 1) is written offline. Nothing was frozen, launched or flown; no host or guest setting was
changed.

* **The contract:** A-U2 is in force. S9 and FC-5 now name the ledger's disk copy, and FC-10 (`evidence_lost`) is
  added (contract §4, §8).
* **`scripts/p9_memory_run.py` (new; inside the namespace):**
  * `prepare_run` creates the run folder on disk, then mounts tmpfs over it (4 GiB) and over each home-folder log
    target (256 MiB each): `.ros/log`, `.gz/sim/log`, `.gz/rendering`, `.sdformat` and QGC's telemetry folder.
  * Each mount is checked: it is a mount point and reports its cap. A failed mount stops the flight before anything
    starts.
  * After P3's `finalize`:
    * the namespace's other processes get SIGKILL and are reaped (in the receipt only);
    * the run is copied back through handles opened before the mounts; each file is fsynced, then each folder;
    * each copy is dropped from the page cache and read back;
    * the copy is compared with P3's artifact list and `summary.json`'s memory hash;
    * the log folders' new and changed files are copied back too.
  * The copy runs under its own 300 s limit.
  * The receipt `runs/<id>.u2-copy.json` and the line `P9_U2_COPY <status> <receipt>` report it.
  * The copy never changes `summary.json`, the cleanup records or the exit code; it never raises.
* **`p9_runner.py`:**
  * Every scope uses the memory run, except the diagnostic's DG-2.
  * The new scope `p9-u2-diag` (world V2-D3, slot 1 = DG-1, slot 2 = DG-2) has its own authorization and marker.
  * The summary records the mounts (`p9.memory_run`).
* **`scripts/p9_host_io.py` (new; outside the namespace, read-only towards the host):**
  * C1's clock check: `timesyncd` not active, `tick` 10000 ± 10, no step over 5 ms in 10 s.
  * The host-preparation record `state/p9-host-prep-<UTC>.json`, with `boot_id`, the Windows time, the last power
    event and the clock check.
  * The host-sleep check: the same `boot_id`, and no Kernel-Power 41/42/107, Power-Troubleshooter 1 or Kernel-General
    12/13 event since. It reads them through WSL interop and fails closed.
  * The 50 ms I/O record.
  * The diagnostic's pressure (W1, W2) and sentinel, and the reading rules exactly as design §10.
* **`run_p9_block.py`, in every scope (design §11):**
  * Before the authorization is consumed, and before each flight: R3's check, the clock check and the host-sleep
    check. A failure consumes nothing, or starts no runtime and stops the sequence.
  * Around each runtime call: the GPU and I/O records, staged in `/dev/shm`, then copied beside the result.
  * After it: the status line and the receipt are checked against `summary.json` and the ledger on disk.
    * Without a verified copy, the flight is failed (`evidence_lost:<reason>`) and not evaluated. It is never
      infrastructure-invalid, never replaced, and the sequence stops (FC-10).
    * FC-5 also needs the ledger's fsynced, verified disk copy.
  * In `p9-u2-diag`: DG-0 for 300 s first. Only if DG-0 finds a sentinel stall are DG-1 and DG-2 flown, with no
    replacement, under the pressure. The result is `p9-u2-diag-result-v1`, with the readings and the overall reading.
* **`p9_manifest.py`:**
  * The diagnostic's scope, slots, authorization (phrase `authorize P9 U2 diagnostic <sha> running DG-0 DG-1 DG-2`),
    marker, result path and file folder `~/uav_autonomy/diag/p9-u2/<DG-n>/`.
  * `OFFLINE_RECORDS` V2 → `docs/evidence/v3_sim_p9_v2_record_r11.json`.
* **`v1/p9_v2_record.py`:**
  * Revision r11; previous r10 `d9358953…`.
  * `host_baseline` names R3, U2, A-U2, C1, the host-sleep rule and the I/O record.
  * A flight without a verified copy is failed and not evaluated.
  * Each flight carries its copy-back result, its checks and its I/O summary (swap deltas) as diagnostics.
* **Tests:**
  * New: `validation/test_p9_u2.py`.
  * Updated: `test_p9_host_gpu.py` (every scope, staging), `test_p9_v2.py` (r11, r10 bound, `evidence_lost`) and
    `test_p9_runtime.py` (a verified copy, or `evidence_lost`).
* **Results:**
  * The full suite: 292 of 293 passed. The one failure is the known flaky test (a fresh `sleep` read in state D),
    which passed 3/3 alone and in its file.
  * The nodes check passes. Specs `83037c29…` show no differences. Package `60761030…` is unchanged.

**What did not change:**
* the P2 package (the rosbag writer, `clock_callback`, the 0.2 s limit);
* P3's runner and the QGC-pinned owner;
* the P4–P8 runners;
* the evaluator, V2-0..V2-7 and every threshold;
* the evidence.

**Next, each with its own authorization:**
1. The operator masks `systemd-timesyncd`, then the 3-minute clock recheck.
2. The V2 candidate (development only), binding this code.
3. Host preparation and the quiet-host check, ending with `p9_host_io.py host-prep`.
4. The diagnostic: DG-0, then DG-1 and DG-2 if DG-0 shows a stall.
5. The V2 flights as record r11, if the operator decides after step 4.

**M3 stays stopped.** Nothing was pushed.

## 55. The clock change and its recheck (2026-12-12, "Clock change next")

The operator authorized the clock change (C1, U2 design §9 and §13 step 2), with the operator masking the time service
and this session running the recheck.

**The change (by the operator):** `systemd-timesyncd` masked in the guest (the design's command is
`sudo systemctl mask --now systemd-timesyncd`); the journal shows the service stopped at 12:05:42Z.
* The guest's journal for that boot (`boot_id d377d926…`, started 12:05:18Z):
  * `systemd-timesyncd` started at 2.5 s of uptime.
  * The mask stopped it at 23.2 s.
* The unit is `masked`, linked to `/dev/null`. No other time service is active (chrony, ntp, ntpsec and openntpd
  checked).
* In its 21 s of running, timesyncd had set the kernel's `tick` to 10008 (frequency +3.456 ppm), as read at 66 s.
* By 97 s, `tick` was 10000 again, and it stayed there. What reset it is not identified. The kernel's Hyper-V time
  sync (`hv_utils`, `timesync_implicit=1`) and WSL's init are the candidates; nothing in the guest was changed to find
  out.

**The recheck (read-only, 12:06:56–12:10:16Z, nothing else running):**
* `p9_host_io.clock_check()` (the committed check: 10 s) at the start: **met**.
  * timesyncd inactive and masked;
  * `tick` 10000 at both ends;
  * largest step 0.026 ms.
* 180 s of samples every 50 ms (3,578 samples, largest gap between samples 0.054 s):
  * wall minus monotonic drifted +1 µs;
  * the largest step was 0.093 ms;
  * **no step over 5 ms** (in §50 there were steps of +0.45 to +0.76 s every 32 s);
  * `tick` read once a second, 179 times: always 10000;
  * `CLOCK_MONOTONIC` against `CLOCK_MONOTONIC_RAW`: −0.3 ppm (in §50 the kernel ran about 1.5 % slow).
* `clock_check()` at the end: **met** (largest step 0.014 ms, `tick` 10000).
* **Result: met** (U2 design §9: timesyncd not active, `tick` 10000 ± 10, no step over 5 ms).

**Not covered:**
* No host sleep was tested, so resync after a sleep is not shown. The host-sleep rule covers it: host preparation is
  repeated after any sleep, wake or restart.
* This boot ran timesyncd for its first 23 s. The next host preparation (`wsl --shutdown`) starts a VM with timesyncd
  masked from boot. Its clock check runs before the sequence, before each flight, and in the host-preparation record.

**A slip of mine after the recheck (12:11:13Z), recorded here:**
* While editing this section, I passed document text through `wsl.exe` inline. The guest's bash executed the
  text's backtick-quoted parts as commands.
* That ran `sudo systemctl mask --now systemd-timesyncd` once. sudo asked no password. The guest's journal records it
  and a systemd reload (135 ms).
* A second command, `systemctl maskn--now`, failed as an unknown verb. `systemd-timesyncd` as a command was not found.
* **Effect:** none on the state. The unit was already masked: its link is unchanged (dated 12:05:42), it stayed
  inactive, and `tick` stayed 10000. The recheck had ended 57 s earlier, so it is unaffected.
* **Lesson:** document text and anything with backticks or `$` never go inline through `wsl.exe`; only script files.

The raw samples are a working file, not evidence. Nothing else was changed, frozen, launched or flown.

**Next, each with its own authorization:** the V2 candidate (development only, binding `62d6b8f`'s code); then host
preparation, ending with `p9_host_io.py host-prep`; then the diagnostic; then the V2 flights as r11.

**M3 stays stopped.** Nothing was pushed.

## 56. The V2 candidate with U2 frozen (2026-12-12)

**"Freeze the candidate"** (answering "Freeze the V2 candidate with U2 next?").

**The candidate: `01d1a816e89a122daa547de2d97d743f480cdf60ab91de04c85e67f5b87b2471`**
* File: `state/p9-candidate-v2-dev-62d6b8f.json` (`8dd716b5…`), frozen at 12:52:50Z.
* Development only, stage V2, scope `p9-v2-5`, replacement cap 2, no credit.
* U2's diagnostic (`p9-u2-diag`) uses this same candidate under its own authorization, which requires a V2
  development candidate (U2 design §10: the diagnostic and the V2 flights bind the same code).
* It was frozen with the absolute approval path and verified from `/tmp`: same hash, drift [].
* No result, authorization, marker or lock of this candidate exists yet.

**The approval:** `state/p9-policy-A-approval-v2r11-dev.json` (`3f35bd8a…`).
* Development only, Policy A `bf1ef9b1…` (unchanged).
* It covers the 86 P9 files with digest `1f973cf8…` at commit `62d6b8f`. The same computation reproduces r10's
  digest `b567b7bb…` from `0d0117e7`'s 83 files.
* It allows U2's diagnostic (DG-1 and DG-2, at most 2 live runs, no replacement; DG-0 starts no simulator) and the
  5 V2 flights (at most 7 live runs). That is at most 9 live runs in all, simulated flight only, each needing its own
  authorization.
* Its keys are those of the r10 approval (`5468346a…`). Only the channel, the time, the file count, the digest, the
  commit, the phase and the scope text differ.

**What it binds:**
* P8 `fe2a0c6e…`, specs `83037c29…`, V1 record r3 `ee8d6f40…`;
* package `60761030…`, build receipt `6b62c0dc…`;
* base world `457a363a22c4`, the 5 V2 worlds and the vehicle as in `0d0117e7`, and the derived server configuration
  `dbb151d3…`.

**Against `0d0117e7` (r10's candidate), only these differ:**
* the 10 P9 files of the code step (§54): `p9_host_io.py` and `p9_memory_run.py` (new), `p9_manifest.py`,
  `p9_runner.py` (now `2f088f3e…`), `run_p9_block.py`, `v1/p9_v2_record.py`, `test_p9_u2.py` (new),
  `test_p9_host_gpu.py`, `test_p9_runtime.py` and `test_p9_v2.py`;
* the approval inside `runtime` (its content and path);
* the frozen head and time.

**Next, each with its own authorization:**
1. **The operator prepares the host:**
   * Docker Desktop quit, then `wsl --shutdown`, so the VM starts with `systemd-timesyncd` masked from boot (§55);
   * the GPU lock confirmed, or set again after a reboot or driver update (`nvidia-smi --lock-gpu-clocks=1500,3105`);
   * the R1 setting at its previous value;
   * AC power, and no switch of the vendor's performance mode.
2. **The quiet-host check** (read-only, as §50), now with the clock check. It ends with the host-preparation record:
   `p9_host_io.py host-prep` writes `state/p9-host-prep-<UTC>.json`. From then on, any host sleep, wake or restart
   means the preparation is repeated.
3. **The diagnostic:** `p9_manifest.py authorize-diag` with the phrase
   `authorize P9 U2 diagnostic 01d1a816e89a122daa547de2d97d743f480cdf60ab91de04c85e67f5b87b2471 running DG-0 DG-1 DG-2`,
   then `run_p9_block.py --scope p9-u2-diag`.
   * DG-0 runs first. DG-1 and DG-2 fly only if DG-0 finds a sentinel stall.
   * The pressure writes about 4.8 GiB per run into `~/uav_autonomy/diag/p9-u2/`, which is kept.
4. **The V2 flights as record r11,** if the operator decides after step 3.

**M3 stays stopped.** Nothing was pushed.

## 57. Host preparation for U2 (2026-12-12): done on the second attempt, with the VM kept running

**"Host ready"**, then **"Yes, shut it down"**: I found Ubuntu still on the 12:05:18Z boot (`d377d926…`, 51 minutes
up), so `wsl --shutdown` had not been done. The operator asked me to run it, and I did at 13:01:25Z. Every
distribution stopped, `docker-desktop` included. Docker Desktop's processes were not running. A second `vmmem`
process (not WSL's `vmmemWSL`) stayed. It was present before the shutdown too, and was not examined.

**The read-only pre-check (13:01:50Z, boot `486f37a2…`, 3.6 s up; timesyncd masked and never started in this boot):**
* the candidate verifies as `01d1a816…`, unchanged (23 s);
* the selected MC-trace build is the frozen one;
* the V2 items are `V2-D1`..`V2-D5`;
* there is no V2 or diagnostic result, marker or authorization for it, no live lock, no source drift, and no
  host-preparation record yet;
* the P7 host check passed: AC power, the power overlay, host CPU, no simulator process, the workspace lock free,
  the disk floor;
* **R3's check passed:** 93 samples, all in P5, graphics 1,500 MHz, memory 810 MHz, PCIe generation 4; AC online,
  battery charging; Docker Desktop: no process, `docker-desktop` stopped;
* **the clock check passed:** timesyncd inactive and masked, `tick` 10000 at both ends, largest step 0.004 ms;
* the last Windows power event is still the wake at 02:50:18Z;
* HEAD is `9961983`.

**Measured 13:03:01–13:06:01Z, with no SITL,** as in §50 (Windows' counters every second, 175 samples in the
window; the guest every 50 ms, 3,581 samples):

| Reading | Now | r10 (§50) | r9 (§46) |
|---|---|---|---|
| Guest I/O fully stalled in 180 s | 161 ms | 286 ms | 274 ms |
| Largest stall in a 50 ms interval | 34 ms | 36 ms | 35 ms |
| D: write latency, mean / worst second | 1.4 / 30.0 ms | 2.6 / 32.0 ms | 1.8 / 29.3 ms |
| Seconds with D: writes over 20 ms / over 50 ms | 5 / 0 | 9 / 0 | 4 / 0 |
| D: writes per second, mean | 0.6 | 1.6 | 1.3 |
| Host CPU busy, mean / max | 1.1 / 3.5 % | 0.9 / 2.8 % | 0.9 / 2.9 % |
| Available memory | 13.2–15.9 GB | 13.0–15.5 GB | 12.7–15.2 GB |
| Committed memory | 34–36 GB | 33–36 GB | 33–35 GB |
| Defender, mean / max | 0.9 / 7.7 % of one core | 0.9 / 12.2 % of one core | 0.7 / 4.6 % of one core |
| WSL VM working set | 1.2–3.6 GB | 1.2–3.6 GB | 1.2–3.6 GB |
| Guest wall-clock steps over 5 ms | 0 (largest 0.49 ms) | 6 (+0.42 to +0.48 s) | not measured |

* **The guest was quiet.** Ubuntu's disk took 55 writes, 16.6 ms on average; the slowest 50 ms interval averaged
  30 ms a write, with at most 12 in flight. No memory pressure, no swap, no major fault, no CPU steal; the VM used
  0.014 cores; CPU pressure was 79 ms in 180 s. The sampler's longest gap was 51 ms.
* **The host:** no thermal limit (passive limit 100 %), 40 °C on average, at most 68 °C; processor performance 97 %
  of nominal on average.
* **The busiest processes,** as % of one core (mean / max): System 5.3 / 10.7, PredatorSense 3.6 / 10.7, the desktop
  window manager 2.2 / 7.6, Memory Compression 1.3 / 35.1, this session's client 1.3 / 6.1, the audio engine
  1.2 / 6.1.
* **Result: the host was quiet,** as in r7–r10. The check has no threshold and is reported only.

**The host-preparation record, and why it does not hold:**
* `p9_host_io.py host-prep` wrote `state/p9-host-prep-20261212T130920Z.json` (`343aafbc…`) at 13:09:20Z. Its clock
  check passed (largest step 0.006 ms, `tick` 10000), and the host-sleep check passed against it.
* **But its boot is `57c62118…`, not `486f37a2…`.** The guest's journal shows boot `486f37a2…` powering off cleanly
  at 13:06:44Z, about half a minute after the measurement's last guest command, and a new boot at 13:08:45Z, when my
  next command started the VM.
* **Cause:** WSL stops an idle VM. After `wsl --shutdown` no WSL window was open, so nothing kept it running between
  my commands. There is no `.wslconfig`, so WSL's defaults apply. Before the shutdown, the operator's open WSL window
  had kept `d377d926…` running for 51 minutes. In r7–r10 the VM most likely restarted the same way between the
  quiet-host check and the flights. That did not matter then: no check was bound to the boot.
* **What it means under U2-d (U2 design §9):**
  * A guest restart sends the operator back to host preparation. Here the restart fell between the quiet-host
    check and the record, so the record does not cover the measured boot.
  * The VM has most likely stopped again since. The next sequence's host-sleep check would then fail closed before
    anything is consumed (`guest_restarted_since_host_preparation`).
  * The record is left in place and is not used. A newer record supersedes it.

### The second attempt, with the VM kept running ("Redo with keep-alive")

**The keep-alive:**
* At 13:16:47Z WSL was already stopped (idle), and I ran `wsl --shutdown` again. Docker Desktop had no process.
* I then started one idle process, `wsl.exe -d Ubuntu-24.04 -- sleep infinity` (guest PID 449), from this session.
  It booted the VM (`eac16353…`, 13:16:50Z) and keeps it running.
* I stop it only after the sequence starts, or when the operator says.
* It was present throughout the measurement below. It uses no CPU and does no I/O.

**The read-only pre-check (13:16:56Z, boot `eac16353…`, 6 s up):**
* timesyncd was masked and never started in this boot.
* Every item as in the first attempt: the candidate `01d1a816…` verified in 22 s; the MC-trace build, the V2 items,
  no result, marker, authorization, lock or drift; the P7 host check; R3's check (93 samples, all P5, 1,500 MHz);
  the clock check (largest step 0.126 ms, `tick` 10000); the last power event still 02:50:18Z.
* The first attempt's record was present. Nothing else was.

**Measured 13:17:58–13:20:58Z, with no SITL,** the same way:

| Reading | Now | First attempt (13:03) | r10 (§50) |
|---|---|---|---|
| Guest I/O fully stalled in 180 s | 172 ms | 161 ms | 286 ms |
| Largest stall in a 50 ms interval | 35 ms | 34 ms | 36 ms |
| D: write latency, mean / worst second | 1.6 / 29.3 ms | 1.4 / 30.0 ms | 2.6 / 32.0 ms |
| Seconds with D: writes over 20 ms / over 50 ms | 6 / 0 | 5 / 0 | 9 / 0 |
| D: writes per second, mean | 0.5 | 0.6 | 1.6 |
| Host CPU busy, mean / max | 1.3 / 5.1 % | 1.1 / 3.5 % | 0.9 / 2.8 % |
| Available memory | 13.1–15.7 GB | 13.2–15.9 GB | 13.0–15.5 GB |
| Committed memory | 34–37 GB | 34–36 GB | 33–36 GB |
| Defender, mean / max | 0.9 / 13.7 % of one core | 0.9 / 7.7 % of one core | 0.9 / 12.2 % of one core |
| WSL VM working set | 1.2–3.6 GB | 1.2–3.6 GB | 1.2–3.6 GB |
| Guest wall-clock steps over 5 ms | 0 (largest 0.28 ms) | 0 (largest 0.49 ms) | 6 (+0.42 to +0.48 s) |

* **The guest:** quiet.
  * Ubuntu's disk took 48 writes, 25.9 ms on average. The slowest 50 ms interval averaged 30 ms a write, with at most
    12 in flight.
  * No swap, no major fault, no reclaim, no CPU steal. The VM used 0.014 cores; CPU pressure was 72 ms.
  * The sampler's longest gap was 68 ms.
* **The host:**
  * No thermal limit: 42 °C on average, at most 67 °C.
  * Processor performance 101 % of nominal on average.
  * The busiest processes, as % of one core (mean / max): System 5.3 / 16.7, PredatorSense 3.4 / 13.7, the desktop
    window manager 2.4 / 10.6, NVIDIA's display container 1.7 / 7.6, the audio engine 1.5 / 9.2, this session's
    client 1.3 / 6.1.
* **Result: the host was quiet.** The check has no threshold and is reported only.
* The boot was still `eac16353…` after the measurement (uptime 279 s), with the keep-alive running.

**The host-preparation record:** `state/p9-host-prep-20261212T132145Z.json` (`8fc3bd4a…`), written at 13:21:45Z.
* It binds boot `eac16353…`, the measured boot.
* Windows time 13:21:34Z. Last power event: the wake at 02:50:18Z.
* The clock check met: timesyncd inactive and masked, `tick` 10000, largest step 0.006 ms.
* The host-sleep check passed against it, with no power event since.
* It is now the latest record, so the sequence's checks read it. The first attempt's record stays in place, unused.

**Host preparation is done.** The operator should keep the host from sleeping and leave Docker Desktop closed, the
GPU lock as it is, and the keep-alive running, until the sequence ends. Any sleep, wake or restart, or a VM restart,
sends the operator back to host preparation.

**Next, with its own authorization: the diagnostic.**
* `p9_manifest.py authorize-diag`, then `run_p9_block.py --scope p9-u2-diag`.
* DG-0 first, 300 s, no simulator. DG-1 and DG-2 fly only if DG-0 finds a sentinel stall.

Nothing was changed on the host or in the guest other than the keep-alive. Nothing was frozen, launched or flown.
**M3 stays stopped.** Nothing was pushed.

## 58. U2's diagnostic (2026-12-12): DG-0 found no stall, DG-1 and DG-2 not flown

**"Authorize diagnostic"** (answering "Run U2's diagnostic next?").

**The run:**
* Authorization `state/p9-authorization-p9-u2-diag-01d1a816e89a.json` (`76900ec9…`), written with the exact phrase
  `authorize P9 U2 diagnostic 01d1a816… running DG-0 DG-1 DG-2`, by Neura-Shadow.
* Launched detached at 13:25:49Z on boot `eac16353…`, with the keep-alive holding the VM (§57).
* The sequencer re-verified the candidate. Before consuming, its host checks passed:
  * the P7 host check;
  * R3's check (92 samples, all P5);
  * the clock check;
  * the host-sleep check against the record of §57.
* It then consumed the authorization (marker `…consumed.json`) and ran DG-0. It ended at 13:31:58Z.
* Result `state/p9-p9-u2-diag-01d1a816….result.json` (`61d12eb3…`):
  * not stopped, no exception;
  * no flight and no replacement; the accounting is complete (0 planned, 0 flown);
  * the candidate unchanged at the end (drift []).

**DG-0 (300.1 s, no simulator, files in `~/uav_autonomy/diag/p9-u2/DG-0/`, kept):**
* **The pressure wrote 5.12 GB:**
  * W1: 5.03 GB in 1 MiB appends at 16 MiB/s, with `fdatasync` every 2 s. The slowest `fdatasync` took 36 ms.
  * W2: 15 MB from each of the six line appenders.
  * No error, exit 0.
* **The sentinel made 30,000 buffered writes of 120 bytes,** every 10 ms:
  * median 0.007 ms, 99th percentile 0.036 ms, 99.9th 0.065 ms, **the slowest 0.278 ms**;
  * no write over 10 ms;
  * start to start at most 11.6 ms apart.
* **Reading (U2-g, fixed before the run): `no_stall`.** No sentinel stall of 0.2 s or more.
  * So, by U2-j, DG-1 and DG-2 were not flown (`dg_flights_not_flown: dg0_no_stall`).
  * Overall: `reported_operator_decides`. The pressure is not tuned within the authorization.
* **The I/O record** (5,919 samples at 50 ms, staged in `/dev/shm`, `bc225431…`):
  * the guest's I/O was fully stalled 1.99 s in total in 300 s, at most 25 ms within one 50 ms interval;
  * no paging (`pswpin`/`pswpout` 0), 7 major faults, at least 15.4 GB available;
  * `tick` 10000 throughout, no clock step over 5 ms (largest 0.05 ms);
  * the sampler's largest gap was 60 ms.

**What it shows, and what it does not:**
* **Write volume does not reproduce F-V2-9 here.** The guest took 2.3 times the depth recorder's append rate, with a
  flush every 2 s, for 5 minutes. No write stalled even 1 ms. So the stall's trigger is not the volume of writes
  alone.
* **It does not show U2's effect.** DG-1 was not flown, so U2's effect is undetermined, not a pass.
* **What else could explain the stalls,** none tested here:
  * the simulator's own mix of writes, such as the rosbag's SQLite writes;
  * a host or Hyper-V event;
  * an event that pauses the whole VM.
* The stall rate was 6 aborts in 28 V2 flights. A flight takes about 4.7 minutes of sequence time (r10: 5 flights in
  23 minutes), so that is about one abort every 20 minutes. A 5-minute window can easily miss one, even under load.
* **One open question bears on U2 directly: does a stall block only disk writes, or the whole guest?** If the whole
  guest, writes to memory would block too, and U2 would not protect the controller. In r10's D3 the GPU recorder,
  outside the namespace, had its largest gap ending within 1 ms of the stall's end. That recorder wrote to disk then.
  From r11 on, the I/O record and the GPU record are staged in `/dev/shm`. A stall during the r11 flights would show
  which kind it is.

**State after the run:**
* The host-preparation record of §57 still holds the boot (`eac16353…`). The keep-alive is still running.
* The diagnostic's files are kept: 5.1 GB in `diag/p9-u2/DG-0/`, plus the sentinel and I/O records beside the result.
* Nothing was flown, changed or deleted.

**Next, the operator decides:**
* **The V2 flights as r11, with U2** (U2 design §13 step 6), on this prepared host. It needs its own authorization:
  `authorize P9 V2 01d1a816… running 5 flights`, stating the GPU lock (1500,3105, set by the operator before R3's
  check, §39).
* **Or a new diagnostic** with a longer window or a different load. That needs a code change and a new candidate,
  because DG-0's 300 s and the pressure are frozen.

V2-7, P2's limit and every threshold are unchanged. **M3 stays stopped.** Nothing was pushed.

## 59. The r11 V2 flights (2026-12-12): stopped after V2-D2 on FC-10; record r11 NOT PASSED; M3 stopped (P9-C9)

**"Authorize V2 flights"** (answering "Fly the 5 V2 flights as r11 with U2 on this prepared host?").

**The run:**
* Authorization `state/p9-authorization-p9-v2-5-01d1a816e89a.json` (`85546628…`), with the exact phrase
  `authorize P9 V2 01d1a816… running 5 flights`, by Neura-Shadow.
* The GPU lock: as recorded in §39. The operator set it (`nvidia-smi --lock-gpu-clocks=1500,3105`) before R3's check
  on 2026-12-12 and left it on. Every R3 check below read P5 at 1,500 MHz.
* Launched detached at 13:34:57Z on boot `eac16353…`, with the keep-alive holding the VM.
* Before consuming, every check passed: the P7 host check, R3 (92 samples, all P5), the clock check, the host-sleep
  check.
* **Stopped at 13:43:25Z, after 7.4 minutes:** `stop_rule:evidence_lost:status_line:mismatch`.
  * Result `14ef2056…`, ledger `8c52e676…`.
  * V2-D1 valid; V2-D2 failed (FC-10); V2-D3, V2-D4 and V2-D5 not flown.
  * No replacement (FC-10 allows none). The candidate was unchanged at the end.
* I stopped the keep-alive after the sequence ended (about 13:49Z). WSL was stopped at 13:50:09Z.

**V2-D1: met V2-0..V2-7.**
* Goal reached. RTF 0.9984. Position p95 0.060 m, radius p95 0.008 m (limits 0.15 and 0.10 m).
* E-11 met at all 3 stops: stop times 1.60, 2.22 and 1.37 s; largest distances 0.254, 0.277 and 0.221 m (limits
  2.5 s and 0.30 m).
* **U2's copy back verified:**
  * 313 artifacts and summary.json, 1.94 GB, in 5.4 s;
  * no residual process;
  * tmpfs peak 1.94 GB of 4 GiB.
* **I/O record:**
  * no paging;
  * the guest's I/O fully stalled 2.6 s in 266 s, at most 50 ms within one 50 ms interval;
  * `tick` 10000 throughout, no clock step;
  * the sampler's largest gap 70 ms.
* GPU record: no P8 sample. Pre-flight R3, clock and host-sleep checks passed.
* No stall of the F-V2-9 kind occurred. So D1 says nothing for or against U2 on the stall.

**V2-D2: a startup abort, then a crash in the shutdown, then FC-10.**

1. **A slow start.** The runner took about 79 s from the runtime call to creating the run. In D1 and every r9/r10 flight
   it took 20–24 s.
   * The phases that read the repository on `/mnt/d` (Windows' D: through WSL's file server) were the slow ones:
     * the wrapper and imports took 11 s, against 4 s in D1;
     * the preconditions, which hash the frozen sources, took about 68 s, against about 21 s.
   * PX4's boot from the guest's disk took 11.2 s from its origin, against 10.6 s in D1: normal.
   * The I/O record shows the guest idle meanwhile: no disk read, no major fault, no reclaim, almost no CPU pressure.
   * **The cause is undetermined (F-V2-14).** Windows' side was not recorded during the flights. Candidates:
     * D: busy after D1's copy back, which had just written 1.94 GB, fsynced, to the VHDX on the same drive;
     * WSL's file server;
     * Defender.
2. **The startup deadline.** P3's frozen `startup_wall_s` (75 s) counts from the runner's start and includes the
   preconditions, so about 7 s were left.
   * P3 aborted with `Abort:deadline:depth_fresh`. The vehicle never took off: the final console state was landed, at
     rest, on the ground.
3. **The shutdown crashed (F-V2-13)** with `shutdown_exception:AttributeError:'str' object has no attribute 'poll'`.
   * P3's frozen `shutdown()` runs `if hasattr(self, "controller") and self.controller.poll() is None`.
   * P9's runner, like the frozen P7 and P7-E runners, has the class attribute `controller = "p4"`. It names the
     controller kind. Only when the controller process starts does an instance attribute of the same name replace it.
   * When an abort comes before the controller starts, `self.controller` is the string `"p4"`. The shutdown then raises
     at that line, outside its per-step guards, so none of the 8 processes is stopped: QGC, the DDS agent, PX4,
     Gazebo, the clock and sensor bridges, the source probe and the depth adapter.
   * Of the 578 kept runs, only this one has the crash. Every earlier abort came after the controller had started.
   * Before U2, the namespace's end killed such processes and nothing compared the run with P3's artifact list, so
     the crash had no visible effect.
4. **FC-10.** P3's `finalize` listed the run's files while those processes still ran. U2's residual step then
   killed them (8 found, none remaining), and the copy found 8 problems:
   * `mavlink/packets.bin` and `.jsonl` changed after the finalize;
   * six `source/*` files not in the artifact list. The source probe writes and lists them when it is stopped, as in
     D1, and here it never was.
   * Status `mismatch`, receipt `d7fbffb8…`. The sequencer classified the flight `evidence_lost` (valid, failed, not
     evaluated) and stopped the sequence, as A-U2 defines it.
   * **The files were not lost:** 268 files, 7.9 MB, were copied back. The mismatch comes from the crash, not from the
     copy.
   * **My design error:** U2 assumed that P3's shutdown always stops the run's processes before `finalize`.

**Record r11:** `docs/evidence/v3_sim_p9_v2_record_r11.json` (`575548e1…`, previous r10 `d9358953…`), compiled once.
* Not passed, `sequence_ok` false.
* V2-D1 passed. V2-D2 failed (`evidence_lost`). V2-D3..D5 not flown.
* `p9_c9_stop`: E-10 and E-11 are unmet for the sequence. **M3 is stopped (P9-C9).**

**Options (the operator decides):**
* **X1 (recommended): fix F-V2-13 in P9's runner only, and record Windows' side during flights.**
  * In P9's runner, a pre-controller abort makes P3's unchanged shutdown see "no controller running", so P3 stops its
    processes before `finalize`. P3, P7 and P7-E stay unchanged.
  * A test reproduces an abort before the controller starts.
  * The sequencer records Windows' D: and process counters (`typeperf`, as in the quiet-host check) beside each
    flight. If F-V2-14 recurs, its cause can be read.
  * Then a new candidate, host preparation, and the re-fly as r12. FC-10, A-U2 and every threshold stay unchanged.
* **X2:** X1 without the Windows record.
* **X3:** re-fly unchanged as r12. A pre-controller abort would again end as `evidence_lost` and stop the sequence.

V2-7, P2's limit, `startup_wall_s` and every threshold are unchanged. Nothing was pushed.

## 60. X1 (2026-12-12): F-V2-13's guard and the Windows record; code step written offline

The operator chose X1 after §59 ("X1: fix + Windows record"). This section records the code step only. Nothing was
frozen, launched or flown, and no host or guest setting was changed. M3 stays stopped (P9-C9) until the r12 flights.

### 60.1 F-V2-13: P3's shutdown before the controller starts

**`scripts/p9_runner.py`.** `P9Flight.shutdown` wraps P3's shutdown, which is unchanged.

* **What P3 does.** P3 asks `hasattr(self, "controller") and self.controller.poll() is None`. Before the controller
  process exists, `controller` is still the class attribute that names its kind (`"p4"`). So `"p4".poll()` raised
  outside P3's per-step guards, and nothing was stopped before `finalize`. This is what happened in r11 V2-D2.
* **What P9 does now.** If the instance has no `controller` of its own, then for P3's call only a stand-in
  (`ControllerNotStarted`) takes its place. Its `poll()` answers "ended", so P3 skips the controller's stop. P3 then
  stops the bridges, the probe, PX4, the QGC monitor, the DDS agent and Gazebo as usual, and kills any residual
  namespace processes. The class attribute is restored afterwards, even if P3's shutdown raises.
* **The record.** `summary.p9.controller_at_shutdown` records `not_started` or `started`.
* **Once a controller has started,** nothing changes: P3 sees the real process.
* **Other runners.** P3, P7 and P7-E are unchanged. They are frozen, still contain the same `hasattr` line, and are not
  flown again.
* **What the guard does not change.** With the guard, an abort before the controller starts reaches U2's copy with
  every process stopped. How such a flight is classified is still decided by the frozen FC-3 assessment, unchanged by
  X1. The start-up deadline (`startup_wall_s`, 75 s) and its abort are unchanged.

### 60.2 F-V2-14: the Windows record

This is a new part of `scripts/p9_host_io.py`: `WindowsRecorder`, contract `p9-windows-record-v1`.

* **What it does.** Around each runtime call, the sequencer starts `typeperf` on Windows through WSL's interop
  (`Start-Process`, hidden). It records the counters in `configs/p9_windows_counters.txt` every second (39 counters):
  * the quiet-host check's list;
  * D:'s reads per second and read bytes per second;
  * each process's I/O read and write bytes per second.
* **Where the file goes.** The CSV is written under Windows' TEMP (`gwm-p9-windows`, on C:, not on D:). The stop
  addresses only that `typeperf`: it must match the same PID, process name and start time. `typeperf` also ends by
  itself after 1,800 samples. After the stop, the CSV is copied beside the result as `*.win-<item>-a<attempt>.csv`
  (exclusive, fsynced).
* **What the flight's record holds.** `windows_record` carries the CSV's SHA-256, the stop's answer, the counter file's
  SHA-256 and a summary:
  * D:'s and C:'s latency;
  * D:'s seconds over 20 and 50 ms;
  * D:'s queue and idle time;
  * the busiest processes by CPU and by I/O;
  * Defender's CPU.
* **It is descriptive only.** A failure to start or stop is recorded, and the flight goes on. It is never a gate and
  changes no criterion.
* **Scope.** Every scope uses it.
* **Binding.** The counter file sits in P9's `configs` folder, so the next candidate's manifest binds it.

**`scripts/run_p9_block.py`.** `win_start`, `win_stop` and `win_path` are new. `fly_one` takes `win`, and the
sequence passes it in every scope.

### 60.3 Record r12

* **`v1/p9_v2_record.py`:** revision r12, with previous record r11 (`575548e1…`). Each flight carries
  `windows_record` as a diagnostic, including a flight without a verified copy. The host baseline and `governed_by`
  name X1. Nothing else changes.
* **`scripts/p9_manifest.py`:** the V2 offline record is now `docs/evidence/v3_sim_p9_v2_record_r12.json`.

### 60.4 Tests and checks

* **Tests.** The new file `validation/test_p9_x1.py` covers five things:
  * P3's frozen shutdown, called on P9's runner before the controller exists, raises the r11 error and stops nothing;
  * P9's shutdown stops the rest and records `not_started`, and the class attribute is back afterwards;
  * once a controller runs, P3's stop of it is unchanged;
  * the Windows recorder starts, stops only its own `typeperf`, copies and summarizes, and records failures without
    raising;
  * the sequencer runs the recorder around the runtime call, and the counter file is bound.

  `validation/test_p9_v2.py` now pins r12, previous r11 and `windows_record`.
* **Suite: 301 of 302 (the one failure is the known flaky state-D test `test_gazebos_threads_name_the_one_with_sigint_blocked`; it passed 3 of 3 alone, and its file with the new one passed 58 of 58).** The nodes check passes. Specs `83037c29` show no differences. Package `60761030` is unchanged.
* **Live check of the recorder.** This was read-only towards the host: one `typeperf` for about 6 s through
  `WindowsRecorder`.
  * Start took 0.27 s and the stop 0.46 s. The stop answered `STOPPED`, no `typeperf` was left, and there were no
    errors.
  * The CSV had 6 samples × 1,472 columns, because `Process(*)` expands to every process.
  * At about 23 KB a sample, a ten-minute flight gives about 14 MB beside the result, plus the same file left in
    Windows' TEMP.

### 60.5 Unchanged, and next

* **Unchanged:** the P2 package, P3's runner, P7's and P7-E's runners, QGC's pinned owner, the evaluator, FC-10, A-U2,
  `startup_wall_s`, V2-0..V2-7, P2's limit and every threshold. The GPU lock (1500,3105) is still on, as the operator
  left it.
* **Not addressed:** F-V2-14's cause is only recorded. F-V2-9 has U2 in place.
* **Next,** each step separately authorized:
  1. the V2 candidate with X1 (a new policy approval for the r12 flights, then the freeze);
  2. host preparation (`wsl --shutdown`, the keep-alive, the quiet-host check, the host-preparation record);
  3. the V2 flights as r12.

## 61. The V2 candidate with X1 frozen (2026-12-12): `e21fab04…`, development only

The operator answered "Freeze the candidate" to "Freeze the V2 candidate with X1 next?". Nothing was launched or flown,
and no host or guest setting was changed. M3 stays stopped (P9-C9).

* **The approval.** `state/p9-policy-A-approval-v2r12-dev.json` (`14324130…`) is a development-only approval of Policy A
  (`bf1ef9b1…`, the same native-command content as P3-P8).
  * It covers the 88 P9 files with canonical digest `f98bd9cc…` at commit `51fae2b`.
  * It allows only the 5 V2 flights of scope `p9-v2-5`: at most 7 live runs (the 5 flights and at most 2 B6
    replacements), in simulated flight only, with no credit, and each run needs its own authorization.
  * Unlike r11's approval, it does not cover U2's diagnostic.
  * Against r11's approval, only the approval channel, the time, the file count and digest, the commit, the phase
    and the scope differ.
  * I checked the working tree with Windows git (clean, `51fae2b`). WSL's git lists line-ending differences only,
    because it does not apply Windows' `autocrlf`. A first run of the approval script stopped on that check before
    writing anything.
* **The candidate.** `state/p9-candidate-v2-dev-51fae2b.json` (`ae271ac6…`) has manifest
  **`e21fab04ab1fd488e30af80e4faefd90daaaee2f241e62010aa50207d51f7640`**, frozen at 14:05:47Z. Verified from `/tmp`, its
  drift is `[]`.
  * Stage V2, scope `p9-v2-5`, development only, no credit, replacement cap 2.
  * It binds P8 `fe2a0c6e`, specs `83037c29`, V1 r3 `ee8d6f40`, package `60761030` and build receipt `6b62c0dc`.
  * It also binds base world `457a363a22c4`, the 5 V2 worlds, the vehicle and server config `dbb151d3`, as in
    `01d1a816`.
* **Against `01d1a816` (r11),** only the following differ:
  * the 8 files of the X1 code step: `p9_runner.py` (now `f59903a8`), `run_p9_block.py` (`56dcb46f`), `p9_host_io.py`
    (`68ed13a8`), `p9_manifest.py`, `p9_v2_record.py`, the new counter list `configs/p9_windows_counters.txt`
    (`a55599df`), `test_p9_v2.py` and the new `test_p9_x1.py`;
  * the approval;
  * the frozen commit and the freeze time.
* **No authorization, result, marker or lock of it exists.**
* **The guest.** WSL ran for the suite, the recorder's live check and the freeze, so host preparation must start with
  `wsl --shutdown` as before (§57).
* **Next,** each step separately authorized:
  1. host preparation: `wsl --shutdown`, the keep-alive, the pre-check (candidate unchanged, P7 host check, R3, clock),
     the 3-minute quiet-host check and the host-preparation record;
  2. the V2 flights as r12.

  V2-7, P2's limit and every threshold are unchanged.

## 62. Host preparation for r12 (2026-12-12): quiet, record `d398fefb…` on boot `37bb7a0c`

The operator answered "Host ready" to "Start host preparation for r12?". This follows §57's second attempt. Nothing was
launched or flown, and no host or guest setting was changed.

* **Shutdown and keep-alive.**
  * At 14:09:13Z every WSL distribution was already Stopped (WSL had idle-stopped the VM), and Docker Desktop was not
    running.
  * I ran `wsl --shutdown` anyway at 14:09:16Z. A `vmmem` process (PID 8244) stayed; it is not WSL's VM, which is
    `vmmemWSL`, and I left it alone.
  * I then started one idle `wsl.exe -d Ubuntu-24.04 -- sleep infinity` from this session (guest PID 451). It holds
    boot **`37bb7a0c-f350-4166-8153-70e6725089b7`** (kernel 6.18.58.1) and must stay up until the sequence starts.
* **Pre-check (14:09:43-14:10:40Z): passed.**
  * `systemd-timesyncd` is masked and inactive and did not run this boot.
  * The candidate verified from `/tmp` as `e21fab04…` with drift `[]`, and the MC-trace build is the frozen one.
  * No V2 result, marker, diagnostic result or live lock exists for it.
  * The P7 host check passed.
  * R3's check passed: 95 samples, all at P5, at 1,500 MHz; mains power; Docker Desktop stopped.
  * The clock check passed: tick 10000, largest step 3 µs.
  * Windows' last power event was Power-Troubleshooter 1 at 02:50:18Z, before R3 and every V2 flight since r8.
* **The 3-minute quiet-host check: quiet.** Windows was recorded by `typeperf` (175 samples used) and the guest by the
  50 ms sampler, 14:10:50-14:13:50Z.

  | Reading | now | r11 prep (§57) | r10 (§50) |
  |---|---|---|---|
  | guest io_full, ms in 180 s | 240 | 172 | 286 |
  | largest io_full in a 50 ms sample, ms | 44.2 | 35.4 | 35.6 |
  | D: write latency mean / worst second, ms | 1.5 / 29.4 | 1.6 / 29.3 | 2.6 / 32.0 |
  | D: seconds over 20 / 50 ms | 6 / 0 | 6 / 0 | 9 / 0 |
  | CPU busy mean / max, % | 1.1 / 4.1 | 1.3 / 5.1 | 0.9 / 2.8 |
  | Windows available memory, GB | 12.4-15.1 | 13.1-15.7 | 13.0-15.5 |
  | Defender CPU mean / max, % | 0.87 / 12.2 | 0.88 / 13.7 | 0.86 / 12.2 |
  | CPU temperature mean / max, °C | 48.9 / 69.9 | 41.7 / 66.9 | 43.4 / 72.9 |
  | guest samples / largest gap, s | 3,582 / 0.053 | 3,581 / 0.068 | 3,586 / 0.055 |

  * There was no swapping and no direct reclaim (1 major fault).
  * The clock drifted −1 µs, with a largest step of 0.17 ms and no step over 5 ms.
  * The temperature is higher than at r11's preparation because the suite, the recorder's check and the freeze had run
    shortly before.
* **The host-preparation record.** `state/p9-host-prep-20261212T141426Z.json` (`d398fefb…`) binds boot `37bb7a0c`, the
  clock check (met: largest step 62 µs, tick 10000) and the last power event (02:50:18Z). The host-sleep check against
  it passed, with no newer power event.
* **What must hold until the flights.** The keep-alive stays up. Any host sleep, wake or restart, or a stop of the VM,
  makes the record stale and needs host preparation again.
* **Next:** the V2 flights as r12 with candidate `e21fab04…`, under their own authorization. V2-7, P2's limit and every
  threshold are unchanged. M3 stays stopped (P9-C9).

## 63. The r12 V2 flights (2026-12-12): 5 of 5 valid, record r12 PASSED

The operator answered "Authorize V2 flights" to "Authorize the r12 V2 flights?".

### 63.1 The sequence

* **Authorization and launch.** `state/p9-authorization-p9-v2-5-e21fab04ab1f.json` (`66143d0b…`) was written with the
  exact phrase. The GPU lock (1500,3105) was still on, as recorded in §39.
* **Run.** The sequence was launched at 14:16:09Z on boot `37bb7a0c`, with the keep-alive holding the VM. Every check
  before the sequence passed:
  * the P7 host check;
  * R3: 92 samples, all at P5, at 1,500 MHz;
  * the clock check;
  * the host-sleep check against `d398fefb`.
* **Result.** The sequence COMPLETED at 14:42:57Z (25.8 min). It was not stopped and needed no replacement. All 5
  flights were flown and valid, with outcome `goal_success`. The candidate was unchanged at the end, with drift `[]`.
  The result is `a77d9ce6…` and the ledger `3e20dc1d…`.
* **Per-flight checks.** Every pre-flight check passed (R3, clock, host sleep). Every flight passed the V2 script check
  (2,491-2,510 decisions), the ledger close and FC-9 (not applied), with retention `FULL_VALIDATION`.
* **Keep-alive.** I stopped it after the sequence (14:45Z).

### 63.2 The flights (V2-0..V2-7 met in all five)

| Flight | Run | RTF (V2-7) | position p95, m | radius p95, m | E-11 stops: t_stop s / d_max m |
|---|---|---|---|---|---|
| V2-D1 | `…141748Z-p9v2-V2-D1-b5bf7462` | 0.9983 | 0.087 | 0.007 | 1.82/0.252, 1.62/0.249, 1.49/0.217 |
| V2-D2 | `…142257Z-p9v2-V2-D2-90112811` | 0.9981 | 0.133 | 0.010 | 1.56/0.250, 1.78/0.286, 1.80/0.271 |
| V2-D3 | `…142807Z-p9v2-V2-D3-8523ada8` | 0.9980 | 0.046 | 0.011 | 1.41/0.204, 1.43/0.221, 1.47/0.227 |
| V2-D4 | `…143314Z-p9v2-V2-D4-2317e51d` | 0.9982 | 0.079 | 0.011 | 1.51/0.223, 1.61/0.267, 1.69/0.260 |
| V2-D5 | `…143824Z-p9v2-V2-D5-724f9e50` | 0.9984 | 0.076 | 0.008 | 1.61/0.230, 1.34/0.230, 1.49/0.231 |

The limits are unchanged: E-10 position p95 0.15 m and radius p95 0.10 m; E-11 2.5 s and 0.30 m; RTF at least 0.95.

* **Heading.** The heading against truth (descriptive) had a mean of −0.0025 to +0.0021 rad and a largest error of
  0.011 rad. F2b's fix holds.
* **Start-up.** PX4 booted 31.4-33.7 s after each runner started, as in r11's V2-D1, well inside `startup_wall_s`
  (75 s). F-V2-14's slow start did not recur.
* **Shutdown.** Each flight's controller had started before the shutdown (`controller_at_shutdown` `started`), with
  no shutdown errors. X1's guard was not needed in r12.
* **U2's copy back.** Verified in all five: 313-314 artifacts, 1.95-1.99 GB, 5.1-5.6 s each, no residual process, no
  problem.
* **I/O record.** No paging. io_full was 1.30-2.59 s in about 265 s per flight, and the largest 50 ms interval was
  50 ms. Tick stayed at 10000, and the largest clock step was 76 µs or less. No F-V2-9 stall occurred.
* **GPU record.** No P8 sample and no sample below the lock's minimum. The clocks ran at 1,500-2,250 MHz, on mains
  power throughout.
* **Windows record (X1).** All five stopped with `STOPPED` and no errors, 254-257 samples each.
  * D: write latency averaged 0.8-1.6 ms with a worst second of 29.4 ms. D: read latency had a worst second of
    31.6 ms. No second was over 50 ms.
  * Defender's CPU averaged 0.6-1.1 %, with a highest second of 24 %. `vmmemWSL` averaged 16-34 %.
  * One counter artifact: V2-D5's `svchost#92` shows a 3,542 % second, which is above the 24-core maximum, so it is
    not a real load.

### 63.3 Record r12

`docs/evidence/v3_sim_p9_v2_record_r12.json` (`1ba728d6add21114280f53b05aeb6303fb9e531d2bc2f9d78b272db278b3c053`;
previous r11 `575548e1`) was compiled once (14:43:17-14:45:04Z).

* **`summary.passed` is true.** V2-0..V2-7 are met in all five flights. `sequence_ok` is true, there are no problems,
  and `p9_c9_stop` is false.
* **E-10 and E-11 are met,** so P9-C9 does not apply.
* **It binds** candidate `e21fab04…`, package `60761030`, the five world hashes and each flight's evaluation hash
  (§3).

### 63.4 What this means and what comes next

* **M3's step 5 (§8) is done.** The V2 record that H11 requires, and that the P9 manifest binds
  (`OFFLINE_RECORDS["V2"]`, r12), now passes.
* **A later change of the package invalidates V1 and V2** (FC-8).
* **Next in M3's order** is step 6: the development candidate and its dry run (V3). It needs its own authorization;
  nothing of it has started. Step 7 is the production Policy A and the real freeze.
* **Unchanged:** V2-7, P2's limit, `startup_wall_s` and every threshold. Nothing was pushed.
