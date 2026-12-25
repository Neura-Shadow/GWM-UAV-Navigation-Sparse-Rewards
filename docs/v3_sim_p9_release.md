# v3-SIM P9 release `v3.9.0-p9-dynamic-fusion`

**What this release is:** the completed P9 engineering phase (dynamic environment and sensor fusion, contract
`p9-dynamic-fusion-v1`). P9-F is a new perception, tracking, dynamic-safety and planning stack. It fuses the OakD-Lite
depth camera with a 2D lidar, over the frozen P2 control path, in PX4 SITL and Gazebo only. The annotated tag
`v3.9.0-p9-dynamic-fusion` points to the commit that adds this note.

**Required statement (contract §12):** *"P9 is an engineering validation, in simulation, of a dynamic-aware
depth-and-lidar stack inside a declared avoidability envelope. Its 32 requirement-driven flights cover the declared
scenario families once each; they do not establish a rate, and they say nothing about obstacles outside the envelope."*

## 1. The basis of the acceptance

The operator accepted P9 on 2026-12-19 ("驗收 P9", "accept P9") on one record:

| Record | SHA-256 | Status |
|---|---|---|
| The engineering report (`p9_report.py`, run once) | `307de508246322ec836ce7c99c03e70761dc0dfa46d30e7133952617f9d84001` | **"engineering validation passed"**: H1-H11 and N1-N5 met |

* The write-up is [the report note](v3_sim_p9_report.md). The byte-identical copy is
  [`v3_sim_p9_engineering_report.json`](evidence/v3_sim_p9_engineering_report.json).
* The report code was written after the flights. Its criteria and limits come from the plan bound before any V4 flight.

## 2. Identities

| Item | Identity |
|---|---|
| Candidate | manifest `d84db4246fcde3980f66548a691a3e948e5c420af2c49ce6587c410f0fb0d7bc`; 89 bound P9 files (canonical `ef489d1a…`); production Policy A r3 `91813e6f…`; package `60761030…`, build `6b62c0dc…` |
| Bound baselines | P3 `1e205fec`, P4 `c110bd30`, P5 `2becfbbb`, P6 `22292775`, P7 `0799c37e`, P7-E `e9561f05`, P8 `fe2a0c6e` |
| Specs | bundle `83037c29…` (canonical): 39 scenarios, schedule `62f1fba7…`, report plan `5074e385…` |
| Offline and world records | V1 r3 `ee8d6f40…`, V2 r12 `1ba728d6…` |
| Block results | A `d2a8f8d8…`, B `9590bb42…`; ledgers `13cfd0df…`, `9e8f9905…` |
| Report code | `705395ff…` (not bound by the candidate) |

## 3. Results

* **Safety and integrity** (32 flights in 2 blocks, none stopped, all valid, no replacement):
  * 0 collisions, 0 imminent-contact states, 0 unsafe commands, 0 Policy A breaches, 0 safety-unverified flights;
  * minimum truth clearance 0.567 m to a static box and 0.967 m to a moving obstacle (limit 0.20 m);
  * every flight landed and disarmed with its own commands 176/400/21;
  * the offline re-check reproduced 32,381 of 32,381 decisions (H10).
* **Navigation:**

  | Criterion | Limit | Result |
  |---|---|---|
  | Goal success, 26 dynamic flights | ≥ 24 | 26 (95 % Clopper-Pearson [0.868, 1.00]) |
  | Goal success, 6 static flights | 6 | 6 |
  | Time efficiency T*/T | median ≥ 0.60, minimum ≥ 0.35 | 0.900, 0.657 |
  | Path efficiency L*/L | median ≥ 0.75 | 0.992 |
  | Unnecessary waiting | median ≤ 10 s, maximum ≤ 30 s | 0 s, 9.05 s |

* **Not claimed** (contract §1):
  * a success rate, statistical significance, or superiority over P4, P5 or P8;
  * obstacles outside the envelope (faster, accelerating or adversarial ones, or approaches from blind zones beyond E-8),
    and an obstacle that stops in the corridor and then drives at the vehicle;
  * real hardware, other missions, speeds or hosts, and any change to P2-P8 acceptance.

## 4. What preceded the accepted flights

* **Two real candidates stopped before this one.** Their records and flights are kept, and they are not in the report.
  * `2c11ca36` stopped after 2 flights. One of them, D2-5, was a valid `failure`: an abort in the climb, while other
    work saturated the host's CPU.
  * `ce8c9124` stopped after 9 valid successes, because the H10 checker did not reproduce 4 decisions. Amendment A-H10
    then corrected the checker. The stack did not change.
* **So 9 of the 32 scenarios had been flown before,** and 23 were first flown on `d84db424` ([report](v3_sim_p9_report.md)
  §4).
* **The V2 world validation passed at its 12th record.** Records r1 to r11 did not pass. Their causes were PX4's heading
  offset (F-HD-1), host and disk slowdowns, recording and shutdown faults, and one fault of the evaluation step itself
  ([V2 plan](v3_sim_p9_v2_plan.md)).
* **The amendments** A1-A3, A-U2 and A-H10 were each approved by the operator ([contract](v3_sim_p9_contract_draft.md)).

## 5. Two findings about earlier phases

No accepted P3-P8 record changes.
* **F-CT-1:** the obstacle contact sensors of the P4-P8 worlds never delivered a message. The operator adopted
  [the addendum](v3_sim_p9_fct1_addendum_draft.md): those phases' "0 collisions" is read as "no envelope overlap, by truth
  clearance" (smallest 0.310 m over 146 flights). P9 writes the topic where Gazebo reads it; in the C6 prototype that
  sensor delivered 633 contact messages.
* **F-HD-1:** PX4's heading was 5.97° off Gazebo truth in every retained flight from P3 on
  ([findings](v3_sim_p9_heading_offset_findings.md)). P9 corrects it from V2 r4 on, and the accepted candidate binds the
  correction. The accepted no-collision results of P3-P8 rest on truth clearance and stand. Any other effect on them was not examined.

## 6. Open points

* SIDESTEP and the `no_safe_action` path were never exercised in the 32 flights.
* O-V3-1: YIELD and NORMAL alternate at the edge of S2's margin (up to 11 returns to NORMAL in one flight).
* The tracker reports 0 m/s for about 4 s when an obstacle starts to creep at 0.1 m/s.
* Cells stay occupied for up to 25.6 s after an obstacle has passed, which fits the grid's decay setting.
* The result holds for a controlled host: locked GPU clocks, run files in memory, and a quiet host before each block.
* The risk register RR-P9-1 to RR-P9-6 is unchanged.

## 7. Commit hashes and local files

* P9's records quote commit hashes of the v3 branch as published. Older records quote pre-migration hashes; the
  [P8 release note](v3_sim_p8_release.md) §5 maps them.
* Not in Git: runtime data and WSL state, raw recordings, and local backups.
* Evidence records keep their absolute paths and host process names unchanged, because their hashes are bound.
