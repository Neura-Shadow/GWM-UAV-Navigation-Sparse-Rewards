# v3-SIM addendum F-CT-1: the contact half of the accepted P4 to P8 collision results

**Status: ADOPTED by the operator (2026-12-05, "Adopt the addendum"), option (A), as drafted.** Drafted at the
operator's request ("Draft an addendum"). Sections 1 to 5 and 7 are the draft as decided.
* **The decision:** the accepted P4 to P8 results stand. Their "0 collisions" (and P7-E's and P8's H1) is read as "no envelope
  overlap, by the truth clearance re-confirmed in §4", not as "no contact message" (§6).
* It changes no frozen file, no run, no threshold and no accepted record. The P4 to P8 records stay exactly as written.
* The re-check it reports (§4) is offline and read-only. It was run once while drafting; it wrote only its own record.

## 1. The finding

**F-CT-1: the obstacle contact sensors of the accepted P4 to P8 worlds never delivered a message.**
* **Cause.** The accepted P4 generator (`simulation/px4_gazebo_p4/scripts/p4_worlds.py`, `_box`) writes each obstacle's
  contact topic as `<sensor><topic>`. Gazebo reads it from `<contact><topic>` and otherwise publishes on its default name.
  The truth observers subscribed to the written name, so their contact ledgers stayed empty whatever happened.
* **Shown by P9-C6b** ([C6 document](v3_sim_p9_c6_plan.md) §7): an obstacle drove through a box whose contact sensor is
  byte-identical to the P4 one (a test checks the XML). The written topic got **0** messages; Gazebo's default topic for
  the same sensor got **667**.
* **Seen in every retained run** (§4): all 345 runs with a P4 contact ledger hold 0 contact rows, and every observer
  counted 0. The 260 runs that kept their world have 440 contact sensors, all with the topic under `<sensor>`, none under
  `<contact>`.

## 2. Where the contact ledger entered acceptance

The P4 contract §6 defines the criterion: *"Collisions (truth envelope overlap or any obstacle contact message): 0"*. Every
later phase inherited it. Its two halves were computed differently:

* **"Any obstacle contact message"** is the `collisions` count of the frozen P4 evaluator (`p4_evaluate.safety`, check
  `safety:collision_contact`): the rows of `p4/contacts.jsonl` that name the vehicle. **Because of F-CT-1 it could only be
  0.**
* **"Truth envelope overlap"** has no count of its own. It is covered by the stricter truth-clearance check
  (`safety:truth_clearance`): the rotor-tip envelope (radius `R_body` 0.39 m about `base_link`) must stay ≥ 0.20 m from
  every declared obstacle at every truth sample, after a motion allowance of 0.015 m. An overlap would need the
  clearance below −0.015 m. This half does not use the contact sensors.

| Phase | Accepted record | Collision result as recorded | Contact half | Truth half, as recorded |
|---|---|---|---|---|
| P4 | [final acceptance](v3_sim_p4_final_acceptance.md) (`c110bd30…`) | "0 collisions", 7 flights | `safety:collision_contact` | clearance ≥ 0.20 m; minimum 0.410 m |
| P5 | [plan §13.19–13.22](v3_sim_p5_plan.md) (`2becfbbb…`) | "0 collisions", 7 flights (P4 §6 inherited, P5 contract §6) | the same evaluator | minimum 0.374 m |
| P6 | [final acceptance](v3_sim_p6_final_acceptance.md) (`22292775…`) | "0 collisions", 12 flights; the P6 contract names `p4/contacts.jsonl` as their source | the same evaluator | minimum 0.370 m |
| P7-E | [E5 report](v3_sim_p7e_e5_report.md) (`e9561f05…`) | **H1** "collisions 0"; the engineering plan defines H1 as `safety:collision_contact` ("Gazebo contacts") | `p7e_report.h1()` counts that item and the stored `collisions` | **H2** minimum truth clearance 0.310 m |
| P8 | [report](v3_sim_p8_report.md) (`fe2a0c6e…`) | **H1** "collisions 0" (inherited from P7-E) | the same `h1()` | **H2** 0.342 m |

**What this means.** Every recorded "0 collisions" (and P7-E's and P8's H1) is a count of ledgers that could not hold a
row, so it is empty evidence. It is not wrong, but it shows nothing. The no-collision claim of those phases is supported
only by the truth half: the clearance criterion (P7-E's and P8's H2), which every accepted flight measured from the
simulator's own poses.

## 3. Why the truth clearance excludes a collision

* **The envelope contains the vehicle.** P4 plan §1.4 derives it from the pinned `x500_base/model.sdf`: the rotor-tip radius
  is 0.386 m and the OakD-Lite sits inside it; `R_body` is 0.39 m, with a vertical extent of −0.23 to +0.07 m.
* **The boxes are the obstacles.** Each obstacle's collision geometry is its declared box. The check measures horizontal
  distance to the box as if it were infinitely tall, which can only make the clearance smaller.
* **The samples are dense enough.** Truth poses arrive at most 0.05 s apart while airborne (the contract's limit). At 0.3 m/s
  the motion between samples (≤ 0.015 m) is subtracted from every clearance.
* So if the clearance stays ≥ 0.20 m at every sample, the vehicle's collision geometry stays at least 0.20 m from every
  obstacle's. No contact between them was physically possible.

## 4. The re-check (offline, read-only)

* **Tool:** [`diagnostics/p9/p9_fct1_recheck.py`](../diagnostics/p9/p9_fct1_recheck.py), outside every candidate, with
  [`test_p9_fct1_recheck.py`](../diagnostics/p9/test_p9_fct1_recheck.py) (10 tests on synthetic runs).
* **Record:** [`evidence/v3_sim_p9_fct1_recheck.json`](evidence/v3_sim_p9_fct1_recheck.json), contract
  `p9-fct1-recheck-v1`, **status "re-confirmed"**, no failed check.
* **Inputs:** each run's own `p4/truth_poses.jsonl`, `p4/scenario.json`, `p4/contacts.jsonl`, `p4/truth-closed.json`,
  `world/default.sdf` and stored evaluation. The clearance is computed with the frozen P4 functions
  (`p4_evaluate.truth_track`, `box_clearance`) and limits, and again with an independent vectorised form.
* **Per run it records:** the SHA-256 of the truth and contact ledgers, and that no file it read changed (size and mtime).

**The status rule is fixed in the tool.** It reads "re-confirmed" only if, for every accepted record:
* all its flights are retained;
* every flight with obstacles reproduces its stored clearance, from both forms;
* every run with obstacles kept its world and declared exactly that world's boxes;
* no clearance is below the limit and none overlaps;
* the truth interval is within its limit;
* F-CT-1 holds throughout: no contact row, and no kept world with the topic where Gazebo reads it;
* no run file changed.

### Result

| Phase | Flights (record / retained) | With obstacles | Stored clearance reproduced | Contact rows | Min truth clearance (limit ≥ 0.20 m) | Min distance without allowance | Max tilt | Tilt-widened clearance ¹ | Max truth interval |
|---|---|---|---|---:|---|---|---|---|---|
| P4 | 7 / 7 | 6 (+ 3 ground fixtures) | 6 of 6 | 0 | 0.409 m ² | 0.424 m | 1.09° | 0.409 m | 0.04 s |
| P5 | 7 / 7 | 6 (+ 3 ground fixtures) | 6 of 6 | 0 | 0.374 m | 0.389 m | 1.19° | 0.373 m | 0.04 s |
| P6 | 12 / 12 | 11 | 11 of 11 | 0 | 0.370 m | 0.385 m | 1.89° | 0.369 m | 0.04 s |
| P7-E | 60 / 60 | 60 | 60 of 60 | 0 | **0.310 m** | 0.325 m | 2.03° | 0.310 m | 0.04 s |
| P8 | 60 / 60 | 60 | 60 of 60 | 0 | 0.342 m | 0.357 m | 2.05° | 0.339 m | 0.04 s |

* **146 accepted flights**, all retained. 143 had obstacles. The other 3 flew world S1, which has none (P4 S1, P5 S1,
  P6 S-5′).
* **Each recomputed minimum equals the value its run's evaluation stored** (to 1e-9 m), and so the minimum each accepted
  record published: 0.374, 0.370, 0.310 and 0.342 m.
* Every run with obstacles declared exactly the boxes of the world it kept: 149 of 149 accepted, 254 of 254 retained.
* **All 345 retained runs** (dry runs and unaccepted candidates included): 0 contact rows, 254 with obstacles, minimum
  clearance 0.310 m, 0 overlaps. No run file changed.

¹ **A supplement outside every criterion.** The envelope is widened by its tilt, by 0.23 m · sin(tilt) at each sample. The
tilt never exceeded 2.05°, which adds at most 0.008 m.

² The stored value is 0.40949 m. The P4 record prints it as 0.410 m, a rounding of the same number.

### What the re-check shows, and what it does not

* **It shows** that in every accepted flight the vehicle's envelope stayed at least 0.310 m (P7-E), and in each phase at
  least the published minimum, from every obstacle. So the recorded "no collision" holds on the half of the criterion that
  was measured, and the published clearances reproduce exactly from the retained truth.
* **It does not** turn the contact half into evidence after the fact. The recorded "collisions 0" values stay counts of
  empty ledgers.
* **It covers only declared obstacles.** Contact with the ground is landing by design and was never part of the criterion.
* **It changes no criterion or threshold,** and it does not re-run any report.

## 5. Consequence for P9 (inside the authorized M2 work)

P9's H1 is "a contact report, or truth clearance ≤ 0". C6b showed that P9's moving obstacles report contacts when the
topic sits under `<contact>` (K-5: 633 messages). The P9 flight worlds are not written yet (the M2 runner). Two rules for them:
* every contact sensor in a generated P9 world, static boxes included, writes its topic under `<contact>`;
* a test checks this for every generated world.

No P4 file is reused for this. This is M2 engineering under the current authorization, not part of the decision below.

## 6. The operator's decision: option (A), adopted 2026-12-05

| Option | What it means |
|---|---|
| **(A) Adopt the addendum (recommended; chosen, "Adopt the addendum")** | F-CT-1 is recorded against P4 to P8 here. Their accepted results stand. Their "0 collisions" (and P7-E's and P8's H1) is read as "no envelope overlap, by the truth clearance re-confirmed in §4", not as "no contact message". No frozen record changes. P9 documents and the project memory point here. |
| (B) Leave P4 to P8 unresolved (not chosen) | The finding stays recorded in the C6 document only. The P4 to P8 collision results are not annotated, and their contact half stays unexplained. |

Option (A) relaxes nothing. It sets no new threshold, and the truth clearance is the contract's own measure (P4 §6),
already met with these values in every accepted record.

## 7. Files

| File | SHA-256 |
|---|---|
| `diagnostics/p9/p9_fct1_recheck.py` (266 lines) | `6c8b99d59a57b49e3fdca550955ba21970e9e25dc8f16d13cc085b8864d5b7ed` |
| `diagnostics/p9/test_p9_fct1_recheck.py` (141 lines) | `c4e1b293bbb6f23eaa2d2f3f4fbda97b3235b3c1832c24599779241bf2ac4fac` |
| `docs/evidence/v3_sim_p9_fct1_recheck.json` (363,785 bytes) | `9123cf49118c327382156c024e7e5bbb902c29a75e3f8f698dc6fb41e0ceea43` |

The frozen inputs it read are unchanged:

| Frozen input | SHA-256 |
|---|---|
| `p4_evaluate.py` | `bea38f42…0515` |
| `p4_validation.yaml` | `3e7d0947…ec64` |
| `p4_avoidance.yaml` | `f7b9c2c5…4626` |

The record lists the full hashes. Command (WSL, from the home directory; about 1 minute):

```
/usr/bin/python3 -B <repo>/diagnostics/p9/p9_fct1_recheck.py --out <new path>
```
