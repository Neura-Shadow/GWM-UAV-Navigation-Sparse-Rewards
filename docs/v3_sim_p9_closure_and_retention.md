# v3-SIM P9: closure audit, storage audit and cleanup proposal

**Status: PROPOSAL, 2026-12-19. Nothing has been deleted, moved, compressed or changed.** Sections 1 and 2 are read-only
audits. Section 3 is a proposal, and every step in it needs its own authorization.

## 1. Closure audit

P9's accepted identities and dependencies were re-checked on 2026-12-19 by re-computing hashes. The report was not rerun
and nothing was flown.

| Checked | Result |
|---|---|
| Candidate `d84db424…` and its 89 bound files (`ef489d1a…`) | verify |
| Report `307de508…` and its copy in the repository | identical |
| V1 record r3 `ee8d6f40…`, V2 record r12 `1ba728d6…` | match |
| Bound baselines: P3 `1e205fec`, P4 `c110bd30`, P5 `2becfbbb`, P6 `22292775`, P7 `0799c37e`, P7-E `e9561f05`, P8 `fe2a0c6e` | verify |
| P8 report `f03253d0…` and addendum `f2903a17…`; P7-E report `e2fb9607…` | match |
| P2–P8 source since the P8 release | no change |
| P9 source since the candidate was frozen | only the report code and its test, which the candidate does not bind |
| Release: v3 branch at `3e573f8`, tag `v3.9.0-p9-dynamic-fusion` | the same locally and on the remote |
| Key figures across the contract, report, release note, block record and tag | agree |

**Two documentation gaps, neither affecting the acceptance:**
* `README.md` stops its v3-SIM table at P4 and calls P5 "Next". P5 to P9 are missing.
* The status header of the P9 contract still describes 2026-11-29. The acceptance is recorded in its §13.

Both can be corrected with the next milestone commit. The contract is not one of the 89 bound files, but its text is
normative, so only its header would change.

## 2. Storage audit

**Where things stand.** The WSL disk holds 484 GB of 1,007 GB. The project's runs are 387 GB of that. The disk image on D:
is 527.7 GB, and D: has 767 GB free. **There is no storage pressure today.**

**P9 is the largest phase:** 126 run directories, 31,887 files, 153.48 GB.

| P9 evidence | Directories | Size |
|---|---|---|
| V0, V0b, C6 and C6b (sensor and world measurements) | 27 | 0.20 GB |
| V2 sequences r1–r12 | 51 | 93.67 GB |
| V3 dry runs | 4 | 5.14 GB |
| V4, all three real candidates (with one build directory) | 44 | 54.46 GB |
| Copy receipts of U2 | 54 files | 0.01 GB |

**85.6 % of it is raw depth** (97 files, 131.34 GB). Everything else together is 22.13 GB. Duplicated files add up to
0.43 GB, mostly simulator caches, and are not worth a cleanup of their own.

**Earlier cleanups** removed 91.2 GB in three executed sets, each with a receipt: P6 26.68 GB (`ce326ddf…`), P7-E
34.94 GB (`68bb51b1…`) and P8 29.58 GB.

### 2.1 Classification

The classes apply to raw evidence only: `sensors/depth.bin` and files under `tmp/`. That is all the retention tool can
remove. **Every other record of every flight is Essential and stays.**

| Class | Flights | Files | Size | What it is |
|---|---|---|---|---|
| **Essential** | all 126 directories | 31,111 | 22.13 GB | every record except raw depth and `tmp/`, plus 310 state files (0.27 GB) |
| **Protected** | 22 | 176 | 28.03 GB | raw depth of failures, safety and integrity events, stop rules and the 4 dry runs |
| **Regression reference** | 16 | 128 | 20.82 GB | raw depth of V2 r12 (5) and of 11 accepted V4 flights |
| **Manual review** | 21 | 168 | 35.39 GB | raw depth of V2 r1–r7 flights that P9's investigations used |
| **Eligible for cleanup** | 38 | 304 | **47.11 GB** | raw depth of the remaining successful flights |

Exact sizes in bytes: Protected 28,028,269,281; Regression 20,818,860,829; Review 35,394,073,135; Eligible
47,110,820,063; together 131,352,023,308.

**Protected (22).** The retention triggers select 18 flights, and the P8 rule adds the 4 dry runs:
* V2: r2 D4, r3 D1, r4 D4, r5 D1 and D2, r6 D1 and D3 (the safety event), r7 D3, r8 all five, r9 D3, r10 D3;
* V4: D2-5 on `2c11ca36` (failure), D5-3 on `ce8c9124` (stop rule), D4-4 on `d84db424` (Gazebo kill).

r11's D2 is protected too. It stopped before any depth was recorded, so it has no raw file to count.

**Regression reference (16), also the replay set for P10:**
* V2 r12, all five: the passing V2 record, whose check V2-4 reads raw depth;
* D1-1, D2-1, D3-1, D4-1 and D5-1: the contract's reference flights. D3-1 also has the creeping obstacle;
* D1-3 (most returns from waiting), D1-4 (longest wait), D2-6 (longest phantom trail), D3-4 (lowest time efficiency),
  D5-3 (smallest moving clearance, most phantom cells), S-2 (smallest static clearance, the only HOLD).

**Eligible (38):**

| Source | Flights | Size |
|---|---|---|
| V2 r9, r10, r11 (valid flights of records that did not pass) | 9 | 15.16 GB |
| V4 on `2c11ca36` (S-3) and `ce8c9124` (8) | 9 | 10.00 GB |
| V4 on `d84db424` | 20 | 21.95 GB |

Outside their own batch records, no test, configuration or study names any of these flights.

**Manual review (21):** r1 (5), r2 (4), r4 (4), r5 (3), r6 (1), r7 (4). The heading, render, RTF, disk-stall and shutdown
studies name them. Reading the study code shows that it does not open raw depth. The retention design requires a
recorded proof of that before anything is removed (C-11). With the proof, these 35.39 GB would become eligible.

### 2.2 Outside the P9 set

| Item | Size | Class and reason |
|---|---|---|
| P8 raw depth, 37 flights | 56.64 GB | **Protected** by P8's own decisions. 35 of them were also V1's inputs. That second protection ended with P9's acceptance; the first did not. |
| `diag/p9-u2`, 8 synthetic files from the disk test | 5.13 GB | **Manual review.** The U2 design says they are not evidence. The retention tool does not cover them. |
| `~/retention-rehearsal` | 0.55 GB | **Manual review.** Copies from earlier rehearsals. |
| Release-check clones in the guest's `/tmp` | 0.09 GB | temporary files of the release session |

### 2.3 One risk found

**P9's run evidence exists in one place only:** the WSL disk image on D:. The repository and its remote hold the records
and reports, but not the runs. If that image is lost, the accepted flights can no longer be re-checked. C: is a separate
physical disk with 169 GB free, and already holds a verified P7 backup. A copy of the Essential class needs about 23 GB,
or about 72 GB with the Protected and Regression classes.

## 3. Cleanup proposal

**Recommendation: one cleanup set of 38 flights, 304 files and 47,110,820,063 bytes. It is not urgent.** P10 as proposed
needs little new storage, so this can wait for a convenient moment.

What has to happen first, each step with its own authorization:
1. **Write `p9_lineage.py`** in `tools/evidence_retention`, with tests, following `p8_lineage.py`. It binds the P9
   manifest, applies the existing triggers and adds the decisions below. No new framework and no new contract.
2. **Build the set file.** Every depth file is hashed and checked frame by frame against its index.
3. **Prove the records do not need the removed files** (C-11), using the existing `record_only_check.py`.
4. **Rehearse on copies,** then `prepare`. This produces the exact authorization phrase.
5. **Execute** only after that phrase is given, then run the after-check: the receipt, the protected files, every
   manifest, and the retained records of sampled flights.

**What the cleanup does and does not give.** It frees 47 GB inside WSL for later runs. It does not shrink the disk image on
D:. Compacting that is a separate host operation, and is not proposed.

**Future recordings.** Recorder V2 stored depth at 0.25–0.27 of today's size in its benchmark, without loss. Using it for
P10 would prevent most of this growth. Converting the retained files is possible in principle and is not proposed.

## 4. Decisions

| ID | Decision | Recommendation |
|---|---|---|
| P9-R1 | The classification of §2.1, including the 16 reference flights | approve |
| P9-R2 | Write `p9_lineage.py` and its tests, and build the set. No deletion. | approve, at low priority |
| P9-R3 | The 21 reviewed flights: run the C-11 proof with the same work | approve the proof; decide on removal from its result |
| P9-R4 | The 5.13 GB of synthetic disk-test files | delete by hand when convenient; they are not evidence |
| P9-R5 | Copy P9's Essential, Protected and Regression evidence to C: (about 72 GB) | do this before any cleanup |
