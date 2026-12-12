# v3-SIM P9-M3: U2, the flight's files in memory, and one time source (study and design)

**Status: DRAFT for the operator's approval (2026-12-12).** Prepared after "選 U2" (V2 design §51, §52). This is a
read-only feasibility study and a design. During the study:
* no program was changed;
* no host or guest setting was changed;
* nothing was flown or launched.

The only executed checks were:
* reads of the guest, the host and past runs;
* a 3-minute read-only clock check;
* two throwaway mount tests (§3).

The design needs the operator's approval. Each step after it needs its own authorization (§11).

**What stays as written:**
* V2-7, P2's `max_sample_gap_sim_s` (0.2 s) and every other threshold;
* the frozen P2 and P3 code, the QGC-pinned namespace owner, and the accepted P4–P8 runners;
* the evidence.

M3 stays stopped. Nothing is pushed, merged, tagged or deleted.

## 1. Summary

* **Feasible without touching frozen code.**
  * Every P9 flight runs in its own private user, mount and PID namespace (`run_p9.sh`).
  * Inside it, an unprivileged process can mount a memory file system over the run directory, at the same absolute
    path. It can then copy the files back into the covered disk directory through a directory handle opened before
    the mount. This was tested in a throwaway namespace.
  * All of it fits in P9's own `p9_runner.py`, which already overrides `prepare_run`.
* **Swap.** WSL has a 4 GB swap partition and `swappiness` 60. tmpfs's `noswap` option is refused inside a user
  namespace (tested). **ramfs** mounts there and its pages are never swapped (tested). The recommendation is ramfs,
  with a size watchdog, and every flight records the guest's swap counters (§4).
* **Evidence.**
  * The copy back to disk, the `fsync`s and the hash check against P3's own artifact list run inside the namespace,
    before it ends.
  * A flight whose evidence is not copied and verified is **failed** (`evidence_lost`). It is never
    infrastructure-invalid, never excluded and never re-flown (B6), and it stops the sequence.
  * FC-5's "fsynced ledger" is checked on the disk copy (§5).
* **Other disk writers in the flight.** The flight also writes `~/.ros/log`, `~/.gz/sim/log`, `~/.gz/rendering`,
  `~/.sdformat` and QGC's telemetry folder. These are mounted in memory too, and copied back after the flight (§2).
* **The clock.** The operator's "Sync now" did not correct Windows (the logged change was 0 ms). Windows is still
  0.49 s behind four NTP servers, and the guest's two time sources still pull it apart. The recommended single
  source is the host, by masking `systemd-timesyncd` in the guest (C1), with a clock check before each sequence and
  each flight (§7).
* **The proof.** A non-acceptance diagnostic run, flown on the same candidate as the next V2 flights, puts heavy
  write pressure on WSL's disk. A disk sentinel and the guest I/O record (U3) run with it. It shows whether the
  controller's callbacks stay unaffected while the disk stalls (§8).

## 2. Where a flight writes (item 1)

Measured on r10's V2-D1 (`20261212T082657Z-…`, 1.95 GB, 314 files) and the home folder's modification times during
r10's flights. Today every target below is on WSL's ext4 disk (`D:\WSL\Ubuntu-24.04\ext4.vhdx`).

**Inside the flight's namespace: the run directory (`runs/<id>`)**

| Writer | Files | Size per flight | Written during flight |
|---|---|---|---|
| P3 depth recorder (sensor adapter) | `sensors/depth.bin`, `depth-index.jsonl`, `observations.jsonl`, `health.jsonl` | 1.70 GB | yes; blocked in every stall (§25) |
| P2/P9 controller | `rosbag/rosbag_0.db3` (sqlite3, written in `clock_callback`) | 16 MB | yes; **the stall site of all 6 aborts** |
| P2/P9 controller | `ros-events.jsonl`, `p9/decision-ledger.jsonl` (fsynced at the end) | 33 MB | yes |
| P2/P9 controller | `timing-trace.jsonl` | 68 MB | no; persisted after control stops |
| PX4 (logger and MC trace) | `rootfs/log/*/*.ulg`, `mc-trace.bin` | 62 + 24 MB | yes |
| Source probe, truth observer, lidar recorder | `source/*.jsonl`, `p9/truth_poses.jsonl`, `p9/lidar-scans.jsonl`, `lidar-stream/` | tens of MB | yes; blocked in every stall |
| MAVLink capture | `mavlink/packets.jsonl` | 26 MB | yes |
| P4 decisions | `p4/decisions.jsonl` | small | yes; blocked in every stall |
| P3 resource sampler | `resources.jsonl` | small | yes, each second |
| Every process's stdout and stderr | `px4-console.log`, `ros-controller.log`, `dds-agent.log`, … | small | yes, through file descriptors the runner opened |
| QGC | `qgc-config/`, `qgc-data/`, `qgc-cache/` | small | yes |
| Gazebo (through PX4) | world and models in the run | small | at start |
| `TMPDIR` | `tmp/` | small | possible |

**Inside the namespace, but outside the run (the home folder, `HOME` is not redirected)**

| Writer | Path | Size per flight |
|---|---|---|
| Every ROS 2 node (rcl file logging) | `~/.ros/log/<node>_<pid>_<time>.log` | a few kB each |
| Gazebo server | `~/.gz/sim/log/<time>/server_console.log` | about 23 kB; copied into the run after the flight |
| Gazebo rendering | `~/.gz/rendering/ogre2.log` | about 33 kB; copied into the run at finalize |
| SDFormat | `~/.sdformat/sdformat.log` | small |
| QGC telemetry | `~/Documents/QGroundControl Daily/Telemetry/*.tlog` | about 4.2 MB, written through the flight (845 MB so far) |

No file under `/var/log` or `/tmp` was written during r10's flights.

**Outside the namespace (not on the control path)**
* The sequencer:
  * its result and ledger, between flights;
  * its log;
  * T1's GPU record in `state/`, every 100 ms.
* Guest services: journald, snapd, and `systemd-timesyncd`'s clock file.

**After U2, still written to disk during a flight:** only the writers outside the namespace listed above.
* The GPU record and the new I/O record (U3) are written to `/dev/shm` and copied to `state/` after the runtime
  returns, so a stall cannot block or thin them (§8).
* The diagnostic run checks that nothing from the namespace reached the disk: a listing of files changed under
  `$HOME`, `/tmp` and `/var/tmp` during the flight.
* The flight still reads from disk: binaries, libraries, models, and Python modules imported late. After start-up
  these come from the page cache, with 11 GB or more available. A cache miss during a stall would still block.

## 3. The mechanism, and what it leaves untouched

**Where:** `p9_runner.py`, a P9 file:
* `prepare_run`, which P9 already overrides;
* the end of `execute`, after P3's `finalize`.

**Order inside the namespace:**
1. Create `runs/<id>` on disk, as today, under the same name.
2. Open a directory handle (`O_RDONLY|O_DIRECTORY`) to it.
3. Mount ramfs over it (§4). The run's absolute path is unchanged, so every path in every record stays as it is.
4. Mount ramfs over each home-folder target of §2, each with its own handle to the covered disk folder.
5. The flight runs exactly as today: P3's start-up, the stack, the controller, shutdown and `finalize`.
   * `finalize` hashes every file into `summary.artifacts` and writes `summary.json`, now from memory.
6. Copy back and verify (§5). This happens before `execute` returns, because the namespace and its memory file
   systems end when the owner process exits.

**Tested now, in a throwaway user and mount namespace under `/dev/shm`** (removed afterwards):
* An unprivileged process mounted tmpfs over a directory that held a file. The file was hidden.
* A file written in memory was copied into the covered directory through the handle opened before the mount, and
  fsynced. The hashes were equal.
* After the namespace ended, the memory file system was gone and the copy remained.
* tmpfs with `noswap`: **refused** (EINVAL) in the user namespace.
* ramfs: mounted, written, and `statvfs` reports 0 blocks (ramfs has no size limit).

**Untouched:**
* The P2 package, including the rosbag writer, its `clock_callback` and the 0.2 s limit.
* P3's runner (`simulation/px4_gazebo/scripts/p3_runner.py`).
  * Its environment, `TMPDIR`, stdout files, `finalize` and artifact list all run unchanged; they only see memory
    instead of disk.
  * Its disk-reserve checks and the resource sampler's `disk_free_bytes` read `~/uav_autonomy`, the disk, as before.
    The run's bytes no longer count against it during the flight.
* `owner/p9_namespace_owner.py`, whose SHA-256 the unattended QGC build pins.
* The accepted P4–P8 runners, imported unchanged.

**Compatibility to confirm in the diagnostic run.** ramfs supports regular writes, `fsync` (a no-op), `mmap` and
locks. It does not support `fallocate`, `O_DIRECT` or extended attributes.
* SQLite (the rosbag), PX4's logger, Python writers and QGC are not known to need these by default, but no flight has
  run on ramfs yet.
* If a writer fails there, tmpfs is the fallback, with the swap condition of §4.

## 4. Memory and swap (item 2)

**Current settings:**
* There is no `.wslconfig`, so WSL's defaults apply: 15.85 GB of memory and a 4 GB swap partition (`/dev/sdc`, a
  separate virtual disk).
* `swappiness` 60, `min_free_kbytes` 45 MB, `overcommit_memory` 0.
* At rest with no SITL: 15.0 GB available, swap unused.

**Headroom:**
* The lowest available memory during r9's and r10's flights was 13.4–13.8 GB (sampled each second by P3).
* A run holds 1.94–2.00 GB (0.73–0.92 GB for an aborted V2-D3). The home-folder targets add about 5 MB.
* In memory, the lowest available would be about 11.4 GB.

**The choice:**

| | ramfs (recommended) | tmpfs |
|---|---|---|
| Can it go to swap? | no: its pages are never reclaimed | yes, under memory pressure (`noswap` is refused in the namespace) |
| Size limit | none, so a watchdog is needed | `size=` (writers get ENOSPC) |
| Mount in the user namespace | tested | tested |
| Features | no `fallocate`, `O_DIRECT` or xattrs | all |

**The watchdog (ramfs).**
* A thread in `p9_runner.py` sums the run's bytes and the home-folder targets every second.
* Above **4 GB** (twice the largest run), it ends the flight through the runner's normal failure path: the status
  is failed, then shutdown, `finalize` and the copy back.
* 4 GB is a memory guard for the host, not an acceptance threshold. At the cap, about 9.4 GB would still be
  available.

**The record that proves no paging.** The I/O record (U3, §8) samples the guest every 50 ms, outside the namespace,
into `/dev/shm`. Each sample holds:
* `/proc/vmstat`: `pswpin`, `pswpout`, `pgmajfault`, `nr_dirty`, `nr_writeback`, `pgscan_*`, `allocstall_*`;
* `/proc/meminfo`: `MemAvailable`, `Shmem`, `Unevictable`, `SwapFree`;
* `/proc/pressure/{cpu,memory,io}`;
* `/proc/diskstats` for every `sd*`.

The flight's record states `pswpin` and `pswpout` over the runtime call.
* A delta of 0 proves that no page of any guest process, the flight's or another, moved to or from swap during the
  flight.
* A nonzero delta is reported; it changes no criterion.
* Swap can also be removed altogether with `swap=0` in `.wslconfig`. That is a host setting and the operator's
  choice. It is not needed with ramfs.

## 5. The evidence: copy, binding and loss (item 3)

**Copy back, inside the namespace, after `finalize`:**
1. Walk the memory run directory. Create each subfolder in the covered disk folder through the handle.
2. Copy each file, then `fsync` the file. After all files, `fsync` each folder.
3. Hash each disk copy and compare it with:
   * `summary.artifacts` (P3's list, computed in memory);
   * the in-memory hash of `summary.json`, which is not in its own list.

   The files and their hashes must match exactly, with no extra and no missing file.
4. Copy the home-folder targets back to their own disk folders the same way. These are not evidence today and stay
   outside the run; they are recorded in the receipt.
5. Write the receipt `runs/<id>.u2-copy.json` beside the run, not inside it, so P3's artifact list stays complete. It
   holds:
   * the mount type and options, and the watchdog's peak;
   * each file's bytes and its memory and disk hashes;
   * the `fsync` results;
   * timings;
   * any error.
6. Only then does `execute` return.

The sequencer binds the receipt's SHA-256 in the flight's record, as it does for the summary.

**What `fsync` means:**
* `fsync` on ramfs does nothing. The controller's "fsynced" decision ledger (S9, FC-5) is durable only after step 2.
* **FC-5 is therefore checked on the disk copy.** The sequencer's ledger check also requires:
  * a verified receipt;
  * the ledger file among the copied files, fsynced on disk;
  * the ledger's disk hash equal to the one the controller closed.

  This adds a condition and relaxes none.

**Loss (the operator's rule, item 3).** The flight is **failed**, with stop reason `evidence_lost`, if any of these
holds:
* the receipt is missing or unreadable;
* any file is missing, extra or has a different hash;
* any `fsync` failed;
* the runtime ended without a receipt (killed, crashed, or the host failed while the files were in memory).

Then:
* It is never `infrastructure_invalid`, so B6 never replaces it, and it is never excluded.
* The sequence stops, as an unclassified flight does today, and the record is not passed.
* If the decision ledger is among the lost files, FC-5 applies: safety-unverified, and the batch stops.
* There is no retry of the copy, beyond one pass over the files.

**The exposure.** Today the files reach the disk during the flight. With U2 they exist only in memory until the copy
back. If the guest or the host fails during a flight (about 4 minutes) or the copy (estimated 10–30 s for 2 GB, to be
measured), that flight's evidence is lost, and the rule above makes the flight failed.

## 6. Stall exposure that remains

* **Page-cache misses.** A control-path process that reads an uncached file during a stall still blocks. The
  diagnostic run lists late reads through `pgmajfault` and the stall record.
* **The sequencer's own writes.** These wait out a stall, but the flight does not depend on them.
* **The cause of the stall.** It stays unknown: below the page cache, in the virtual disk or ext4's journal (§25).
  U2 removes the flight's dependence on it, not the stall.

## 7. The clock (item 5)

**The check after the operator's "Sync now" (09:09:33Z):**
* **Windows:**
  * Windows logged a time change of **0 ms** (Kernel-General event 1).
  * The Windows Time service is stopped, with start type Manual, and its configured source is
    `time.windows.com,0x9`.
  * `w32tm /stripchart` (09:12Z) puts Windows **0.49 s behind** each of `time.windows.com`, `time.google.com`,
    `ntp.ubuntu.com` and `pool.ntp.org` (+0.438 to +0.496 s).
  * The gap grew from 0.44 s at 08:14Z, so Windows loses about 50 ms an hour.
* **The guest's 3 minutes** (fresh VM, 09:13:08–09:16:10Z):
  * At boot `tick` was 10000. `systemd-timesyncd`'s first sync found +492 ms and stepped the clock.
  * After 184 s, `tick` was **9861** (frequency +14.6 ppm).
  * There were **4 steps of +0.50 to +0.59 s**, 33 s apart, and the wall clock gained 2.15 s on the monotonic clock.
  * Over 15 s the monotonic clock ran 1.7 % slower than the raw TSC clock.
* **Result: the steps did not stop, and `tick` did not return to 10000.**

**The mechanism (probable; it fits every observation).**
* The WSL kernel's Hyper-V time sync (`hv_utils.timesync_implicit=1`) holds the guest to the host's clock, and
  `systemd-timesyncd` holds it to NTP.
* While the host is more than about 0.4 s off NTP, `timesyncd` steps the clock (below 0.4 s it slews).
* The guest is then slowed back towards the host, by a reduced `tick`.
* Each step is about the size of the host's offset. The slowdown grew with it: `tick` 9854 at 08:10Z, 9775 after
  the r10 flights.
* Ubuntu enables `timesyncd` on WSL on purpose: its drop-in `systemd-timesyncd.service.d/wsl.conf` says it is there
  to resync the clock after the host resumes from suspend.

**Options for one time source:**

| Option | What | Assessment |
|---|---|---|
| **C1 (recommended)** | **The host is the only source:** mask `systemd-timesyncd` in the guest (`sudo systemctl mask --now systemd-timesyncd`; restore with `unmask` and `start`). | One source, no steps. The guest's clocks run at the host's rate, and the wall clock follows the host's, 0.49 s behind UTC and drifting about 50 ms an hour. No evidence uses absolute UTC: durations use the monotonic clock and the simulation's clock. Resync after host suspend relies on Hyper-V's time sync; the recheck must confirm it. Needs the operator's root command in the guest. |
| C2 | **NTP everywhere:** keep `timesyncd`, and make Windows keep time (the Windows Time service automatic, polling an NTP source; `w32tm` configuration). | Removes the trigger: with the host within milliseconds of NTP, `timesyncd` slews instead of stepping. But the guest still has two sources, and any lapse in Windows' sync brings the steps back. "Sync now" alone did not work. Host settings, the operator's. |
| C3 | C1 and C2 together. | Single source in the guest, accurate host time. The most work; C2 adds nothing the evidence needs. |

**The clock check (host preparation, like R3's GPU check; not an acceptance threshold):**
* when: before the authorization is consumed, and before each flight, in every P9 sequence (V2, the V3 dry run, V4
  blocks);
* `systemd-timesyncd` not active (C1);
* `tick` within 10000 ± 10 (± 0.1 %);
* over the check's 10 s of samples, no step between the wall and the monotonic clock larger than 5 ms.

The proposed values are for the operator's approval. A failure:
* before the authorization is consumed: writes the not-flown record and consumes nothing;
* before a flight: starts no runtime, and stops the sequence (as §40).

**Per flight:** the I/O record (§4) also samples `tick` and the wall-minus-monotonic offset, so a step during a
flight is visible. T1's GPU record already shows the steps.

## 8. The diagnostic run (item 4; non-acceptance, its own authorization)

**Purpose:** to show, under deliberate disk pressure, that a disk stall leaves the controller's callbacks and PX4's
samples unaffected when the flight's files are in memory.

**Candidate and scope:**
* The candidate is the next V2 candidate, with U2, the clock check and the I/O record, so the diagnostic and the V2
  flights bind the same code.
* A new scope `p9-u2-diag`: development only, no credit, its own authorization phrase and its own result file. It
  never counts toward V2, V3 or V4.
* World **V2-D3**, which has 3 of the 6 aborts.

**Flights:**
* **DG-1:** U2 on, with pressure.
* **DG-2 (optional, positive control):** U2 off for this flight only (the run on disk, as today), with the same
  pressure. It shows that the pressure reproduces the failure. If the controller aborts, P2 lands the vehicle, as in
  r9 and r10.
* Each flight runs once, with no retry.

**The pressure, outside the namespace, started by the sequencer around the runtime call:**
* a bulk writer: a preallocated 2 GB ring file in `~/uav_autonomy/diag/`, overwritten in 64 MB chunks, each followed
  by `fsync`, in cycles of 10 s on and 10 s off;
* six appenders, 250 lines a second each, as §25's probe;
* nothing is deleted afterwards: the ring file is reused;
* §25's probe reproduced a 0.2 s stall of all writers in a 5-second trial at a lower load.

**The sentinel:** a 4 kB append and `fdatasync` every 20 ms to a disk file. Each latency is recorded in `/dev/shm`. A
latency of 0.2 s or more marks a disk stall.

**The I/O record (U3):** the 50 ms sampler of §4, outside the namespace, into `/dev/shm`. It runs in the diagnostic
flights and in every V2 flight, as a diagnostic that changes no criterion.

**Reading rules (stated before the run, for approval; diagnostic only):**
* **Conclusive, U2 works:** DG-1 has at least one sentinel stall of 0.2 s or more, and during every such stall:
  * the controller's `clock_callback` spans stay under 0.05 s (`SPAN_FLOOR_S`, the stall study's floor);
  * no PX4 sample gap at the controller exceeds P2's 0.2 s;
  * the flight has no `observation_gap`.
* **Inconclusive:** no sentinel stall in DG-1. This is reported, and the operator decides.
* **U2 fails:** a controller span of 0.05 s or more overlaps a sentinel stall. The trace shows where it blocked.
* **Also recorded:**
  * the copy back and its receipt;
  * the swap counters;
  * the watchdog's peak;
  * the clock check;
  * RTF;
  * the files changed outside the namespace during the flight.

**Safety:** the same simulated flight, envelope and rules. The pressure runs only in this scope.

## 9. The host baseline and H11 (timing)

**Before the next V2 attempt,** the host baseline is extended. H11 carries V2's configuration into V4, so the same
baseline applies to the V3 dry run and both V4 blocks:
* R3: the GPU lock, checked (§40);
* U2: the run and the home-folder targets in ramfs, with the copy back and the receipt;
* the clock source chosen (C1 recommended) and its check;
* the I/O record in every flight.

The V2 record's `host_baseline` text and the contract's §13 record it. A later change to the baseline needs a new V2
record.

## 10. Code changes, P9 files only (the step after approval)

| File | Change |
|---|---|
| `scripts/p9_runner.py` | The memory run (§3), the home-folder mounts, the watchdog, the copy back, the receipt. |
| `scripts/p9_host_io.py` (new) | The I/O sampler (U3), the clock check, the diagnostic pressure and sentinel, all outside the namespace. |
| `scripts/run_p9_block.py` | The clock check before the authorization is consumed and before each flight, in every scope. The I/O record around each runtime call, its file beside the result. The receipt's binding, `evidence_lost` and FC-5's disk-copy check. The `p9-u2-diag` scope. |
| `scripts/p9_manifest.py` | The diagnostic scope, its authorization and result paths; `OFFLINE_RECORDS` V2 → r11. |
| `v1/p9_v2_record.py` | Revision r11; `host_baseline` with U2 and the clock; each flight's receipt, I/O record and swap delta as diagnostics. |
| Tests | Mount and copy logic with injected mounts. Receipt mismatches give `evidence_lost`, never a replacement. FC-5 on the disk copy. The watchdog. The clock check's limits. No new process in the runtime's namespace from the sequencer. Frozen P2 and P3 files and the pinned owner unchanged (hashes). |

Unchanged: the evaluator, V2-0..V2-7 and every threshold.

## 11. Steps after approval (each separately authorized)

1. **The code step** (offline), as §10, with the full suite.
2. **The clock change** (the operator, in the guest, C1), then a 3-minute read-only recheck. It must show no step,
   `tick` near 10000, and resync after a host sleep, if the operator tests one.
3. **The V2 candidate** with U2 (development only).
4. **Host preparation and the quiet-host check,** now with the clock check.
5. **The diagnostic run** (DG-1, and DG-2 if chosen), reported against §8's rules.
6. **The V2 flights** as record r11, only if the operator decides after step 5.

## 12. Decisions for the operator

| # | Decision | Recommended |
|---|---|---|
| U2-a | ramfs or tmpfs for the run | ramfs, with the 4 GB watchdog |
| U2-b | The home-folder targets in memory too | yes |
| U2-c | `evidence_lost` as in §5 | as the operator stated |
| U2-d | The clock source: C1, C2 or C3 | C1 |
| U2-e | The clock check's values (§7) | as proposed |
| U2-f | DG-2, the positive control | yes: it shows the pressure is enough |
| U2-g | The diagnostic reading rules (§8) | as proposed |
