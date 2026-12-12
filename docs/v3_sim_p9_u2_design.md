# v3-SIM P9-M3: U2, the flight's files in memory, and one time source (study and design)

**Status: APPROVED, revision 2 (2026-12-12, "Approve as recommended": U2-a..U2-k as recommended, amendment A-U2
included; V2 design §54).** The code step (§13 step 1) is written offline (§12, as built). Each later step needs its
own authorization.

**Before the approval:**
* Revision 1 (b3ca3e4) was the read-only study and the first design, prepared after "選 U2" (V2 design §51, §52).
* Revision 2 follows the operator's replies to its decisions (V2 design §53).
  * **U2-a was left open:** ramfs reports 0 free space. The free-space readers were checked (§4), and **ramfs fails**:
    PX4's logger would write no ULog. This revision uses **tmpfs with a size cap** (§5).
  * **U2-b agreed:** the log folders go to memory. What they hold was checked (§2): logs only, no cache.
  * **U2-c agreed,** with the copy's order and its own time limit (§6).
  * **U2-d agreed (C1),** with a host-sleep condition (§9).
  * **U2-e and U2-f agreed.**
  * **U2-g:** the reading rules are rewritten as the operator stated (§10).
  * **The change to FC-5's meaning** is written into the contract as a proposed amendment for approval (§7).

**During the study and this revision:**
* no program was changed;
* no host or guest setting was changed;
* nothing was flown or launched.

**The only executed checks were:**
* reads of the guest, the host, past runs and the frozen sources (PX4 v1.17.0, QGC, P3, P9);
* a 3-minute read-only clock check;
* three throwaway mount tests in private namespaces under `/dev/shm`, all removed;
* one read of the Windows event log from the guest.

The design needed the operator's approval, now given. Each step after it needs its own authorization (§13).

**What stays as written:**
* V2-7, P2's `max_sample_gap_sim_s` (0.2 s) and every other threshold;
* the frozen P2 and P3 code, the QGC-pinned namespace owner, and the accepted P4–P8 runners;
* the evidence.

M3 stays stopped. Nothing is pushed, merged, tagged or deleted.

## 1. Summary

* **Feasible without touching frozen code.**
  * Every P9 flight runs in its own private user, mount and PID namespace (`run_p9.sh`). The namespace owner runs
    the runner as PID 1.
  * Inside it, the runner can mount a memory file system over the run directory, at the same absolute path. It can
    then copy the files back into the covered disk directory through a directory handle opened before the mount.
    Tested in a throwaway namespace.
  * All of it fits in P9's own `p9_runner.py`, which already overrides `prepare_run`.
* **The file system: tmpfs with a cap, not ramfs.**
  * ramfs reports 0 blocks and 0 free. PX4's logger then refuses to start ("Not logging; SD almost full: 0 MiB"), so
    no flight would have a ULog. PX4's SD-card check would also report a missing card.
  * tmpfs with `size=4G` reports 4 GiB, and every reader behaves as on disk (§4).
  * tmpfs pages can go to swap. Every flight records the guest's swap counters, and `swap=0` is assessed (§5).
* **Evidence.**
  * The copy back to disk runs after P3's `finalize` and after every other process of the flight has ended, under its
    own 300 s limit.
  * The copy is checked against P3's artifact list, re-read from the disk.
  * A flight whose evidence is not copied and verified in time is **failed** (`evidence_lost`). It is never
    infrastructure-invalid, never replaced, never excluded, and the sequence stops.
  * The copy never changes P3's cleanup judgment or the runtime's exit code (§6).
* **Contract.** The decision ledger's "fsynced" (S9, FC-5) would mean the verified disk copy after the flight, not the
  controller's fsync during it. This is written into the contract as proposed amendment **A-U2**, for approval (§7).
* **The clock.** C1: the host is the guest's only time source.
  * Before each sequence and each flight, the check confirms the clock (as approved).
  * It also confirms that the host has not slept, woken, hibernated or restarted since host preparation. Any of these
    sends the operator back to host preparation (§9).
* **The proof.** The diagnostic has three runs:
  * **DG-0:** a 5-minute pressure-only calibration, with no simulator;
  * **DG-1:** a V2-D3 flight with U2, under disk pressure;
  * **DG-2:** a V2-D3 flight without U2, as a control, under the same pressure.

  A sentinel writer on the same file system marks the disk stalls. The reading rules are fixed before the run, and
  the write volume and the file locations are stated (§10).

## 2. Where a flight writes (item 1, and U2-b)

Measured on r10's V2-D1 (`20261212T082657Z-…`, 1.95 GB, 314 files) and the home folder's modification times during
r10's flights. Today every target below is on WSL's ext4 disk (`D:\WSL\Ubuntu-24.04\ext4.vhdx`).

**Inside the flight's namespace: the run directory (`runs/<id>`)**

| Writer | Files | Size per flight | Written during flight |
|---|---|---|---|
| P3 depth recorder (sensor adapter) | `sensors/depth.bin`, `depth-index.jsonl`, `observations.jsonl`, `health.jsonl` | 1.70 GB | yes; blocked in every stall (§25) |
| P2/P9 controller | `rosbag/rosbag_0.db3` (sqlite3, written in `clock_callback`) | 16 MB | yes; **the stall site of all 6 aborts** |
| P2/P9 controller | `ros-events.jsonl`, `p9/decision-ledger.jsonl` (fsynced at the end) | 33 MB | yes |
| P2/P9 controller | `timing-trace.jsonl` | 68 MB | no; persisted after control stops |
| PX4 (logger and MC trace) | `rootfs/log/*/*.ulg`, `mc-trace.bin`, `rootfs/dataman`, parameters | 62 + 24 MB | yes |
| Source probe, truth observer, lidar recorder | `source/*.jsonl`, `p9/truth_poses.jsonl`, `p9/lidar-scans.jsonl`, `lidar-stream/` | tens of MB | yes; blocked in every stall |
| MAVLink capture | `mavlink/packets.jsonl` | 26 MB | yes |
| P4 decisions | `p4/decisions.jsonl` | small | yes; blocked in every stall |
| P3 resource sampler | `resources.jsonl` | small | yes, each second |
| Every process's stdout and stderr | `px4-console.log`, `ros-controller.log`, `dds-agent.log`, … | small | yes, through file descriptors the runner opened |
| QGC | `tmp/` (its telemetry log while connected, and the vehicle's component metadata), `qgc-config/`, `qgc-cache/` | about 4.2 MB + small | yes (`TMPDIR` is `run/tmp`) |
| Gazebo (through PX4) | world and models in the run | small | at start |

**Inside the namespace, but outside the run (`HOME` is not redirected)**

| Writer | Path | What it is | Size per flight | When |
|---|---|---|---|---|
| Every ROS 2 node (rcl file logging) | `~/.ros/log/<node>_<pid>_<time>.log` | logs, a new file per process | a few kB each | through the flight |
| Gazebo server | `~/.gz/sim/log/<time>/server_console.log` | log, a new folder per start; copied into the run after the flight | about 23 kB | through the flight |
| Gazebo rendering (Ogre) | `~/.gz/rendering/ogre2.log` | **log only**, rewritten at each start; copied into the run at finalize | about 33 kB | start and end |
| SDFormat | `~/.sdformat/sdformat.log` | **log only**, rewritten at each start | about 4.7 kB | start |
| QGC | `~/Documents/QGroundControl Daily/Telemetry/<time>.tlog` | QGC's copy of its telemetry log from `run/tmp` | about 4.2 MB | at disconnect, during shutdown |

* For the five r10 tlogs, creation and last change are less than 5 ms apart, at each flight's end. So QGC writes its
  telemetry log into `run/tmp` during the flight, and copies it to `Documents` only at disconnect.
* No file under `/var/log` or `/tmp` was written during r10's flights.

**Caches (U2-b).**
* `~/.gz/rendering` and `~/.sdformat` hold one log file each and nothing else, so there is no cache to carry into
  memory.
* The caches the flight uses are elsewhere, and **they stay on disk, not mounted**, so they are never cold:
  * `~/.cache/mesa_shader_cache` (2.9 MB, 113 files): Gazebo's shaders. Not written during r10's flights: every
    shader was found in the cache, so it was only read.
  * `~/.cache/Gazebo`: the GUI's QML cache, unused by the headless server.
  * QGC's caches are already inside the run (`qgc-cache`, `XDG_CACHE_HOME`). They start empty at every flight today,
    and U2 does not change that.
* The rule is general all the same: a memory mount over a folder that holds a cache is first filled with that
  folder's current content (tested in the throwaway namespace: the copy was equal). Under this design, no mounted
  folder needs it.

**Mounted in memory (U2-b):**
* the run;
* `~/.ros/log`, `~/.gz/sim/log`, `~/.gz/rendering`, `~/.sdformat`;
* `~/Documents/QGroundControl Daily/Telemetry`.

Each mount starts empty. After the flight, new and changed files are copied back into the disk folder (§6).

**Still written to disk during a flight:** only writers outside the namespace.
* The sequencer:
  * its result and ledger, between flights;
  * its log.
* T1's GPU record and the new I/O record go to `/dev/shm` during the flight, and are copied to `state/` after the
  runtime returns.
* Guest services: journald, snapd, and `systemd-timesyncd`'s clock file (masked under C1).

**Still read from disk:**
* binaries, libraries, models, Python modules imported late, and the shader cache;
* after start-up these come from the page cache, with 11 GB or more available;
* a cache miss during a stall would still block. The diagnostic records major page faults.

## 3. The mechanism, and what it leaves untouched

**Where:** `p9_runner.py`, a P9 file:
* `prepare_run`, which P9 already overrides;
* the end of `execute`, after P3's `finalize`.

**Order inside the namespace:**
1. Create `runs/<id>` on disk, as today, under the same name. P9's preconditions, the 20 GiB reserve check
   included, run before this, on `~/uav_autonomy`, which is not under any mount (§4).
2. Open a directory handle (`O_RDONLY|O_DIRECTORY`) to it.
3. Mount tmpfs over it (`size=4G`, §5). The run's absolute path is unchanged, so every path in every record stays as
   it is.
4. Mount tmpfs over each home-folder target of §2 (`size=256M` each), each with its own handle to the covered disk
   folder.
5. The flight runs exactly as today: P3's start-up, the stack, the controller, shutdown and `finalize`.
   * `finalize` hashes every file into `summary.artifacts` and writes `summary.json`, now from memory.
6. Copy back and verify (§6). This happens before `execute` returns, because the namespace and its memory file
   systems end when PID 1 (the runner) exits.

**Mount propagation:** `unshare --mount` makes the namespace's mounts private, so nothing outside the flight sees them.

**Tested in throwaway user and mount namespaces under `/dev/shm`** (all removed):
* An unprivileged process mounted tmpfs, and ramfs, over a directory that held a file. The file was hidden.
* A file written in memory was copied into the covered directory through the handle opened before the mount, and
  fsynced. The hashes were equal.
* After the namespace ended, the memory file system was gone and the copy remained.
* tmpfs with `noswap` was refused (EINVAL) in the user namespace.
* `statfs` on ramfs and on tmpfs `size=4G`: see §4.

**Untouched:**
* The P2 package, including the rosbag writer, its `clock_callback` and the 0.2 s limit.
* P3's runner (`simulation/px4_gazebo/scripts/p3_runner.py`). Its environment, `TMPDIR`, stdout files, `finalize` and
  artifact list all run unchanged; they only see memory instead of disk.
* `owner/p9_namespace_owner.py`, whose SHA-256 the unattended QGC build pins.
* The accepted P4–P8 runners, imported unchanged.

## 4. Every free-space reader, on ramfs and on tmpfs (U2-a)

**How this was searched:**
* the frozen PX4 v1.17.0 source (`upstream/PX4-Autopilot`, `d6f12ad`, clean): `src/`, `platforms/posix`,
  `platforms/common`;
* QGC's source (`qgc_closure_v1/source`, `4568b58`);
* every Python file of P3–P9 and the tools;
* the dynamic imports of the flight's binaries and libraries:
  * PX4's `px4` (`build/px4_sitl_default_linux`);
  * QGC and its bundle;
  * the Gazebo, SDFormat and Ogre libraries and plugins;
  * the ROS 2 Jazzy libraries and executables, including rosbag2, SQLite and the Gazebo libraries vendored under
    `/opt/ros/jazzy/opt` (two overlapping sweeps of 371 and 780 ELF files);
  * the ROS Python packages on the path.

  Among the binaries, only PX4's `px4` imports `statfs`, and only QGC's binary imports `QStorageInfo`.

**The search looked for** `statfs`, `statvfs`, `f_bavail`, `std::filesystem::space`, Qt's `QStorageInfo` and Python's
`disk_usage`.

**Measured in the throwaway namespace:**

| | f_bsize | f_blocks | f_bavail |
|---|---|---|---|
| ramfs | 4096 | 0 | 0 |
| tmpfs `size=4G` | 4096 | 1,048,576 (4 GiB) | 1,048,576 |

**The readers:**

| Reader | Path it reads | What it does | ramfs | tmpfs `size=4G` |
|---|---|---|---|---|
| **PX4 logger**, `util::check_free_space` (`src/modules/logger/util.cpp:122`), called once when a log starts (`logger.cpp:590`) | `./log` in PX4's working directory, `run/rootfs` (`CONFIG_BOARD_ROOT_PATH "."`) | Below 50 MiB free it writes no log: "[logger] Not logging; SD almost full". Below `min(300 MiB, 10 % of total)` it deletes the oldest log folders (`SDLOG_DIRS_MAX` 7). | **fails: 0 < 50 MiB, so no ULog in any flight** (the deletion loop finds nothing to delete in a new run) | 4 GiB free at start: logs; no deletion (min_free 300 MiB) |
| **PX4 commander**, SD-card check (`sdcardCheck.cpp:53`), `COM_ARM_SDCARD` 1, the default (P3 and P9 do not set it) | `PX4_STORAGEDIR` = `.` (`run/rootfs`) | The card counts as present if `f_blocks > 0`. If absent, a warning "Preflight Fail: Missing FMU SD Card". At 1 it does not block arming. | **fails: reported missing, a warning in the vehicle's health reports** | present, as today |
| **PX4 MAVLink** `STORAGE_INFORMATION` stream (`STORAGE_INFORMATION.hpp:85`) | `.` | Reports storage only when asked. In r10's V2-D1, 0 of 82,995 captured packets carry it. | would say "no storage" | would say 4 GiB |
| **QGC**, `QGCFileHelper::availableDiskSpace` and `hasSufficientDiskSpace` (Qt `QStorageInfo`) | the output folder | Used only when extracting archives (`QGClibarchive`) and for geotagging, neither in a flight. The vehicle's `.xz` metadata goes through `QGCCompression::decompressFile`, which reads no free space. `optimalBufferSize` reads the block size only. | not reached in a flight (it would refuse an archive) | not reached |
| **P3/P9 reserve check** "Disk reserve below the required 20 GiB" (`p9_runner.py:357`; P3's `p3_runner.py:352` is the same) | `self.root` = `~/uav_autonomy` (`GWM_SIM_ROOT`), before `prepare_run` | Refuses to start below 20 GiB. | not under the mount: ext4, unchanged | unchanged |
| **P3 resource sampler** `disk_free_bytes` (`p3_runner.py:238`), each second | `~/uav_autonomy` | Recorded only; no check reads it. | ext4 | ext4; no longer falls as the run grows, because the run is in memory |
| **P3 `finalize`** `disk_free_after_bytes` (`p3_runner.py:838`) | `~/uav_autonomy` | Recorded only. | ext4 | ext4, measured before the copy back |
| **Sequencer** P7 host check, disk floor for the planned flights (`p7_host.disk_check`, via `p7e_host.check`) | `~/uav_autonomy` | Refuses the sequence below the floor. | unchanged | unchanged |
| Gazebo, SDFormat, Ogre, ROS 2 (rcl, rosbag2), SQLite, DDS, ROS Python packages | none | No free-space call imported or made. | — | — |

**Result:** ramfs is not usable. tmpfs with `size=4G` gives every reader the answer it gets on disk today: logging
starts, the card is present, and the reserve checks read the disk.

## 5. Memory, the cap and swap (item 2, U2-a)

**Current settings:**
* There is no `.wslconfig`, so WSL's defaults apply: 15.85 GB of memory and a 4 GB swap disk (`/dev/sdc`).
  * The swap disk is the virtual disk `swap.vhdx` in `%LOCALAPPDATA%\Temp\<guid>\`, on **C:**, currently 36 MB
    allocated.
* `swappiness` 60, `min_free_kbytes` 45 MB, `overcommit_memory` 0.
* The host has 31.7 GB of memory. Its page file is on C:, 3.2 GB in use, with a peak of 11.2 GB.

**Headroom:**
* The lowest available memory during r9's and r10's flights was 13.4–13.8 GB (sampled each second by P3).
* A run holds 1.94–2.00 GB (0.73–0.92 GB for an aborted V2-D3). The home-folder targets add about 5 MB.
* In memory, the lowest available would be about 11.4 GB.

**The caps (tmpfs `size=`):**
* The run: **4 GiB**, twice the largest run.
  * A writer past the cap gets "no space" (ENOSPC), which fails the flight visibly.
  * At the cap, about 9.4 GB would still be available.
  * The cap is a guard for the host, not an acceptance threshold.
* Each home-folder mount: **256 MiB**.
* tmpfs reserves nothing. It uses memory only for what is written.
* The receipt records each mount's peak use.

**Proving no paging (kept from revision 1).** The I/O record samples the guest every 50 ms, outside the namespace,
into `/dev/shm`:
* `/proc/vmstat`: `pswpin`, `pswpout`, `pgmajfault`, `nr_dirty`, `nr_writeback`, `pgscan_*`, `allocstall_*`;
* `/proc/meminfo`: `MemAvailable`, `Shmem`, `SwapFree`;
* `/proc/pressure/{cpu,memory,io}`;
* `/proc/diskstats` for every `sd*`.

The flight's record states `pswpin` and `pswpout` over the runtime call.
* A delta of 0 proves that no page of any guest process, tmpfs included, moved to or from swap during the flight.
* A nonzero delta is reported; it changes no criterion.

**Host-side paging** is a separate layer, outside the guest:
* The guest's memory is host memory. Windows can page it under host memory pressure.
* The quiet-host check already samples `\Memory\Pages Input/sec` and `\Memory\Available MBytes`.

**`swap=0` in `.wslconfig`: an assessment (U2-i)**

| For | Against |
|---|---|
| tmpfs and every process's memory could never be paged out in the guest. "No guest paging" would hold by construction, not only by measurement. | It applies to the whole WSL VM: every distribution, and Docker Desktop's when it runs. With Docker and Kubernetes running (7.5 GB, §29), memory would run out sooner. |
| A swap read goes to `swap.vhdx` on C:, another virtual disk that could also stall. | When memory runs out, the guest's OOM killer ends a process instead of the system slowing down. In a flight that is a visible failure, not a silent one. |
| The headroom makes swap unnecessary: 11.4 GB still available, and swap unused at rest. | It is a host setting (`[wsl2] swap=0`), effective after `wsl --shutdown`, restored by removing the line. It is the operator's. |
| | It does not stop Windows from paging the VM's memory (the host layer above). |

**Recommendation: not now.**
* Keep the default swap. Every flight's record proves whether paging happened.
* If the diagnostic or a V2 flight records `pswpin` or `pswpout` above 0, the operator decides on `swap=0` before the
  next attempt.

## 6. The evidence: copy, binding and loss (item 3, U2-c)

**When:** only after both of these:
* P3's `finalize` has returned, so `summary.json` is written and **P3's cleanup judgment is final**;
* every other process of the flight has ended.
  * The runner (PID 1 of the namespace) lists the namespace's `/proc`.
  * A process still there after `finalize` is one P3 already recorded as residual. It is sent SIGKILL, as the
    namespace's end would do moments later, and waited for up to 10 s.
  * This is recorded in the receipt only. `summary.json` is not touched.

**The copy, inside the namespace, with its own limit of 300 s** (a guard, not an acceptance threshold; the expected
time is well under 60 s, and the diagnostic measures it):
1. Walk the memory run. Create each subfolder in the disk folder through the handle.
2. Copy each file, then `fsync` it. After all files, `fsync` each folder.
3. Drop the copy's pages from the page cache (`posix_fadvise` `DONTNEED`), then hash each disk copy by reading it
   back. The hash then comes from the virtual disk, not from memory; the advice is best effort, and the receipt
   records it.
4. Compare with `summary.artifacts` (P3's list, computed in memory) and with the in-memory hash of `summary.json`.
   The files and their hashes must match exactly, with no extra and no missing file.
5. Copy the home-folder mounts' new and changed files back the same way. They are recorded in the receipt.
6. Write the receipt `runs/<id>.u2-copy.json` beside the run, not inside it, so P3's artifact list stays complete.
   It holds:
   * the mounts and their peak use;
   * each file's bytes, its memory hash and its disk hash;
   * the `fsync` and read-back results;
   * the residual processes, the timings and any error.
7. Print one status line for the sequencer (`P9_U2_COPY <status> <receipt>`). Only then does `execute` return.

**The limit.**
* The copy runs in a worker thread. If it has not finished within 300 s, the runner records `copy_timeout`, prints the
  status line and returns.
* A write blocked in the kernel can only hold up the process's exit, not change the result.

**Independent of the cleanup judgment:**
* The copy, its limit and its result never change `summary.json`, P3's cleanup and residual-process records, the
  Gazebo-hang record (r5, K1) or the runtime's exit code.
* The exit code is the one `execute` computed before the copy.
* The copy's outcome is reported only through the receipt and the status line, and judged only by the sequencer.

**Binding.** The sequencer binds the receipt's SHA-256 in the flight's record, as it does for the summary. It
evaluates only a verified copy.

**Loss (`evidence_lost`).** The flight is **failed** if any of these holds:
* the status line or the receipt is missing, unreadable or not "verified";
* any file is missing, extra or has a different hash;
* any `fsync` or read-back failed;
* the copy hit its limit;
* the runtime ended without a receipt (killed, crashed, or the guest or host failed while the files were in memory).

Then:
* The flight is never `infrastructure_invalid`, so B6 never replaces it, and it is never excluded.
* The sequence stops, and the record is not passed.
* If the decision ledger is among the lost files, FC-5 applies as well (§7).
* There is no retry of the copy.

**The exposure.** With U2, the files exist only in memory until the copy back. If the guest or the host fails during
a flight (about 4 minutes) or during the copy, that flight's evidence is lost, and the rule above makes it failed.

## 7. Proposed contract amendment A-U2 (for approval, U2-h)

**Today:**
* S9 says every decision goes to an "fsynced ledger".
* FC-5 makes a flight safety-unverified, and stops the batch, if the decision ledger is "missing, unparseable or not
  fsynced".
* The sequencer checks that the controller's own `fsync` at close succeeded (`fsynced: true` in
  `controller-result.json`) and that the line count matches.
* On disk, that `fsync` meant the ledger was durable when the controller closed it, during the flight.

**With U2,** the controller's `fsync` reaches tmpfs, where it makes nothing durable. The ledger becomes durable only
when the copy back has `fsync`ed it on disk, after the flight. That is a change in the contract's meaning, so it is
proposed as an amendment, not made silently.

**Proposed wording, written in the contract (§8, "Proposed amendment A-U2", not in force until approved):**
* **S9:** "Every decision goes to the ledger `p9/decision-ledger.jsonl` (with the snapshot identity, the tracks used,
  the action, and the S1/S2 results). The controller closes it and calls `fsync`. When the run is in memory (U2), the
  ledger is durable only once its disk copy is fsynced and verified after the flight."
* **FC-5:** "The decision ledger is missing or unparseable; or the controller's close and `fsync` failed; or its line
  count differs from the controller's count; or (U2) its disk copy is missing, not fsynced, or differs from the file
  the controller closed; or H10 finds an executed action violating S1–S5 → **safety-unverified: the batch stops**."
* **FC-10 (new):** "A flight's evidence is not copied back and verified (U2: missing, mismatched or timed-out copy;
  no receipt) → the flight is **failed** (`evidence_lost`); never infrastructure-invalid, never replaced or excluded;
  **the batch stops**."

**What does not change:**
* the controller's code and its own `fsync` call;
* H10;
* the other conditions;
* every threshold.

The amendment only adds conditions. It moves FC-5's durability point from the controller's close to the verified
disk copy, and says so.

## 8. Stall exposure that remains

* **Page-cache misses.** A control-path process that reads an uncached file during a stall still blocks. The
  diagnostic records `pgmajfault` and the stalls.
* **The sequencer's own writes.** These wait out a stall, but the flight does not depend on them.
* **The cause of the stall.** It stays unknown: below the page cache, in the virtual disk or ext4's journal (§25).
  U2 removes the flight's dependence on it, not the stall.

## 9. The clock (item 5; C1 and its check agreed)

**The check after the operator's "Sync now" (09:09:33Z):**
* **Windows:**
  * Windows logged a time change of **0 ms** (Kernel-General event 1).
  * The Windows Time service is stopped, start type Manual, with source `time.windows.com,0x9`.
  * Windows is **0.49 s behind** each of `time.windows.com`, `time.google.com`, `ntp.ubuntu.com` and
    `pool.ntp.org`, and loses about 50 ms an hour.
* **The guest's 3 minutes** (fresh VM, 09:13:08–09:16:10Z):
  * `tick` started at 10000 and was **9861** after 184 s.
  * There were **4 steps of +0.50 to +0.59 s**, 33 s apart.
* **Result: the steps did not stop, and `tick` did not return to 10000.**

**The mechanism (probable):** the kernel's Hyper-V time sync holds the guest to the host, and `systemd-timesyncd` holds
it to NTP; with the host about 0.5 s off NTP, the two pull the guest apart.

**C1 (agreed): the host is the guest's only source.**
* The operator masks `systemd-timesyncd` in the guest: `sudo systemctl mask --now systemd-timesyncd`.
* To restore it: `sudo systemctl unmask systemd-timesyncd`, then `sudo systemctl start systemd-timesyncd`.
* The wall clock follows the host's, 0.49 s behind UTC. No evidence uses absolute UTC.
* Ubuntu enables `timesyncd` on WSL to resync after the host resumes from suspend. Under C1 that falls to Hyper-V's
  time sync, and is the reason for the host-sleep condition below.

**The clock check (agreed values; host preparation, not an acceptance threshold):**
* `systemd-timesyncd` not active;
* `tick` within 10000 ± 10;
* over the check's 10 s of samples, no step between the wall and the monotonic clock larger than 5 ms.

**The host-sleep condition (U2-d).** The guest cannot read Hyper-V's PTP clock (`/dev/ptp0` is root-only), so an
absolute offset cannot be measured. Instead:
* **Rule (host baseline):** if the host sleeps, hibernates, wakes or restarts after host preparation, host preparation
  is repeated before any further flight. That means Docker quit, `wsl --shutdown`, the quiet-host check, R3's check
  and the clock check.
* **The record:** at the end of host preparation, a read-only P9 step writes `state/p9-host-prep.json`. It holds:
  * the guest's `boot_id`;
  * the Windows time of preparation;
  * the latest Windows power event at that moment;
  * the clock check.
* **The check, before the sequence and before each flight,** fails if:
  * the guest's `boot_id` differs from the record;
  * or Windows' System log has an event newer than the record from:
    * Kernel-Power 42 (sleep), 107 (resume) or 41 (unexpected restart);
    * Power-Troubleshooter 1 (wake, with its sleep and wake times);
    * Kernel-General 12 (start) or 13 (shutdown).
* **How the check reads the log:** from the guest through WSL's Windows interop (`powershell.exe`, read-only). Tested
  today in 0.27 s. It returned the last wake, 2026-12-12T02:50:18Z, after a sleep from 00:34:09Z. That was before R3's
  lock (about 03:25Z) and before r8–r10.
* **On failure:** the same as R3's check.
  * Before the authorization is consumed: the not-flown record, with nothing consumed.
  * Before a flight: no runtime starts, and the sequence stops.

**Per flight:** the I/O record also samples `tick` and the wall-minus-monotonic offset, so a step during a flight is
visible.

## 10. The diagnostic (item 4, U2-f, U2-g; non-acceptance, its own authorization)

**Purpose:** under deliberate disk pressure, to test whether a disk stall leaves the controller unaffected when the
flight's files are in memory.

**Candidate and scope:**
* The next V2 candidate, with U2, the clock and host-sleep checks and the I/O record. The diagnostic and the V2 flights
  bind the same code.
* A new scope `p9-u2-diag`: development only, no credit, its own authorization phrase and its own result file. It never
  counts toward V2, V3 or V4.
* World **V2-D3** (3 of the 6 aborts).

**Runs, in order, each once, no retry:**
* **DG-0 (calibration, no simulator; U2-j):** the pressure and the sentinel alone, for 300 s.
  * **If DG-0 records no sentinel stall of 0.2 s or more, DG-1 and DG-2 are not flown.** The result is reported, and
    the operator decides; the pressure is not tuned within the authorization.
* **DG-1:** a V2-D3 flight with U2, under the pressure.
* **DG-2 (control, agreed):** a V2-D3 flight without U2 (the run on disk, as today), under the same pressure. If its
  controller aborts, P2 lands the vehicle, as in r9 and r10.

**The pressure (outside the namespace, started by the sequencer just before the runtime call):**
* **W1, bulk appender:** 1 MiB buffered writes appended to a new file, paced at 16 MiB/s, with `fdatasync` every 2 s.
  * This is the depth recorder's pattern (appends, about 7 MB/s) at 2.3 times its rate, with a periodic flush.
* **W2, six line appenders:** 250 lines a second each, about 200 bytes a line, no `fsync`, as §25's probe.
* **When:** DG-1 and DG-2 run it from just before the runtime call until the runtime returns, so the copy back runs
  under it too, with a cap of 600 s. DG-0 runs it for 300 s.

**The sentinel S (outside the namespace):**
* It appends one line of about 120 bytes every 10 ms to its own file, buffered, with no `fsync`. That is the kind of
  write that blocked the controller's rosbag and the GPU recorder in the stalls.
* Each `write()`'s start and duration, and each gap between iterations, go to `/dev/shm` (`CLOCK_MONOTONIC`).
* A **sentinel stall** is a `write()`, or a gap between iterations, of **0.2 s or more**.

**Volume and location:**

| | W1 | W2 | S | Per run |
|---|---|---|---|---|
| Rate | 16 MiB/s | 6 × about 50 kB/s | about 12 kB/s | about 16.3 MiB/s |
| DG-0 (300 s) | 4.7 GiB | 90 MB | 4 MB | **about 4.8 GiB** |
| DG-1, DG-2 (a V2-D3 runtime of about 5 min) | about 4.7 GiB | about 90 MB | about 4 MB | **about 4.8 GiB each** |
| At the 600 s cap | 9.4 GiB | 180 MB | 7 MB | at most 9.6 GiB |

* **Total:** about **14.4 GiB** written for the three runs as expected, at most **24 GiB** at the caps.
* **Location:** `/home/joker0625/uav_autonomy/diag/p9-u2/<DG-n>/`, on the guest's ext4 (`/dev/sdd`, 545 GB free).
  That is the same file system and virtual disk as `runs/` (`D:\WSL\Ubuntu-24.04\ext4.vhdx`).
* **Files:** `w1-bulk.bin`, `w2-lines-1.jsonl` … `w2-lines-6.jsonl`, `sentinel.jsonl`.
* **Nothing is deleted.** These files are not evidence; the latency records copied to `state/` are. Removing the files
  is the operator's decision.
* The 20 GiB reserve and the disk floor are not approached.

**The I/O record (U3):** the 50 ms sampler of §5, outside the namespace, into `/dev/shm`. It runs in DG-0, DG-1, DG-2
and every V2 flight, as a diagnostic that changes no criterion. With T1's GPU record, it is copied to `state/` after
the runtime returns.

**Definitions for the reading rules** (the sentinel and the controller's trace both use `CLOCK_MONOTONIC`; no time
namespace is used):
* **The controller window:** from the first to the last `clock_callback` in the controller's `timing-trace.jsonl`.
* **A sentinel stall in the window:** a sentinel stall `[t0, t1]` that overlaps the controller window.
* **The controller stalled during `[t0, t1]`** if either holds:
  * a trace span (any operation) overlapping `[t0, t1]` lasts **0.05 s or more**;
  * or the gap between consecutive `clock_callback` starts, for a gap overlapping `[t0, t1]`, is **0.05 s or more**.
* **What these values mean:**
  * In r10's V2-D3, `clock_callback` started every 4 ms (99th percentile 5.1 ms). At the stall, the gap was 0.218 s
    and the span 0.215 s.
  * 0.05 s is the stall study's floor, `SPAN_FLOOR_S`.
  * 0.2 s is P2's `max_sample_gap_sim_s`.

**Reading rules (as the operator stated; fixed before the run, diagnostic only).** An abort, or its absence, decides
nothing; it is reported, with its cause.

| Run | Result | Condition |
|---|---|---|
| DG-1 | **U2 effective** | at least one sentinel stall in the window, and the controller did not stall during any of them |
| DG-1 | **U2 not effective** | the controller stalled during at least one sentinel stall in the window |
| DG-1 | **undetermined, not a pass** | no sentinel stall in the window |
| DG-2 | **a valid control** | only if at least one sentinel stall of the same class (0.2 s or more) is in the window; otherwise not a control |
| DG-2, valid | **coupling shown** | the controller stalled during a sentinel stall, as expected on disk |
| DG-2, valid | **no coupling** | the controller did not stall; DG-1's result cannot then be credited to U2 |

**Overall: "U2 demonstrated"** needs DG-1 "effective" and a valid DG-2 with coupling shown. Any other combination is
reported, and the operator decides.

**Also recorded:**
* the copy back and its time under pressure;
* the swap counters, `pgmajfault` and the mounts' peak use;
* the clock and host-sleep checks;
* RTF;
* files changed under `$HOME`, `/tmp` and `/var/tmp` during each flight, to show that nothing from the namespace reached
  the disk.

**Safety:** the same simulated flight, envelope and rules. The pressure runs only in this scope.

## 11. The host baseline and H11

**Before the next V2 attempt,** the host baseline is extended. H11 carries V2's configuration into V4, so the same
baseline applies to the V3 dry run and both V4 blocks:
* R3: the GPU lock, checked (§40);
* U2: the run and the home-folder targets in tmpfs (4 GiB and 256 MiB caps), with the copy back, the receipt and
  `evidence_lost`;
* C1: `systemd-timesyncd` masked; the clock check and the host-sleep check before each sequence and flight;
* the host-sleep rule: after a sleep, hibernation, wake or restart, host preparation is repeated;
* the I/O record in every flight.

The V2 record's `host_baseline` text and the contract's §13 record it. A later change needs a new V2 record.

## 12. Code changes, P9 files only (the step after approval)

| File | Change |
|---|---|
| `scripts/p9_runner.py` | The memory run and the home-folder mounts (§3). The copy back after `finalize`, with the residual-process step, the 300 s limit, the read-back, the receipt and the status line (§6). |
| `scripts/p9_host_io.py` (new) | Outside the namespace: the I/O sampler (U3); the clock check; the host-preparation record and the host-sleep check; the diagnostic's pressure and sentinel. |
| `scripts/run_p9_block.py` | Before the authorization is consumed and before each flight: the clock and host-sleep checks, in every scope. Around each runtime call: the I/O record. The receipt's binding, `evidence_lost` (FC-10), and FC-5's disk-copy condition (if A-U2 is approved). The `p9-u2-diag` scope with DG-0..DG-2. |
| `scripts/p9_manifest.py` | The diagnostic scope, its authorization and result paths; `OFFLINE_RECORDS` V2 → r11. |
| `v1/p9_v2_record.py` | Revision r11; `host_baseline` with U2, C1 and the host-sleep rule; each flight's receipt, I/O record and swap delta as diagnostics. |
| Tests | Mount and copy logic with injected mounts. The copy runs only after `finalize` and the residual step. A timeout or mismatch gives `evidence_lost`, never a replacement, and leaves `summary.json` and the exit code unchanged. FC-5 on the disk copy. The clock and host-sleep checks with injected readings. The sequencer adds no process to the runtime's namespace. The frozen P2 and P3 files and the pinned owner are unchanged (hashes). |

**Unchanged:** the evaluator, V2-0..V2-7 and every threshold.

**As built (the code step, 2026-12-12; V2 design §54):**
* The memory run and the copy back are in a new module, `scripts/p9_memory_run.py`, which `p9_runner.py` imports and
  calls (`prepare_run` mounts; `execute` calls the copy after `finalize`). It runs inside the namespace and starts no
  process but `mount`. Tests drive it with injected mounts.
* The host-preparation record is one file per preparation, `state/p9-host-prep-<UTC>.json` (written once, never
  overwritten); the host-sleep check reads the latest. `p9_host_io.py host-prep` writes it.
* §11's baseline is applied in every scope: R3's check and T1's GPU record, which were V2 only, now also run for the
  V3 dry run and the V4 blocks, with the clock check, the host-sleep check and the I/O record. The GPU and I/O records
  are written in `/dev/shm` and copied beside the result after the runtime returns.
* The diagnostic's runs are named by slot: DG-1 is slot 1 (U2), DG-2 slot 2 (the run on disk). DG-0 runs in the
  sequencer before them; if its reading is not `stall_found`, DG-1 and DG-2 are not flown.
* The authorization phrase of the diagnostic: `authorize P9 U2 diagnostic <manifest-sha> running DG-0 DG-1 DG-2`
  (`p9_manifest.py authorize-diag`).

## 13. Steps after approval (each separately authorized)

1. **The code step** (offline), as §12, with the full suite. **Done (V2 design §54).**
2. **The clock change:** the operator masks `timesyncd` in the guest. Then a 3-minute read-only recheck: no step, and
   `tick` near 10000. It also shows resync after a host sleep, if the operator tests one. **Done: masked by the
   operator, recheck met (V2 design §55); no host sleep was tested.**
3. **The V2 candidate** with U2 (development only). **Done: `01d1a816…` (V2 design §56).**
4. **Host preparation and the quiet-host check,** now with the clock check, ending with the host-preparation record.
   **Done on the second attempt, with the VM kept running (V2 design §57).**
5. **The diagnostic:** DG-0, then DG-1 and DG-2 if DG-0 shows a stall. Reported against §10's rules. **Run: DG-0 found
   no stall, so DG-1 and DG-2 were not flown (V2 design §58).**
6. **The V2 flights** as record r11, only if the operator decides after step 5. **Flown: stopped after V2-D2 on
   FC-10 (a shutdown crash after a startup abort, F-V2-13); record r11 not passed (V2 design §59).**

## 14. Decisions

| # | Decision | State |
|---|---|---|
| U2-a | The memory file system | **tmpfs**: ramfs fails PX4's logger (§4). Caps: run 4 GiB, home-folder mounts 256 MiB each. **Approved.** |
| U2-b | Logs in memory | agreed; no cache to carry over (§2) |
| U2-c | `evidence_lost`; the copy after `finalize` and the processes, 300 s limit, cleanup judgment untouched | agreed; the limit's value **approved** |
| U2-d | C1, with the host-sleep rule and check | agreed; the check's design (§9) **approved** |
| U2-e | The clock check's values | agreed |
| U2-f | DG-2 | agreed |
| U2-g | The reading rules | as stated (§10); the definitions (0.05 s, the window) **approved** |
| **U2-h** | **Contract amendment A-U2** (S9, FC-5, FC-10; §7) | **approved; in force** (contract §8) |
| **U2-i** | `swap=0` | **approved as recommended:** not now; decide if any flight records paging (§5) |
| **U2-j** | DG-0, the pressure calibration | **approved as recommended:** yes (§10) |
| **U2-k** | The pressure, its volume and its location (§10) | **approved** |
