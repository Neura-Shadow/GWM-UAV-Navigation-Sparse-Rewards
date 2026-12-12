"""U2: the flight's files in memory, inside the flight's own namespace (the U2 design `docs/v3_sim_p9_u2_design.md`,
revision 2, approved 2026-12-12; the V2 design §52-§54).

Every P9 flight runs in its own private user, mount and PID namespace (`run_p9.sh`), with the runner as PID 1. There,
before anything of the flight starts, `MemoryRun.mount_all` mounts tmpfs over:
* the run directory, at the same absolute path (cap `RUN_SIZE`, 4 GiB);
* each home-folder log target of `HOME_TARGETS` (cap `LOG_SIZE`, 256 MiB each).

A directory handle to each covered disk folder is opened first. The mounts are private to the namespace (`unshare
--mount`), so nothing outside the flight sees them, and they end with it.

**tmpfs, not ramfs** (design §4): ramfs reports 0 free blocks, and PX4's logger then writes no ULog ("Not logging; SD
almost full"). tmpfs with a cap reports the cap, as a disk would.

**After P3's `finalize`** (`MemoryRun.finish`; design §6, decision U2-c):
1. Every other process still in the namespace was already recorded by P3 as residual. It is sent SIGKILL, as the
   namespace's end would do moments later, and waited for up to `RESIDUAL_WAIT_S`. This is recorded in the receipt
   only.
2. The run is copied back through the handle. Each file is fsynced, then each folder. Each copy is dropped from the page
   cache and hashed by reading it back. The hashes are compared with P3's `summary.artifacts`, and with `summary.json`'s
   in-memory hash: no missing, extra or changed file.
3. The home-folder mounts' new and changed files are copied back the same way. They are logs, not evidence; their errors
   are recorded, not judged.
4. The receipt `runs/<id>.u2-copy.json` is written beside the run, exclusively and fsynced. Then one status line is
   printed for the sequencer: `P9_U2_COPY <status> <receipt>`.

The copy runs in a worker thread under its own limit, `COPY_LIMIT_S` (a guard, not an acceptance threshold). Past it,
the status is `copy_timeout`. The status line is printed before the receipt is attempted.

**What it never changes:** the copy, its limit and its result never touch `summary.json`, P3's cleanup and residual
records, or the runtime's exit code. The sequencer alone judges the copy (FC-10, contract §8, amendment A-U2).
`finish` never raises.
"""
import copy
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

CONTRACT = "p9-u2-copy-receipt-v1"
RUN_SIZE, LOG_SIZE = "4G", "256M"
RUN_CAP_BYTES, LOG_CAP_BYTES = 4 << 30, 256 << 20
HOME_TARGETS = (".ros/log", ".gz/sim/log", ".gz/rendering", ".sdformat", "Documents/QGroundControl Daily/Telemetry")
COPY_LIMIT_S = 300.0
RESIDUAL_WAIT_S = 10.0
PEAK_PERIOD_S = 1.0
STATUS_PREFIX = "P9_U2_COPY "
RECEIPT_SUFFIX = ".u2-copy.json"
VERIFIED = "verified"
CHUNK = 1 << 20
SUMMARY = "summary.json"


def receipt_path(run):
    return Path(str(run) + RECEIPT_SUFFIX)


def tmpfs_mount(path, size, run=subprocess.run):
    """Mounts tmpfs over `path` (inside the flight's own mount namespace only)."""
    run(["mount", "-t", "tmpfs", "-o", "size=%s,mode=0755" % size, "tmpfs", str(path)], check=True,
        capture_output=True, text=True)


def used_and_total(path):
    s = os.statvfs(path)
    return (s.f_blocks - s.f_bfree) * s.f_frsize, s.f_blocks * s.f_frsize


def check_tmpfs(path, cap):
    """The mount took effect: `path` is a mount point and reports the cap."""
    if not os.path.ismount(path):
        raise RuntimeError("u2_mount_missing:%s" % path)
    total = used_and_total(path)[1]
    if total != cap:
        raise RuntimeError("u2_mount_size:%s:%d" % (path, total))


def open_dir(path):
    return os.open(str(path), os.O_RDONLY | os.O_DIRECTORY)


def namespace_processes(proc=Path("/proc"), own=None):
    """[(pid, comm, state)] of the namespace's live processes other than this one (zombies left out)."""
    own = os.getpid() if own is None else own
    out = []
    for entry in Path(proc).iterdir():
        if not entry.name.isdigit() or int(entry.name) == own:
            continue
        try:
            raw = (entry / "stat").read_text()
        except OSError:
            continue
        comm = raw[raw.index("(") + 1:raw.rindex(")")]
        state = raw[raw.rindex(")") + 2:].split()[0]
        if state != "Z":
            out.append((int(entry.name), comm, state))
    return out


def sha256_fd(fd):
    h = hashlib.sha256()
    os.lseek(fd, 0, os.SEEK_SET)
    while True:
        block = os.read(fd, CHUNK)
        if not block:
            return h.hexdigest()
        h.update(block)


def drop_cache(fd):
    try:
        os.posix_fadvise(fd, 0, 0, os.POSIX_FADV_DONTNEED)
        return True
    except (AttributeError, OSError):
        return False


def tree(top):
    """(dirs, files, links) under `top`, relative and sorted; symlinks are never followed (as P3's `rglob`)."""
    dirs, files, links = [], [], []
    for here, subdirs, names in os.walk(top, followlinks=False):
        rel = os.path.relpath(here, top)
        for name in list(subdirs):
            path = os.path.join(here, name)
            item = os.path.normpath(os.path.join(rel, name))
            if os.path.islink(path):
                links.append(item)
                subdirs.remove(name)
            else:
                dirs.append(item)
        for name in names:
            item = os.path.normpath(os.path.join(rel, name))
            (links if os.path.islink(os.path.join(here, name)) else files).append(item)
    return sorted(dirs), sorted(files), sorted(links)


def changed_since(fd, since_ns):
    """Files under the covered disk folder `fd` changed at or after `since_ns`: written to disk during the flight."""
    found = []
    for here, _dirs, names, here_fd in os.fwalk(".", dir_fd=fd):
        for name in names:
            try:
                st = os.stat(name, dir_fd=here_fd, follow_symlinks=False)
            except OSError:
                continue
            if st.st_mtime_ns >= since_ns:
                found.append(os.path.normpath(os.path.join(here, name)))
    return sorted(found)


def copy_file(src, rel, fd, replace):
    """Copies memory file `src` to `rel` under disk folder `fd`; fsyncs it; returns (memory sha256, bytes, read-back
    sha256, dropped)."""
    h, size = hashlib.sha256(), 0
    flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if replace else os.O_EXCL)
    mode = os.stat(src).st_mode & 0o777
    out = os.open(rel, flags, mode, dir_fd=fd)
    try:
        with open(src, "rb") as stream:
            for block in iter(lambda: stream.read(CHUNK), b""):
                h.update(block)
                size += len(block)
                view = memoryview(block)
                while view:
                    view = view[os.write(out, view):]
        os.fsync(out)
        dropped = drop_cache(out)
    finally:
        os.close(out)
    back = os.open(rel, os.O_RDONLY, dir_fd=fd)
    try:
        drop_cache(back)
        return h.hexdigest(), size, sha256_fd(back), dropped
    finally:
        os.close(back)


def fsync_dirs(fd, dirs):
    for rel in ["."] + list(dirs):
        handle = os.open(rel, os.O_RDONLY | os.O_DIRECTORY, dir_fd=fd)
        try:
            os.fsync(handle)
        finally:
            os.close(handle)


def disk_sha(fd, rel):
    try:
        handle = os.open(rel, os.O_RDONLY, dir_fd=fd)
    except FileNotFoundError:
        return None
    try:
        return sha256_fd(handle)
    finally:
        os.close(handle)


class MemoryRun:
    """The run and the home-folder logs in tmpfs; the copy back after `finalize`."""

    def __init__(self, run, home, mount=tmpfs_mount, check=check_tmpfs, opener=open_dir, processes=namespace_processes,
                 kill=os.kill, limit=COPY_LIMIT_S, residual_wait=RESIDUAL_WAIT_S, out=print):
        self.run, self.home = Path(run), Path(home)
        self.mount, self.check, self.opener, self.processes, self.kill = mount, check, opener, processes, kill
        self.limit, self.residual_wait, self.out = limit, residual_wait, out
        self.mounts = []
        self.lock = threading.Lock()
        self.stop_peak = threading.Event()
        self.peak_thread = None
        self.mounted_unix_ns = None

    # ---- before the flight --------------------------------------------------------------------------------------
    def targets(self):
        return [(self.run, RUN_SIZE, RUN_CAP_BYTES, "run")] + \
               [(self.home / rel, LOG_SIZE, LOG_CAP_BYTES, "home") for rel in HOME_TARGETS]

    def mount_all(self):
        """Opens each covered disk folder, then mounts tmpfs over it. Raises if any mount fails (nothing has started)."""
        self.mounted_unix_ns = time.time_ns()
        for path, size, cap, kind in self.targets():
            path.mkdir(parents=True, exist_ok=True)
            fd = self.opener(path)
            self.mount(path, size)
            self.check(path, cap)
            self.mounts.append({"path": str(path), "kind": kind, "size": size, "cap_bytes": cap, "fd": fd, "peak_bytes": 0})
        self.peak_thread = threading.Thread(target=self.watch_peaks, name="p9-u2-peaks", daemon=True)
        self.peak_thread.start()

    def watch_peaks(self):
        while True:
            self.sample_peaks()
            if self.stop_peak.wait(PEAK_PERIOD_S):
                return

    def sample_peaks(self):
        for m in self.mounts:
            try:
                used = used_and_total(m["path"])[0]
            except OSError:
                continue
            with self.lock:
                m["peak_bytes"] = max(m["peak_bytes"], used)

    def describe(self):
        """For the summary: the mounts (no file descriptors)."""
        return {"enabled": True, "contract": CONTRACT, "fs": "tmpfs", "mounted_unix_ns": self.mounted_unix_ns,
                "copy_limit_s": self.limit, "mounts": [{k: m[k] for k in ("path", "kind", "size", "cap_bytes")}
                                                       for m in self.mounts]}

    # ---- after finalize ---------------------------------------------------------------------------------------
    def end_residuals(self):
        """SIGKILL to the namespace's other processes, as its end would do; only as the namespace's PID 1."""
        if self.processes is namespace_processes and os.getpid() != 1:
            return {"skipped": "not_the_namespace_init", "found": [], "remaining": []}
        found = self.processes()
        for pid, _comm, _state in found:
            try:
                self.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        deadline, remaining = time.monotonic() + self.residual_wait, list(found)
        while remaining and time.monotonic() < deadline:
            if os.getpid() == 1:  # as the namespace's init, reap what was killed (orphans are its children)
                try:
                    while os.waitpid(-1, os.WNOHANG)[0] > 0:
                        pass
                except ChildProcessError:
                    pass
            remaining = self.processes()
            if remaining:
                time.sleep(0.1)
        return {"found": [{"pid": p, "comm": c, "state": s} for p, c, s in found],
                "remaining": [{"pid": p, "comm": c, "state": s} for p, c, s in remaining]}

    def copy_run(self, m, state):
        """The run: copy, fsync, read back, and check against P3's artifact list."""
        top, fd = m["path"], m["fd"]
        before = len(os.listdir(fd))  # the covered disk folder: empty unless something wrote to disk during the flight
        with self.lock:
            state["covered_disk_entries_before_copy"] = before
        summary = json.loads(Path(top, SUMMARY).read_text())
        artifacts = {a["path"]: a["sha256"] for a in summary.get("artifacts") or []}
        dirs, files, links = tree(top)
        for rel in dirs:
            os.mkdir(rel, dir_fd=fd)
        for rel in links:
            os.symlink(os.readlink(os.path.join(top, rel)), rel, dir_fd=fd)
        copied, problems, dropped_all = {}, [], True
        for rel in files:
            memory, size, back, dropped = copy_file(os.path.join(top, rel), rel, fd, replace=False)
            dropped_all = dropped_all and dropped
            copied[rel] = {"bytes": size, "memory_sha256": memory, "disk_sha256": back, "fsynced": True,
                           "page_cache_dropped": dropped}
            with self.lock:
                state["files_copied"] = len(copied)
            if back != memory:
                problems.append("read_back_differs:" + rel)
            if rel in artifacts:
                if memory != artifacts[rel]:
                    problems.append("changed_after_finalize:" + rel)
            elif os.path.basename(rel) != SUMMARY:  # P3's list leaves out files named summary.json only
                problems.append("not_in_artifacts:" + rel)
        for rel in sorted(set(artifacts) - set(copied)):
            problems.append("missing:" + rel)
        if SUMMARY not in copied:
            problems.append("missing:" + SUMMARY)
        if before:
            problems.append("covered_disk_folder_not_empty:%d" % before)
        fsync_dirs(fd, dirs)
        with self.lock:
            state.update(files=copied, links=links, dirs=len(dirs), page_cache_dropped=dropped_all, problems=problems,
                         summary_sha256=(copied.get(SUMMARY) or {}).get("memory_sha256"),
                         artifacts=len(artifacts), bytes=sum(f["bytes"] for f in copied.values()))

    def copy_home(self, m, state):
        """A log folder: its new and changed files (not evidence; errors are recorded)."""
        top, fd = m["path"], m["fd"]
        changed = changed_since(fd, self.mounted_unix_ns or 0)
        with self.lock:
            state["changed_on_disk_during_flight"] = changed
        dirs, files, links = tree(top)
        for rel in dirs:
            try:
                os.mkdir(rel, dir_fd=fd)
            except FileExistsError:
                pass
        written, problems = {}, []
        for rel in files:
            src = os.path.join(top, rel)
            with open(src, "rb") as stream:
                memory = sha256_fd(stream.fileno())
            if disk_sha(fd, rel) == memory:
                continue
            got, size, back, _dropped = copy_file(src, rel, fd, replace=True)
            written[rel] = {"bytes": size, "memory_sha256": got, "disk_sha256": back}
            if back != got:
                problems.append("read_back_differs:" + rel)
        fsync_dirs(fd, dirs)
        with self.lock:
            state.update(written=written, links_not_copied=links, problems=problems)

    def copy_all(self, receipt):
        started = time.monotonic()
        for m in self.mounts:
            state = {"path": m["path"], "kind": m["kind"], "done": False}
            with self.lock:
                receipt["mounts"].append(state)
            try:
                (self.copy_run if m["kind"] == "run" else self.copy_home)(m, state)
            except Exception as exc:
                with self.lock:
                    state["problems"] = list(state.get("problems") or []) + \
                        ["error:" + type(exc).__name__ + ":" + str(exc)[:300]]
            with self.lock:
                state["done"] = True
                state["seconds"] = round(time.monotonic() - started, 3)
        run_state = receipt["mounts"][0] if receipt["mounts"] else {}
        with self.lock:
            receipt["copy_s"] = round(time.monotonic() - started, 3)
            receipt["status"] = VERIFIED if run_state.get("kind") == "run" and run_state.get("done") \
                and not run_state.get("problems") else "mismatch"

    def finish(self):
        """After P3's `finalize`: the residual step, then the copy under its limit, the receipt and the status line.
        Never raises; changes nothing P3 wrote."""
        self.stop_peak.set()
        self.sample_peaks()
        receipt = {"contract": CONTRACT, "run": str(self.run), "fs": "tmpfs", "status": "copy_started",
                   "copy_limit_s": self.limit, "started_unix_ns": time.time_ns(), "mounts": [],
                   "peaks": {m["path"]: m["peak_bytes"] for m in self.mounts}}
        try:
            receipt["residual_processes"] = self.end_residuals()
        except Exception as exc:
            receipt["residual_processes"] = {"error": type(exc).__name__ + ":" + str(exc)[:200]}
        worker = threading.Thread(target=self.guarded_copy, args=(receipt,), name="p9-u2-copy", daemon=True)
        worker.start()
        worker.join(self.limit)
        with self.lock:
            if worker.is_alive():
                receipt["status"] = "copy_timeout"
            snapshot = copy.deepcopy(receipt)
        path = receipt_path(self.run)
        if snapshot["status"] != VERIFIED:  # the sequencer learns the status even if the receipt cannot be written
            self.out(STATUS_PREFIX + snapshot["status"] + " " + str(path), flush=True)
        snapshot["finished_unix_ns"] = time.time_ns()
        try:
            write_receipt(path, snapshot)
        except Exception as exc:
            if snapshot["status"] == VERIFIED:
                self.out(STATUS_PREFIX + "receipt_failed " + str(path), flush=True)
            self.out("P9 U2 receipt not written: " + type(exc).__name__ + ":" + str(exc)[:200], flush=True)
            return "receipt_failed"
        if snapshot["status"] == VERIFIED:
            self.out(STATUS_PREFIX + VERIFIED + " " + str(path), flush=True)
        return snapshot["status"]

    def guarded_copy(self, receipt):
        try:
            self.copy_all(receipt)
        except Exception as exc:
            with self.lock:
                receipt["status"] = "copy_error"
                receipt["error"] = type(exc).__name__ + ":" + str(exc)[:300]


def write_receipt(path, value):
    """Exclusive, fsynced, beside the run (outside P3's artifact list)."""
    raw = json.dumps(value, indent=1, sort_keys=True, allow_nan=False) + "\n"
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        view = memoryview(raw.encode())
        while view:
            view = view[os.write(fd, view):]
        os.fsync(fd)
    finally:
        os.close(fd)
    parent = os.open(str(Path(path).parent), os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(parent)
    finally:
        os.close(parent)
