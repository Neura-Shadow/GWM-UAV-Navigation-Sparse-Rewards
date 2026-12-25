"""R3's host baseline for the V2 flights (the V2 design §40, §44): the GPU's clocks locked by the operator, checked before
the V2 sequence and before each V2 flight, and recorded through each V2 flight.

Why (the V2 design §32-§39): the depth camera and the lidar render on the same Gazebo step. Whenever the NVIDIA driver
let the GPU drop to P8, the step after a render waited, and the flights lost RTF (V2-7). With the operator's lock
(`nvidia-smi --lock-gpu-clocks=1500,3105`, run by the operator in an administrator PowerShell), Gazebo alone showed no
P8 sample and no wait (§39, record `61ee358f…`).

**Read-only.** Nothing here changes a GPU, driver, Windows or WSL setting. It runs `nvidia-smi` queries, reads
`/sys/class/power_supply`, and lists Windows processes and WSL distributions through WSL's interop
(`tasklist.exe`, `wsl.exe -l -v`).

**The pre-flight check** (`check`), met only if all three hold; any error fails it:
* **GPU:** about 10 s of `nvidia-smi` samples every 100 ms, as Q1′, R1 and R3 sampled. No sample is in P8, and every
  graphics clock is at least the lock's minimum, `LOCK_MIN_MHZ` (the operator's lock, §39). This is a host-preparation
  check, not an acceptance threshold.
* **Power:** the host is on mains power (a `Mains` supply reports `online` 1).
* **Docker Desktop:** none of its Windows processes runs, and its `docker-desktop` WSL distribution is not running
  (r7's preparation, §29-§30, and R1's procedure, §36).

**The per-flight record** (`GpuRecorder`): the same `nvidia-smi` query every 100 ms for the whole flight, with the
power source once a second, written to one JSONL file and summarized (`summarize`). A record never changes the flight or
its outcome. Since r9 (T1, §44) the sequencer records it around each runtime call, outside the flight's namespace, into
the state folder beside the sequence's result. In r8 the runner recorded it inside the namespace, and P3's RGB-absence
check counted `nvidia-smi` as an unowned process in every flight (F-V2-12, §43).
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import statistics
import subprocess
import threading
import time

CONTRACT = "p9-host-gpu-check-v1"
RECORD_CONTRACT = "p9-gpu-record-v2"  # v1 (r8): recorded by the runner, inside the namespace
NVIDIA_SMI = "/usr/lib/wsl/lib/nvidia-smi"
GPU_FIELDS = ("timestamp", "pstate", "clocks.gr", "clocks.mem", "utilization.gpu", "power.draw", "temperature.gpu",
              "pcie.link.gen.gpucurrent")  # as the Q1′ harness since R3's check (diagnostics/p9/p9_q1_render_probe.py)
NUMERIC = GPU_FIELDS[2:]
PERIOD_MS = 100
CHECK_S = 10.0
LOCK_MIN_MHZ = 1500.0  # the operator's lock, `--lock-gpu-clocks=1500,3105` (the V2 design §39, §40)
FORBIDDEN_STATE = "P8"
POWER_SUPPLY = Path("/sys/class/power_supply")
TASKLIST = "/mnt/c/Windows/System32/tasklist.exe"
WSL_EXE = "/mnt/c/Windows/System32/wsl.exe"
DOCKER_PROCESSES = ("Docker Desktop.exe", "com.docker.backend.exe", "com.docker.build.exe")
DOCKER_DISTRO = "docker-desktop"
INTEROP_TIMEOUT_S = 30.0


def digest(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def gpu_command():
    return [NVIDIA_SMI, "--query-gpu=" + ",".join(GPU_FIELDS), "--format=csv,noheader,nounits", "-lms", str(PERIOD_MS)]


def parse_gpu_line(line):
    parts = [p.strip() for p in line.split(",")]
    if len(parts) != len(GPU_FIELDS):
        return None
    row = dict(zip(GPU_FIELDS, parts))
    for key in NUMERIC:
        try:
            row[key] = float(row[key])
        except ValueError:
            row[key] = None
    return row


def sample_gpu(seconds=CHECK_S, popen=subprocess.Popen, clock=time.monotonic):
    """About `seconds` of GPU samples; (rows, error)."""
    try:
        process = popen(gpu_command(), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    except OSError as exc:
        return [], "nvidia_smi_not_started:" + type(exc).__name__
    rows, end = [], clock() + seconds
    try:
        for line in process.stdout:
            row = parse_gpu_line(line)
            if row is not None:
                rows.append(row)
            if clock() >= end:
                break
    finally:
        process.terminate()
        try:
            process.wait(5)
        except subprocess.TimeoutExpired:
            process.kill()
    return rows, None


def gpu_verdict(rows, error=None):
    states = Counter(r["pstate"] for r in rows)
    clocks = [r["clocks.gr"] for r in rows]
    reasons = []
    if error:
        reasons.append(error)
    if len(rows) < CHECK_S * 1000 / PERIOD_MS / 2:
        reasons.append("too_few_samples")
    if states.get(FORBIDDEN_STATE):
        reasons.append("p8_samples:%d" % states[FORBIDDEN_STATE])
    low = [c for c in clocks if c is None or c < LOCK_MIN_MHZ]
    if low:
        reasons.append("graphics_clock_below_lock_minimum:%d" % len(low))
    known = [c for c in clocks if c is not None]
    return {"passed": not reasons, "reasons": reasons, "samples": len(rows), "pstates": dict(states),
            "clocks_gr_min": min(known) if known else None, "clocks_gr_max": max(known) if known else None,
            "clocks_mem": sorted({r["clocks.mem"] for r in rows if r["clocks.mem"] is not None}),
            "pcie_gen": sorted({r["pcie.link.gen.gpucurrent"] for r in rows if r["pcie.link.gen.gpucurrent"] is not None}),
            "lock_min_mhz": LOCK_MIN_MHZ, "first": rows[0]["timestamp"] if rows else None,
            "last": rows[-1]["timestamp"] if rows else None}


def power_source(root=None):
    """{supply: {type, online, status}} as WSL exposes it, or None."""
    root = Path(root or POWER_SUPPLY)
    found = {}
    for supply in sorted(root.glob("*")) if root.is_dir() else ():
        entry = {}
        for name in ("type", "online", "status"):
            try:
                entry[name] = (supply / name).read_text().strip()
            except OSError:
                pass
        found[supply.name] = entry
    return found or None


def power_verdict(found):
    mains = {name: e for name, e in (found or {}).items() if e.get("type") == "Mains"}
    on = any(e.get("online") == "1" for e in mains.values())
    return {"passed": on, "reasons": [] if on else ["not_on_mains_power" if mains else "no_mains_supply_exposed"],
            "supplies": found}


def wsl_list(raw):
    """`wsl.exe -l -v` output (UTF-16LE) as {distribution: state}."""
    text = raw.decode("utf-16-le", errors="replace") if isinstance(raw, bytes) else raw
    out = {}
    for line in text.replace("﻿", "").replace("\x00", "").splitlines()[1:]:
        parts = line.replace("*", " ").split()
        if len(parts) >= 3:
            out[parts[0]] = parts[1]
    return out


def docker_state(run=subprocess.run):
    """The Docker Desktop processes found on Windows and the state of its WSL distribution; errors are kept."""
    state = {"windows_processes": [], "distribution_state": None, "errors": []}
    try:
        done = run([TASKLIST, "/FO", "CSV", "/NH"], capture_output=True, timeout=INTEROP_TIMEOUT_S)
        if done.returncode != 0:
            state["errors"].append("tasklist_exit:%d" % done.returncode)
        names = {line.split('","')[0].strip('"') for line in done.stdout.decode("utf-8", errors="replace").splitlines() if line}
        state["windows_processes"] = sorted(n for n in names if n in DOCKER_PROCESSES)
    except (OSError, subprocess.TimeoutExpired) as exc:
        state["errors"].append("tasklist:" + type(exc).__name__)
    try:
        done = run([WSL_EXE, "-l", "-v"], capture_output=True, timeout=INTEROP_TIMEOUT_S)
        if done.returncode != 0:
            state["errors"].append("wsl_list_exit:%d" % done.returncode)
        state["distribution_state"] = wsl_list(done.stdout).get(DOCKER_DISTRO)
    except (OSError, subprocess.TimeoutExpired) as exc:
        state["errors"].append("wsl_list:" + type(exc).__name__)
    return state


def docker_verdict(state):
    reasons = list(state["errors"])
    if state["windows_processes"]:
        reasons.append("docker_desktop_running:" + ",".join(state["windows_processes"]))
    if state["distribution_state"] not in (None, "Stopped"):
        reasons.append("docker_desktop_distribution:" + str(state["distribution_state"]))
    return {"passed": not reasons, "reasons": reasons, **state}


def check(sample=sample_gpu, power=power_source, docker=docker_state):
    """The pre-flight check: GPU, power and Docker Desktop; met only if all three are."""
    started = time.time_ns()
    rows, error = sample()
    out = {"contract": CONTRACT, "started_unix_ns": started, "gpu": gpu_verdict(rows, error),
           "power": power_verdict(power()), "docker_desktop": docker_verdict(docker())}
    out["passed"] = all(out[k]["passed"] for k in ("gpu", "power", "docker_desktop"))
    out["finished_unix_ns"] = time.time_ns()
    return out


def summarize(rows):
    """The per-flight GPU record's summary (diagnostic; no criterion)."""
    gpu = [r for r in rows if r.get("kind") == "gpu"]
    power = [r for r in rows if r.get("kind") == "power"]
    states = Counter(r["pstate"] for r in gpu)
    clocks = [r["clocks.gr"] for r in gpu if r["clocks.gr"] is not None]
    mains = [any(e.get("type") == "Mains" and e.get("online") == "1" for e in (r.get("supplies") or {}).values())
             for r in power]
    return {"samples": len(gpu), "pstate_share": {k: round(v / len(gpu), 4) for k, v in sorted(states.items())} if gpu else {},
            "p8_samples": states.get(FORBIDDEN_STATE, 0),
            "clocks_gr_mhz": {"min": min(clocks), "median": statistics.median(clocks), "max": max(clocks)} if clocks else None,
            "below_lock_minimum": sum(1 for c in clocks if c < LOCK_MIN_MHZ),
            "clocks_mem_mhz": sorted({r["clocks.mem"] for r in gpu if r["clocks.mem"] is not None}),
            "pcie_gen": sorted({r["pcie.link.gen.gpucurrent"] for r in gpu if r["pcie.link.gen.gpucurrent"] is not None}),
            "power_samples": len(power), "mains_share": round(sum(mains) / len(mains), 4) if mains else None,
            "first_unix_ns": gpu[0]["unix_ns"] if gpu else None, "last_unix_ns": gpu[-1]["unix_ns"] if gpu else None}


class GpuRecorder:
    """`nvidia-smi` every 100 ms and the power source once a second, into one JSONL file, until `stop`."""

    def __init__(self, path, popen=None, power=None, covers=None):
        self.path, self.popen, self.power = Path(path), popen or subprocess.Popen, power or power_source
        self.covers = covers
        self.process = self.thread = self.stream = None
        self.rows, self.errors = [], []
        self.lock = threading.Lock()

    def start(self):
        self.stream = self.path.open("x", buffering=1)  # never another file: a record is written once
        self.process = self.popen(gpu_command(), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.thread = threading.Thread(target=self.read, name="p9-gpu-record", daemon=True)
        self.thread.start()

    def write(self, row):
        with self.lock:
            self.rows.append(row)
            self.stream.write(json.dumps(row, sort_keys=True) + "\n")

    def read(self):
        count = 0
        try:
            for line in self.process.stdout:
                row = parse_gpu_line(line)
                if row is None:
                    continue
                self.write(dict(row, kind="gpu", mono_ns=time.monotonic_ns(), unix_ns=time.time_ns()))
                if count % (1000 // PERIOD_MS) == 0:
                    self.write({"kind": "power", "mono_ns": time.monotonic_ns(), "unix_ns": time.time_ns(),
                                "supplies": self.power()})
                count += 1
        except Exception as exc:  # recorded; the flight goes on
            self.errors.append("read:" + type(exc).__name__ + ":" + str(exc)[:200])

    def stop(self):
        """Stops `nvidia-smi` and the reader, closes the file; returns the record (its file, SHA-256 and summary)."""
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(5)
                self.errors.append("nvidia_smi_killed")
        if self.thread is not None:
            self.thread.join(timeout=5)
        with self.lock:
            opened = self.stream is not None
            if opened:
                self.stream.close()
            rows = list(self.rows)
        return {"contract": RECORD_CONTRACT, "file": str(self.path), "sha256": digest(self.path) if opened else None,
                "period_ms": PERIOD_MS, "fields": list(GPU_FIELDS), "covers": self.covers, "errors": list(self.errors),
                "summary": summarize(rows)}
