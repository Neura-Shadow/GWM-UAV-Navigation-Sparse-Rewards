"""U2's host baseline outside the flight's namespace (the U2 design `docs/v3_sim_p9_u2_design.md`, revision 2,
approved 2026-12-12; the V2 design §52-§54). Run by the sequencer, never inside a flight's namespace.

**Read-only towards the host.** Nothing here changes a Windows, WSL, clock or guest setting. It reads `/proc`, the
kernel's clock state (`adjtimex` with no mode bits), `systemctl is-active` and `is-enabled`, and Windows' System event
log through WSL's interop (`powershell.exe`, a query).

* **The clock check** (`clock_check`; design §9, decision U2-e). Host preparation, not an acceptance threshold:
  * `systemd-timesyncd` not active (C1: masked by the operator; the host is the guest's only time source);
  * the kernel's `tick` within `TICK_NOMINAL` ± `TICK_TOLERANCE` (10000 ± 10);
  * over `CLOCK_CHECK_S` (10 s) of samples, no step between the wall and the monotonic clock above `STEP_LIMIT_S`
    (5 ms).
* **The host-preparation record and the host-sleep check** (design §9, decision U2-d). The record
  (`state/p9-host-prep-<UTC>.json`, written once at the end of host preparation) holds the guest's `boot_id`, the
  Windows time, the latest Windows power event and the clock check. The check fails if:
  * there is no record, or its clock check failed;
  * the `boot_id` differs;
  * Windows logged a sleep, resume, wake, start, shutdown or unexpected restart after it (`POWER_EVENTS`);
  * the event log cannot be read.
  Then host preparation must be repeated.
* **The I/O record** (`IoRecorder`, U3; design §5, §10): every `IO_PERIOD_S` (50 ms), the guest's swap and paging
  counters, memory, pressure stall information, disk counters, `tick` and the wall-minus-monotonic offset, written to
  `/dev/shm` during the flight and copied to the state folder after the runtime returns. A diagnostic: it changes no
  criterion. `pswpin` and `pswpout` deltas of 0 prove that no page moved to or from swap.
* **The diagnostic's pressure and sentinel** (scope `p9-u2-diag` only; design §10, decisions U2-j, U2-k): `pressure`
  and `sentinel` run as their own processes, started and stopped by the sequencer. `dg_reading` applies the reading
  rules fixed before the run (U2-g).
"""
import argparse
import base64
import csv
import ctypes
import ctypes.util
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

CLOCK_CONTRACT = "p9-clock-check-v1"
SLEEP_CONTRACT = "p9-host-sleep-check-v1"
PREP_CONTRACT = "p9-host-prep-v1"
IO_CONTRACT = "p9-io-record-v1"
WIN_CONTRACT = "p9-windows-record-v1"
WIN_COUNTERS = Path(__file__).resolve().parents[1] / "configs" / "p9_windows_counters.txt"
WIN_FOLDER = "gwm-p9-windows"  # under Windows' TEMP (C:), not on D:
WIN_PERIOD_S = 1
WIN_CAP_SAMPLES = 1800  # typeperf's own end, 30 minutes, if the stop never comes
WIN_OVER_MS = (20, 50)
DIAG_CONTRACT = "p9-u2-diag-reading-v1"
STAGING = Path("/dev/shm")
CLOCK_CHECK_S = 10.0
CLOCK_PERIOD_S = 0.05
TICK_NOMINAL, TICK_TOLERANCE = 10000, 10
STEP_LIMIT_S = 0.005
TIMESYNCD = "systemd-timesyncd"
NOT_ACTIVE = ("inactive", "failed")
POWERSHELL = "/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe"
INTEROP_TIMEOUT_S = 60.0
POWER_EVENTS = {"Microsoft-Windows-Kernel-Power": (41, 42, 107), "Microsoft-Windows-Power-Troubleshooter": (1,),
                "Microsoft-Windows-Kernel-General": (12, 13)}
PREP_GLOB = "p9-host-prep-*.json"
IO_PERIOD_S = 0.05
VMSTAT_KEYS = ("pswpin", "pswpout", "pgmajfault", "nr_dirty", "nr_writeback", "pgscan_kswapd", "pgscan_direct",
               "allocstall_normal", "allocstall_movable")
MEMINFO_KEYS = ("MemAvailable", "Shmem", "SwapFree", "SwapTotal")
# ---- the diagnostic (design §10) ----
SENTINEL_PERIOD_S = 0.010
SENTINEL_LINE_BYTES = 120
STALL_S = 0.2  # a sentinel stall: P2's max_sample_gap_sim_s
CONTROLLER_STALL_S = 0.05  # the stall study's SPAN_FLOOR_S
W1_CHUNK = 1 << 20
W1_RATE = 16 << 20  # bytes per second: the depth recorder's appends (about 7 MB/s) at 2.3 times
W1_SYNC_EVERY = 32  # chunks: fdatasync every 2 s
W2_WRITERS, W2_RATE, W2_LINE_BYTES = 6, 250, 200  # as the §25 probe
DG0_S = 300.0
DG_CAP_S = 600.0


def digest(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


# ---- the clock ----------------------------------------------------------------------------------------------------
class Timex(ctypes.Structure):
    _fields_ = [("modes", ctypes.c_uint), ("offset", ctypes.c_long), ("freq", ctypes.c_long),
                ("maxerror", ctypes.c_long), ("esterror", ctypes.c_long), ("status", ctypes.c_int),
                ("constant", ctypes.c_long), ("precision", ctypes.c_long), ("tolerance", ctypes.c_long),
                ("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long), ("tick", ctypes.c_long),
                ("pad", ctypes.c_long * 20)]


_LIBC = None


def read_timex():
    """The kernel's clock state, read only (`adjtimex` with modes 0)."""
    global _LIBC
    if _LIBC is None:
        _LIBC = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
    t = Timex()
    if _LIBC.adjtimex(ctypes.byref(t)) < 0:
        raise OSError(ctypes.get_errno(), "adjtimex")
    return {"tick": int(t.tick), "freq_ppm": round(t.freq / 65536.0, 3), "status": int(t.status)}


def timesyncd_state(run=subprocess.run):
    out = {}
    for verb in ("is-active", "is-enabled"):
        done = run(["systemctl", verb, TIMESYNCD], capture_output=True, text=True, timeout=30)
        out[verb] = (done.stdout or "").strip() or ("exit:%d" % done.returncode)
    return out


def offset_samples(seconds=CLOCK_CHECK_S, period=CLOCK_PERIOD_S):
    """[(monotonic s, wall minus monotonic s)] every `period` for `seconds`."""
    rows, end = [], time.monotonic() + seconds
    while True:
        mono = time.monotonic()
        rows.append((mono, time.time() - mono))
        if mono >= end:
            return rows
        time.sleep(period)


def largest_step(rows):
    return max((abs(b[1] - a[1]) for a, b in zip(rows, rows[1:])), default=None)


def clock_check(timex=read_timex, state=timesyncd_state, sample=offset_samples):
    """C1's clock check (design §9): met only if all three hold; any error fails it."""
    out, reasons = {"contract": CLOCK_CONTRACT, "started_unix_ns": time.time_ns(), "limits": {
        "tick": [TICK_NOMINAL - TICK_TOLERANCE, TICK_NOMINAL + TICK_TOLERANCE], "step_s": STEP_LIMIT_S,
        "seconds": CLOCK_CHECK_S, "timesyncd_not_active": list(NOT_ACTIVE)}}, []
    try:
        out["timesyncd"] = state()
        if out["timesyncd"].get("is-active") not in NOT_ACTIVE:
            reasons.append("timesyncd_active:" + str(out["timesyncd"].get("is-active")))
    except Exception as exc:
        reasons.append("timesyncd_unreadable:" + type(exc).__name__)
    try:
        first = timex()
        rows = sample()
        last = timex()
        out["timex"] = {"first": first, "last": last}
        for t in (first, last):
            if abs(t["tick"] - TICK_NOMINAL) > TICK_TOLERANCE:
                reasons.append("tick:%d" % t["tick"])
                break
        step = largest_step(rows)
        out.update(samples=len(rows), largest_step_s=step)
        if step is None or len(rows) < 2:
            reasons.append("too_few_samples")
        elif step > STEP_LIMIT_S:
            reasons.append("step_s:%.4f" % step)
    except Exception as exc:
        reasons.append("clock_unreadable:" + type(exc).__name__ + ":" + str(exc)[:120])
    out.update(passed=not reasons, reasons=reasons, finished_unix_ns=time.time_ns())
    return out


# ---- host preparation and host sleep ---------------------------------------------------------------------------
def boot_id(path="/proc/sys/kernel/random/boot_id"):
    return Path(path).read_text().strip()


def powershell(script, run=subprocess.run):
    """Runs a read-only PowerShell query through WSL's interop; its stdout lines."""
    encoded = base64.b64encode(script.encode("utf-16-le")).decode()
    done = run([POWERSHELL, "-NoProfile", "-NonInteractive", "-EncodedCommand", encoded], capture_output=True,
               timeout=INTEROP_TIMEOUT_S)
    text = done.stdout.decode("utf-8", errors="replace") if isinstance(done.stdout, bytes) else (done.stdout or "")
    if done.returncode != 0:
        raise RuntimeError("powershell_exit:%d" % done.returncode)
    return [line.strip() for line in text.replace("\r", "").splitlines() if line.strip()]


def events_script(since_utc=None):
    ids = sorted({i for v in POWER_EVENTS.values() for i in v})
    providers = ",".join("'%s'" % p for p in POWER_EVENTS)
    wanted = " -or ".join("($_.ProviderName -eq '%s' -and @(%s) -contains $_.Id)" % (p, ",".join(map(str, v)))
                          for p, v in POWER_EVENTS.items())
    since = ("$f['StartTime'] = [DateTime]::Parse('%s', $null, [Globalization.DateTimeStyles]::RoundtripKind)"
             % since_utc) if since_utc else ""
    return ("$ErrorActionPreference = 'Stop'\n"
            "'NOW|' + [DateTime]::UtcNow.ToString('o')\n"
            "$f = @{LogName='System'; ProviderName=@(%s); Id=@(%s)}\n%s\n"
            "try { $e = @(Get-WinEvent -FilterHashtable $f -MaxEvents 500) } catch {\n"
            "  if ($_.FullyQualifiedErrorId -like 'NoMatchingEventsFound*') { $e = @() } else { throw } }\n"
            "$e | Where-Object { %s } | ForEach-Object { 'EVENT|{0}|{1}|{2}' -f "
            "$_.TimeCreated.ToUniversalTime().ToString('o'), $_.ProviderName, $_.Id }\n"
            "'END'\n") % (providers, ",".join(map(str, ids)), since, wanted)


def utc_key(text):
    """A sortable key for a round-trip UTC time (`...T..:..:..[.fffffff]Z`)."""
    found = re.match(r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})(?:\.(\d+))?", text or "")
    if not found:
        raise ValueError("not a UTC time: %r" % text)
    return found.group(1) + "." + (found.group(2) or "").ljust(7, "0")[:7]


def windows_events(since_utc=None, run=subprocess.run):
    """(Windows' UTC now, [power events newer than `since_utc`, newest first])."""
    lines = powershell(events_script(since_utc), run)
    if not lines or lines[-1] != "END" or not lines[0].startswith("NOW|"):
        raise RuntimeError("event_query_incomplete")
    events = []
    for line in lines[1:-1]:
        parts = line.split("|")
        if len(parts) == 4 and parts[0] == "EVENT":
            events.append({"utc": parts[1], "provider": parts[2], "id": int(parts[3])})
    if since_utc:
        events = [e for e in events if utc_key(e["utc"]) > utc_key(since_utc)]
    return lines[0][4:], sorted(events, key=lambda e: utc_key(e["utc"]), reverse=True)


def host_prep_record(clock=clock_check, events=windows_events, boot=boot_id):
    now, found = events()
    return {"contract": PREP_CONTRACT, "unix_ns": time.time_ns(), "windows_utc": now, "boot_id": boot(),
            "last_power_event": found[0] if found else None, "clock_check": clock(),
            "rule": "Host preparation is repeated after any host sleep, hibernation, wake or restart (U2-d)."}


def latest_host_prep(root):
    found = sorted((Path(root) / "state").glob(PREP_GLOB))
    return found[-1] if found else None


def host_sleep_check(root, events=windows_events, boot=boot_id):
    """The host-sleep check (design §9): the latest host-preparation record still holds."""
    out, reasons = {"contract": SLEEP_CONTRACT, "started_unix_ns": time.time_ns()}, []
    path = latest_host_prep(root)
    if path is None:
        reasons.append("no_host_preparation_record")
    else:
        try:
            prep = json.loads(path.read_text())
            out["prep"] = {"path": str(path), "sha256": digest(path), "windows_utc": prep.get("windows_utc"),
                           "boot_id": prep.get("boot_id")}
            if not (prep.get("clock_check") or {}).get("passed"):
                reasons.append("host_preparation_clock_check_not_met")
            out["boot_id"] = boot()
            if out["boot_id"] != prep.get("boot_id"):
                reasons.append("guest_restarted_since_host_preparation")
            now, found = events(prep.get("windows_utc"))
            out.update(windows_utc=now, events=found)
            if found:
                reasons.append("host_power_events_since_host_preparation:%d" % len(found))
        except Exception as exc:
            reasons.append("host_sleep_unverifiable:" + type(exc).__name__ + ":" + str(exc)[:160])
    out.update(passed=not reasons, reasons=reasons, finished_unix_ns=time.time_ns())
    return out


# ---- the I/O record (U3) ----------------------------------------------------------------------------------------
def read_keyed(path, keys):
    out = {}
    for line in Path(path).read_text().splitlines():
        parts = line.replace(":", " ").split()
        if len(parts) >= 2 and parts[0] in keys:
            out[parts[0]] = int(parts[1])
    return out


def read_psi():
    out = {}
    for kind in ("cpu", "memory", "io"):
        try:
            for line in Path("/proc/pressure/" + kind).read_text().splitlines():
                head, *fields = line.split()
                out[kind + "_" + head] = int(dict(f.split("=") for f in fields)["total"])
        except (OSError, KeyError, ValueError):
            pass
    return out


def read_disks():
    out = {}
    for line in Path("/proc/diskstats").read_text().splitlines():
        f = line.split()
        if len(f) >= 14 and re.fullmatch(r"sd[a-z]+", f[2]):
            out[f[2]] = [int(f[3]), int(f[7]), int(f[9]), int(f[11]), int(f[12]), int(f[13])]
    return out  # reads, writes, sectors written, in flight, io ms, weighted ms


def io_sample(timex=read_timex):
    mono = time.monotonic_ns()
    row = {"mono_ns": mono, "unix_ns": time.time_ns(), "vm": read_keyed("/proc/vmstat", VMSTAT_KEYS),
           "mem": read_keyed("/proc/meminfo", MEMINFO_KEYS), "psi": read_psi(), "disk": read_disks()}
    try:
        row["tick"] = timex()["tick"]
    except Exception:
        row["tick"] = None
    row["wall_minus_mono_s"] = row["unix_ns"] / 1e9 - mono / 1e9
    return row


def summarize_io(rows):
    """The flight's I/O summary (diagnostic): the swap deltas prove paging or its absence."""
    if not rows:
        return {"samples": 0}

    def delta(key):
        a, b = rows[0]["vm"].get(key), rows[-1]["vm"].get(key)
        return None if a is None or b is None else b - a
    gaps = [(b["mono_ns"] - a["mono_ns"]) / 1e9 for a, b in zip(rows, rows[1:])]
    steps = [abs(b["wall_minus_mono_s"] - a["wall_minus_mono_s"]) for a, b in zip(rows, rows[1:])]
    io_full = [b["psi"].get("io_full", 0) - a["psi"].get("io_full", 0) for a, b in zip(rows, rows[1:])]
    ticks = [r["tick"] for r in rows if r.get("tick") is not None]
    avail = [r["mem"].get("MemAvailable") for r in rows if r["mem"].get("MemAvailable") is not None]
    return {"samples": len(rows), "seconds": (rows[-1]["mono_ns"] - rows[0]["mono_ns"]) / 1e9,
            "pswpin_delta": delta("pswpin"), "pswpout_delta": delta("pswpout"),
            "paging": None if delta("pswpin") is None else bool(delta("pswpin") or delta("pswpout")),
            "pgmajfault_delta": delta("pgmajfault"), "largest_sample_gap_s": max(gaps, default=None),
            "io_full_total_us": sum(io_full), "io_full_largest_interval_us": max(io_full, default=None),
            "mem_available_min_kb": min(avail, default=None),
            "shmem_max_kb": max((r["mem"].get("Shmem", 0) for r in rows), default=None),
            "tick_min": min(ticks, default=None), "tick_max": max(ticks, default=None),
            "largest_clock_step_s": max(steps, default=None),
            "clock_steps_over_limit": sum(1 for s in steps if s > STEP_LIMIT_S)}


def stage_and_copy(staged, final):
    """Copies a record from `/dev/shm` to the state folder, exclusively and fsynced; returns its SHA-256. The staged copy
    stays (it ends with the VM)."""
    with open(staged, "rb") as src, open(final, "xb") as dst:
        shutil.copyfileobj(src, dst, 1 << 20)
        dst.flush()
        os.fsync(dst.fileno())
    return digest(final)


# ---- the Windows record (F-V2-14, the V2 design §60) ------------------------------------------------------------
def ps_quote(text):
    """A PowerShell single-quoted string."""
    return "'" + str(text).replace("'", "''") + "'"


def wslpath(flag, path, run=subprocess.run):
    done = run(["wslpath", flag, str(path)], capture_output=True, text=True, timeout=INTEROP_TIMEOUT_S)
    if done.returncode != 0 or not (done.stdout or "").strip():
        raise RuntimeError("wslpath_failed:%s" % flag)
    return done.stdout.strip()


def win_start_script(counters_win, name, period=WIN_PERIOD_S, cap=WIN_CAP_SAMPLES):
    """Starts typeperf hidden, writing a CSV under Windows' TEMP; prints its PID, start time and file."""
    return ("$ErrorActionPreference = 'Stop'\n"
            "$d = Join-Path ([IO.Path]::GetTempPath()) %s\n"
            "New-Item -ItemType Directory -Force -Path $d | Out-Null\n"
            "$o = Join-Path $d %s\n"
            "$cf = %s\n"
            "$a = '-cf \"' + $cf + '\" -si %d -sc %d -f CSV -o \"' + $o + '\" -y'\n"
            "$p = Start-Process -FilePath typeperf.exe -ArgumentList $a -WindowStyle Hidden -PassThru\n"
            "'STARTED|' + $p.Id + '|' + $p.StartTime.ToUniversalTime().ToString('o') + '|' + $o\n"
            "'END'\n") % (ps_quote(WIN_FOLDER), ps_quote(name), ps_quote(counters_win), int(period), int(cap))


def win_stop_script(pid, started_utc):
    """Stops that typeperf only (same PID, name and start time); prints STOPPED, GONE or OTHER."""
    return ("$ErrorActionPreference = 'Stop'\n"
            "$p = Get-Process -Id %d -ErrorAction SilentlyContinue\n"
            "if ($p -eq $null) { 'GONE' } "
            "elseif ($p.ProcessName -ne 'typeperf' -or $p.StartTime.ToUniversalTime().ToString('o') -ne %s) { 'OTHER' } "
            "else { Stop-Process -Id %d -Force; $p.WaitForExit(10000) | Out-Null; 'STOPPED' }\n"
            "'END'\n") % (int(pid), ps_quote(started_utc), int(pid))


def _number(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _stats(values, scale=1.0):
    values = [v * scale for v in values if v is not None]
    if not values:
        return None
    return {"n": len(values), "mean": round(sum(values) / len(values), 3), "max": round(max(values), 3),
            "min": round(min(values), 3)}


def summarize_windows_csv(path, top=5):
    """typeperf's CSV: D:'s and C:'s latency, D:'s queue and idle time, and the busiest processes by CPU and I/O."""
    with open(path, newline="", encoding="utf-8", errors="replace") as stream:
        rows = [row for row in csv.reader(stream) if row]
    if not rows:
        return {"samples": 0}
    header, data = rows[0], rows[1:]

    def column(index):
        return [_number(row[index]) if index < len(row) else None for row in data]

    def find(needle):
        return [i for i, name in enumerate(header) if i and name.endswith(needle)]

    out = {"samples": len(data), "columns": len(header) - 1, "first": data[0][0] if data else None,
           "last": data[-1][0] if data else None}
    for key, needle, scale in (("D_write_ms", "\\PhysicalDisk(1 D:)\\Avg. Disk sec/Write", 1000.0),
                               ("D_read_ms", "\\PhysicalDisk(1 D:)\\Avg. Disk sec/Read", 1000.0),
                               ("D_queue", "\\PhysicalDisk(1 D:)\\Current Disk Queue Length", 1.0),
                               ("D_idle_pct", "\\PhysicalDisk(1 D:)\\% Idle Time", 1.0),
                               ("D_read_bytes_s", "\\PhysicalDisk(1 D:)\\Disk Read Bytes/sec", 1.0),
                               ("C_write_ms", "\\PhysicalDisk(0 C:)\\Avg. Disk sec/Write", 1000.0)):
        found = find(needle)
        values = column(found[0]) if found else []
        out[key] = _stats(values, scale)
        if key in ("D_write_ms", "D_read_ms") and values:
            for limit in WIN_OVER_MS:
                out["%s_seconds_over_%d" % (key, limit)] = sum(1 for v in values if v is not None and v * scale > limit)
    for key, counter in (("cpu_pct", "% Processor Time"), ("io_read_bytes_s", "IO Read Bytes/sec"),
                         ("io_write_bytes_s", "IO Write Bytes/sec")):
        ranked = []
        for i, name in enumerate(header):
            if not i or "\\Process(" not in name or not name.endswith("\\" + counter):
                continue
            process = name.split("\\Process(", 1)[1].rsplit(")\\", 1)[0]
            if process in ("_Total", "Idle"):
                continue
            stats = _stats(column(i))
            if stats:
                ranked.append([process, stats["mean"], stats["max"]])
        out["top_" + key] = sorted(ranked, key=lambda r: (-r[1], r[0]))[:top]
    defender = find("\\Process(MsMpEng)\\% Processor Time")
    out["defender_cpu_pct"] = _stats(column(defender[0])) if defender else None
    return out


class WindowsRecorder:
    """F-V2-14 (the V2 design §60): Windows' disk, process, memory and Hyper-V counters every second by `typeperf`,
    started through WSL's interop before the runtime call and stopped after it returns. The CSV is written under
    Windows' TEMP (C:), then copied beside the result. Descriptive only: never a gate, never raises in `stop`."""

    def __init__(self, path, counters=WIN_COUNTERS, ps=None, to_path=None, covers=None):
        self.path, self.counters, self.covers = Path(path), Path(counters), covers
        self.ps = ps or powershell
        self.to_path = to_path or wslpath
        self.pid = self.started_utc = self.windows_file = self.staged = None
        self.errors = []

    def start(self):
        lines = self.ps(win_start_script(self.to_path("-w", self.counters),
                                         "p9-%d-%s" % (time.time_ns(), self.path.name.replace(".jsonl", ".csv"))))
        found = [line.split("|", 3) for line in lines if line.startswith("STARTED|")]
        if not found or len(found[0]) != 4 or not lines or lines[-1] != "END":
            raise RuntimeError("typeperf_start_unconfirmed")
        self.pid, self.started_utc, self.windows_file = int(found[0][1]), found[0][2], found[0][3]
        self.staged = Path(self.to_path("-u", self.windows_file))

    def stop(self):
        out = {"contract": WIN_CONTRACT, "covers": self.covers, "counters": str(self.counters),
               "counters_sha256": None, "period_s": WIN_PERIOD_S, "cap_samples": WIN_CAP_SAMPLES, "pid": self.pid,
               "started_utc": self.started_utc, "windows_file": self.windows_file,
               "staged": str(self.staged) if self.staged else None, "file": str(self.path), "sha256": None,
               "stop": None, "summary": None, "errors": list(self.errors)}
        try:
            out["counters_sha256"] = digest(self.counters)
        except Exception as exc:
            out["errors"].append("counters:" + type(exc).__name__)
        if self.pid is None:
            out["errors"].append("never_started")
            return out
        try:
            lines = self.ps(win_stop_script(self.pid, self.started_utc))
            out["stop"] = lines[0] if lines and lines[-1] == "END" else "unconfirmed"
        except Exception as exc:
            out["errors"].append("stop:" + type(exc).__name__ + ":" + str(exc)[:200])
        try:
            if self.staged is not None and self.staged.exists():
                out["sha256"] = stage_and_copy(self.staged, self.path)
                out["summary"] = summarize_windows_csv(self.path)
            else:
                out["errors"].append("no_csv")
        except Exception as exc:
            out["errors"].append("copy:" + type(exc).__name__ + ":" + str(exc)[:200])
        return out


class IoRecorder:
    """The I/O record every 50 ms into `/dev/shm`, then into the state folder."""

    def __init__(self, path, staging=None, sample=io_sample, period=IO_PERIOD_S, covers=None):
        self.path = Path(path)
        self.staged = Path(staging or STAGING) / ("p9-" + self.path.name)
        self.sample, self.period, self.covers = sample, period, covers
        self.stop_event, self.thread, self.stream = threading.Event(), None, None
        self.rows, self.errors = [], []

    def start(self):
        self.stream = self.staged.open("x", buffering=1)
        self.thread = threading.Thread(target=self.loop, name="p9-io-record", daemon=True)
        self.thread.start()

    def loop(self):
        while True:
            try:
                row = self.sample()
                self.rows.append(row)
                self.stream.write(json.dumps(row, sort_keys=True) + "\n")
            except Exception as exc:
                if len(self.errors) < 20:
                    self.errors.append("sample:" + type(exc).__name__ + ":" + str(exc)[:120])
            if self.stop_event.wait(self.period):
                return

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=5)
        sha = None
        if self.stream is not None:
            self.stream.close()
            try:
                sha = stage_and_copy(self.staged, self.path)
            except Exception as exc:
                self.errors.append("copy:" + type(exc).__name__ + ":" + str(exc)[:120])
        return {"contract": IO_CONTRACT, "file": str(self.path), "staged": str(self.staged), "sha256": sha,
                "period_s": self.period, "covers": self.covers, "errors": list(self.errors),
                "summary": summarize_io(self.rows)}


# ---- the diagnostic: pressure and sentinel (scope p9-u2-diag only) ------------------------------------------------
def pressure(directory, seconds, stop=None):
    """W1 and W2 (design §10) into new files in `directory`; returns the bytes written by each writer."""
    directory = Path(directory)
    stop = stop or threading.Event()
    end = time.monotonic() + seconds
    out = {"w1_bytes": 0, "w1_fdatasync_s_max": 0.0, "w2_bytes": [0] * W2_WRITERS, "errors": []}

    def w1():
        fd = os.open(str(directory / "w1-bulk.bin"), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        chunk, n, start = os.urandom(W1_CHUNK), 0, time.monotonic()
        try:
            while not stop.is_set() and time.monotonic() < end:
                os.write(fd, chunk)
                n += 1
                out["w1_bytes"] += len(chunk)
                if n % W1_SYNC_EVERY == 0:
                    t = time.monotonic()
                    os.fdatasync(fd)
                    out["w1_fdatasync_s_max"] = max(out["w1_fdatasync_s_max"], time.monotonic() - t)
                wait = start + n * W1_CHUNK / W1_RATE - time.monotonic()
                if wait > 0:
                    stop.wait(wait)
        finally:
            os.close(fd)

    def w2(k):
        line = ("x" * (W2_LINE_BYTES - 1) + "\n").encode()
        fd = os.open(str(directory / ("w2-lines-%d.jsonl" % (k + 1))), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        n, start = 0, time.monotonic()
        try:
            while not stop.is_set() and time.monotonic() < end:
                os.write(fd, line)
                n += 1
                out["w2_bytes"][k] += len(line)
                wait = start + n / W2_RATE - time.monotonic()
                if wait > 0:
                    stop.wait(wait)
        finally:
            os.close(fd)

    def guarded(fn, *a):
        try:
            fn(*a)
        except Exception as exc:
            out["errors"].append(type(exc).__name__ + ":" + str(exc)[:160])
    threads = [threading.Thread(target=guarded, args=(w1,), daemon=True)] + \
              [threading.Thread(target=guarded, args=(w2, k), daemon=True) for k in range(W2_WRITERS)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    out["total_bytes"] = out["w1_bytes"] + sum(out["w2_bytes"])
    return out


def sentinel(disk_file, record, seconds, stop=None):
    """One buffered line every 10 ms to `disk_file`; each write's start and duration (ns, CLOCK_MONOTONIC) into `record`
    (in /dev/shm)."""
    stop = stop or threading.Event()
    line = ("s" * (SENTINEL_LINE_BYTES - 1) + "\n").encode()
    fd = os.open(str(disk_file), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    n, start = 0, time.monotonic()
    with open(record, "x", buffering=1) as rec:
        try:
            while not stop.is_set() and time.monotonic() < start + seconds:
                t0 = time.monotonic_ns()
                os.write(fd, line)
                t1 = time.monotonic_ns()
                rec.write("%d %d\n" % (t0, t1 - t0))
                n += 1
                wait = start + n * SENTINEL_PERIOD_S - time.monotonic()
                if wait > 0:
                    stop.wait(wait)
        finally:
            os.close(fd)
    return {"writes": n, "bytes": n * len(line)}


def read_sentinel(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if len(parts) == 2:
            rows.append((int(parts[0]), int(parts[1])))
    return rows


def sentinel_stalls(rows, threshold=STALL_S):
    """[(t0, t1) s] where the sentinel was blocked: a write, or the gap from one write's end to the next's start, of
    `threshold` or more."""
    out = []
    for i, (start, dur) in enumerate(rows):
        if dur / 1e9 >= threshold:
            out.append((start / 1e9, (start + dur) / 1e9))
        if i:
            prev_end = (rows[i - 1][0] + rows[i - 1][1]) / 1e9
            if start / 1e9 - prev_end >= threshold:
                out.append((prev_end, start / 1e9))
    return sorted(out)


def read_trace(path):
    """The controller's spans [(operation, start s, end s)] from `timing-trace.jsonl` (CLOCK_MONOTONIC seconds)."""
    spans = []
    with open(path) as stream:
        for line in stream:
            r = json.loads(line)
            spans.append((r["operation"], r["start_wall_s"], r["end_wall_s"]))
    return spans


def controller_stalled(spans, starts, t0, t1, limit=CONTROLLER_STALL_S):
    """During [t0, t1]: a span of `limit` or more overlapping it, or a `clock_callback` start gap of `limit` or more
    overlapping it."""
    long_spans = [s for s in spans if s[1] < t1 and s[2] > t0 and s[2] - s[1] >= limit]
    gaps = [(a, b) for a, b in zip(starts, starts[1:]) if a < t1 and b > t0 and b - a >= limit]
    return {"stalled": bool(long_spans or gaps), "long_spans": [list(s) for s in long_spans[:10]],
            "clock_gaps": [[a, b] for a, b in gaps[:10]]}


def dg_reading(dg, sentinel_rows, spans):
    """The reading rules (design §10, U2-g; fixed before the run). An abort decides nothing."""
    starts = sorted(s[1] for s in spans if s[0] == "clock_callback")
    window = [starts[0], starts[-1]] if starts else None
    stalls = [s for s in sentinel_stalls(sentinel_rows) if window and s[0] < window[1] and s[1] > window[0]]
    during = [dict(interval=list(s), **controller_stalled(spans, starts, *s)) for s in stalls]
    coupled = any(d["stalled"] for d in during)
    if dg == "DG-1":
        result = "undetermined" if not stalls else "not_effective" if coupled else "effective"
    else:
        result = "not_a_control" if not stalls else "coupling_shown" if coupled else "no_coupling"
    return {"contract": DIAG_CONTRACT, "dg": dg, "result": result, "controller_window": window,
            "sentinel_stalls_in_window": len(stalls), "during": during,
            "limits": {"sentinel_stall_s": STALL_S, "controller_stall_s": CONTROLLER_STALL_S}}


def dg0_reading(sentinel_rows):
    stalls = sentinel_stalls(sentinel_rows)
    return {"contract": DIAG_CONTRACT, "dg": "DG-0", "result": "stall_found" if stalls else "no_stall",
            "sentinel_stalls": [list(s) for s in stalls[:50]], "count": len(stalls), "writes": len(sentinel_rows),
            "limits": {"sentinel_stall_s": STALL_S}}


def overall(dg1, dg2):
    if dg1 == "effective" and dg2 == "coupling_shown":
        return "u2_demonstrated"
    return "reported_operator_decides"


def changed_outside(since_ns, home=None, budget_s=60.0):
    """Files changed at or after `since_ns` under $HOME (the workspace `uav_autonomy` left out), /tmp and /var/tmp:
    whether anything from the flight's namespace reached the disk. Diagnostic; bounded by `budget_s`."""
    home = Path(home or Path.home())
    found, end, truncated = [], time.monotonic() + budget_s, False
    for top in (home, Path("/tmp"), Path("/var/tmp")):
        for here, dirs, names in os.walk(top):
            if time.monotonic() > end:
                truncated = True
                break
            if Path(here) == home:
                dirs[:] = [d for d in dirs if d != "uav_autonomy"]
            for name in names:
                try:
                    if os.lstat(os.path.join(here, name)).st_mtime_ns >= since_ns:
                        found.append(os.path.join(here, name))
                except OSError:
                    pass
    return {"files": sorted(found)[:200], "count": len(found), "truncated": truncated}


# ---- the command line (processes started by the sequencer) ------------------------------------------------------
def _stop_on_term():
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    return stop


def main(argv=None):
    parser = argparse.ArgumentParser(description="U2's host baseline (read-only), and the diagnostic's writers.")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("clock-check")
    h = sub.add_parser("host-prep", help="the host-preparation record, at the end of host preparation")
    h.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    s = sub.add_parser("host-sleep-check")
    s.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    p = sub.add_parser("pressure")
    p.add_argument("--dir", type=Path, required=True)
    p.add_argument("--seconds", type=float, required=True)
    t = sub.add_parser("sentinel")
    t.add_argument("--file", type=Path, required=True)
    t.add_argument("--record", type=Path, required=True)
    t.add_argument("--seconds", type=float, required=True)
    args = parser.parse_args(argv)
    if args.command == "clock-check":
        out = clock_check()
    elif args.command == "host-sleep-check":
        out = host_sleep_check(args.root)
    elif args.command == "host-prep":
        out = host_prep_record()
        path = args.root / "state" / ("p9-host-prep-%s.json" % time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()))
        with path.open("x") as stream:
            stream.write(json.dumps(out, indent=1, sort_keys=True) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
        out = {"path": str(path), "passed": out["clock_check"]["passed"], "clock_check": out["clock_check"]["reasons"],
               "boot_id": out["boot_id"], "last_power_event": out["last_power_event"]}
    elif args.command == "pressure":
        out = pressure(args.dir, args.seconds, _stop_on_term())
    else:
        out = sentinel(args.file, args.record, args.seconds, _stop_on_term())
    print(json.dumps(out, sort_keys=True), flush=True)
    return 0 if out.get("passed", True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
