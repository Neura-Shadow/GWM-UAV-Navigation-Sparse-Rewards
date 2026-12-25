"""P9 runtime supervisor: one P9 flight of an approved scenario (contract `p9-dynamic-fusion-v1` §2, §6, §8, §9).

**Reuse (B1).** The accepted P7-E runner is imported from its own file, unchanged, and through it the frozen P7 runner
and the accepted P5, P4 and P3 runners. These stay exactly as accepted:
* the P3 start-up and isolation, the PX4/Gazebo/QGC/DDS launch, the depth sensor stack, MC trace, shutdown and
  finalization;
* the accepted P4 controller command, whose executable and parameter files alone change;
* the D15 flight window (`P7Flight.run_controller`).

**P9 overrides only:**
* `p7_init`: the flight is one approved P9 scenario: a V3 scenario in a dry run, a V4 scenario in a block, a V2 world
  in the V2 flights (scope `p9-v2-5`, the V2 design `docs/v3_sim_p9_v2_plan.md`).
* `preconditions`: the P9 manifest, which re-verifies P8 `fe2a0c6e` and, inside it, P7-E, P7 and P3–P6; then either
  a block authorization of scope `p9-validation-32`, its consumption marker and the flight's slot in the approved
  schedule; or the V2 authorization of a V2 candidate, its marker and the V2 slot; or a dry-run approval naming this
  V3 scenario.
* `prepare_run`: run naming `…-p9-<scenario>-…` (dry runs `…-p9dry-…`, V2 `…-p9v2-…`); the accepted run-local configs, plus the
  two P9 parameter files; `p9/flight.json`.
* `prepare_world` (`p9_flight_assets`): the scenario world from the pinned PX4 `default.sdf` (static boxes and moving
  obstacles, **every contact topic under `<contact>`**, addendum F-CT-1 §5), V0b C3's composed vehicle model, the
  trajectory file, the obstacle system, and F2b's server configuration (the V2 design §17: the pinned `server.config`
  without the Magnetometer system). The world and the server configuration must equal the hashes the candidate
  binds, and the PX4 assets the V0b pins.
* `point_px4_at_world`: the run-local `gz_env.sh` points PX4's world and model folders, and Gazebo's server
  configuration, at the run. The obstacle system's module path and trajectory file are exported there, for Gazebo
  only (B4).
* `launch_p4_sensing`: the P9 truth observer, the lidar recorder (Recorder V2), the lidar bridge, then
  `p9_perception`. Nothing of the truth side is bridged to ROS.
* `p4_controller_command`: the accepted P4 command with `p9_control` from the P9 install, the bound parameters and the
  mode (`v2` for the V2 flights, else `transit`).
* `stop`: perception, then the lidar bridge, before the depth bridge; truth and the lidar recorder after the clock
  bridge, so both record through landing. Gazebo (N2, the V2 design §22): P3's stop, unchanged (SIGINT, the grace,
  then the kill). If Gazebo outlives the grace, its threads (`gz-hang-threads.json`) and a gdb backtrace
  (`gz-hang-gdb.txt`) are recorded before the kill. Its console log is copied into the run (`gz-server-console.log`)
  with its shutdown order. The records never change the stop or its outcome.
* `environment` and `launch` (F2b, findings F-HD-1, F-V2-6 and §10; the V2 design §17, replacing H1 of §14): PX4's
  own launch gets `P9_PX4_PARAMS` (`SENS_EN_MAGSIM` 1) as `PX4_PARAM_*` (PX4's `rcS` sets them after the parameter
  import, before `px4-rc.gzsim` starts `sensor_mag_sim`); EKF2 keeps PX4's defaults. After PX4 boots and before the
  first ROS process (the clock bridge), the parameters and EKF2's defaults are read back with `param show`, and
  `sensor_mag_sim` must run as the one magnetometer publishing; otherwise the flight stops.
* `execute`: the P8 sequence, with a `p9` block in the summary.
* U2 (the U2 design `docs/v3_sim_p9_u2_design.md`, approved 2026-12-12; the V2 design §54; `p9_memory_run`): in
  `prepare_run`, right after the run folder is created on disk, tmpfs is mounted over it (4 GiB) and over each
  home-folder log target (256 MiB each), inside the flight's own mount namespace, so the flight's files are in memory.
  After P3's `finalize`, the residual processes end and the files are copied back through handles opened before the
  mounts, fsynced, read back and checked against P3's artifact list, under a 300 s limit; the receipt
  `runs/<id>.u2-copy.json` and the status line `P9_U2_COPY <status> <receipt>` report it. The copy never changes
  `summary.json` or the exit code; the sequencer alone judges it (FC-10). Every scope uses it except the diagnostic's
  DG-2 (scope `p9-u2-diag`, slot 2), the control run on disk.
* `shutdown` (F-V2-13, the V2 design §59-§60): P3's shutdown, unchanged, made safe before the controller starts. P3
  asks `hasattr(self, "controller") and self.controller.poll() is None`; before the controller process exists,
  `controller` is the class attribute naming its kind (`"p4"`, as in the frozen P7 and P7-E runners), and `"p4".poll()`
  raised outside P3's per-step guards, so nothing was stopped before `finalize` (r11 V2-D2). For P3's call only, a
  stand-in whose `poll()` says "ended" takes the attribute's place, so P3 skips the controller's stop and stops the
  rest as usual; the class attribute is restored after. `p9.controller_at_shutdown` records which case it was.
"""
import argparse
import datetime
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import uuid

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
P7E = REPO / "simulation/px4_gazebo_p7e"
_spec = importlib.util.spec_from_file_location("p7e_runner_accepted", P7E / "scripts/p7e_runner.py")
p7er = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(p7er)  # the accepted P7-E runner; it loads the frozen P7 runner and the accepted runners
p7r, base, p4, p5r = p7er.p7r, p7er.base, p7er.p4, p7er.p5r
if str(P9 / "scripts") not in sys.path:
    sys.path.insert(0, str(P9 / "scripts"))

import p9_flight_assets as FA  # noqa: E402
import p9_manifest  # noqa: E402
import p9_memory_run  # noqa: E402
import p9_worlds  # noqa: E402
from p3_provenance import digest, strict_json  # noqa: E402

OWNER = p9_manifest.OWNER
p7er.OWNER = p7r.OWNER = p4.OWNER = p5r.OWNER = OWNER  # the receipt names the owner copy running as PID 1
SCOPES = (p9_manifest.SCOPE, p9_manifest.DRY_RUN, p9_manifest.V2_SCOPE, p9_manifest.DIAG_SCOPE)
SUMMARY_CONTRACT = "p9-runtime-summary-v1"
EVIDENCE_LINE = "P9 evidence: "
PY = ["/usr/bin/python3", "-s", "-P"]  # as the accepted probes: no user site or cwd, the sourced ROS path kept
P9_RUNTIME_ENV = {"GWM_ALLOW_P9_RUNTIME": "1", "GWM_P9_OWNED_NAMESPACE": "1"}
# F2b (findings F-HD-1, F-V2-6 and §10, docs/v3_sim_p9_heading_offset_findings.md; the V2 design §17, replacing H1 of
# §14): gz-sim 8's magnetometer and PX4's gz_bridge reverse the simulated field's declination, and PX4 v1.17's EKF2 always
# uses PX4's table (+3.4058 deg at the world), so the heading was 5.97 deg off truth, and no EKF2 parameter changes that.
# F2b makes the sensed field PX4's table: SENS_EN_MAGSIM 1 starts sensor_mag_sim (px4-rc.gzsim), which turns PX4's table
# at the ground-truth position by the ground-truth attitude, and the run's server.config has no Magnetometer system, so
# the gz magnetometer is silent. EKF2 keeps PX4's defaults, as in P3-P8 (the P2 reference lock needs the Auto mode).
P9_PX4_PARAMS = {"SENS_EN_MAGSIM": 1}
# Read back only. Under EKF2_DECL_TYPE 3 PX4 itself writes its table's declination into EKF2_MAG_DECL once the table
# exists (EKF2.cpp UpdateMagCalibration, findings §9: 3.4058 at this world), so either 0 or that value is PX4's own.
PX4_DEFAULTS = {"EKF2_DECL_TYPE": (3,), "EKF2_MAG_DECL": (0.0, 3.4058), "EKF2_MAG_TYPE": (0,)}
PX4_PARAM_TOLERANCE = 5e-5  # `param show` prints four decimals
MAGSIM_DEVICE_ID = 197388  # SensorMagSim.hpp line 81 (the gz bridge's magnetometer uses the same ID)
MAG_CHECK_ATTEMPTS, MAG_CHECK_WAIT_S = 10, 0.5
RUN_SERVER_CONFIG = "p9_gz_server.config"  # F2b: the run's copy, without the Magnetometer system
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
# N2 (the V2 design §21, §22): Gazebo's own console log, and a record of its threads when it outlives its grace.
GZ_LOG = Path.home() / ".gz/sim/log"
GZ_CONSOLE = "server_console.log"
GZ_LOG_WINDOW_S = 240.0  # a log that started this long after the run's start at most (§21)
RUN_GZ_CONSOLE, RUN_GZ_THREADS, RUN_GZ_GDB = "gz-server-console.log", "gz-hang-threads.json", "gz-hang-gdb.txt"
GDB_TIMEOUT_S = 60.0
GZ_EVENTS = (("signal", "Received signal"), ("sensors_stop", "SensorsPrivate::Stop"),
             ("render_stopped", "SensorsPrivate::RenderThread stopped"),
             ("main_loop_returned", "Shutting down gz-sim-server"),
             ("postupdate_exit", "Exiting postupdate worker thread"))
GZ_NORMAL_ORDER = ["signal", "sensors_stop", "render_stopped", "main_loop_returned", "postupdate_exit", "sensors_stop"]
SIGINT_BIT = 1 << (signal.SIGINT - 1)


def px4_param_env():
    """The `PX4_PARAM_*` variables PX4's rcS applies with `param set`."""
    return {"PX4_PARAM_" + name: str(value) for name, value in P9_PX4_PARAMS.items()}


def px4_param_value(text, name):
    """The value `param show NAME` printed (`x + NAME [i,j] : value`), or None."""
    found = re.search(r"\b" + re.escape(name) + r"\s+\[[-0-9,]+\]\s*:\s*(-?[0-9.]+)", ANSI.sub("", text))
    return float(found.group(1)) if found else None


def px4_readback_expected():
    """{name: accepted values}: the parameters P9 sets, and EKF2's defaults."""
    return dict({name: (value,) for name, value in P9_PX4_PARAMS.items()}, **PX4_DEFAULTS)


def px4_params_applied(values):
    return all(values.get(name) is not None and any(abs(values[name] - v) <= PX4_PARAM_TOLERANCE for v in accepted)
               for name, accepted in px4_readback_expected().items())


def px4_module_running(text):
    """`<module> status` prints `running` (ModuleBase::print_status) or `not running`."""
    text = ANSI.sub("", text)
    return re.search(r"\brunning\b", text) is not None and "not running" not in text


def sensor_mag_reading(text):
    """(instances, device ID, timestamp) from `listener sensor_mag -n 1`: `never published` is 0 instances; more than
    one prints `TOPIC: sensor_mag N instances`; one prints `TOPIC: sensor_mag` and the message (timestamp 0 or absent:
    advertised, not yet published)."""
    text = ANSI.sub("", text).replace("\r", "")
    if "never published" in text:
        return 0, None, None
    many = re.search(r"TOPIC: sensor_mag (\d+) instances", text)
    if many:
        return int(many.group(1)), None, None
    if not re.search(r"^TOPIC: sensor_mag$", text, re.M):
        return None, None, None
    device = re.search(r"^\s*device_id: (\d+)", text, re.M)
    stamp = re.search(r"^\s*timestamp: (\d+)", text, re.M)
    return 1, int(device.group(1)) if device else None, int(stamp.group(1)) if stamp else None


def magnetometer_settled(readings):
    """A second instance settles the check (it fails); so do two readings in a row of one instance with data."""
    if (readings[-1][0] or 0) > 1:
        return True
    return len(readings) >= 2 and all(r[0] == 1 and r[2] for r in readings[-2:])


def magnetometer_ok(running, readings):
    """`sensor_mag_sim` running, and the last two readings (MAG_CHECK_WAIT_S apart) each one instance of its device ID,
    the second newer: one magnetometer, still alone after a second publisher would have appeared."""
    last = readings[-2:]
    return bool(running and len(last) == 2 and all(r[0] == 1 and r[1] == MAGSIM_DEVICE_ID and r[2] for r in last)
                and last[1][2] > last[0][2])


def profile_for(item, dry, doc=None):
    """Contract §9: FULL_VALIDATION for the 5 reference flights, the dry runs and the V2 flights (the V2 design §2);
    SELECTIVE_RETENTION otherwise. A flight with a safety or integrity event is promoted afterwards by its assessment."""
    doc = doc or p9_manifest.schedule()
    full = dry or item in doc["reference_flights_full_validation"] or item in doc["v2"]
    return "FULL_VALIDATION" if full else "SELECTIVE_RETENTION"


def param_args(run):
    """The two bound parameter files, as the run holds them, with the hashes the candidate binds."""
    return ["--p9-stack-params", str(run / "p9_stack_params.json"),
            "--p9-stack-params-sha256", digest(P9 / p9_manifest.PARAM_FILES["stack"]),
            "--p9-impl-params", str(run / "p9_impl_params.json"),
            "--p9-impl-params-sha256", digest(P9 / p9_manifest.PARAM_FILES["impl"])]


# ---- N2: Gazebo's shutdown (the V2 design §22) ----------------------------------------------------------------------
def gz_console_open(pid, proc=Path("/proc")):
    """The `server_console.log` Gazebo holds open, or None."""
    try:
        fds = list((Path(proc) / str(pid) / "fd").iterdir())
    except OSError:
        return None
    for fd in fds:
        try:
            target = os.readlink(fd)
        except OSError:
            continue
        if target.endswith("/" + GZ_CONSOLE):
            return Path(target)
    return None


def gz_console_by_start(started_unix_s, logs=GZ_LOG):
    """The first Gazebo log (named by its local start time) that started within GZ_LOG_WINDOW_S of `started_unix_s`."""
    start = datetime.datetime.fromtimestamp(started_unix_s).replace(microsecond=0)
    end = start + datetime.timedelta(seconds=GZ_LOG_WINDOW_S)
    found = []
    for path in Path(logs).iterdir() if Path(logs).is_dir() else ():
        try:
            began = datetime.datetime.strptime(path.name[:19], "%Y-%m-%dT%H:%M:%S")
        except ValueError:
            continue
        if start <= began <= end and (path / GZ_CONSOLE).is_file():
            found.append((began, path / GZ_CONSOLE))
    return min(found)[1] if found else None


def gz_shutdown_order(text):
    """The GZ_EVENTS after the log's last "Received signal" line (repeated worker exits once); None without one."""
    start = text.rfind(GZ_EVENTS[0][1])
    if start < 0:
        return None
    names = {needle: name for name, needle in GZ_EVENTS}
    order = []
    for match in re.finditer("|".join(re.escape(needle) for _, needle in GZ_EVENTS), text[start:]):
        name = names[match.group(0)]
        if not (name == "postupdate_exit" and order and order[-1] == name):
            order.append(name)
    return order


def keep_gz_console(source, found_by, run):
    """Copy Gazebo's console log into the run, with its shutdown order."""
    if source is None or not Path(source).is_file():
        return {"source": str(source) if source else None, "found_by": found_by if source else None, "copied": None}
    dest = Path(run) / RUN_GZ_CONSOLE
    shutil.copyfile(source, dest)
    order = gz_shutdown_order(dest.read_text(errors="replace"))
    return {"source": str(source), "found_by": found_by, "copied": RUN_GZ_CONSOLE, "sha256": digest(dest),
            "bytes": dest.stat().st_size, "shutdown_order": order, "normal_order": order == GZ_NORMAL_ORDER}


def proc_status(text):
    return {key.strip(): value.strip() for key, _, value in (line.partition(":") for line in text.splitlines()) if key}


def has_sigint(mask):
    try:
        return bool(int(mask, 16) & SIGINT_BIT)
    except (TypeError, ValueError):
        return None


def gz_threads(pid, proc=Path("/proc")):
    """Each thread's id, name, state, wait channel and signal masks (and system call where readable)."""
    root = Path(proc) / str(pid)
    status = proc_status((root / "status").read_text())
    threads = []
    for tid in sorted(os.listdir(root / "task"), key=int):
        task = root / "task" / tid
        try:
            raw = (task / "stat").read_text()
            own = proc_status((task / "status").read_text())
            wchan = (task / "wchan").read_text().strip()
        except OSError:
            continue  # the thread ended meanwhile
        try:
            syscall = (task / "syscall").read_text().strip()
        except OSError as exc:
            syscall = "unreadable:" + type(exc).__name__
        threads.append({"tid": int(tid), "comm": raw[raw.index("(") + 1:raw.rindex(")")],
                        "state": raw.rsplit(")", 1)[1].split()[0], "wchan": wchan, "syscall": syscall,
                        "sig_blocked": own.get("SigBlk"), "sig_pending": own.get("SigPnd"),
                        "sigint_blocked": has_sigint(own.get("SigBlk")), "sigint_pending": has_sigint(own.get("SigPnd"))})
    return {"pid": int(pid), "monotonic_s": time.monotonic(), "shared_pending": status.get("ShdPnd"),
            "caught": status.get("SigCgt"), "ignored": status.get("SigIgn"),
            "sigint_shared_pending": has_sigint(status.get("ShdPnd")), "threads": threads}


def gdb_backtrace(pid, out, run=subprocess.run, which=shutil.which):
    """A backtrace of every thread, at most GDB_TIMEOUT_S; debuginfod off (nothing fetched from the network)."""
    gdb = which("gdb")
    if gdb is None:
        return {"ran": False, "reason": "gdb_not_found"}
    command = [gdb, "-nx", "-batch", "-iex", "set debuginfod enabled off", "-ex", "set pagination off",
               "-p", str(pid), "-ex", "thread apply all bt"]
    env = {"PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": str(Path.home()), "LANG": "C", "DEBUGINFOD_URLS": ""}
    began = time.monotonic()
    try:
        done = run(command, env=env, text=True, capture_output=True, timeout=GDB_TIMEOUT_S)
        text, code, timed_out = (done.stdout or "") + (done.stderr or ""), done.returncode, False
    except subprocess.TimeoutExpired as exc:
        parts = [p.decode(errors="replace") if isinstance(p, bytes) else p for p in (exc.stdout, exc.stderr) if p]
        text, code, timed_out = "".join(parts), None, True
    with Path(out).open("x") as stream:
        stream.write(text)
    # gdb exits 0 even when it cannot attach; its own lines tell (checked 2026-12-06, the V2 design §22).
    return {"ran": True, "command": command, "exit_code": code, "timed_out": timed_out,
            "seconds": round(time.monotonic() - began, 2), "file": Path(out).name, "sha256": digest(out),
            "attached": bool(re.search(r"\[Inferior \d+ \(process %d\) detached\]" % int(pid), text)),
            "attach_refused": "Could not attach to process" in text or "ptrace: Operation not permitted" in text}


def record_gz_hang(pid, run, threads=gz_threads, backtrace=gdb_backtrace):
    """Gazebo outlived its grace: its threads, then a backtrace. Never raises (the kill must follow)."""
    out = {"threads": None, "sigint_blocked_tids": None, "gdb": None, "errors": []}
    try:
        record = threads(pid)
        with (Path(run) / RUN_GZ_THREADS).open("x") as stream:
            stream.write(json.dumps(record, indent=1) + "\n")
        out["threads"] = {"file": RUN_GZ_THREADS, "sha256": digest(Path(run) / RUN_GZ_THREADS),
                          "count": len(record["threads"])}
        out["sigint_blocked_tids"] = [t["tid"] for t in record["threads"] if t["sigint_blocked"]]
    except Exception as exc:
        out["errors"].append("threads:" + type(exc).__name__ + ":" + str(exc)[:200])
    try:
        out["gdb"] = backtrace(pid, Path(run) / RUN_GZ_GDB)
    except Exception as exc:
        out["errors"].append("gdb:" + type(exc).__name__ + ":" + str(exc)[:200])
    return out


class ControllerNotStarted:
    """F-V2-13: stands in for the controller process during P3's shutdown when no controller process was started.
    `poll()` answers "already ended": there is nothing to stop."""
    pid = None

    def poll(self):
        return 0


class P9Flight(p7er.P7EFlight):
    """Mixed in before the accepted P7-E/P7 classes; the frozen D15 controller phase is inherited."""

    def shutdown(self):
        """F-V2-13 (the V2 design §60): P3's shutdown, unchanged. Before the controller process exists, `controller`
        is still the class attribute naming its kind, a string; for P3's call only, a stand-in replaces it."""
        placeholder = "controller" not in vars(self)
        if placeholder:
            self.controller = ControllerNotStarted()
        try:
            self.summary["p9"]["controller_at_shutdown"] = "not_started" if placeholder else "started"
        except Exception:  # the record never changes the shutdown
            pass
        try:
            return super().shutdown()
        finally:
            if placeholder:
                del self.controller

    def p7_init(self):
        a = self.args
        self.p7_scope, self.block, self.slot, self.item = a.p7_scope, a.block, a.slot, a.item
        self.dry = a.p7_scope == p9_manifest.DRY_RUN
        self.diag = a.p7_scope == p9_manifest.DIAG_SCOPE  # U2's diagnostic: a V2 flight of world V2-D3
        self.v2 = a.p7_scope == p9_manifest.V2_SCOPE or self.diag
        self.memory_run = p9_manifest.diag_slot(self.slot)["memory_run"] if self.diag else True  # DG-2: on disk
        self.memory = None
        self.spec_doc = FA.scenarios()
        self.scn = FA.scenario(self.item, self.spec_doc)
        expected = "v2" if self.v2 else "v3" if self.dry else "v4"
        if self.scn["kind"] != expected:
            raise ValueError("Scope %s flies %s scenarios, not %s" % (a.p7_scope, expected.upper(), self.item))
        self.scenarios = self.spec_doc
        self.p9_frozen = self.slot_record = self.marker = None

    # ---- preconditions ----------------------------------------------------------------------------------------
    def preconditions(self):
        missing = [key for key in base.GATES if os.environ.get(key) != "1"]
        if os.environ.get("GWM_ALLOW_SITL_COMMANDS") != "1" or not self.args.allow_simulated_flight:
            raise PermissionError("A P9 flight needs GWM_ALLOW_SITL_COMMANDS=1 and --allow-simulated-flight")
        if missing:
            raise ValueError("Missing explicit gates: " + ", ".join(missing))
        if os.getpid() != 1:
            raise ValueError("Owned private PID/network namespace required")
        interfaces = json.loads(subprocess.check_output(["ip", "-j", "link"], text=True))
        if {item["ifname"] for item in interfaces} != {"lo"}:
            raise ValueError("Owned private PID/network namespace required")
        lock = Path("/proc/1/fd/9").resolve()
        probe = os.open(lock, os.O_RDWR)
        try:
            base.fcntl.flock(probe, base.fcntl.LOCK_EX | base.fcntl.LOCK_NB)
            raise ValueError("Exclusive P1-P9 workspace lock is not held by this owner")
        except BlockingIOError:
            pass
        finally:
            os.close(probe)
        if shutil.disk_usage(self.root).free < self.validation["disk_reserve_bytes"]:
            raise ValueError("Disk reserve below the required 20 GiB")
        frozen, sha = p9_manifest.verify_current(self.root, self.args.manifest)  # P8, P7-E, P7 and P3-P6 inside
        if self.dry:
            authorization = p9_manifest.require_dry_run_approval(self.args.authorization, sha, frozen)
            if self.item not in authorization["items"]:
                raise PermissionError("The dry-run approval does not name " + self.item)
            approval = digest(self.args.authorization)
            done = [p for p in (self.root / "runs").glob("*-p9dry-*") if (p / "summary.json").exists()
                    and (strict_json(p / "summary.json").get("p9") or {}).get("dry_run_approval_sha256") == approval]
            if len(done) >= authorization["live_runs_max"]:
                raise PermissionError("Dry-run cap reached (%d/%d)" % (len(done), authorization["live_runs_max"]))
        elif self.diag:
            authorization = p9_manifest.require_diag_authorization(self.args.authorization, sha, frozen)
            marker = p9_manifest.diag_marker_path(self.root, sha)
            if not marker.exists() or strict_json(marker)["authorization_sha256"] != digest(self.args.authorization):
                raise PermissionError("U2 diagnostic authorization was not consumed by the P9 sequencer")
            self.slot_record = p9_manifest.diag_slot(self.slot)
            if self.slot_record["scenario"] != self.item:
                raise PermissionError("U2's diagnostic flies %s only" % self.slot_record["scenario"])
            self.marker = marker
        elif self.v2:
            authorization = p9_manifest.require_v2_authorization(self.args.authorization, sha, frozen)
            marker = p9_manifest.v2_marker_path(self.root, sha)
            if not marker.exists() or strict_json(marker)["authorization_sha256"] != digest(self.args.authorization):
                raise PermissionError("V2 authorization was not consumed by the P9 sequencer")
            self.slot_record = p9_manifest.v2_slot(self.slot)
            if self.slot_record["scenario"] != self.item:
                raise PermissionError("Slot %s of the V2 flights is not %s" % (self.slot, self.item))
            self.marker = marker
        else:
            if frozen["development"]:
                raise PermissionError("A development candidate never flies a P9 block")
            authorization = p9_manifest.require_authorization(self.args.authorization, self.block, sha)
            marker = p9_manifest.marker_path(self.root, self.block, sha)
            if not marker.exists() or strict_json(marker)["authorization_sha256"] != digest(self.args.authorization):
                raise PermissionError("Block authorization was not consumed by the P9 block sequencer")
            self.slot_record = p9_manifest.schedule_slot(self.block, self.slot)
            if self.slot_record["scenario"] != self.item:
                raise PermissionError("Slot %s of P9 block %s is not %s" % (self.slot, self.block, self.item))
            self.marker = marker
        if not base.p3_manifest.wsl_host():
            raise PermissionError("P9 runs only on the WSL D3D12 host")
        self.p9_frozen, self.p9_sha = frozen, sha
        return p9_manifest.runner_view(frozen), sha, authorization

    # ---- run directory and run-local inputs -----------------------------------------------------------------
    def prepare_run(self, frozen):
        label = ("-p9dry-" if self.dry else "-p9u2diag-" if self.diag else "-p9v2-" if self.v2 else "-p9-") + self.item
        self.run = self.root / "runs" / (time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()) + label + "-" + uuid.uuid4().hex[:8])
        self.run.mkdir(parents=True)
        if self.memory_run:  # U2: before anything of the flight is written; a failed mount stops here, nothing started
            self.memory = p9_memory_run.MemoryRun(self.run, Path.home())
            self.memory.mount_all()
        for name in ("tmp", "p4", "p9"):
            (self.run / name).mkdir()
        for name in ("p3_sensors.yaml", "p3_validation.yaml", "p3_sensor_bridge.yaml", "p3_fastdds.xml",
                     "p3_native_command_policy.json"):
            shutil.copyfile(p5r.SIM / "configs" / name, self.run / name)
        for name in ("p4_validation.yaml", "p4_scenarios.json"):
            shutil.copyfile(p5r.P4 / "configs" / name, self.run / name)
        local = strict_json(p5r.P4 / "configs/p4_avoidance.yaml")
        local["enabled"] = True  # P4 contract C4, as the accepted runners
        (self.run / "p4_avoidance.yaml").write_text(json.dumps(local, indent=2) + "\n")
        for name, rel in p9_manifest.PARAM_FILES.items():
            shutil.copyfile(P9 / rel, self.run / Path(rel).name)
        record = {"contract": "p9-flight-v1", "item": self.item, "kind": self.scn["kind"], "family": self.scn["family"],
                  "scope": self.p7_scope, "block": self.block, "slot": self.slot, "slot_record": self.slot_record,
                  "scenario_sha256": self.scn["sha256"], "world": p9_manifest.world_record(self.p9_frozen, self.item),
                  "specs": self.p9_frozen["specs"], "params": self.p9_frozen["params"],
                  "lidar_profile": profile_for(self.item, self.dry)}
        (self.run / "p9/flight.json").write_text(json.dumps(record, indent=2, sort_keys=True) + "\n")
        if self.dry:
            self.marker = self.run / "p9/dry-run-marker.json"
            self.marker.write_text(json.dumps({"contract": "p9-dry-run-marker-v1", "approval_sha256": digest(self.args.authorization),
                                               "item": self.item, "credit": False}) + "\n")

    # ---- world, vehicle and obstacles (B5, P9-C6, F-CT-1) ---------------------------------------------------------
    def prepare_world(self):
        worlds, _models, tree = p9_manifest.px4_gz_dirs(self.root)
        base_world = worlds / "default.sdf"
        if digest(base_world) != self.frozen["runtime"]["assets"]["Tools/simulation/gz/worlds/default.sdf"]:
            raise base.Abort("px4_default_world_differs_from_pinned_asset")
        bad = p9_manifest.asset_differences(tree)
        if bad:
            raise base.Abort("px4_assets_differ_from_v0b_pins:" + ",".join(bad[:4]))
        text, declaration = FA.world(self.scn, base_world.read_text(), self.spec_doc["envelope"])
        self.world_dir = self.run / "world"
        self.world_dir.mkdir()
        (self.world_dir / "default.sdf").write_text(text)
        models = self.run / "models"
        for rel, content in FA.vehicle_model().items():
            (models / rel).parent.mkdir(parents=True, exist_ok=True)
            (models / rel).write_text(content)
        if self.scn["obstacles"]:
            (self.world_dir / "obstacles.json").write_text(p9_worlds.trajectories(self.scn["obstacles"]))
            (self.world_dir / "systems").mkdir()
            shutil.copyfile(P9 / "gz/p9_obstacle_system.py", self.world_dir / "systems/p9_obstacle_system.py")
        (self.run / "p9_lidar_bridge.yaml").write_text(FA.bridge(strict_json(self.run / "p9_impl_params.json")))
        self.server_config = self.run / RUN_SERVER_CONFIG
        self.server_config.write_text(FA.server_config((tree / FA.SERVER_CONFIG).read_text()))  # F2b
        base.atomic_json(self.run / "p9/scenario.json", declaration, exclusive=True)
        self.declaration = declaration
        bound = p9_manifest.world_record(self.p9_frozen, self.item)
        vehicle = self.p9_frozen["worlds"]["vehicle"]
        got = {"world_sha256": digest(self.world_dir / "default.sdf"), "scenario_sha256": self.scn["sha256"],
               "trajectories_sha256": digest(self.world_dir / "obstacles.json") if self.scn["obstacles"] else None}
        model_files = {rel: digest(models / rel) for rel in vehicle["model_files_sha256"]}
        checks = {"world": got == bound, "vehicle_model": model_files == vehicle["model_files_sha256"],
                  "bridge": digest(self.run / "p9_lidar_bridge.yaml") == vehicle["bridge_sha256"],
                  "obstacle_system": not self.scn["obstacles"]
                  or digest(self.world_dir / "systems/p9_obstacle_system.py") == vehicle["obstacle_system_sha256"],
                  "server_config": digest(self.server_config) == self.p9_frozen["worlds"]["server_config_sha256"]}
        self.summary.update(scenario=declaration, generated_world_sha256=got["world_sha256"])
        self.summary["p9"]["world"] = {"generated": got, "bound": bound, "model_files_sha256": model_files,
                                       "server_config_sha256": digest(self.server_config), "checks": checks}
        if not all(checks.values()):
            raise base.Abort("p9_world_differs_from_the_bound_world:" + ",".join(k for k, v in checks.items() if not v))

    def point_px4_at_world(self):
        """PX4 sources rootfs/gz_env.sh before it starts Gazebo and spawns the vehicle from PX4_GZ_MODELS."""
        path = self.run / "rootfs/gz_env.sh"
        moving = bool(self.scn["obstacles"])
        text, pinned = FA.gz_env(path.read_text(), self.world_dir, self.run / "models",
                                 self.world_dir / "systems" if moving else None,
                                 self.world_dir / "obstacles.json" if moving else None,
                                 server_config=self.server_config)
        path.write_text(text)
        self.summary["px4_world"] = {"worlds_dir": str(self.world_dir), "sha256": digest(self.world_dir / "default.sdf"),
                                     "models_dir": str(self.run / "models"), "pinned_models_dir": pinned,
                                     "server_config": str(self.server_config),
                                     "server_config_sha256": digest(self.server_config),
                                     "gz_env_sha256": digest(path), "obstacle_system": moving}

    # ---- PX4's magnetometer (F2b) ---------------------------------------------------------------------------
    def environment(self, extra=None):
        env = super().environment(extra)
        if extra and "PX4_SIM_MODEL" in extra:  # PX4's own launch (the accepted P3 `px4_stack`) and no other
            env.update(px4_param_env())
        return env

    def launch(self, name, command, env, stop_method="SIGINT", grace=None, cwd=None):
        if name == "clock-bridge":  # PX4 has booted; nothing of ROS runs yet
            self.check_px4_magnetometer()
        return super().launch(name, command, env, stop_method, grace, cwd)

    def console_record(self, command, name=None):
        text = self.console.command(command)
        (self.run / ("console-" + (name or command.replace(" ", "_")) + ".txt")).write_text(text)
        return text

    def check_px4_magnetometer(self):
        """F2b at boot: `SENS_EN_MAGSIM` 1 and EKF2's defaults read back; `sensor_mag_sim` running; exactly one
        `sensor_mag` instance, with its device ID, publishing. A uORB instance appears at its publisher's first message
        (`sensor_mag_sim`'s and the gz bridge's alike, with the same device ID), so `sensor_mag` is read every
        MAG_CHECK_WAIT_S (at most MAG_CHECK_ATTEMPTS readings) until a second instance appears or two readings in a row
        show one instance with data; the second must be newer."""
        values = {name: px4_param_value(self.console_record("param show " + name), name) for name in px4_readback_expected()}
        self.summary["p9"]["px4_params"] = {"set": dict(P9_PX4_PARAMS), "accepted": px4_readback_expected(),
                                            "effective": values, "applied": px4_params_applied(values)}
        running = px4_module_running(self.console_record("sensor_mag_sim status"))
        readings = []
        for attempt in range(MAG_CHECK_ATTEMPTS):
            if attempt:
                time.sleep(MAG_CHECK_WAIT_S)
            text = self.console_record("listener sensor_mag -n 1", "listener_sensor_mag-%d" % (attempt + 1))
            readings.append(sensor_mag_reading(text))
            if magnetometer_settled(readings):
                break
        self.summary["p9"]["magnetometer"] = {
            "sensor_mag_sim_running": running, "readings": [list(r) for r in readings],
            "expected_device_id": MAGSIM_DEVICE_ID, "ok": magnetometer_ok(running, readings)}
        if not (self.summary["p9"]["px4_params"]["applied"] and self.summary["p9"]["magnetometer"]["ok"]):
            raise base.Abort("p9_px4_magnetometer_setup_not_applied")

    # ---- the P9 sensing side ------------------------------------------------------------------------------------
    def launch_p4_sensing(self):
        receipt = strict_json(self.root / p9_manifest.BUILD_RECEIPT)
        env = self.environment({"FASTRTPS_DEFAULT_PROFILES_FILE": str(self.run / "p3_fastdds.xml")})
        truth_env = dict(self.environment(), **P9_RUNTIME_ENV)
        obstacles = [x for o in self.scn["obstacles"] for x in ("--obstacle", o["id"])]
        contacts = [x for t in sorted(self.declaration["contact_topics"].values()) for x in ("--contact", t)]
        self.launch("p9-truth-observer", PY + [str(P9 / "validation/p9_truth_observer.py"), str(self.run),
                                               FA.WORLD_NAME, self.sensors["model"]] + obstacles + contacts, truth_env)
        self.launch("p9-lidar-recorder", PY + [str(P9 / "validation/p9_lidar_recorder.py"), str(self.run),
                                               "--profile", profile_for(self.item, self.dry)], truth_env)
        self.launch("p9-lidar-bridge", [base.PARAMETER_BRIDGE, "--ros-args", "-p",
                                        "config_file:=" + str(self.run / "p9_lidar_bridge.yaml")], env)
        lib = Path(receipt["install"]) / "gwm_dynamic_navigation/lib/gwm_dynamic_navigation"
        self.launch("p9-perception", [str(lib / "p9_perception"), "--config", str(self.run / "p4_avoidance.yaml"),
                                      "--sensors", str(self.run / "p3_sensors.yaml"), "--run-dir", str(self.run)]
                    + param_args(self.run) + ["--authorization-marker", str(self.marker), "--px4-prefix", "/px4_71"], env)

    def p4_controller_command(self, env):
        command, env = super().p4_controller_command(env)  # the accepted P4 command, unchanged
        receipt = strict_json(self.root / p9_manifest.BUILD_RECEIPT)
        lib = Path(receipt["install"]) / "gwm_dynamic_navigation/lib/gwm_dynamic_navigation"
        mode = ["--p9-mode", "v2" if self.v2 else "transit"]
        return [str(lib / "p9_control")] + command[1:] + param_args(self.run) + mode, env

    def stop(self, name, sig=signal.SIGINT):
        if name == "gazebo":
            return self.stop_gazebo(sig)
        if name == "sensor-bridge":
            base.Runner.stop(self, "p9-perception")  # the lidar and second depth subscriber stop before their sources
            base.Runner.stop(self, "p9-lidar-bridge")
        super().stop(name, sig)
        if name == "clock-bridge":
            base.Runner.stop(self, "p9-truth-observer")  # truth and the lidar record through landing
            base.Runner.stop(self, "p9-lidar-recorder")

    def stop_gazebo(self, sig):
        """N2 (the V2 design §22): P3's stop of Gazebo, unchanged (the signal, the grace, then the kill), with two
        records added. If Gazebo outlives its grace, its threads and a backtrace are recorded before the kill. Its
        console log, located while it runs, is copied into the run after it ends."""
        item = next((o for o in self.owned if o.name == "gazebo"), None)
        if item is None:
            return
        record = self.summary["p9"].setdefault("gazebo_shutdown", {"console_log": None, "hang": None, "errors": []})
        source = found_by = None
        try:  # the records never change the stop or its outcome
            source, found_by = gz_console_open(item.pid), "open_file"
            if source is None:
                source, found_by = gz_console_by_start(self.summary["started_unix_ns"] / 1e9), "start_time"
        except Exception as exc:
            record["errors"].append("console_log_locate:" + type(exc).__name__ + ":" + str(exc)[:200])
        try:
            if item.poll() is None:
                item.request_stop(sig)
                if not item.wait(item.record["grace_s"]):
                    try:
                        record["hang"] = record_gz_hang(item.pid, self.run)
                    finally:
                        item.force()
        finally:
            try:
                record["console_log"] = keep_gz_console(source, found_by, self.run)
            except Exception as exc:
                record["errors"].append("console_log_copy:" + type(exc).__name__ + ":" + str(exc)[:200])

    # ---- entry ----------------------------------------------------------------------------------------------
    def execute(self):
        self.world_dir = self.declaration = None
        frozen, sha, authorization = self.preconditions()
        self.frozen = frozen
        self.prepare_run(frozen)
        print(EVIDENCE_LINE + str(self.run), flush=True)
        approval = digest(self.args.authorization) if self.dry else None
        self.summary = {"schema_version": 1, "contract": SUMMARY_CONTRACT, "run_id": self.run.name,
                        "p3_kind": self.args.scope, "p4_scope": self.p4_scope, "gate": self.args.gate, "role": self.args.role,
                        "frozen_manifest_sha256": sha, "authorization_sha256": digest(self.args.authorization),
                        "started_unix_ns": time.time_ns(), "status": "incomplete", "failure": None, "identity": {},
                        "processes": [], "startup": {"milestones": [], "origin_monotonic_ns": None},
                        "native_command_policy": frozen["runtime"]["native_command_policy"],
                        "project_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=P9, text=True).strip(),
                        "isolation": "private user/mount/PID/network namespace, loopback only, exclusive workspace lock",
                        "flight_commands_possible": True, "finalized": False, "diagnostic_variant": None,
                        "acceptance_credit_possible": False, "p4_enabled_run_local": True,
                        **self.controller_summary(frozen),
                        "p9": {"contract": SUMMARY_CONTRACT, "p9_manifest_sha256": sha, "item": self.item,
                               "kind": self.scn["kind"], "family": self.scn["family"], "scope": self.p7_scope,
                               "block": self.block, "slot": self.slot, "v2": self.v2, "stage": self.p9_frozen.get("stage"),
                               "block_name": p9_manifest.V2_STAGE if self.v2 else p9_manifest.BLOCKS.get(self.block),
                               "p8_manifest_sha256": p9_manifest.P8_SHA256, "baselines": self.p9_frozen["baselines"],
                               "specs_canonical_sha256": self.p9_frozen["specs"]["canonical_sha256"],
                               "params": self.p9_frozen["params"], "lidar_profile": profile_for(self.item, self.dry),
                               "development": self.p9_frozen["development"], "dry_run": self.dry,
                               "dry_run_approval_sha256": approval,
                               "engineering_credit_possible": not (self.dry or self.v2),
                               "flight_record_sha256": digest(self.run / "p9/flight.json"), "world": None,
                               "memory_run": self.memory.describe() if self.memory else {"enabled": False},
                               "diag": self.slot_record.get("run") if self.diag else None}}
        self.sampler = base.ResourceSampler(self.run, self.owned, self.root)
        self.sampler.start()
        try:
            self.save()
            self.prepare_world()
            config = self.px4_stack(frozen)
            self.run_controller(config)
        except (Exception, KeyboardInterrupt) as exc:
            self.summary["status"] = "failed"
            self.summary["failure"] = type(exc).__name__ + ":" + str(exc)
            print("P9 stopped: " + self.summary["failure"], flush=True)
        finally:
            try:
                errors = self.shutdown()
            except Exception as exc:
                errors = ["shutdown_exception:" + type(exc).__name__ + ":" + str(exc)]
            self.summary["shutdown_errors"] = errors
            if errors and self.summary["status"] == "passed":
                self.summary["status"], self.summary["failure"] = "failed", "shutdown:" + errors[0]
            try:
                self.finalize()
            finally:
                code = 0 if self.summary["status"] == "passed" else 1  # before U2's copy, which never changes it
                print(json.dumps({"run_id": self.run.name, "status": self.summary["status"],
                                  "failure": self.summary["failure"]}), flush=True)
                self.u2_copy_back()
        return code

    def u2_copy_back(self):
        """U2 (the U2 design §6): after `finalize`, the copy back, the receipt and the status line; never raises, never
        touches the summary or the exit code."""
        if self.memory is None:
            return None
        try:
            return self.memory.finish()
        except Exception as exc:  # finish() never raises; this is the last guard
            print(p9_memory_run.STATUS_PREFIX + "copy_error " + str(p9_memory_run.receipt_path(self.run)), flush=True)
            print("P9 U2 copy failed: " + type(exc).__name__ + ":" + str(exc)[:200], flush=True)
            return "copy_error"


class P9Runner(P9Flight, p7r.P7P4Runner):
    controller = "p4"  # the accepted P4 runner and controller command underneath


def parse(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", action="store_true", required=True)
    parser.add_argument("--item", required=True, help="a P9 scenario id (V3 in a dry run, V4 in a block, V2 in p9-v2-5, "
                                                      "V2-D3 in p9-u2-diag)")
    parser.add_argument("--scope", choices=SCOPES, required=True)
    parser.add_argument("--block", type=int, default=0)
    parser.add_argument("--slot", type=int, default=0)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--authorization", type=Path, required=True)
    parser.add_argument("--allow-simulated-flight", action="store_true")
    a = parser.parse_args(argv)
    if a.scope == p9_manifest.DRY_RUN and (a.block or a.slot):
        parser.error("a dry run has no block or slot")
    if a.scope == p9_manifest.V2_SCOPE and (a.block or a.slot < 1):
        parser.error("a V2 flight has no block and needs its slot")
    if a.scope == p9_manifest.DIAG_SCOPE and (a.block or a.slot not in p9_manifest.DIAG_SLOTS):
        parser.error("U2's diagnostic has no block; its slot is 1 (DG-1) or 2 (DG-2)")
    if a.scope == p9_manifest.SCOPE and (a.block not in p9_manifest.BLOCKS or a.slot < 1):
        parser.error("a P9 block flight needs its block (1 or 2) and slot")
    role = "p9-%s-b%02d-s%03d-%s" % (a.scope, a.block, a.slot, a.item)
    # `variant` stays None: the accepted P3 runner reads args.variant as its diagnostic variant.
    return argparse.Namespace(run=True, controller="p4", item=a.item, p7_scope=a.scope, block=a.block, slot=a.slot,
                              gate="P9", role=role, manifest=a.manifest, authorization=a.authorization,
                              allow_simulated_flight=a.allow_simulated_flight, scope="flight", fixture=None,
                              scenario=a.item, variant=None)


def main(argv=None):
    return P9Runner(parse(argv)).execute()


if __name__ == "__main__":
    raise SystemExit(main())
