"""U2 (the U2 design `docs/v3_sim_p9_u2_design.md`, revision 2, approved; the V2 design §54): the flight's files in
memory, the copy back and its receipt, `evidence_lost` (FC-10) and FC-5 on the disk copy (amendment A-U2), C1's clock
check, the host-sleep check, the I/O record and the diagnostic's reading rules. Offline: no mount, simulator, Windows or
clock setting is touched (mounts, readings and queries are injected)."""
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time
import types

import pytest

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation")]
import p9_host_io as H  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_memory_run as MR  # noqa: E402
import p9_runner as R  # noqa: E402
import run_p9_block as B  # noqa: E402


def sha(data):
    return hashlib.sha256(data).hexdigest()


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value))


# ---- a memory run without a mount: the "memory" view and the covered disk folder are two folders ---------------------
class Rig:
    """`run` and `home` are what the flight sees (memory); `disk/...` is what the handles opened "before the mount"
    reach. The mount itself is a no-op."""

    def __init__(self, tmp_path, **kw):
        self.tmp = tmp_path
        self.run = tmp_path / "mem/uav/runs/20261212T000000Z-p9v2-V2-D3-abcd1234"
        self.home = tmp_path / "mem/home"
        self.lines, self.kills = [], []
        self.order = []
        kw.setdefault("processes", lambda: [])
        self.memory = MR.MemoryRun(self.run, self.home, mount=self.mount, check=lambda path, cap: None,
                                   opener=self.opener, kill=lambda pid, sig: self.kills.append((pid, sig)),
                                   out=lambda line, flush=True: self.lines.append(line), **kw)

    def disk(self, path):
        return self.tmp / "disk" / Path(path).relative_to(self.tmp / "mem")

    def opener(self, path):
        self.disk(path).mkdir(parents=True, exist_ok=True)
        return os.open(str(self.disk(path)), os.O_RDONLY | os.O_DIRECTORY)

    def mount(self, path, size):
        self.order.append(("mount", str(path), size))

    def fly(self, files):
        """Writes the flight's files in memory, then P3's finalize (artifacts and summary.json)."""
        for rel, data in files.items():
            (self.run / rel).parent.mkdir(parents=True, exist_ok=True)
            (self.run / rel).write_bytes(data)
        artifacts = [{"path": rel, "bytes": len(data), "sha256": sha(data)} for rel, data in sorted(files.items())]
        (self.run / "summary.json").write_text(json.dumps({"artifacts": artifacts, "finalized": True}))

    def receipt(self):
        return json.loads(MR.receipt_path(self.disk(self.run)).read_text())


FILES = {"p9/decision-ledger.jsonl": b'{"kind": "header"}\n', "timing-trace.jsonl": b"{}\n", "rosbag/b.db3": b"x" * 5000,
         "tmp/empty": b""}


def mounted(tmp_path, **kw):
    rig = Rig(tmp_path, **kw)
    rig.run.mkdir(parents=True)
    rig.memory.mount_all()
    rig.memory.run = rig.run  # the receipt goes beside the covered run: in the rig, that is disk/
    return rig


def finish(rig):
    rig.memory.run = rig.disk(rig.run)  # the receipt's path: beside the run on disk (runs/ is not mounted)
    status = rig.memory.finish()
    return status


def test_mounts_cover_the_run_and_the_home_log_folders_with_their_caps(tmp_path):
    rig = mounted(tmp_path)
    assert [o[1:] for o in rig.order] == [(str(rig.run), "4G")] + [(str(rig.home / rel), "256M") for rel in MR.HOME_TARGETS]
    assert MR.HOME_TARGETS == (".ros/log", ".gz/sim/log", ".gz/rendering", ".sdformat",
                               "Documents/QGroundControl Daily/Telemetry")
    assert (MR.RUN_CAP_BYTES, MR.LOG_CAP_BYTES, MR.COPY_LIMIT_S) == (4 << 30, 256 << 20, 300.0)
    described = rig.memory.describe()
    assert described["enabled"] and described["fs"] == "tmpfs" and len(described["mounts"]) == 6
    assert all(set(m) == {"path", "kind", "size", "cap_bytes"} for m in described["mounts"])  # no descriptors
    rig.memory.stop_peak.set()


def test_tmpfs_mount_command_and_the_cap_check(tmp_path, monkeypatch):
    calls = []
    MR.tmpfs_mount(tmp_path, "4G", run=lambda command, **kw: calls.append(command))
    assert calls == [["mount", "-t", "tmpfs", "-o", "size=4G,mode=0755", "tmpfs", str(tmp_path)]]
    with pytest.raises(RuntimeError, match="u2_mount_missing"):
        MR.check_tmpfs(str(tmp_path / "nowhere"), MR.RUN_CAP_BYTES)


def test_the_copy_back_is_verified_byte_for_byte_and_leaves_the_summary_alone(tmp_path):
    rig = mounted(tmp_path)
    rig.fly(FILES)
    (rig.home / ".ros/log/ros.log").write_text("log\n")
    before = sha((rig.run / "summary.json").read_bytes())
    assert finish(rig) == MR.VERIFIED
    assert sha((rig.run / "summary.json").read_bytes()) == before  # summary.json untouched
    disk = rig.disk(rig.run)
    for rel, data in FILES.items():
        assert (disk / rel).read_bytes() == data
    assert (disk / "summary.json").read_bytes() == (rig.run / "summary.json").read_bytes()
    receipt = rig.receipt()
    run = receipt["mounts"][0]
    assert receipt["status"] == "verified" and run["kind"] == "run" and run["problems"] == [] and run["done"]
    assert set(run["files"]) == set(FILES) | {"summary.json"} and run["summary_sha256"] == before
    entry = run["files"]["p9/decision-ledger.jsonl"]
    assert entry["fsynced"] and entry["memory_sha256"] == entry["disk_sha256"] == sha(FILES["p9/decision-ledger.jsonl"])
    home = [m for m in receipt["mounts"] if m["path"].endswith(".ros/log")][0]
    assert list(home["written"]) == ["ros.log"] and (rig.disk(rig.home) / ".ros/log/ros.log").read_text() == "log\n"
    # the status line comes after the receipt is on disk
    assert rig.lines == [MR.STATUS_PREFIX + "verified " + str(MR.receipt_path(disk))]


@pytest.mark.parametrize("damage, problem", [
    (lambda run: (run / "extra.txt").write_text("late"), "not_in_artifacts:extra.txt"),
    (lambda run: (run / "timing-trace.jsonl").write_text("changed"), "changed_after_finalize:timing-trace.jsonl"),
    (lambda run: (run / "rosbag/b.db3").unlink(), "missing:rosbag/b.db3"),
])
def test_any_missing_extra_or_changed_file_is_a_mismatch(tmp_path, damage, problem):
    rig = mounted(tmp_path)
    rig.fly(FILES)
    damage(rig.run)
    assert finish(rig) == "mismatch"
    assert problem in rig.receipt()["mounts"][0]["problems"]
    assert rig.lines == [MR.STATUS_PREFIX + "mismatch " + str(MR.receipt_path(rig.disk(rig.run)))]


def test_a_file_on_the_covered_disk_folder_is_a_mismatch(tmp_path):
    rig = mounted(tmp_path)
    rig.fly(FILES)
    (rig.disk(rig.run) / "written-to-disk").write_text("x")
    assert finish(rig) == "mismatch"
    assert "covered_disk_folder_not_empty:1" in rig.receipt()["mounts"][0]["problems"]


def test_no_summary_means_no_verified_copy(tmp_path):
    rig = mounted(tmp_path)
    (rig.run / "p9").mkdir()
    assert finish(rig) == "mismatch"


def test_the_copy_limit_gives_copy_timeout_and_prints_first(tmp_path, monkeypatch):
    rig = mounted(tmp_path, limit=0.3)
    rig.fly(FILES)
    release = threading.Event()
    monkeypatch.setattr(rig.memory, "copy_run", lambda m, state: release.wait(5))
    began = time.monotonic()
    assert finish(rig) == "copy_timeout"
    assert time.monotonic() - began < 3
    assert rig.lines[0] == MR.STATUS_PREFIX + "copy_timeout " + str(MR.receipt_path(rig.disk(rig.run)))
    assert rig.receipt()["status"] == "copy_timeout"
    release.set()


def test_residuals_end_before_the_copy_and_only_as_the_namespaces_init(tmp_path, monkeypatch):
    seen = []
    procs = [[(41, "gz", "S")], []]
    rig = mounted(tmp_path, processes=lambda: procs.pop(0) if procs else [], residual_wait=1.0)
    rig.fly(FILES)
    original = rig.memory.copy_all
    monkeypatch.setattr(rig.memory, "copy_all", lambda receipt: (seen.append(list(rig.kills)), original(receipt)))
    assert finish(rig) == MR.VERIFIED
    assert seen == [[(41, signal.SIGKILL)]]  # killed before the copy started
    assert rig.receipt()["residual_processes"]["found"] == [{"pid": 41, "comm": "gz", "state": "S"}]
    real = MR.MemoryRun(tmp_path / "x", tmp_path / "h")  # the real /proc scan: never outside a namespace's PID 1
    assert os.getpid() != 1 and real.end_residuals()["skipped"] == "not_the_namespace_init"


def test_a_receipt_that_cannot_be_written_still_reports(tmp_path):
    rig = mounted(tmp_path)
    rig.fly(FILES)
    MR.receipt_path(rig.disk(rig.run)).write_text("taken")  # the receipt is exclusive
    assert finish(rig) == "receipt_failed"
    assert rig.lines[0] == MR.STATUS_PREFIX + "receipt_failed " + str(MR.receipt_path(rig.disk(rig.run)))


def test_the_runner_mounts_before_the_flight_and_copies_after_finalize():
    source = Path(R.__file__).read_text()
    prep = source.index("def prepare_run(")
    assert source.index("self.run.mkdir(parents=True)", prep) < source.index("self.memory.mount_all()", prep) \
        < source.index('for name in ("tmp", "p4", "p9"):', prep)
    end = source.index("    def u2_copy_back(")
    block = source[source.index("def execute(self):"):end]
    assert block.index("self.finalize()") < block.index('code = 0 if self.summary["status"] == "passed" else 1') \
        < block.index("self.u2_copy_back()") < block.index("return code")
    assert "self.summary[" not in source[end:source.index("class P9Runner")]  # the copy never touches the summary


def test_the_runner_scope_and_its_memory_run():
    def init(scope, slot, item="V2-D3"):
        obj = types.SimpleNamespace(args=types.SimpleNamespace(p7_scope=scope, block=0, slot=slot, item=item))
        R.P9Flight.p7_init(obj)
        return obj
    assert init(M.V2_SCOPE, 3).memory_run and not init(M.V2_SCOPE, 3).diag
    one, two = init(M.DIAG_SCOPE, 1), init(M.DIAG_SCOPE, 2)
    assert one.diag and one.v2 and one.memory_run and two.diag and two.v2 and not two.memory_run
    a = R.parse(["--run", "--item", "V2-D3", "--scope", M.DIAG_SCOPE, "--slot", "2", "--manifest", "m",
                 "--authorization", "a", "--allow-simulated-flight"])
    assert (a.p7_scope, a.block, a.slot) == (M.DIAG_SCOPE, 0, 2)
    for extra in (["--slot", "3"], ["--slot", "0"], ["--block", "1", "--slot", "1"]):
        with pytest.raises(SystemExit):
            R.parse(["--run", "--item", "V2-D3", "--scope", M.DIAG_SCOPE, "--manifest", "m", "--authorization", "a"] + extra)


def test_frozen_files_stay_unchanged():
    """U2 changes P9 files only: P3's runner and the pinned owner keep their bound hashes (the P9 manifest's own check),
    and the ROS package is untouched."""
    assert M.owner_identity()["sha256"] == M.digest(M.P3_OWNER)
    for path in (REPO / "simulation/px4_gazebo/scripts/p3_runner.py", M.OWNER):
        assert "tmpfs" not in path.read_text() and "memory_run" not in path.read_text()
    assert not any("p9_memory_run" in p.read_text() for p in M.PACKAGE.rglob("*.py"))


# ---- the sequencer: the receipt, FC-10 and FC-5 on the disk copy ------------------------------------------------------
def copied_run(tmp_path, status="verified", ledger=b'{"kind": "header"}\n'):
    run = tmp_path / "runs/r1"
    (run / "p9").mkdir(parents=True)
    (run / "p9/decision-ledger.jsonl").write_bytes(ledger)
    (run / "summary.json").write_text(json.dumps({"p9": {"memory_run": {"enabled": True}}}))
    files = {rel: {"memory_sha256": sha((run / rel).read_bytes()), "disk_sha256": sha((run / rel).read_bytes()),
                   "fsynced": True, "bytes": 1} for rel in ("summary.json", "p9/decision-ledger.jsonl")}
    receipt = {"status": status, "run": str(run), "copy_s": 1.2, "peaks": {},
               "mounts": [{"kind": "run", "files": files, "problems": [], "bytes": 2}]}
    MR.receipt_path(run).write_text(json.dumps(receipt))
    return run, "P9 evidence: %s\n%s%s %s\n" % (run, MR.STATUS_PREFIX, status, MR.receipt_path(run))


def test_the_sequencer_verifies_the_receipt(tmp_path):
    run, stdout = copied_run(tmp_path)
    out = B.u2_copy_check(stdout, run)
    assert out["verified"] and out["receipt_sha256"] == M.digest(MR.receipt_path(run)) and out["files"] == 2
    assert B.u2_copy_check("", run)["problems"] == ["no_status_line"]
    (run / "p9/decision-ledger.jsonl").write_text("changed\n")
    assert B.u2_copy_check(stdout, run)["problems"] == ["hash_differs:p9/decision-ledger.jsonl"]
    run2, stdout2 = copied_run(tmp_path / "b", status="copy_timeout")
    assert B.u2_copy_check(stdout2, run2)["problems"][:2] == ["status_line:copy_timeout", "receipt_status:copy_timeout"]
    MR.receipt_path(run2).unlink()
    assert "no_receipt" in B.u2_copy_check(stdout2, run2)["problems"]


def runtime_printing(stdout):
    calls = []

    def runtime(command, **kwargs):
        calls.append(command)
        return types.SimpleNamespace(returncode=0, stdout=stdout, stderr="")
    return runtime, calls


def test_a_lost_copy_fails_the_flight_unevaluated_and_stops_the_sequence(tmp_path, monkeypatch):
    run, stdout = copied_run(tmp_path, status="mismatch")
    evaluated = []
    monkeypatch.setattr(B, "evidence", lambda mode, path, runner=None: evaluated.append(mode))
    runtime, _ = runtime_printing(stdout)
    flight = B.v2_flights(M.schedule())[2]
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, judge=lambda p: evaluated.append("judge"))
    c = out["classification"]
    assert c["validity"] == "valid" and c["outcome"] == "failed" and c["stop_reasons"][0].startswith("evidence_lost:")
    assert evaluated == [] and out["u2_copy"]["verified"] is False  # never evaluated
    assert B.p7eb.stopping_flight(out)
    rules = B.P9BlockRules(5)
    rules.after(flight, out)
    assert rules.stop.startswith("stop_rule:evidence_lost") and rules.replacements == []  # never replaced
    # no status line at all (killed, crashed, the guest failed): the same
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime_printing("P9 evidence: %s\n" % run)[0],
                    judge=lambda p: evaluated.append("judge"))
    assert out["classification"]["stop_reasons"] == ["evidence_lost:no_status_line"] and evaluated == []


def test_a_verified_copy_is_evaluated_and_dg2_needs_none(tmp_path, monkeypatch):
    run, stdout = copied_run(tmp_path)
    monkeypatch.setattr(B, "evidence", lambda mode, path, runner=None: types.SimpleNamespace(returncode=0, stderr=""))
    judged = []
    flight = B.v2_flights(M.schedule())[0]
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime_printing(stdout)[0],
                    judge=lambda p: judged.append(p) or {"validity": "valid", "stop_reasons": []})
    assert judged == [run] and out["u2_copy"]["verified"] and out["u2_copy"]["expected"]
    dg1, dg2 = B.diag_flights()
    assert (dg1["diag_run"], dg1["slot"], dg2["diag_run"], dg2["slot"]) == ("DG-1", 1, "DG-2", 2)
    assert B.memory_run_expected(M.DIAG_SCOPE, dg1) and not B.memory_run_expected(M.DIAG_SCOPE, dg2)
    assert all(B.memory_run_expected(s, flight) for s in (M.SCOPE, M.DRY_RUN, M.V2_SCOPE))
    out = B.fly_one(dg2, M.DIAG_SCOPE, "m", "a", run=runtime_printing("P9 evidence: %s\n" % run)[0],
                    judge=lambda p: {"validity": "valid", "stop_reasons": []})
    assert out["u2_copy"] == {"expected": False} and out["classification"]["stop_reasons"] == []


def test_fc5_checks_the_ledgers_disk_copy(tmp_path):
    run, _ = copied_run(tmp_path)
    ok, detail = B.ledger_disk_copy(run)
    assert ok and detail["applies"] and detail["ledger_sha256"] == M.digest(run / "p9/decision-ledger.jsonl")
    (run / "p9/decision-ledger.jsonl").write_text("differs\n")
    assert not B.ledger_disk_copy(run)[0]
    run2, _ = copied_run(tmp_path / "b", status="mismatch")
    assert not B.ledger_disk_copy(run2)[0]
    MR.receipt_path(run2).unlink()
    assert B.ledger_disk_copy(run2)[1]["error"].startswith("FileNotFoundError")
    (run2 / "summary.json").write_text(json.dumps({"p9": {"memory_run": {"enabled": False}}}))
    assert B.ledger_disk_copy(run2) == (True, {"applies": False})  # the run on disk (DG-2): as before U2
    source = Path(B.__file__).read_text()
    assert "stops.append(FC5_DISK)" in source and B.FAIL_CLOSED[-1] == "FC-10"


def test_a_failed_clock_or_host_sleep_check_starts_no_runtime(tmp_path):
    runtime, calls = runtime_printing("")
    flight = B.v2_flights(M.schedule())[0]
    ok = lambda: {"passed": True}  # noqa: E731
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=ok, clock=lambda: {"passed": False}, sleep=ok)
    assert calls == [] and out["not_started"] and out["classification"]["stop_reasons"] == ["clock_check_failed"]
    assert out["host_gpu_check"] == {"passed": True} and out["host_sleep_check"] is None
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=ok, clock=ok, sleep=lambda: {"passed": False})
    assert calls == [] and out["classification"]["stop_reasons"] == ["host_sleep_check_failed"]
    assert B.p7eb.stopping_flight(out)
    base, passed = B.host_baseline_check(tmp_path, gpu=ok, clock=ok, sleep=lambda: {"passed": False})
    assert not passed and set(base) == {"p9_host_gpu", "clock_check", "host_sleep_check"}
    assert B.host_baseline_check(tmp_path, gpu=ok, clock=ok, sleep=ok)[1]


def test_the_io_record_is_staged_then_copied_beside_the_result(tmp_path):
    rows = iter([{"mono_ns": i * 50_000_000, "unix_ns": 0, "vm": {"pswpin": 7, "pswpout": 3, "pgmajfault": i},
                  "mem": {"MemAvailable": 13_000_000 - i}, "psi": {"io_full": i * 10}, "disk": {}, "tick": 10000,
                  "wall_minus_mono_s": 0.0} for i in range(1000)])
    (tmp_path / "shm").mkdir()
    final = tmp_path / "p9-x.io-V2-D1-a1.jsonl"
    rec = H.IoRecorder(final, staging=tmp_path / "shm", sample=lambda: next(rows), period=0.01)
    rec.start()
    time.sleep(0.2)
    out = rec.stop()
    s = out["summary"]
    assert out["sha256"] == M.digest(final) and Path(out["staged"]).parent == tmp_path / "shm" and out["errors"] == []
    assert s["samples"] > 5 and s["pswpin_delta"] == 0 and s["pswpout_delta"] == 0 and s["paging"] is False
    assert s["tick_min"] == s["tick_max"] == 10000 and s["clock_steps_over_limit"] == 0
    assert B.io_path(tmp_path / "p9-x.result.json")({"layout": "V2-D1", "attempt": 1}) == final
    assert B.io_path(tmp_path / "p.result.json")({"layout": "V2-D3", "attempt": 1, "diag_run": "DG-2"}).name == \
        "p.io-DG-2-a1.jsonl"
    real = H.io_sample()  # the guest's own counters, read only
    assert {"pswpin", "pswpout"} <= set(real["vm"]) and "MemAvailable" in real["mem"]


# ---- C1's clock check and the host-sleep check ---------------------------------------------------------------------
def steady(step=0.0):
    return lambda: [(i * 0.05, 0.4 + (step if i >= 100 else 0.0)) for i in range(201)]


@pytest.mark.parametrize("state, tick, rows, reason", [
    ({"is-active": "inactive", "is-enabled": "masked"}, 10000, steady(), None),
    ({"is-active": "active", "is-enabled": "enabled"}, 10000, steady(), "timesyncd_active:active"),
    ({"is-active": "inactive", "is-enabled": "masked"}, 9861, steady(), "tick:9861"),
    ({"is-active": "inactive", "is-enabled": "masked"}, 10000, steady(0.5), "step_s:0.5000"),
    ({"is-active": "inactive", "is-enabled": "masked"}, 10010, steady(0.004), None),
])
def test_the_clock_check(state, tick, rows, reason):
    out = H.clock_check(timex=lambda: {"tick": tick, "freq_ppm": 0.0, "status": 0}, state=lambda: state, sample=rows)
    assert out["passed"] is (reason is None) and (reason is None or reason in out["reasons"])
    assert (H.TICK_NOMINAL, H.TICK_TOLERANCE, H.STEP_LIMIT_S, H.CLOCK_CHECK_S) == (10000, 10, 0.005, 10.0)


def test_the_clock_check_fails_closed_on_errors():
    def broken():
        raise OSError("no adjtimex")
    out = H.clock_check(timex=broken, state=lambda: {"is-active": "inactive"}, sample=steady())
    assert not out["passed"] and out["reasons"][0].startswith("clock_unreadable:OSError")
    assert H.read_timex()["tick"] > 0  # the real read: adjtimex with no mode bits (read only)


def test_the_host_sleep_check(tmp_path):
    (tmp_path / "state").mkdir()
    no_events = lambda since=None: ("2026-12-12T10:00:00.0000000Z", [])  # noqa: E731
    assert H.host_sleep_check(tmp_path, events=no_events, boot=lambda: "b1")["reasons"] == ["no_host_preparation_record"]
    prep = H.host_prep_record(clock=lambda: {"passed": True, "reasons": []}, events=no_events, boot=lambda: "b1")
    (tmp_path / "state/p9-host-prep-20261212T100000Z.json").write_text(json.dumps(prep))
    assert H.host_sleep_check(tmp_path, events=no_events, boot=lambda: "b1")["passed"]
    assert H.host_sleep_check(tmp_path, events=no_events, boot=lambda: "b2")["reasons"] == \
        ["guest_restarted_since_host_preparation"]
    woke = lambda since=None: ("now", [{"utc": "2026-12-12T11:00:00Z", "provider": "x", "id": 107}])  # noqa: E731
    assert H.host_sleep_check(tmp_path, events=woke, boot=lambda: "b1")["reasons"] == \
        ["host_power_events_since_host_preparation:1"]

    def unreadable(since=None):
        raise RuntimeError("powershell_exit:1")
    assert H.host_sleep_check(tmp_path, events=unreadable, boot=lambda: "b1")["reasons"][0].startswith(
        "host_sleep_unverifiable:RuntimeError")
    bad = dict(prep, clock_check={"passed": False})
    (tmp_path / "state/p9-host-prep-20261212T110000Z.json").write_text(json.dumps(bad))  # the latest counts
    assert "host_preparation_clock_check_not_met" in H.host_sleep_check(tmp_path, events=no_events, boot=lambda: "b1")["reasons"]


def test_windows_events_are_read_with_a_query_and_filtered_by_time():
    seen = []

    def run(command, **kw):
        seen.append(command)
        lines = ["NOW|2026-12-12T12:00:00.1234567Z", "EVENT|2026-12-12T02:50:18.0000000Z|Microsoft-Windows-Power-Troubleshooter|1",
                 "EVENT|2026-12-12T11:00:00.0000000Z|Microsoft-Windows-Kernel-Power|107", "END"]
        return types.SimpleNamespace(returncode=0, stdout="\r\n".join(lines).encode())
    now, found = H.windows_events("2026-12-12T10:00:00.0000000Z", run=run)
    assert now == "2026-12-12T12:00:00.1234567Z" and found == [{"utc": "2026-12-12T11:00:00.0000000Z",
                                                                  "provider": "Microsoft-Windows-Kernel-Power", "id": 107}]
    assert seen[0][0] == H.POWERSHELL and "-EncodedCommand" in seen[0]
    script = H.events_script("2026-12-12T10:00:00Z")
    assert "Get-WinEvent" in script and "NoMatchingEventsFound" in script and "Set-" not in script
    for provider, ids in H.POWER_EVENTS.items():
        assert provider in script and all(str(i) in script for i in ids)
    with pytest.raises(RuntimeError, match="event_query_incomplete"):
        H.windows_events(run=lambda c, **k: types.SimpleNamespace(returncode=0, stdout=b"NOW|x\r\n"))


# ---- the diagnostic: load, reading rules, authorization ------------------------------------------------------------
def sentinel_rows(stalls=()):
    """10 ms writes over 0..30 s; each stall (t0, t1) is one blocked write."""
    rows, t = [], 0.0
    while t < 30.0:
        stall = next((s for s in stalls if abs(s[0] - t) < 0.005), None)
        dur = (stall[1] - stall[0]) if stall else 0.00002
        rows.append((int(t * 1e9), int(dur * 1e9)))
        t += dur + 0.01
    return rows


def spans(gap=None):
    out, t = [], 1.0
    while t < 29.0:
        out.append(("clock_callback", t, t + 0.0005))
        t += (gap[1] - gap[0]) if gap and abs(t - gap[0]) < 0.003 else 0.004
    return out


def test_the_reading_rules():
    stall = (10.0, 10.3)
    rows = sentinel_rows([stall])
    found = H.sentinel_stalls(rows)
    assert len(found) == 1 and found[0][1] - found[0][0] == pytest.approx(0.3, abs=0.01)
    assert H.dg_reading("DG-1", rows, spans())["result"] == "effective"
    assert H.dg_reading("DG-1", rows, spans((found[0][0], found[0][0] + 0.22)))["result"] == "not_effective"
    assert H.dg_reading("DG-1", sentinel_rows(), spans())["result"] == "undetermined"
    assert H.dg_reading("DG-2", sentinel_rows(), spans())["result"] == "not_a_control"
    assert H.dg_reading("DG-2", rows, spans((found[0][0], found[0][0] + 0.22)))["result"] == "coupling_shown"
    assert H.dg_reading("DG-2", rows, spans())["result"] == "no_coupling"
    long_span = spans() + [("bag_write:/clock", 10.05, 10.12)]  # a span of 0.07 s overlapping the stall
    assert H.dg_reading("DG-1", rows, long_span)["result"] == "not_effective"
    outside = H.dg_reading("DG-1", sentinel_rows([(29.5, 29.8)]), [s for s in spans() if s[1] < 20])
    assert outside["result"] == "undetermined"  # a stall outside the controller window does not count
    assert H.overall("effective", "coupling_shown") == "u2_demonstrated"
    assert H.overall("effective", "no_coupling") == H.overall("undetermined", "coupling_shown") == "reported_operator_decides"
    assert H.dg0_reading(rows)["result"] == "stall_found" and H.dg0_reading(sentinel_rows())["result"] == "no_stall"
    assert (H.STALL_S, H.CONTROLLER_STALL_S, H.DG0_S, H.DG_CAP_S) == (0.2, 0.05, 300.0, 600.0)


def test_pressure_and_sentinel_write_new_files_and_stop_on_time(tmp_path):
    out = H.pressure(tmp_path, 0.3)
    names = sorted(p.name for p in tmp_path.iterdir())
    assert names == ["w1-bulk.bin"] + ["w2-lines-%d.jsonl" % i for i in range(1, 7)] and out["errors"] == []
    assert out["w1_bytes"] == (tmp_path / "w1-bulk.bin").stat().st_size > 0
    assert (H.W1_RATE, H.W1_SYNC_EVERY * H.W1_CHUNK / H.W1_RATE, H.W2_WRITERS, H.W2_RATE) == (16 << 20, 2.0, 6, 250)
    again = H.pressure(tmp_path, 0.1)  # never reuses a file: each writer refuses and records it
    assert len(again["errors"]) == 7 and all(e.startswith("FileExistsError") for e in again["errors"])
    got = H.sentinel(tmp_path / "s.jsonl", tmp_path / "rec.txt", 0.2)
    rows = H.read_sentinel(tmp_path / "rec.txt")
    assert got["writes"] == len(rows) > 5 and (tmp_path / "s.jsonl").stat().st_size == got["bytes"]


def test_the_diag_load_runs_outside_and_keeps_its_files(tmp_path):
    started = []

    class Proc:
        def __init__(self, command, **kw):
            started.append(command)
            self.returncode, self.code = None, None

        def poll(self):
            return self.returncode

        def terminate(self):
            self.returncode = 0

        def communicate(self, timeout=None):
            return '{"ok": 1}\n', ""
    (tmp_path / "shm").mkdir()
    load = B.DiagLoad("DG-1", tmp_path, tmp_path / "p.sentinel-DG-1.txt", 600, popen=Proc, staging=tmp_path / "shm")
    load.start()
    load.staged.write_text("1 2\n")
    out = load.stop()
    assert [c[3] for c in started] == ["sentinel", "pressure"] and started[0][2] == str(B.HOST_IO)
    assert out["pressure"] == {"ok": 1} and out["sentinel_record"]["sha256"] == M.digest(tmp_path / "p.sentinel-DG-1.txt")
    assert load.dir == tmp_path / "diag/p9-u2/DG-1" and load.dir.is_dir()
    with pytest.raises(FileExistsError):  # a second run of the same name never reuses the folder
        B.DiagLoad("DG-1", tmp_path, tmp_path / "q.txt", 600, popen=Proc, staging=tmp_path / "shm").start()


def test_the_diag_authorization_and_slots(tmp_path):
    sha_ = "s" * 64
    path = tmp_path / "auth.json"
    path.write_text(json.dumps(M.diag_authorization_template(sha_, "operator")))
    frozen = {"stage": M.V2_STAGE, "development": True}
    assert M.require_diag_authorization(path, sha_, frozen)["runs"] == ["DG-0", "DG-1", "DG-2"]
    for bad in ({"stage": None, "development": True}, {"stage": M.V2_STAGE, "development": False}):
        with pytest.raises(PermissionError):
            M.require_diag_authorization(path, sha_, bad)
    with pytest.raises(PermissionError):
        M.require_diag_authorization(path, "t" * 64, frozen)
    path.write_text(json.dumps(M.v2_authorization_template(sha_, "operator")))  # a V2 authorization is not one
    with pytest.raises(PermissionError):
        M.require_diag_authorization(path, sha_, frozen)
    assert M.diag_slot(1) == {"block": 0, "block_name": "U2-diag", "slot": 1, "scenario": "V2-D3", "run": "DG-1",
                              "memory_run": True}
    assert not M.diag_slot(2)["memory_run"] and M.DIAG_ITEM in M.v2_items()
    with pytest.raises(PermissionError):
        M.diag_slot(3)
    assert M.diag_result_path(tmp_path, sha_).name == "p9-p9-u2-diag-%s.result.json" % sha_
    assert M.diag_marker_path(tmp_path, sha_) != M.v2_marker_path(tmp_path, sha_)
    assert M.diag_dir(tmp_path, "DG-0") == tmp_path / "diag/p9-u2/DG-0"
    source = Path(B.__file__).read_text()
    assert source.index('result["dg0"] = run_dg0(output, root)') < source.index("p7eb.sequence(result, flights")
    assert "flights = []  # DG-1 and DG-2 are not flown (U2-j)" in source
    assert "replacements_allowed=not (dry or diag)" in source
