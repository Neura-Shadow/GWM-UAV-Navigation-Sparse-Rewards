"""X1 (the V2 design §60): F-V2-13's shutdown guard in P9's runner and the Windows record (F-V2-14) in the sequencer.
Offline: no SITL, no Windows process; PowerShell and wslpath are fakes."""
import json
from pathlib import Path
import sys
import types

import pytest

P9 = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation")]
import p9_host_io as H  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_runner as R  # noqa: E402
import run_p9_block as B  # noqa: E402


# ---- F-V2-13 ----------------------------------------------------------------------------------------------------------
def stopping_runner(monkeypatch, controller=None):
    """A P9 runner at P3's shutdown after an abort in the start-up (r11 V2-D2): no console, no Gazebo handle, the
    namespace's process list faked; `stop` records the names it was asked to stop."""
    r = object.__new__(R.P9Runner)
    r.summary = {"p9": {}}
    r.console = r.capture = None
    r.scope, r.owned, r.stopped = "p9", [], []
    r.stop = lambda name, sig=None: r.stopped.append(name)
    if controller is not None:
        r.controller = controller
    monkeypatch.setattr(R.base, "namespace_processes", lambda: [])
    return r


def test_p3s_frozen_shutdown_crashes_on_the_class_attribute_before_the_controller_exists(monkeypatch):
    """The r11 V2-D2 failure, reproduced: P3's own shutdown on P9's runner raises before stopping anything."""
    r = stopping_runner(monkeypatch)
    assert R.P9Runner.controller == "p4" and "controller" not in vars(r)
    with pytest.raises(AttributeError, match="'str' object has no attribute 'poll'"):
        R.base.Runner.shutdown(r)
    assert r.stopped == []


def test_p9s_shutdown_stops_the_rest_before_the_controller_exists(monkeypatch):
    r = stopping_runner(monkeypatch)
    errors = r.shutdown()
    assert errors == [] and "ros-controller" not in r.stopped
    assert r.stopped == ["sensor-bridge", "sensor-adapter", "source-probe", "clock-bridge", "qgc-monitor", "dds-agent"]
    assert r.summary["p9"]["controller_at_shutdown"] == "not_started"
    assert "controller" not in vars(r) and r.controller == "p4"  # the class attribute is back for finalize


def test_p9s_shutdown_is_p3s_once_the_controller_runs(monkeypatch):
    class Running:
        def poll(self):
            return None
    process = Running()
    r = stopping_runner(monkeypatch, controller=process)
    assert r.shutdown() == [] and r.stopped[0] == "ros-controller" and r.controller is process
    assert r.summary["p9"]["controller_at_shutdown"] == "started"
    ended = stopping_runner(monkeypatch, controller=types.SimpleNamespace(poll=lambda: 0))
    assert ended.shutdown() == [] and "ros-controller" not in ended.stopped


def test_the_stand_in_is_removed_even_when_p3s_shutdown_raises(monkeypatch):
    r = stopping_runner(monkeypatch)
    r.summary = None  # the record cannot be written: the shutdown still runs
    monkeypatch.setattr(R.base, "namespace_processes", lambda: 1 / 0)
    with pytest.raises(ZeroDivisionError):
        r.shutdown()
    assert "controller" not in vars(r) and r.stopped[-1] == "dds-agent"


def test_only_p9s_runner_changes():
    """P3, P7 and P7-E keep their shutdown: P9's override is the only one, and it calls P3's."""
    source = Path(R.__file__).read_text()
    assert source.count("def shutdown(self):") == 1 and "return super().shutdown()" in source
    assert R.P9Flight.shutdown is R.P9Runner.shutdown and R.base.Runner.shutdown is R.p7r.P7P4Runner.shutdown


# ---- the Windows record (F-V2-14) -------------------------------------------------------------------------------------
CSV_HEADER = ['(PDH-CSV 4.0) (Coordinated Universal Time)(0)', r'\\HOST\PhysicalDisk(1 D:)\Avg. Disk sec/Write',
              r'\\HOST\PhysicalDisk(1 D:)\Avg. Disk sec/Read', r'\\HOST\PhysicalDisk(1 D:)\Current Disk Queue Length',
              r'\\HOST\Process(MsMpEng)\% Processor Time', r'\\HOST\Process(vmmem)\% Processor Time',
              r'\\HOST\Process(_Total)\% Processor Time', r'\\HOST\Process(vmmem)\IO Read Bytes/sec']


def write_csv(path, rows):
    lines = [",".join('"%s"' % c for c in CSV_HEADER)]
    lines += [",".join('"%s"' % c for c in row) for row in rows]
    Path(path).write_text("\n".join(lines) + "\n")


class FakeWindows:
    """PowerShell and wslpath: start writes the CSV where typeperf would, stop answers STOPPED."""

    def __init__(self, root, rows, refuse=False):
        self.root, self.rows, self.refuse, self.scripts = Path(root), rows, refuse, []

    def ps(self, script):
        self.scripts.append(script)
        if self.refuse:
            raise RuntimeError("powershell_exit:1")
        if "Start-Process" in script:
            write_csv(self.root / "win.csv", self.rows)
            return ["STARTED|4242|2026-12-12T13:34:57.0000000Z|C:\\Temp\\gwm-p9-windows\\x.csv", "END"]
        return ["STOPPED", "END"]

    def to_path(self, flag, path):
        return "D:\\counters.txt" if flag == "-w" else str(self.root / "win.csv")


def test_the_windows_record_starts_typeperf_and_copies_its_csv(tmp_path):
    rows = [["12/12/2026 13:35:00.000", "0.004", "0.120", "3", "1.5", "40", "300", "1000"],
            ["12/12/2026 13:35:01.000", "0.002", "0.010", "0", "0.5", "60", "300", "3000"]]
    fake = FakeWindows(tmp_path, rows)
    rec = H.WindowsRecorder(tmp_path / "p9-x.win-V2-D1-a1.csv", ps=fake.ps, to_path=fake.to_path, covers="c")
    rec.start()
    assert rec.pid == 4242 and rec.started_utc == "2026-12-12T13:34:57.0000000Z"
    assert "typeperf.exe" in fake.scripts[0] and "-si 1 -sc 1800 -f CSV" in fake.scripts[0]
    assert "'D:\\counters.txt'" in fake.scripts[0] and "'gwm-p9-windows'" in fake.scripts[0]
    out = rec.stop()
    assert "Get-Process -Id 4242" in fake.scripts[1] and "'typeperf'" in fake.scripts[1]
    assert "'2026-12-12T13:34:57.0000000Z'" in fake.scripts[1]  # only that typeperf: same PID, name and start time
    assert out["stop"] == "STOPPED" and out["errors"] == [] and out["covers"] == "c"
    assert out["sha256"] == H.digest(tmp_path / "p9-x.win-V2-D1-a1.csv")
    assert out["counters_sha256"] == H.digest(H.WIN_COUNTERS) and out["contract"] == H.WIN_CONTRACT
    s = out["summary"]
    assert s["samples"] == 2 and s["D_read_ms"]["max"] == 120.0 and s["D_read_ms_seconds_over_50"] == 1
    assert s["D_write_ms"]["mean"] == 3.0 and s["D_write_ms_seconds_over_20"] == 0 and s["D_queue"]["max"] == 3.0
    assert s["top_cpu_pct"] == [["vmmem", 50.0, 60.0], ["MsMpEng", 1.0, 1.5]]  # _Total left out
    assert s["defender_cpu_pct"]["max"] == 1.5 and s["top_io_read_bytes_s"] == [["vmmem", 2000.0, 3000.0]]
    assert s["C_write_ms"] is None  # a counter not in the CSV


def test_a_failed_windows_record_is_recorded_and_never_raises(tmp_path):
    fake = FakeWindows(tmp_path, [], refuse=True)
    rec = H.WindowsRecorder(tmp_path / "w.csv", ps=fake.ps, to_path=fake.to_path)
    with pytest.raises(RuntimeError):
        rec.start()
    out = B.win_stop(rec, "start:RuntimeError:powershell_exit:1")
    assert out["errors"] == ["start:RuntimeError:powershell_exit:1", "never_started"] and out["sha256"] is None
    unconfirmed = H.WindowsRecorder(tmp_path / "u.csv", ps=lambda s: ["no"], to_path=fake.to_path)
    with pytest.raises(RuntimeError, match="typeperf_start_unconfirmed"):
        unconfirmed.start()


def test_the_sequencer_records_windows_around_each_runtime_call(tmp_path, monkeypatch):
    fake = FakeWindows(tmp_path, [["12/12/2026 13:35:00.000", "0.004", "0.004", "0", "0", "1", "1", "1"]])
    monkeypatch.setattr(H, "powershell", fake.ps)
    monkeypatch.setattr(H, "wslpath", fake.to_path)
    seen = []

    def runtime(command, **kwargs):
        seen.append(len(fake.scripts))  # typeperf started before the runtime
        return types.SimpleNamespace(returncode=0, stdout="", stderr="")

    flight = B.v2_flights(M.schedule())[0]
    win = B.win_path(tmp_path / "p9-p9-v2-5-s.result.json")
    assert win(flight) == tmp_path / "p9-p9-v2-5-s.win-V2-D1-a1.csv"
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=lambda: {"passed": True}, win=win)
    assert seen == [1] and len(fake.scripts) == 2  # stopped after the runtime returned
    assert out["windows_record"]["sha256"] == H.digest(win(flight)) and out["windows_record"]["stop"] == "STOPPED"
    monkeypatch.setattr(H, "powershell", FakeWindows(tmp_path, [], refuse=True).ps)
    failed = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=lambda: {"passed": True},
                       win=lambda f: tmp_path / "other.csv")
    assert failed["windows_record"]["errors"][0].startswith("start:RuntimeError") and seen == [1, 2]  # the flight ran
    assert failed["runtime_exit_code"] == 0 and failed["windows_record"]["sha256"] is None
    assert B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime)["windows_record"] is None


def test_every_scope_records_windows_and_the_counters_are_bound():
    source = Path(B.__file__).read_text()
    assert "win = win_path(output)" in source and "sleep=sleep, io=io, load=load, win=win)" in source
    assert H.WIN_COUNTERS == P9 / "configs/p9_windows_counters.txt"
    assert "simulation/px4_gazebo_p9/configs/p9_windows_counters.txt" in M.p9_source_files()  # bound by the freeze
    lines = H.WIN_COUNTERS.read_text().splitlines()
    assert len(lines) == len(set(lines)) and all(line.startswith("\\") for line in lines)
    assert "\\PhysicalDisk(1 D:)\\Avg. Disk sec/Read" in lines and "\\Process(*)\\IO Read Bytes/sec" in lines
    assert H.WIN_CAP_SAMPLES >= 1800 and H.WIN_PERIOD_S == 1
