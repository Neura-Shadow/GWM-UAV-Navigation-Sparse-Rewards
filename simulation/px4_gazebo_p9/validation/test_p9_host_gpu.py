"""R3's host baseline (the V2 design §40): the pre-flight check, the per-flight GPU record, and how the sequencer and the
runner use them. Offline: no GPU, Windows or simulator is touched (every query is faked)."""
import json
from pathlib import Path
import sys
import types

import pytest

P9 = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(P9 / "scripts"), str(P9 / "validation")]
import p9_host_gpu as G  # noqa: E402
import p9_manifest as M  # noqa: E402
import p9_runner as R  # noqa: E402
import run_p9_block as B  # noqa: E402

LOCKED = "2026/12/12 11:35:43.409, P5, 1500, 810, 0, 10.9, 47, 4"


def rows(n=100, line=LOCKED):
    return [G.parse_gpu_line(line) for _ in range(n)]


class FakeSmi:
    """`nvidia-smi -lms 100` as a process: its lines, then the end of its output."""

    def __init__(self, lines):
        self.stdout, self.calls, self.code = iter(lines), [], None

    def __call__(self, command, **kwargs):
        self.calls.append(command)
        return self

    def poll(self):
        return self.code

    def terminate(self):
        self.code = 0

    def kill(self):
        self.code = -9

    def wait(self, timeout=None):
        return self.code


def supplies(tmp_path, ac="1"):
    for name, kind, field, value in (("AC1", "Mains", "online", ac), ("BAT1", "Battery", "status", "Charging")):
        (tmp_path / name).mkdir(parents=True, exist_ok=True)
        (tmp_path / name / "type").write_text(kind + "\n")
        (tmp_path / name / field).write_text(value + "\n")
    return tmp_path


def test_gpu_lines_follow_the_q1_harness_fields():
    row = G.parse_gpu_line(LOCKED)
    assert row["pstate"] == "P5" and row["clocks.gr"] == 1500.0 and row["pcie.link.gen.gpucurrent"] == 4.0
    assert G.parse_gpu_line("t, P5, 1500, 810, 0, 10.9, 47") is None and G.parse_gpu_line("garbage") is None
    assert G.parse_gpu_line("t, P8, [N/A], 405, 0, 5, 40, 1")["clocks.gr"] is None
    assert G.gpu_command()[0] == G.NVIDIA_SMI and G.gpu_command()[-2:] == ["-lms", "100"]
    assert ",".join(G.GPU_FIELDS) in G.gpu_command()[1]


def test_the_gpu_part_needs_no_p8_and_the_lock_minimum_throughout():
    assert G.gpu_verdict(rows())["passed"] and G.gpu_verdict(rows())["clocks_gr_min"] == 1500.0
    p8 = rows(99) + rows(1, "t, P8, 1500, 405, 0, 5, 40, 1")
    assert G.gpu_verdict(p8)["reasons"] == ["p8_samples:1"]
    low = rows(99) + rows(1, "t, P5, 1485, 810, 0, 9, 40, 4")
    assert G.gpu_verdict(low)["reasons"] == ["graphics_clock_below_lock_minimum:1"]
    unknown = rows(99) + rows(1, "t, P5, [N/A], 810, 0, 9, 40, 4")
    assert not G.gpu_verdict(unknown)["passed"]  # a clock that cannot be read is not at the lock
    assert G.gpu_verdict(rows(10))["reasons"] == ["too_few_samples"]
    assert G.gpu_verdict([], "nvidia_smi_not_started:OSError")["reasons"][0] == "nvidia_smi_not_started:OSError"
    assert G.LOCK_MIN_MHZ == 1500.0 and G.FORBIDDEN_STATE == "P8"


def test_sampling_reads_about_ten_seconds_then_stops_nvidia_smi():
    smi, t = FakeSmi([LOCKED + "\n"] * 500), iter(x * 0.1 for x in range(1000))
    got, error = G.sample_gpu(popen=smi, clock=lambda: next(t))
    assert error is None and 95 <= len(got) <= 101 and smi.code == 0

    def refuses(command, **kwargs):
        raise FileNotFoundError(command[0])
    assert G.sample_gpu(popen=refuses) == ([], "nvidia_smi_not_started:FileNotFoundError")


def test_power_needs_mains_online(tmp_path):
    on = G.power_source(supplies(tmp_path / "on"))
    assert on["AC1"] == {"type": "Mains", "online": "1"} and G.power_verdict(on)["passed"]
    off = G.power_source(supplies(tmp_path / "off", ac="0"))
    assert G.power_verdict(off)["reasons"] == ["not_on_mains_power"]
    assert G.power_source(tmp_path / "absent") is None
    assert G.power_verdict(None)["reasons"] == ["no_mains_supply_exposed"]


def wsl_bytes(docker_state="Stopped"):
    text = ("  NAME              STATE           VERSION\r\n* Ubuntu-24.04      Running         2\r\n"
            "  Ubuntu            Stopped         2\r\n  docker-desktop    %s         2\r\n" % docker_state)
    return text.encode("utf-16-le")


def interop(tasks=(), docker_state="Stopped", fail=None):
    calls = []

    def run(command, **kwargs):
        calls.append(command)
        if fail and fail in command[0]:
            raise OSError("interop")
        if command[0] == G.TASKLIST:
            out = "".join('"%s","%d","Console","5","10 K"\r\n' % (name, i) for i, name in enumerate(tasks, 100))
            return types.SimpleNamespace(returncode=0, stdout=out.encode())
        return types.SimpleNamespace(returncode=0, stdout=wsl_bytes(docker_state))
    return run, calls


def test_docker_desktop_must_be_stopped_on_windows_and_in_wsl():
    assert G.wsl_list(wsl_bytes()) == {"Ubuntu-24.04": "Running", "Ubuntu": "Stopped", "docker-desktop": "Stopped"}
    run, calls = interop(tasks=("explorer.exe", "docker.exe"))
    state = G.docker_verdict(G.docker_state(run))
    assert state["passed"] and state["windows_processes"] == [] and state["distribution_state"] == "Stopped"
    assert calls == [[G.TASKLIST, "/FO", "CSV", "/NH"], [G.WSL_EXE, "-l", "-v"]]  # read-only queries
    run, _ = interop(tasks=("Docker Desktop.exe", "com.docker.backend.exe"), docker_state="Running")
    assert G.docker_verdict(G.docker_state(run))["reasons"] == [
        "docker_desktop_running:Docker Desktop.exe,com.docker.backend.exe", "docker_desktop_distribution:Running"]
    run, _ = interop(fail="wsl.exe")
    assert G.docker_verdict(G.docker_state(run))["reasons"] == ["wsl_list:OSError"]  # an error fails closed


def test_the_check_is_met_only_when_all_three_are(tmp_path):
    good = dict(sample=lambda: (rows(), None), power=lambda: G.power_source(supplies(tmp_path)),
                docker=lambda: G.docker_state(interop()[0]))
    out = G.check(**good)
    assert out["passed"] and out["contract"] == G.CONTRACT and out["gpu"]["samples"] == 100
    assert not G.check(**dict(good, sample=lambda: (rows(99) + rows(1, "t, P8, 210, 405, 0, 5, 40, 1"), None)))["passed"]
    assert not G.check(**dict(good, power=lambda: None))["passed"]
    assert not G.check(**dict(good, docker=lambda: G.docker_state(interop(docker_state="Running")[0])))["passed"]


def test_the_recorder_writes_every_sample_and_the_power_once_a_second(tmp_path):
    smi = FakeSmi([LOCKED + "\n"] * 25 + ["t, P8, 210, 405, 0, 5, 40, 1\n"] * 5)
    path = tmp_path / "gpu.jsonl"
    rec = G.GpuRecorder(path, popen=smi, power=lambda: {"AC1": {"type": "Mains", "online": "1"}})
    rec.start()
    rec.thread.join(timeout=5)
    out = rec.stop()
    lines = [json.loads(x) for x in path.read_text().splitlines()]
    assert [x["kind"] for x in lines].count("gpu") == 30 and [x["kind"] for x in lines].count("power") == 3
    s = out["summary"]
    assert s["samples"] == 30 and s["p8_samples"] == 5 and s["pstate_share"] == {"P5": 0.8333, "P8": 0.1667}
    assert s["below_lock_minimum"] == 5 and s["clocks_gr_mhz"]["max"] == 1500.0 and s["mains_share"] == 1.0
    assert out["contract"] == G.RECORD_CONTRACT and out["file"] == "p9/gpu.jsonl" and out["errors"] == []
    assert smi.calls == [G.gpu_command()]
    with pytest.raises(FileExistsError):
        G.GpuRecorder(path, popen=smi).start()  # a record is never overwritten


def test_a_recorder_that_never_started_still_stops():
    out = G.GpuRecorder(Path("/nonexistent/dir/gpu.jsonl")).stop()
    assert out["summary"]["samples"] == 0 and out["errors"] == []


# ---- the sequencer --------------------------------------------------------------------------------------------------
def test_a_failed_pre_flight_check_flies_nothing_and_stops(tmp_path):
    calls = []

    def runtime(command, **kwargs):
        calls.append(command)
        return types.SimpleNamespace(returncode=0, stdout="", stderr="")

    flight = B.v2_flights(M.schedule())[0]
    failed = {"passed": False, "gpu": {"reasons": ["p8_samples:3"]}}
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=lambda: failed)
    assert calls == [] and out["not_started"] and out["run"] is None and out["host_gpu_check"] == failed
    assert out["classification"]["stop_reasons"] == ["host_gpu_check_failed"]
    assert B.p7eb.stopping_flight(out)  # the accepted rules stop the sequence on it
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime, pre=lambda: {"passed": True})
    assert len(calls) == 1 and out["host_gpu_check"] == {"passed": True} and "not_started" not in out
    out = B.fly_one(flight, M.V2_SCOPE, "m", "a", run=runtime)
    assert len(calls) == 2 and out["host_gpu_check"] is None  # without `pre`, as before R3


def test_the_sequencer_checks_before_consuming_and_before_each_v2_flight():
    source = Path(B.__file__).read_text()
    head = source.index("host = p7e_host.check(root, len(flights))")
    assert source.index('host["p9_host_gpu"] = p9_host_gpu.check()', head) < source.index("consume_v2", head)
    assert "pre = p9_host_gpu.check if v2 else None" in source and "pre=pre)" in source


# ---- the runner -----------------------------------------------------------------------------------------------------
def gpu_runner(tmp_path, v2=True):
    r = object.__new__(R.P9Runner)
    r.run, r.v2 = tmp_path / "run", v2
    (r.run / "p9").mkdir(parents=True)
    r.summary = {"p9": {"gpu_record": None}}
    return r


def test_the_runner_records_the_gpu_through_a_v2_flight_and_stops_it_before_shutdown(tmp_path, monkeypatch):
    smi = FakeSmi([LOCKED + "\n"] * 20)
    monkeypatch.setattr(R.p9_host_gpu, "GpuRecorder", lambda path, real=G.GpuRecorder: real(path, popen=smi))
    order = []
    monkeypatch.setattr(R.p7er.P7EFlight, "shutdown", lambda self: order.append("p3_shutdown") or [], raising=False)
    r = gpu_runner(tmp_path)
    r.start_gpu_record()
    r.gpu_recorder.thread.join(timeout=5)
    original = r.stop_gpu_record
    r.stop_gpu_record = lambda: order.append("gpu_stop") or original()
    assert r.shutdown() == [] and order == ["gpu_stop", "p3_shutdown"]
    rec = r.summary["p9"]["gpu_record"]
    assert rec["summary"]["samples"] == 20 and rec["summary"]["p8_samples"] == 0 and (r.run / "p9/gpu.jsonl").exists()
    r = gpu_runner(tmp_path / "dry", v2=False)
    r.start_gpu_record()
    assert r.gpu_recorder is None and not (r.run / "p9/gpu.jsonl").exists()  # V2 flights only


def test_a_recorder_that_cannot_start_never_fails_the_flight(tmp_path, monkeypatch):
    def refuses(command, **kwargs):
        raise FileNotFoundError(command[0])
    monkeypatch.setattr(R.p9_host_gpu, "GpuRecorder", lambda path, real=G.GpuRecorder: real(path, popen=refuses))
    r = gpu_runner(tmp_path)
    r.start_gpu_record()
    rec = r.summary["p9"]["gpu_record"]
    assert r.gpu_recorder is None and rec["errors"][0].startswith("start:FileNotFoundError")
    r.stop_gpu_record()  # nothing to stop
