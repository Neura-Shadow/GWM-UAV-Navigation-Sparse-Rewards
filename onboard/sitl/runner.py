"""One M4A flight or ground rehearsal: the simulator on one side, the sealed onboard computer on the other (P10-M4A).

It is started by `run.sh`, and imports P9's accepted runner unchanged, as P9 imports P7-E's. PX4, Gazebo, the ground station,
the sensor bridges, the truth and lidar recorders, the memory-backed run and the order of the shutdown all stay P9's. Only this
differs (scope amendment §4.3):
* the DDS agent and the onboard runtime run in the sealed side (`box.py`), behind the virtual cable (`cable.py`);
* the depth recorder runs in place of P3's depth adapter, and P9's perception and control do not run;
* PX4 looks for the agent at the other end of the cable, and lands in place when it no longer hears the runtime;
* the ground station can be left out, and a flight has one of five expected endings (`evaluate.py`).
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "tools"), str(HERE.parents[1] / "simulation/px4_gazebo_p9/scripts")]
import box  # noqa: E402
import cable  # noqa: E402
import candidate  # noqa: E402
import limits  # noqa: E402
import p9_runner as accepted  # noqa: E402  (P9's runner, unchanged)

base, FA, p9_manifest = accepted.base, accepted.FA, accepted.p9_manifest
digest, strict_json = accepted.digest, accepted.strict_json
for module in (accepted, accepted.p7er, accepted.p7r, accepted.p4, accepted.p5r):
    module.OWNER = candidate.OWNER  # the ground station checks the file that runs as the first process
NETWORK = HERE.parent / "configs/network_fastdds.xml"
SIDE = "onboard-side"
FAULT_AFTER_M, CUT_S, REHEARSE_S, SETTLE_S = 2.0, 3.0, 30, 5.0
LANDING_S, RUNTIME_END_S, SIDE_END_S = 45.0, 90.0, 100.0  # limits on waiting; P2's recovery time is 45 s
AGENT_IP = int.from_bytes(bytes(map(int, cable.BOARD_ADDRESS.split("."))), "big")
LAND_IN_PLACE = 4  # P10-D7


class Runtime:
    """Stands where P3 expects the controller's process, and answers for the three onboard processes."""

    def __init__(self, board):
        self.board = board

    def poll(self):
        ended = self.board.event("runtime_ended")
        return ended["exit_code"] if ended else self.board.process.poll()


class M4ARunner(accepted.P9Runner):
    def p7_init(self):
        self.flight = self.args.flight
        self.ending, self.rehearsal = self.flight["ending"], self.flight["ending"] == "rehearsed"
        self.p7_scope, self.block, self.slot, self.item = "p10-m4a", 0, 0, self.flight["scenario"]
        self.dry, self.v2, self.diag = True, False, False  # to P9 this is never a counted flight
        self.memory_run, self.memory = True, None
        self.scenarios = self.spec_doc = candidate.scenarios()
        self.scn = FA.scenario(self.item, self.spec_doc)
        self.p9_frozen = self.slot_record = self.marker = None
        self.cable = self.board = self.side = self.groups = None
        self.cable_events = []

    # ---- before anything starts ------------------------------------------------------------------------------------------
    def preconditions(self):
        wanted = (*base.GATES, "GWM_ALLOW_SITL_COMMANDS") if not self.rehearsal else base.GATES
        missing = [gate for gate in wanted if os.environ.get(gate) != "1"]
        if missing or not self.args.allow_simulated_flight:
            raise PermissionError("Missing explicit gates: " + ", ".join(missing or ["--allow-simulated-flight"]))
        links = json.loads(subprocess.check_output(["ip", "-j", "link"], text=True))
        if os.getpid() != 1 or {link["ifname"] for link in links} != {"lo"}:
            raise ValueError("Owned private PID/network namespace required")
        probe = os.open(Path("/proc/1/fd/9").resolve(), os.O_RDWR)
        try:
            base.fcntl.flock(probe, base.fcntl.LOCK_EX | base.fcntl.LOCK_NB)
            raise ValueError("The workspace lock is not held by this owner")
        except BlockingIOError:
            pass
        finally:
            os.close(probe)
        if shutil.disk_usage(self.root).free < self.validation["disk_reserve_bytes"]:
            raise ValueError("Disk reserve below the required 20 GiB")
        self.candidate, sha = candidate.verify_current(self.root, self.args.manifest)
        authorization = candidate.require_authorization(self.args.authorization, sha, self.candidate, self.flight["name"])
        if not candidate.marker(self.root, sha, self.args.authorization, self.flight["name"]).exists():
            raise PermissionError("This flight was not started by the sequencer")
        self.groups = limits.Groups(("onboard",), box.LIMITS["processors"], box.LIMITS["memory_bytes"])  # before Gazebo starts
        self.p9_frozen = candidate.p9_view(self.root, self.candidate)
        return p9_manifest.runner_view(self.p9_frozen), sha, authorization

    def prepare_run(self, frozen):
        name = "%s-p10m4a-%s-%s" % (time.strftime("%Y%m%dT%H%M%SZ", time.gmtime()), self.flight["name"], uuid.uuid4().hex[:8])
        self.run = self.root / "runs" / name
        self.run.mkdir()
        self.memory = accepted.p9_memory_run.MemoryRun(self.run, Path.home())
        self.memory.mount_all()
        for folder in ("tmp", "p9"):
            (self.run / folder).mkdir()
        p3 = accepted.p5r.SIM / "configs"
        for source in [p3 / n for n in ("p3_sensors.yaml", "p3_validation.yaml", "p3_sensor_bridge.yaml", "p3_native_command_policy.json")] \
                + [accepted.P9 / f for f in p9_manifest.PARAM_FILES.values()] + [NETWORK]:
            shutil.copyfile(source, self.run / source.name)
        (self.run / "p9/flight.json").write_text(json.dumps(
            {"contract": "p10-m4a-flight-v1", **self.flight, "scenario_sha256": self.scn["sha256"],
             "world": p9_manifest.world_record(self.p9_frozen, self.item)}, indent=1) + "\n")

    def prepare_world(self):
        self.summary["m4a"] = {"flight": self.flight["name"], "scenario": self.item, "ending": self.ending,
                               "ground_station": self.flight["ground_station"], "onboard_first": self.flight["onboard_first"],
                               "must_use": self.flight.get("must_use", []), "development": self.candidate["development"],
                               "image": self.candidate["image"], "fault": None, "limits": None, "cable": self.cable_events}
        super().prepare_world()

    # ---- PX4's settings --------------------------------------------------------------------------------------------------
    def px4_settings(self):
        """{name: value}: what PX4 is given at its start, and everything that is read back before anything else starts."""
        given = {"UXRCE_DDS_AG_IP": AGENT_IP, "COM_OBL_RC_ACT": LAND_IN_PLACE}
        return given, {"NAV_DLL_ACT": 2 if self.flight["ground_station"] else 0, "COM_OF_LOSS_T": 1.0, **given}

    def environment(self, extra=None):
        env = super().environment(extra)
        if extra and "PX4_SIM_MODEL" in extra:
            env.update({"PX4_PARAM_" + name: str(value) for name, value in self.px4_settings()[0].items()})
        return env

    def check_px4_settings(self):
        """P10-D8: without a ground station `NAV_DLL_ACT` is set here, not given at the start. There PX4 skips a value that equals
        the firmware's default (0), and the vehicle's own file then makes 2 the default (amendment §4.7)."""
        if not self.flight["ground_station"]:
            self.console_record("param set NAV_DLL_ACT 0")
        expected = self.px4_settings()[1]
        found = {name: accepted.px4_param_value(self.console_record("param show " + name), name) for name in expected}
        self.summary["m4a"]["px4_settings"] = found
        if found != expected:
            raise base.Abort("px4_settings_not_applied")

    # ---- starting --------------------------------------------------------------------------------------------------------
    def launch(self, name, command, env, stop_method="SIGINT", grace=None, cwd=None):
        if name == "qgc-monitor" and not self.flight["ground_station"]:
            self.point_px4_at_world()
            return None
        if name == "dds-agent":  # it runs on the other side; the cable must be there before the first ROS process here
            self.cable = cable.Cable(self.cable_events.append)
            if self.flight["onboard_first"]:
                self.start_onboard()
            return None
        if name == "sensor-adapter":
            name, command = "depth-recorder", accepted.PY + [str(HERE / "depth_recorder.py"), str(self.run)]
            env = self.environment()
        if name == "p9-perception":
            return None
        if name == "ros-controller":
            self.launch_p4_sensing()
            if self.board is None:
                self.start_onboard()
            return Runtime(self.board)
        if name == "clock-bridge":
            self.check_px4_settings()
        if name in ("clock-bridge", "sensor-bridge", "p9-lidar-bridge"):
            env = {**env, "FASTRTPS_DEFAULT_PROFILES_FILE": str(self.run / NETWORK.name)}
        return super().launch(name, command, env, stop_method, grace, cwd)

    def start_onboard(self):
        """A rehearsal has no permission to command PX4, and could not use it."""
        gates = (*base.GATES, *(() if self.rehearsal else ("GWM_ALLOW_SITL_COMMANDS",)))
        output = (self.run / (SIDE + ".log")).open("x")
        self.streams.append(output)
        self.board = box.Box(self.candidate["image"]["folder"], self.run / "onboard", self.cable,
                             {"mode": "sitl", "rehearse": REHEARSE_S if self.rehearsal else None}, dict.fromkeys(gates, "1"), output,
                             self.groups.prefix("onboard"))
        self.side = base.Owned(SIDE, self.board.pid, self.board.command, "console_shutdown", SIDE_END_S, self.board.process)
        self.owned.append(self.side)
        self.summary["processes"].append(self.side.record)
        self.save()

    # ---- the flight ------------------------------------------------------------------------------------------------------
    def run_controller(self, config):
        limit = self.start + config["wall_deadline_s"] + 90
        if self.ending in ("killed", "cut"):
            self.fly_to_the_fault(limit)
        else:
            self.wait_for(lambda: self.controller.poll() is not None, limit, "runtime")
        self.summary["controller_exit_code"] = code = self.controller.poll()
        result = self.run / "onboard/runtime/control/result.json"
        self.summary["controller_result"] = strict_json(result) if result.exists() else None
        if self.ending in ("completed", "rehearsed") and code != 0:
            raise base.Abort("runtime_failed")
        self.summary["status"] = "passed"

    def fly_to_the_fault(self, limit):
        truth = base.Tail(self.run / "p9/truth_poses.jsonl")

        def way():
            truth.read()
            if self.controller.poll() is not None:
                raise base.Abort("runtime_ended_before_the_fault")
            return truth.last and math.hypot(*truth.last["poses"][self.sensors["model"]]["position"][:2]) >= FAULT_AFTER_M
        self.wait_for(way, limit, "two_metres")
        if self.ending == "killed":
            moment = self.board.kill()
            self.side.record.update(stop_requested_monotonic_s=moment, stop_signal="killed_on_purpose")
        else:
            self.cable.cut()
            moment = self.cable_events[-1]["monotonic_s"]
        fault = {"kind": self.ending, "monotonic_s": moment, "restored_monotonic_s": None, "position_m": truth.last["poses"][self.sensors["model"]]["position"],
                 "sim_s": truth.last["stamp_ns"] / 1e9 + moment - truth.last["receipt_monotonic_ns"] / 1e9}
        self.summary["m4a"]["fault"] = fault
        if self.ending == "cut":
            self.wait_for(lambda: time.monotonic() >= moment + CUT_S, moment + 2 * CUT_S, "cable_cut")
            self.cable.restore()
            fault["restored_monotonic_s"] = self.cable_events[-1]["monotonic_s"]
        if self.wait_landed_disarmed(LANDING_S) is None:
            raise base.Abort("px4_did_not_land")
        if self.ending == "cut":
            self.wait_for(lambda: self.controller.poll() is not None, time.monotonic() + RUNTIME_END_S, "runtime_after_the_cut")
        end = time.monotonic() + SETTLE_S  # a new movement would show here
        self.wait_for(lambda: time.monotonic() >= end, end + SETTLE_S, "settle")

    # ---- stopping, in P3's order -----------------------------------------------------------------------------------------
    def stop_qgc(self, ground):
        """The vehicle is on the ground and disarmed. The cable goes first: the ground station only ends in order when its
        network holds nothing but the loopback, which is how it knows that no real vehicle can be connected."""
        if self.controller.poll() is None:
            self.stop("ros-controller")
        self.remove_cable()
        if self.flight["ground_station"]:
            super().stop_qgc(ground)

    def remove_cable(self):
        if self.cable is not None:
            self.cable.close()
            self.cable = None

    def stop(self, name, sig=signal.SIGINT):
        if name == "ros-controller":
            if self.board.stop_runtime(RUNTIME_END_S) is None:
                raise base.Abort("runtime_did_not_stop")
        elif name == "dds-agent":
            self.stop_onboard()
        else:
            super().stop("depth-recorder" if name == "sensor-adapter" else name, sig)

    def stop_onboard(self):
        if self.side is not None and self.side.poll() is None:
            self.side.mark_console_stop()
            self.board.shut_down()
            if not self.side.wait(SIDE_END_S):
                self.side.force()
        self.summary["m4a"]["limits"] = self.groups.result()
        self.remove_cable()


def parse(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", action="store_true", required=True)
    parser.add_argument("--flight", required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--authorization", type=Path, required=True)
    parser.add_argument("--allow-simulated-flight", action="store_true")
    a = parser.parse_args(argv)
    flight = candidate.flight(a.flight)
    return argparse.Namespace(controller="p4", flight=flight, gate="M4A", role="p10-m4a-" + a.flight, manifest=a.manifest,  # as P9's
                              authorization=a.authorization, allow_simulated_flight=a.allow_simulated_flight, scope="flight",
                              fixture=None, scenario=flight["scenario"], variant=None)


def main(argv=None):
    return M4ARunner(parse(argv)).execute()


if __name__ == "__main__":
    raise SystemExit("Started by run.sh only")
