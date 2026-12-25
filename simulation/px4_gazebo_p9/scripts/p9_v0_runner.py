"""P9 V0 ground measurement: one run of one configuration (plan `configs/p9_v0_plan.json`, or a V0-family plan such
as `configs/p9_v0b_plan.json` given with --plan; the plan's own `runtime_gate`, if any, is required too).

It runs as PID 1 of the private PID/network namespace that `run_p9_v0.sh` creates, holding the workspace lock (fd 9),
and only after `p9_v0_sequence.py execute` consumed the authorization. It launches only:
* the Gazebo server with the V0 world (the vehicle rests on the ground; rendering on the pinned P3 D3D12 profile),
* the native probe, the ros_gz bridge, the ROS receipt counter,
* an nvidia-smi sampler (optional: if it cannot run inside the namespace, that is recorded, not fatal).
No PX4, no DDS agent, no QGC, no controller and no flight API exist in a V0 run.

The runner records raw facts only: launches, milestones, the measurement window, the 1 s resource ledger, the stop of
every process and the renderer strings. Validity and every limit are decided by `validation/p9_v0_evaluate.py`.
A memory floor (plan V-5) and the run deadline abort the run with the ordered shutdown. Nothing is retried.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
P3 = REPO / "simulation/px4_gazebo"
sys.path[:0] = [str(P9 / "scripts"), str(P3 / "scripts"), str(P3 / "validation")]
from p3_provenance import atomic_json, digest, strict_json  # noqa: E402
from p3_runner import PARAMETER_BRIDGE, Owned, SOFTWARE_RENDERERS, Tail  # noqa: E402  (frozen P3, read-only)
import p9_v0_assets as A  # noqa: E402
import p9_worlds  # noqa: E402

PLAN = P9 / "configs/p9_v0_plan.json"  # the default plan; V0b passes its own with --plan
GATES = ("GWM_ALLOW_OPTIONAL_RUNTIME", "GWM_ALLOW_P9_V0")
NVIDIA_SMI = "/usr/lib/wsl/lib/nvidia-smi"
STOP_FILE = "state/p9-v0.stop"  # S-7: the operator creates it; the current run stops in order, the sequence stops
COMMON = ("simulation/px4_gazebo_p9/scripts/p9_v0_assets.py",
          "simulation/px4_gazebo_p9/scripts/p9_v0_runner.py", "simulation/px4_gazebo_p9/scripts/run_p9_v0.sh",
           "simulation/px4_gazebo_p9/scripts/p9_v0_sequence.py", "simulation/px4_gazebo_p9/validation/p9_v0_probe.py",
           "simulation/px4_gazebo_p9/validation/p9_v0_ros_counter.py",
           "simulation/px4_gazebo_p9/validation/p9_v0_evaluate.py", "simulation/px4_gazebo_p9/validation/p9_v0_geometry.py",
           "simulation/px4_gazebo/configs/p3_d3d12_profile.json",
           "simulation/px4_gazebo/configs/p3_fastdds.xml", "simulation/px4_gazebo/scripts/p3_gz_shim/gz",
           "simulation/px4_gazebo/scripts/p3_runner.py", "simulation/px4_gazebo/validation/p3_source_probe.py",
           "simulation/px4_gazebo/validation/p3_process_exit.py", "simulation/px4_gazebo_p7/scripts/p7_host.py",
           "tools/evidence_recorder/recorder.py", "tools/evidence_recorder/gws_format.py",
           "tools/evidence_recorder/gws_codecs.py", "tools/evidence_recorder/stream_eval_v2.py")


class Abort(RuntimeError):
    pass


def plan_path(path=None):
    """The plan to run: the V0 default, or another plan file in this phase's configs (V0b)."""
    path = Path(path).resolve() if path else PLAN
    if path.parent != P9 / "configs" or path.suffix != ".json":
        raise PermissionError("a P9 V0-family plan must be a JSON file in simulation/px4_gazebo_p9/configs")
    return path


def harness(plan=None):
    """The bound files: the plan itself, then the common harness (for V0 this is the 20-file set it was run with)."""
    path = plan_path(plan)
    return (str(path.relative_to(REPO)),) + COMMON + tuple(json.loads(path.read_text()).get("extra_harness", ()))


HARNESS = harness()


def gates(plan_data):
    return GATES + ((plan_data["runtime_gate"],) if plan_data.get("runtime_gate") else ())


def harness_digests(plan=None):
    return {name: digest(REPO / name) for name in harness(plan)}


def d3d12_environment(path):
    """The P3 contract v1.2 environment (`p3_runner.d3d12_environment`, same profile and shim)."""
    profile = strict_json(P3 / "configs/p3_d3d12_profile.json")
    shim = P3 / "scripts/p3_gz_shim"
    real = shutil.which("gz", path=path)
    if real is None or Path(real).parent == shim:
        raise Abort("real_gz_not_found_for_shim")
    return dict(profile["environment"], PATH=str(shim) + ":" + path, GWM_P3_REAL_GZ=real,
                GWM_P3_GZ_SIM_PRELOAD=profile["gz_sim_preload"])


def d3d12_pins():
    profile = strict_json(P3 / "configs/p3_d3d12_profile.json")
    return {path: digest(path) == want if Path(path).exists() else False
            for path, want in profile["pinned_libraries"].items()}


def mem_available_bytes():
    meminfo = dict(line.split(":", 1) for line in Path("/proc/meminfo").read_text().splitlines())
    return int(meminfo["MemAvailable"].split()[0]) * 1024


class Sampler(threading.Thread):
    """1 s ledger (P3 ResourceSampler fields) plus the V-5 memory floor: below it, `abort` is set."""

    def __init__(self, path, owned, root, floor_bytes, period_s):
        super().__init__(name="p9-v0-resources", daemon=True)
        self.path, self.owned, self.root = path, owned, root
        self.floor, self.period = floor_bytes, period_s
        self.stop_event, self.abort = threading.Event(), threading.Event()
        self.mem_min = None

    def run(self):
        ticks = os.sysconf("SC_CLK_TCK")
        with self.path.open("x", buffering=1) as stream:
            while not self.stop_event.wait(self.period):
                mem = mem_available_bytes()
                self.mem_min = mem if self.mem_min is None else min(self.mem_min, mem)
                row = {"monotonic_s": time.monotonic(), "disk_free_bytes": shutil.disk_usage(self.root).free,
                       "loadavg": os.getloadavg(), "mem_available_kb": mem // 1024, "processes": {}}
                for item in list(self.owned):
                    try:
                        stat = Path(f"/proc/{item.pid}/stat").read_text().rsplit(")", 1)[1].split()
                        status = dict(line.split(":", 1) for line in Path(f"/proc/{item.pid}/status").read_text().splitlines())
                    except (OSError, ValueError):
                        continue
                    row["processes"][item.name] = {"cpu_s": (int(stat[11]) + int(stat[12])) / ticks,
                                                   "rss_kb": int(status.get("VmRSS", "0 kB").split()[0])}
                stream.write(json.dumps(row) + "\n")
                if mem < self.floor:
                    self.abort.set()


class Runner:
    def __init__(self, args):
        self.args = args
        self.root = Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy")))
        self.plan_file = plan_path(args.plan)
        self.plan = strict_json(self.plan_file)
        self.config = A.configuration(self.plan, args.config)
        self.timing = self.plan["timing"]
        self.owned, self.streams, self.required = [], [], set()
        self.start = time.monotonic()
        self.run = self.summary = self.sampler = None

    # ---- preconditions (nothing is launched if one fails) -------------------------------------------------------
    def preconditions(self):
        missing = [key for key in gates(self.plan) if os.environ.get(key) != "1"]
        if missing:
            raise ValueError("Missing explicit gates: " + ", ".join(missing))
        if os.getpid() != 1:
            raise ValueError("Owned private PID/network namespace required")
        interfaces = json.loads(subprocess.check_output(["ip", "-j", "link"], text=True))
        if {item["ifname"] for item in interfaces} != {"lo"}:
            raise ValueError("Owned private PID/network namespace required")
        probe = os.open(Path("/proc/1/fd/9").resolve(), os.O_RDWR)
        try:
            fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            raise ValueError("The workspace lock is not held by this owner")
        except BlockingIOError:
            pass
        finally:
            os.close(probe)
        consumed = strict_json(self.args.consumed)
        plan_sha = digest(self.plan_file)
        if consumed.get("contract") != "p9-v0-consumed-v1" or consumed.get("plan_sha256") != plan_sha:
            raise PermissionError("the V0 authorization was not consumed for this plan")
        if consumed.get("harness_sha256") != harness_digests(self.plan_file):
            raise PermissionError("the V0 harness differs from the consumed authorization")
        order = self.plan["order"]
        if not 0 <= self.args.index < len(order) or order[self.args.index] != self.args.config:
            raise PermissionError("run index and configuration differ from the plan order")
        wsl = self.plan["host"]["wsl"]
        if shutil.disk_usage(self.root).free - wsl["planned_bytes_per_run"] < wsl["disk_floor_bytes"]:
            raise ValueError("disk below the floor")
        if mem_available_bytes() < wsl["mem_available_start_min_bytes"]:
            raise ValueError("MemAvailable below the start minimum")
        pins = d3d12_pins()
        if not all(pins.values()):
            raise ValueError("pinned D3D12 libraries differ: " + ",".join(k for k, v in pins.items() if not v))
        px4 = self.root / "upstream/PX4-Autopilot"
        assets = {name: digest(px4 / name) for name in self.plan["pinned_assets_sha256"]}
        if assets != self.plan["pinned_assets_sha256"]:
            raise ValueError("PX4 assets differ from the plan: " + ",".join(
                k for k in assets if assets[k] != self.plan["pinned_assets_sha256"][k]))
        return plan_sha, pins, assets

    # ---- launching ------------------------------------------------------------------------------------------------
    def environment(self, extra=None):
        # The P3 runner's allowed set (the accepted Gate A fixture environment), plus PYTHONDONTWRITEBYTECODE.
        allowed = ("HOME", "PATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH",
                   "DISPLAY", "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR", "GZ_CONFIG_PATH", "GZ_SIM_SYSTEM_PLUGIN_PATH",
                   "GZ_SIM_RESOURCE_PATH", "GZ_GUI_PLUGIN_PATH", "PYTHONNOUSERSITE", "PYTHONDONTWRITEBYTECODE",
                   "ROS_DISTRO", "ROS_VERSION")
        env = {key: os.environ[key] for key in allowed if key in os.environ}
        env.update({"TMPDIR": str(self.run / "tmp"), "ROS_DOMAIN_ID": "71", "GZ_PARTITION": self.run.name,
                    "GZ_IP": "127.0.0.1", "GZ_DISTRO": "harmonic", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                    "FASTRTPS_DEFAULT_PROFILES_FILE": str(self.run / "p3_fastdds.xml")})
        env.update(d3d12_environment(env.get("PATH", "")))
        env.update(extra or {})
        return env

    def launch(self, name, command, env, required=True):
        stream = (self.run / (name + ".log")).open("x")
        self.streams.append(stream)
        process = subprocess.Popen(command, env=env, cwd=self.run, stdout=stream, stderr=stream,
                                   stdin=subprocess.DEVNULL, start_new_session=True)
        owned = Owned(name, process.pid, command, "SIGINT", self.timing["graceful_stop_wall_s"], process)
        owned.record["required"] = required
        self.owned.append(owned)
        if required:
            self.required.add(name)
        self.summary["processes"].append(owned.record)
        self.save()
        return owned

    def save(self):
        atomic_json(self.run / "summary.json", self.summary)

    def milestone(self, name, **extra):
        self.summary["milestones"].append({"name": name, "monotonic_s": time.monotonic(),
                                           "wall_since_start_s": time.monotonic() - self.start, **extra})
        self.save()

    def check(self):
        for item in self.owned:
            if item.poll() is not None and item.record["stop_requested_monotonic_s"] is None:
                if item.name in self.required:
                    raise Abort("owned_process_exited:" + item.name)
                item.record.setdefault("exited_early", True)
        if self.sampler is not None and self.sampler.abort.is_set():
            raise Abort("mem_available_below_floor")
        if (self.root / STOP_FILE).exists():
            raise Abort("operator_stop")

    def wait_for(self, predicate, deadline, label):
        while True:
            self.check()
            value = predicate()
            if value:
                return value
            if time.monotonic() > deadline:
                raise Abort("deadline:" + label)
            time.sleep(0.05)

    # ---- the run ----------------------------------------------------------------------------------------------------
    def assets(self, assets_sha):
        px4 = self.root / "upstream/PX4-Autopilot"
        models = self.run / "world/models"
        models.mkdir(parents=True)
        model, files = A.lidar_model(self.plan, self.args.config)
        for rel, text in files.items():
            (models / rel).parent.mkdir(parents=True, exist_ok=True)
            (models / rel).write_text(text)
        text, declaration = A.world(self.plan, (px4 / "Tools/simulation/gz/worlds/default.sdf").read_text(), self.args.config)
        world_path = self.run / "world" / (self.plan["world"]["name"] + ".sdf")
        world_path.write_text(text)
        atomic_json(self.run / "world/declaration.json", declaration)
        obstacles = self.config.get("obstacles") or []
        if obstacles:  # P9-C6: the trajectories and the system module that reads them, as this run used them
            (self.run / "world/obstacles.json").write_text(p9_worlds.trajectories(obstacles))
            (self.run / "world/systems").mkdir()
            shutil.copyfile(P9 / "gz/p9_obstacle_system.py", self.run / "world/systems/p9_obstacle_system.py")
        (self.run / "bridge.yaml").write_text(A.bridge(self.plan, self.args.config))
        shutil.copyfile(P3 / "configs/p3_fastdds.xml", self.run / "p3_fastdds.xml")
        shutil.copyfile(self.plan_file, self.run / "p9_v0_plan.json")  # the evaluator reads the run's own copy
        self.summary["identity"].update(
            pinned_assets_sha256=assets_sha, world_sha256=digest(world_path), bridge_sha256=digest(self.run / "bridge.yaml"),
            model=model, model_files_sha256={rel: digest(models / rel) for rel in files})
        return px4, models, world_path

    def execute(self):
        plan_sha, pins, assets_sha = self.preconditions()
        self.run = self.root / "runs" / self.args.run_id
        self.run.mkdir()
        (self.run / "tmp").mkdir()
        lidar_hz = self.config["lidar_hz"] or 0
        self.summary = {"contract": "p9-v0-run-v1", "run_id": self.run.name, "plan_sha256": plan_sha,
                        "configuration": self.args.config, "index": self.args.index, "lidar_hz": lidar_hz or None,
                        "plan": str(self.plan_file.relative_to(REPO)),
                        "started_unix_ns": time.time_ns(), "identity": {"harness_sha256": harness_digests(self.plan_file),
                                                                       "d3d12_pins": pins},
                        "processes": [], "milestones": [], "status": "running", "abort_reason": None}
        self.save()
        try:
            px4, models, world_path = self.assets(assets_sha)
            world = self.plan["world"]["name"]
            model = self.plan["world"]["vehicle_name"]
            genv = self.environment({
                "GZ_SIM_RESOURCE_PATH": str(models) + ":" + str(px4 / "Tools/simulation/gz/models"),
                "SDF_PATH": str(models) + ":" + str(px4 / "Tools/simulation/gz/models"),
                "GZ_SIM_SYSTEM_PLUGIN_PATH": str(px4 / "build/px4_sitl_default_linux/src/modules/simulation/gz_plugins"),
                "GZ_SIM_SERVER_CONFIG_PATH": str(px4 / "src/modules/simulation/gz_bridge/server.config")})
            if self.config.get("obstacles"):
                genv.update(GWM_P9_OBSTACLES=str(self.run / "world/obstacles.json"),
                            PYTHONPATH=str(self.run / "world/systems") + ":" + genv.get("PYTHONPATH", ""))
            self.launch("gazebo", ["gz", "sim", "-r", "-s", "--render-engine", "ogre2", "-v", "4", str(world_path)], genv)
            env = self.environment()
            self.launch("source-probe", ["/usr/bin/python3", "-s", "-P", str(P9 / "validation/p9_v0_probe.py"),
                                         str(self.run), world, model, "--plan", str(self.run / "p9_v0_plan.json"),
                                         "--config", self.args.config, "--lidar-hz", str(lidar_hz)], env)
            if self.config.get("obstacles"):
                truth = dict(env, GWM_ALLOW_OPTIONAL_RUNTIME="1", GWM_ALLOW_P9_RUNTIME="1", GWM_P9_OWNED_NAMESPACE="1")
                names = [o["id"] for o in self.config["obstacles"]]
                extra = strict_json(self.run / "world/declaration.json").get("p4_contact_topics", [])
                self.launch("truth-observer", ["/usr/bin/python3", "-s", "-P", str(P9 / "validation/p9_truth_observer.py"),
                                               str(self.run), world, model]
                            + [x for n in names for x in ("--obstacle", n, "--contact", p9_worlds.CONTACT_PREFIX + n)]
                            + [x for t in extra for x in ("--contact", t)], truth)
                self.launch("depth-sampler", ["/usr/bin/python3", "-s", "-P", str(P9 / "validation/p9_c6_depth.py"),
                                              str(self.run), self.plan["depth"]["gz_topic"]], env)
            self.launch("sensor-bridge", [PARAMETER_BRIDGE, "--ros-args", "-p",
                                          "config_file:=" + str(self.run / "bridge.yaml")], env)
            self.launch("ros-counter", ["/usr/bin/python3", "-s", "-P", str(P9 / "validation/p9_v0_ros_counter.py"),
                                        str(self.run), "--plan", str(self.run / "p9_v0_plan.json")]
                        + (["--lidar"] if lidar_hz else []), env)
            if Path(NVIDIA_SMI).exists():
                self.launch("gpu-sampler", [NVIDIA_SMI, "--query-gpu=timestamp,memory.used,utilization.gpu",
                                            "--format=csv,noheader,nounits", "-lms", "1000", "-f", str(self.run / "gpu.csv")],
                            env, required=False)
            self.sampler = Sampler(self.run / "resources.jsonl", self.owned, self.root,
                                   self.plan["validity"]["mem_abort_floor_bytes"], self.timing["resource_sample_wall_s"])
            self.sampler.start()
            tails = {"clock": Tail(self.run / "source/clock.jsonl"), "depth": Tail(self.run / "source/depth-headers.jsonl"),
                     "ros_depth": Tail(self.run / "ros/depth-receipts.jsonl")}
            if lidar_hz:
                tails.update(lidar=Tail(self.run / "source/lidar-scans.jsonl"),
                             ros_lidar=Tail(self.run / "ros/lidar-receipts.jsonl"))
            seen = set()

            def started():
                for name, tail in tails.items():
                    tail.read()
                    if tail.last is not None:
                        seen.add(name)
                return seen == set(tails)

            self.wait_for(started, self.start + self.timing["startup_wall_s"], "startup")
            self.milestone("startup_complete", streams=sorted(seen))

            def sim_now():
                tails["clock"].read()
                return tails["clock"].last["sim_s"]

            begin = sim_now() + self.timing["settle_sim_s"]
            end = begin + self.timing["window_sim_s"]
            self.summary["window_sim_s"] = [begin, end]
            self.save()
            deadline = self.start + self.timing["run_wall_deadline_s"]
            self.wait_for(lambda: sim_now() >= begin, deadline, "window_begin")
            self.milestone("window_begin", sim_s=sim_now())
            self.wait_for(lambda: sim_now() >= end + 0.5, deadline, "window_end")
            self.milestone("window_end", sim_s=sim_now())
            self.summary["status"] = "completed"
        except Abort as exc:
            self.summary.update(status="aborted", abort_reason=str(exc))
        except Exception as exc:  # recorded, never hidden
            self.summary.update(status="aborted", abort_reason="error:" + type(exc).__name__ + ":" + str(exc))
        finally:
            self.shutdown()
            self.finalize()
        return 0 if self.summary["status"] == "completed" else 3

    def shutdown(self):
        """Consumers first, Gazebo last; a stop past the grace period is forced and recorded as not graceful."""
        order = ["ros-counter", "sensor-bridge", "source-probe", "truth-observer", "depth-sampler", "gpu-sampler", "gazebo"]
        for name in order:
            for item in [o for o in self.owned if o.name == name]:
                if item.request_stop(signal.SIGINT) and not item.wait(self.timing["graceful_stop_wall_s"]):
                    item.force()
        if self.sampler is not None:
            self.sampler.stop_event.set()
            self.sampler.join(5)
            self.summary["mem_available_min_bytes"] = self.sampler.mem_min

    def renderer(self):
        log = Path.home() / ".gz/rendering/ogre2.log"
        result = {"identified": False, "source": str(log)}
        if log.exists() and log.stat().st_mtime >= self.summary["started_unix_ns"] / 1e9:
            shutil.copyfile(log, self.run / "ogre2.log")
            text = (self.run / "ogre2.log").read_text(errors="replace")
            found = re.findall(r"GL_RENDERER\s*=\s*(.+)", text) + re.findall(r"GL_VENDOR\s*=\s*(.+)", text)
            result.update(strings=sorted(set(s.strip() for s in found)), sha256=digest(self.run / "ogre2.log"))
            result["software"] = any(SOFTWARE_RENDERERS.search(s) for s in result["strings"])
            result["identified"] = bool(found) and not result["software"]
        return result

    def finalize(self):
        for stream in self.streams:
            stream.close()
        self.summary["renderer"] = self.renderer()
        self.summary["wall_duration_s"] = time.monotonic() - self.start
        self.summary["finished_unix_ns"] = time.time_ns()
        self.summary["run_bytes"] = sum(p.stat().st_size for p in self.run.rglob("*") if p.is_file())
        self.save()


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", action="store_true", required=True)
    parser.add_argument("--plan", type=Path, default=None)
    parser.add_argument("--config", required=True)  # must name a configuration of the plan (A.configuration)
    parser.add_argument("--index", type=int, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--consumed", type=Path, required=True)
    args = parser.parse_args(argv)
    return Runner(args).execute()


if __name__ == "__main__":
    raise SystemExit(main())
