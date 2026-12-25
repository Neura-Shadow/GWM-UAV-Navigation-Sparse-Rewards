"""Q1′ render-wait measurement (V2 design §34): Gazebo alone, on the flights' renderer, to see what makes the lidar's
render wait. It launches Gazebo; `run` needs the operator's authorization, stated on the command line.

**What it runs.** Five settings, one after another, each in a fresh Gazebo with its own `GZ_PARTITION` on loopback:

| Setting | Vehicle model | Renderer |
|---|---|---|
| `as_flown` | as flown (depth camera and lidar) | D3D12, P3's pinned profile |
| `depth_only` | a copy without the lidar's sensor | D3D12 |
| `lidar_only` | a copy without the OakD-Lite camera | D3D12 |
| `software_reference` | as flown | Mesa's software renderer (`GALLIUM_DRIVER=llvmpipe`) |
| `as_flown_again` | as flown | D3D12 |

Each setting: `gz sim --verbose=1 -r -s` on a copy of the r7 V2-D1 world and server configuration, launched as PX4's
`px4-rc.gzsim` does; the vehicle spawned as `x500_depth_71` through `/world/default/create`, as PX4 does; a listener
subscribed to the world clock, the depth image, the camera info and the lidar scan, as the flights' bridges were (Gazebo
may skip rendering a sensor with no subscriber); 20 s of warm-up and 120 s of measurement, both wall time; then the
listener and Gazebo are stopped (SIGINT, then SIGKILL after 20 s, recorded).

**What it records,** under a new directory (never reused):
* per setting: the listener's clock, depth and lidar records with monotonic receipt times; the setting's timeline;
  Gazebo's log and `ogre2.log` (the renderer actually used);
* across the sequence: the GPU's state from `nvidia-smi` every 100 ms (power state, clocks, load, power and, since
  R3's check, the PCIe generation), read-only;
  the host's CPU counters, load, Gazebo's CPU and (since R3's check) the power source every second.

**What it does not do.** No PX4, no ROS, no candidate, no V2 record. It changes no P9 file and no run: the source run is
only read, and its world, model and server configuration are copied. It refuses to start while any simulator process is
running. The analysis (`p9_q1_render_analysis.py`) is separate and offline.

Usage (WSL, with ROS Jazzy sourced for Gazebo and its Python bindings):
  python3 -B p9_q1_render_probe.py run --authorization TEXT [--settings NAME ...] [--root SIM_ROOT] [--out DIR]

`--settings` runs only the named settings, in the table's order (R1's check, V2 design §36, runs `as_flown` and
`as_flown_again`); without it, all five run.
"""
import argparse
import hashlib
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
import xml.etree.ElementTree as ET

CONTRACT = "p9-q1-render-measurement-v1"
REPO = Path(__file__).resolve().parents[2]
SOURCE_RUN = "20261211T140621Z-p9v2-V2-D1-f6bc5309"
D3D12_PROFILE = REPO / "simulation/px4_gazebo/configs/p3_d3d12_profile.json"
PROCESS_PLAN = REPO / "simulation/px4_gazebo_p9/configs/p9_v0b_plan.json"
WORLD = "default"
MODEL_INSTANCE = "x500_depth_71"
TOPICS = {"clock": "/world/%s/clock" % WORLD, "depth": "/depth_camera", "camera_info": "/camera_info",
          "lidar": "/gwm/p9/lidar/scan"}
SETTINGS = ({"name": "as_flown", "model": "as_flown", "renderer": "d3d12"},
            {"name": "depth_only", "model": "no_lidar", "renderer": "d3d12"},
            {"name": "lidar_only", "model": "no_camera", "renderer": "d3d12"},
            {"name": "software_reference", "model": "as_flown", "renderer": "llvmpipe"},
            {"name": "as_flown_again", "model": "as_flown", "renderer": "d3d12"})
WARMUP_WALL_S = 20.0
MEASURE_WALL_S = 120.0
READY_TIMEOUT_S = 60.0
SENSOR_TIMEOUT_S = 30.0
STOP_GRACE_S = 20.0
PAUSE_BETWEEN_S = 10.0
GPU_PERIOD_MS = 100
HOST_PERIOD_S = 1.0
GPU_FIELDS = ("timestamp", "pstate", "clocks.gr", "clocks.mem", "utilization.gpu", "power.draw", "temperature.gpu",
              "pcie.link.gen.gpucurrent")  # the PCIe generation was added for R3's check (V2 design §39)
NVIDIA_SMI = "/usr/lib/wsl/lib/nvidia-smi"
POWER_SUPPLY = Path("/sys/class/power_supply")
BASE_ENV_KEYS = ("HOME", "PATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH",
                 "GZ_CONFIG_PATH", "GZ_SIM_RESOURCE_PATH", "GZ_SIM_SYSTEM_PLUGIN_PATH", "ROS_DISTRO", "ROS_VERSION",
                 "XDG_RUNTIME_DIR")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


# ---- the vehicle model's variants ------------------------------------------------------------------------------------
LIDAR_SENSOR = re.compile(r"\n[ \t]*<sensor name=\"lidar_2d_v2\" type=\"gpu_lidar\">.*?</sensor>", re.S)
CAMERA_INCLUDE = re.compile(r"\n[ \t]*<include merge=\"true\">\s*<uri>model://OakD-Lite</uri>.*?</include>", re.S)
CAMERA_JOINT = re.compile(r"\n[ \t]*<joint name=\"CameraJoint\" type=\"fixed\">.*?</joint>", re.S)


def remove_once(pattern, text, what):
    found = pattern.findall(text)
    if len(found) != 1:
        raise ValueError("model variant: %s found %d times, expected once" % (what, len(found)))
    return pattern.sub("", text, count=1)


def model_variant(text, variant):
    """The flown model's SDF as `as_flown` (unchanged), `no_lidar` (without the lidar's sensor; its link stays) or
    `no_camera` (without the OakD-Lite include and its joint)."""
    if variant == "as_flown":
        out = text
    elif variant == "no_lidar":
        out = remove_once(LIDAR_SENSOR, text, "the lidar sensor")
    elif variant == "no_camera":
        out = remove_once(CAMERA_JOINT, remove_once(CAMERA_INCLUDE, text, "the OakD-Lite include"), "the camera joint")
    else:
        raise ValueError("unknown model variant " + variant)
    root = ET.fromstring(out)
    sensors = [s.get("name") for s in root.iter("sensor")]
    includes = [u.text for u in root.iter("uri") if u.text and u.text.startswith("model://")]
    want = {"as_flown": ["lidar_2d_v2"], "no_lidar": [], "no_camera": ["lidar_2d_v2"]}[variant]
    if sensors != want or (variant != "no_camera") != ("model://OakD-Lite" in includes):
        raise ValueError("model variant %s: unexpected sensors %s or includes %s" % (variant, sensors, includes))
    return out


# ---- environment ------------------------------------------------------------------------------------------------------
def parse_gz_env(text):
    """From the source run's `rootfs/gz_env.sh`: PX4's Gazebo plugin directory and its pinned model directory."""
    plugins = re.findall(r"^export PX4_GZ_PLUGINS=(\S+)$", text, re.M)
    resource = re.findall(r"^export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:\$PX4_GZ_MODELS:(\S+):\$PX4_GZ_WORLDS$",
                          text, re.M)
    if len(plugins) != 1 or len(resource) != 1:
        raise ValueError("gz_env.sh: PX4_GZ_PLUGINS or the pinned model path not found exactly once")
    return {"plugins": plugins[0], "px4_models": resource[0]}


def gazebo_env(base, setting, out, pins, profile):
    """The environment of one setting's `gz sim`, its `gz service` calls and its listener."""
    env = {k: base[k] for k in BASE_ENV_KEYS if k in base}
    work = Path(out) / setting["name"]
    models = Path(out) / ("models-" + setting["model"])
    world = Path(out) / "world"
    env.update({"GZ_PARTITION": "q1-%s-%s" % (Path(out).name, setting["name"]), "GZ_IP": "127.0.0.1",
                "GZ_DISTRO": "harmonic", "TMPDIR": str(work / "tmp"),
                "GZ_SIM_RESOURCE_PATH": ":".join(x for x in (base.get("GZ_SIM_RESOURCE_PATH"), str(models),
                                                             pins["px4_models"], str(world)) if x),
                "GZ_SIM_SYSTEM_PLUGIN_PATH": ":".join(x for x in (base.get("GZ_SIM_SYSTEM_PLUGIN_PATH"), pins["plugins"]) if x),
                "GZ_SIM_SERVER_CONFIG_PATH": str(Path(out) / "p9_gz_server.config"),
                "PYTHONPATH": ":".join(x for x in (str(world / "systems"), base.get("PYTHONPATH")) if x),
                "GWM_P9_OBSTACLES": str(world / "obstacles.json")})
    if setting["renderer"] == "d3d12":
        env.update(profile["environment"])
    elif setting["renderer"] == "llvmpipe":
        env["GALLIUM_DRIVER"] = "llvmpipe"
    else:
        raise ValueError("unknown renderer " + setting["renderer"])
    return env


def gz_sim_env(env, setting, profile):
    """Only `gz sim` gets the libd3d12core preload, and only on D3D12 (P3's shim)."""
    if setting["renderer"] != "d3d12":
        return dict(env)
    return dict(env, LD_PRELOAD=profile["gz_sim_preload"])


def spawn_request(models):
    sdf = '<sdf version="1.6"> <include> <uri>file://%s/x500_depth/model.sdf</uri> </include> </sdf>' % models
    return 'name: "%s", allow_renaming: false, sdf: \'%s\'' % (MODEL_INSTANCE, sdf)


# ---- host checks and samplers ----------------------------------------------------------------------------------------
def process_pattern(plan=PROCESS_PLAN):
    found = []

    def walk(node):
        if isinstance(node, dict):
            for k, v in node.items():
                (found.append(v) if k == "simulator_process_pattern" else walk(v))
        elif isinstance(node, list):
            for v in node:
                walk(v)
    walk(json.loads(Path(plan).read_text()))
    if len(set(found)) != 1:
        raise ValueError("the simulator process pattern is not unique in " + str(plan))
    return found[0]


def simulator_processes(pattern, proc=Path("/proc")):
    out = []
    for entry in Path(proc).iterdir():
        if entry.name.isdigit() and int(entry.name) != os.getpid():
            try:
                cmd = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            except OSError:
                continue
            if cmd and re.search(pattern, cmd):
                out.append({"pid": int(entry.name), "cmdline": cmd[:300]})
    return out


def parse_gpu_line(line):
    parts = [p.strip() for p in line.split(",")]
    if len(parts) != len(GPU_FIELDS):
        return None
    row = dict(zip(GPU_FIELDS, parts))
    for key in ("clocks.gr", "clocks.mem", "utilization.gpu", "power.draw", "temperature.gpu", "pcie.link.gen.gpucurrent"):
        try:
            row[key] = float(row[key])
        except ValueError:
            row[key] = None
    return row


class Jsonl:
    def __init__(self, path):
        self.lock = threading.Lock()
        self.file = Path(path).open("x", buffering=1 << 16)
        self.count = 0

    def write(self, row):
        with self.lock:
            self.count += 1
            self.file.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    def close(self):
        with self.lock:
            self.file.flush()
            os.fsync(self.file.fileno())
            self.file.close()


def power_source(root=None):
    """The host's power source as WSL exposes it, read-only: {supply: online or status}, or None if not exposed."""
    root = Path(root or POWER_SUPPLY)
    found = {}
    for supply in sorted(root.glob("*")) if root.is_dir() else ():
        for name in ("online", "status"):
            try:
                found[supply.name + "." + name] = (supply / name).read_text().strip()
            except OSError:
                pass
    return found or None


def host_sample(pid=None, proc=Path("/proc"), power=None):
    cpu = (Path(proc) / "stat").read_text().splitlines()[0].split()[1:]
    row = {"mono_ns": time.monotonic_ns(), "cpu": [int(x) for x in cpu],
           "loadavg": [float(x) for x in (Path(proc) / "loadavg").read_text().split()[:3]],
           "power": power_source(power)}
    if pid is not None:
        try:
            fields = (Path(proc) / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()
            row["gazebo"] = {"pid": pid, "utime": int(fields[11]), "stime": int(fields[12]), "threads": int(fields[17])}
        except (OSError, IndexError, ValueError):
            row["gazebo"] = None
    return row


# ---- the listener (a child process, like the flights' bridges) -------------------------------------------------------
def varint(raw, pos):
    value, shift = 0, 0
    while True:
        byte = raw[pos]
        pos += 1
        value |= (byte & 127) << shift
        if not byte & 128:
            return value, pos
        shift += 7
        if shift > 63:
            raise ValueError("varint")


def field(raw, number):
    """The first length-delimited field `number` of a protobuf message, as a memoryview (or None)."""
    raw, pos = memoryview(raw), 0
    while pos < len(raw):
        key, pos = varint(raw, pos)
        kind = key & 7
        if kind == 0:
            _, pos = varint(raw, pos)
        elif kind == 2:
            size, pos = varint(raw, pos)
            if key >> 3 == number:
                return raw[pos:pos + size]
            pos += size
        elif kind == 1:
            pos += 8
        elif kind == 5:
            pos += 4
        else:
            raise ValueError("wire type %d" % kind)
    return None


def time_ns(raw):
    """gz.msgs.Time {1 sec, 2 nsec} in ns."""
    sec = nsec = 0
    raw, pos = memoryview(raw), 0
    while pos < len(raw):
        key, pos = varint(raw, pos)
        if key & 7 != 0:
            raise ValueError("Time wire type")
        value, pos = varint(raw, pos)
        if key >> 3 == 1:
            sec = value
        elif key >> 3 == 2:
            nsec = value
    return sec * 1_000_000_000 + nsec


def stamp_ns(raw):
    """A sensor message's header stamp (field 1 header, its field 1 stamp)."""
    header = field(raw, 1)
    stamp = None if header is None else field(header, 1)
    if stamp is None:
        raise ValueError("no header stamp")
    return time_ns(stamp)


def clock_sim_ns(raw):
    """gz.msgs.Clock: field 4 sim."""
    sim = field(raw, 4)
    if sim is None:
        raise ValueError("no sim time")
    return time_ns(sim)


def listen(out):
    from gz.transport13 import Node, SubscribeOptions
    out = Path(out)
    streams = {k: Jsonl(out / (k + ".jsonl")) for k in ("clock", "depth", "lidar", "camera_info")}
    errors = []

    def receiver(kind, decode):
        stream = streams[kind]

        def receive(raw, _info):
            mono = time.monotonic_ns()
            try:
                stream.write({"sim_ns": decode(raw), "mono_ns": mono})
                if stream.count == 1:
                    (out / ("first-" + kind)).write_text(str(mono))
            except Exception as exc:  # recorded, never hidden
                if len(errors) < 20:
                    errors.append("%s:%s:%s" % (kind, type(exc).__name__, exc))
        return receive

    node = Node()
    options = SubscribeOptions()
    subscribed = {"clock": node.subscribe_raw(TOPICS["clock"], receiver("clock", clock_sim_ns), "gz.msgs.Clock", options),
                  "depth": node.subscribe_raw(TOPICS["depth"], receiver("depth", stamp_ns), "gz.msgs.Image", options),
                  "camera_info": node.subscribe_raw(TOPICS["camera_info"], receiver("camera_info", stamp_ns),
                                                    "gz.msgs.CameraInfo", options),
                  "lidar": node.subscribe_raw(TOPICS["lidar"], receiver("lidar", stamp_ns), "gz.msgs.LaserScan", options)}
    stopping = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    (out / "listener-ready").write_text("1")
    stopping.wait()
    for topic in TOPICS.values():
        node.unsubscribe(topic)
    time.sleep(0.2)
    for s in streams.values():
        s.close()
    (out / "listener-closed.json").write_text(json.dumps(
        {"subscribed": {k: bool(v) for k, v in subscribed.items()}, "counts": {k: s.count for k, s in streams.items()},
         "errors": errors}, indent=1) + "\n")
    return 0 if all(subscribed.values()) and not errors else 4


# ---- the sequence -----------------------------------------------------------------------------------------------------
def stop(process, grace=STOP_GRACE_S):
    """SIGINT to the process group, SIGKILL after `grace`; returns what happened."""
    began = time.monotonic()
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        code = process.wait(timeout=grace)
        return {"exit_code": code, "killed": False, "stop_wall_s": round(time.monotonic() - began, 3)}
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        return {"exit_code": process.wait(), "killed": True, "stop_wall_s": round(time.monotonic() - began, 3)}


def gz(env, *args, timeout=15):
    return subprocess.run(["gz", *args], env=env, capture_output=True, text=True, timeout=timeout)


def prepare(root, out):
    """A new output directory with copies of the source run's world, server configuration and model variants."""
    source = Path(root) / "runs" / SOURCE_RUN
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    shutil.copytree(source / "world", out / "world")
    shutil.copy2(source / "p9_gz_server.config", out / "p9_gz_server.config")
    flown = (source / "models/x500_depth/model.sdf").read_text()
    for variant in ("as_flown", "no_lidar", "no_camera"):
        folder = out / ("models-" + variant) / "x500_depth"
        folder.mkdir(parents=True)
        shutil.copy2(source / "models/x500_depth/model.config", folder / "model.config")
        (folder / "model.sdf").write_text(model_variant(flown, variant))
    files = ["world/default.sdf", "world/obstacles.json", "p9_gz_server.config", "models/x500_depth/model.sdf",
             "rootfs/gz_env.sh"]
    copied = {"source_run": SOURCE_RUN, "source_sha256": {f: sha256(source / f) for f in files},
              "copy_sha256": {"world/default.sdf": sha256(out / "world/default.sdf"),
                              "world/obstacles.json": sha256(out / "world/obstacles.json"),
                              "p9_gz_server.config": sha256(out / "p9_gz_server.config"),
                              **{"models-%s/x500_depth/model.sdf" % v: sha256(out / ("models-" + v) / "x500_depth/model.sdf")
                                 for v in ("as_flown", "no_lidar", "no_camera")}}}
    return copied, parse_gz_env((source / "rootfs/gz_env.sh").read_text())


def run_setting(setting, out, profile, host):
    work = Path(out) / setting["name"]
    (work / "tmp").mkdir(parents=True)
    env = gazebo_env(os.environ, setting, out, host["px4_paths"], profile)
    record = {"setting": setting, "partition": env["GZ_PARTITION"], "events": {}}
    mark = lambda name: record["events"].__setitem__(name, time.monotonic_ns())  # noqa: E731
    log = (work / "gz-server.log").open("x")
    mark("gazebo_start")
    server = subprocess.Popen(["gz", "sim", "--verbose=1", "-r", "-s", str(Path(out) / "world/default.sdf")],
                              env=gz_sim_env(env, setting, profile), cwd=work, stdout=log, stderr=log,
                              stdin=subprocess.DEVNULL, start_new_session=True)
    host["pid"] = server.pid
    listener = None
    try:
        deadline = time.monotonic() + READY_TIMEOUT_S
        while "Service providers" not in gz(env, "service", "-i", "--service", "/world/%s/scene/info" % WORLD).stdout:
            if time.monotonic() > deadline or server.poll() is not None:
                raise RuntimeError("gazebo_not_ready")
            time.sleep(1.0)
        mark("world_ready")
        listener = subprocess.Popen([sys.executable, "-B", __file__, "listen", "--out", str(work)], env=env, cwd=work,
                                    stdout=(work / "listener.log").open("x"), stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, start_new_session=True)
        while not (work / "listener-ready").exists():
            if listener.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("listener_not_ready")
            time.sleep(0.2)
        reply = gz(env, "service", "-s", "/world/%s/create" % WORLD, "--reqtype", "gz.msgs.EntityFactory",
                   "--reptype", "gz.msgs.Boolean", "--timeout", "5000",
                   "--req", spawn_request(Path(out) / ("models-" + setting["model"])))
        record["spawn_reply"] = reply.stdout.strip()[:200]
        if "data: true" not in reply.stdout:
            raise RuntimeError("spawn_failed")
        mark("spawned")
        want = {"as_flown": ("depth", "lidar"), "no_lidar": ("depth",), "no_camera": ("lidar",)}[setting["model"]]
        deadline = time.monotonic() + SENSOR_TIMEOUT_S
        while not all((work / ("first-" + k)).exists() for k in want):
            if time.monotonic() > deadline:
                raise RuntimeError("sensors_silent:" + ",".join(want))
            time.sleep(0.5)
        mark("sensors_active")
        time.sleep(WARMUP_WALL_S)
        mark("measure_start")
        time.sleep(MEASURE_WALL_S)
        mark("measure_end")
        record["completed"] = True
    except Exception as exc:
        record["completed"] = False
        record["error"] = "%s:%s" % (type(exc).__name__, exc)
    finally:
        record["listener_stop"] = stop(listener, 10.0) if listener is not None else None
        record["gazebo_stop"] = stop(server)
        host["pid"] = None
        mark("stopped")
        log.close()
        ogre = Path.home() / ".gz/rendering/ogre2.log"
        if ogre.exists():
            shutil.copy2(ogre, work / "ogre2.log")
        record["left_running"] = simulator_processes(process_pattern())
        (work / "setting.json").write_text(json.dumps(record, indent=1) + "\n")
    return record


def selected(names=None):
    """The settings to run, in the table's order: all of them, or the named ones (each known, none twice)."""
    if names is None:
        return SETTINGS
    known = [s["name"] for s in SETTINGS]
    if not names or len(set(names)) != len(names) or any(n not in known for n in names):
        raise SystemExit("--settings takes distinct names from %s" % known)
    return tuple(s for s in SETTINGS if s["name"] in names)


def run(root, out, authorization, names=None):
    chosen = selected(names)
    pattern = process_pattern()
    busy = simulator_processes(pattern)
    if busy:
        raise SystemExit("Refusing to start: simulator processes are running: %s" % busy)
    profile = json.loads(D3D12_PROFILE.read_text())
    pins = {p: sha256(p) for p in profile["pinned_libraries"]}
    copied, gz_pins = prepare(root, out)
    meta = {"contract": CONTRACT, "authorization": authorization, "tool_sha256": sha256(__file__),
            "started_unix_ns": time.time_ns(), "started_mono_ns": time.monotonic_ns(),
            "settings": list(chosen), "warmup_wall_s": WARMUP_WALL_S, "measure_wall_s": MEASURE_WALL_S,
            "d3d12_profile_sha256": sha256(D3D12_PROFILE), "d3d12_libraries_match_profile":
                {p: pins[p] == want for p, want in profile["pinned_libraries"].items()},
            "copies": copied, "px4_paths": gz_pins, "uname": os.uname().release, "nproc": os.cpu_count()}
    (Path(out) / "meta.json").write_text(json.dumps(meta, indent=1) + "\n")
    gpu_rows, host_rows = Jsonl(Path(out) / "gpu.jsonl"), Jsonl(Path(out) / "host.jsonl")
    host = {"pid": None, "px4_paths": gz_pins}
    done = threading.Event()
    smi = subprocess.Popen([NVIDIA_SMI, "--query-gpu=" + ",".join(GPU_FIELDS), "--format=csv,noheader,nounits",
                            "-lms", str(GPU_PERIOD_MS)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                           start_new_session=True)

    def read_gpu():
        for line in smi.stdout:
            row = parse_gpu_line(line)
            if row is not None:
                row["mono_ns"] = time.monotonic_ns()
                gpu_rows.write(row)

    def sample_host():
        while not done.wait(HOST_PERIOD_S):
            host_rows.write(host_sample(host["pid"]))
    threads = [threading.Thread(target=read_gpu, daemon=True), threading.Thread(target=sample_host, daemon=True)]
    for t in threads:
        t.start()
    records = []
    try:
        for i, setting in enumerate(chosen):
            if i:
                time.sleep(PAUSE_BETWEEN_S)
            records.append(run_setting(setting, out, profile, host))
            print("%s: %s" % (setting["name"], "completed" if records[-1]["completed"] else records[-1].get("error")),
                  flush=True)
            if not records[-1]["completed"] or records[-1]["left_running"]:
                break
    finally:
        done.set()
        stop(smi, 5.0)
        for t in threads:
            t.join(timeout=5)
        gpu_rows.close()
        host_rows.close()
        meta.update(finished_mono_ns=time.monotonic_ns(), completed=[r["setting"]["name"] for r in records if r["completed"]])
        (Path(out) / "meta.json").write_text(json.dumps(meta, indent=1) + "\n")
    return 0 if len(meta["completed"]) == len(chosen) else 3


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run")
    r.add_argument("--authorization", required=True, help="the operator's authorization, quoted as given")
    r.add_argument("--root", type=Path, default=Path(os.environ.get("GWM_SIM_ROOT", str(Path.home() / "uav_autonomy"))))
    r.add_argument("--out", type=Path)
    r.add_argument("--settings", nargs="+", metavar="NAME", help="run only these settings (default: all five)")
    listen_parser = sub.add_parser("listen")
    listen_parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.command == "listen":
        return listen(args.out)
    if not args.authorization.strip():
        raise SystemExit("run needs the operator's authorization")
    selected(args.settings)
    out = args.out or args.root / "diagnostics" / time.strftime("p9-q1-%Y%m%dT%H%M%SZ", time.gmtime())
    if out.exists():
        raise SystemExit("The output directory exists: %s" % out)
    return run(args.root, out, args.authorization, args.settings)


if __name__ == "__main__":
    sys.exit(main())
