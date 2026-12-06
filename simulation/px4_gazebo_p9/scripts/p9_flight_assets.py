"""P9 flight assets: the scenario world, the vehicle model PX4 spawns, the lidar bridge and the run-local `gz_env.sh`.

Everything is a pure function of the approved specs (`configs/p9_scenarios.json`), the V0b plan's C3 configuration
(contract B3: the lidar "on the pinned composed model of V0b C3") and the pinned PX4 files, so the same inputs always
give the same bytes. The runner records their SHA-256, and the candidate binds the world hashes.

* **World:** the pinned PX4 `default.sdf` (its name `default` kept, as P4 kept it), with the scenario's static boxes
  (4 m tall, centred at 2 m, as in P4) and its moving obstacles (`p9_worlds.add_obstacles`, model-scoped system,
  P9-C6). **Every contact sensor names its topic under `<contact>`**, where Gazebo reads it (addendum F-CT-1 §5):
  `contact_topics_where_read` must hold for every generated world. The vehicle is not in the world: PX4 spawns it.
* **Vehicle:** PX4 spawns `file://${PX4_GZ_MODELS}/x500_depth/model.sdf` as `x500_depth_71` (`px4-rc.gzsim`). The run's
  model folder holds `x500_depth/model.sdf`, byte-identical to V0b C3's composed model (PX4's `x500_depth` plus one
  `lidar_link`); the spawn request names the instance, so the file's own model name does not matter.
* **Lidar bridge:** one `ros_gz` entry from the model's lidar topic to the stack's scan topic (`p9_impl_params.json`).
* **`gz_env.sh`:** the run-local copy PX4 sources before it starts Gazebo. Its world and model folders point at the
  run, the pinned models stay on the resource path, and the obstacle system's module path and trajectory file are
  exported there only, so no stack process receives them (B4). Its server configuration is the run's copy below.
* **Server configuration (F2b, the V2 design §17; findings F-HD-1 and §10):** the pinned PX4 `server.config` without
  its one Magnetometer system. gz-sim creates magnetometer sensors only in that system, so the vehicle's
  `magnetometer_sensor` publishes nothing, and PX4's own `sensor_mag_sim` (from PX4's table) is the only magnetometer.
  Every other line is kept byte for byte; the vehicle model is unchanged.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import p9_v0_assets as A
import p9_worlds

P9 = Path(__file__).resolve().parents[1]
V0B_PLAN = P9 / "configs/p9_v0b_plan.json"
V0B_CONFIG = "C3"
WORLD_NAME = "default"
VEHICLE = "x500_depth_71"
MODEL_FOLDER = "x500_depth"  # PX4_SIM_MODEL gz_x500_depth
BOX_CONTACT_PREFIX = p9_worlds.CONTACT_PREFIX
DECLARATION_CONTRACT = "p9-flight-world-v1"
SERVER_CONFIG = "src/modules/simulation/gz_bridge/server.config"  # in the PX4 tree; a V0b asset pin
MAGNETOMETER_SYSTEM = "gz::sim::systems::Magnetometer"


def _num(v):
    return repr(float(v))


def scenarios(path=None):
    return json.loads(Path(path or P9 / "configs/p9_scenarios.json").read_text())


def scenario(sid, doc=None):
    doc = doc or scenarios()
    found = [s for s in doc["scenarios"] if s["id"] == sid]
    if len(found) != 1:
        raise KeyError("no scenario %r in the approved specs" % (sid,))
    return found[0]


def vehicle_model(plan=None):
    """{relative path: text} of the model folder PX4 spawns from: V0b C3's composed model, as V0b ran it."""
    plan = plan or json.loads(V0B_PLAN.read_text())
    _name, files = A.lidar_model(plan, V0B_CONFIG)
    sdf = next(text for rel, text in files.items() if rel.endswith("/model.sdf"))
    return {MODEL_FOLDER + "/model.sdf": sdf,
            MODEL_FOLDER + "/model.config": A.MODEL_CONFIG.format(name=MODEL_FOLDER, hz=plan["configurations"][V0B_CONFIG]["lidar_hz"])}


def lidar_spec(plan=None):
    plan = plan or json.loads(V0B_PLAN.read_text())
    return A.lidar_spec(plan, V0B_CONFIG)


def world(scn, base_world_text, envelope):
    """(sdf_text, declaration) for one approved scenario."""
    root = ET.fromstring(base_world_text)
    w = root.find("world")
    if w is None or w.get("name") != WORLD_NAME:
        raise ValueError("unexpected pinned base world structure")
    if w.find("plugin") is not None:
        raise ValueError("the pinned base world must not declare plugins; PX4 server.config supplies the systems")
    if any(m.get("name") in {b["name"] for b in scn["boxes"]} | {o["id"] for o in scn["obstacles"]} for m in w.findall("model")):
        raise ValueError("the pinned base world already holds a model of this scenario")
    height = float(envelope["height"])
    boxes, topics = [], {}
    for b in scn["boxes"]:
        model = ET.SubElement(w, "model", name=b["name"])
        ET.SubElement(model, "static").text = "true"
        center = [float(b["center"][0]), float(b["center"][1]), height / 2]
        ET.SubElement(model, "pose").text = " ".join(_num(v) for v in center + [0, 0, 0])
        link = ET.SubElement(model, "link", name="obstacle_link")
        dims = " ".join(_num(v) for v in (b["size"][0], b["size"][1], height))
        for kind in ("visual", "collision"):
            part = ET.SubElement(link, kind, name=kind)
            ET.SubElement(ET.SubElement(ET.SubElement(part, "geometry"), "box"), "size").text = dims
        sensor = ET.SubElement(link, "sensor", name="contact", type="contact")
        contact = ET.SubElement(sensor, "contact")
        ET.SubElement(contact, "collision").text = "collision"
        topics[b["name"]] = BOX_CONTACT_PREFIX + b["name"]
        ET.SubElement(contact, "topic").text = topics[b["name"]]  # where Gazebo reads it (F-CT-1)
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "100"
        boxes.append({"name": b["name"], "center_m": center, "size_m": [float(b["size"][0]), float(b["size"][1]), height]})
    topics.update(p9_worlds.add_obstacles(w, scn["obstacles"]))
    text = ET.tostring(root, encoding="unicode")
    bad = contact_topics_where_read(text)
    if bad:
        raise ValueError("contact sensors without their topic under <contact>: " + ", ".join(bad))
    declaration = {"contract": DECLARATION_CONTRACT, "world": WORLD_NAME, "scenario": scn["id"],
                   "scenario_sha256": scn["sha256"], "kind": scn["kind"], "family": scn["family"], "vehicle_name": VEHICLE,
                   "frame": "world ENU metres; PX4 spawns the vehicle at the origin facing +x; boxes are static, "
                            "%.1f m tall, centred at %.1f m" % (height, height / 2),
                   "boxes": boxes, "obstacles": [o["id"] for o in scn["obstacles"]], "contact_topics": topics,
                   "transit_start_s": scn["transit_start_s"], "mission": scn["mission"]}
    return text, declaration


def contact_topics_where_read(text):
    """Names of models whose contact sensor does not carry its topic under `<contact>`, or also carries one under
    `<sensor>` (the P4 form Gazebo ignores). Empty for a correct world."""
    bad = []
    for model in ET.fromstring(text).find("world").findall("model"):
        for sensor in model.iter("sensor"):
            if sensor.get("type") == "contact" and (sensor.find("contact/topic") is None or sensor.find("topic") is not None):
                bad.append(model.get("name"))
    return bad


def bridge(impl, plan=None):
    """The lidar's ros_gz parameter_bridge entry: the model's own scan topic to the stack's scan topic."""
    lidar = lidar_spec(plan)
    return A.BRIDGE_ENTRY.format(ros=impl["topics"]["scan"], gz=lidar["gz_topic"], ros_type="sensor_msgs/msg/LaserScan",
                                 gz_type="gz.msgs.LaserScan")


def _plugin_names(text):
    return [p.get("name") for p in ET.fromstring(text).iter("plugin")]


def server_config(pinned_text):
    """F2b: the pinned `server.config` without its single Magnetometer-system line, every other line kept as it is.
    Refused unless that system is declared exactly once, on a line of its own."""
    names = _plugin_names(pinned_text)
    lines = pinned_text.splitlines(keepends=True)
    hits = [i for i, line in enumerate(lines) if MAGNETOMETER_SYSTEM in line]
    if names.count(MAGNETOMETER_SYSTEM) != 1 or len(hits) != 1:
        raise ValueError("server.config: the Magnetometer system is not declared exactly once")
    line = lines[hits[0]].strip()
    if not (line.startswith("<plugin ") and line.endswith("/>")):
        raise ValueError("server.config: the Magnetometer system is not a plugin line of its own")
    text = "".join(lines[:hits[0]] + lines[hits[0] + 1:])
    if _plugin_names(text) != [n for n in names if n != MAGNETOMETER_SYSTEM]:
        raise ValueError("server.config: dropping the Magnetometer system changed other systems")
    return text


def gz_env(text, worlds, models, systems=None, obstacles=None, *, server_config):
    """The run-local `gz_env.sh`: world and model folders in the run, the pinned models still on the resource path,
    Gazebo's server configuration the run's copy (F2b), and (with moving obstacles) the obstacle system's module folder
    and trajectory file, exported for Gazebo only."""
    lines = text.splitlines()

    def only(prefix):
        hits = [i for i, line in enumerate(lines) if line.startswith(prefix)]
        if len(hits) != 1:
            raise ValueError("gz_env.sh: %r is not a unique line" % prefix)
        return hits[0]

    pinned = lines[only("export PX4_GZ_MODELS=")].split("=", 1)[1]
    lines[only("export PX4_GZ_WORLDS=")] = "export PX4_GZ_WORLDS=" + str(worlds)
    lines[only("export PX4_GZ_MODELS=")] = "export PX4_GZ_MODELS=" + str(models)
    lines[only("export PX4_GZ_SERVER_CONFIG=")] = "export PX4_GZ_SERVER_CONFIG=" + str(server_config)
    if lines[only("export GZ_SIM_SERVER_CONFIG_PATH=")] != "export GZ_SIM_SERVER_CONFIG_PATH=$PX4_GZ_SERVER_CONFIG":
        raise ValueError("gz_env.sh: unexpected GZ_SIM_SERVER_CONFIG_PATH line")
    resource = only("export GZ_SIM_RESOURCE_PATH=")
    if lines[resource] != "export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:$PX4_GZ_WORLDS":
        raise ValueError("gz_env.sh: unexpected GZ_SIM_RESOURCE_PATH line")
    lines[resource] = "export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_GZ_MODELS:%s:$PX4_GZ_WORLDS" % pinned
    if (systems is None) != (obstacles is None):
        raise ValueError("the obstacle system needs both its module folder and its trajectory file")
    if systems is not None:
        lines += ["", "# P9: the model-scoped obstacle system (P9-C6), for Gazebo only",
                  "export PYTHONPATH=%s${PYTHONPATH:+:$PYTHONPATH}" % systems, "export GWM_P9_OBSTACLES=%s" % obstacles]
    return "\n".join(lines) + "\n", pinned
