"""P9 moving-obstacle models for a generated world (P9-C6 candidate; V2 to V4 reuse it if C6 adopts it).

Each obstacle is a vertical cylinder (E-1) whose pose the model-scoped `gz/p9_obstacle_system.py` sets at every step. It
has a collision and a contact sensor, as the accepted P4 boxes do, no gravity, and no world-level plugin.
"""
import json
import xml.etree.ElementTree as ET

CONTACT_PREFIX = "/gwm/p9/contacts/"
MODULE = "p9_obstacle_system"


def add_obstacles(world, obstacles):
    """Append one model per obstacle to the `<world>` element; return {name: contact topic}."""
    topics = {}
    for ob in obstacles:
        name, height, p0 = ob["id"], float(ob["height"]), ob["legs"][0]["p0"]
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "pose").text = " ".join(repr(float(v)) for v in (p0[0], p0[1], height / 2, 0, 0, 0))
        link = ET.SubElement(model, "link", name="obstacle_link")
        ET.SubElement(link, "gravity").text = "false"
        for kind in ("visual", "collision"):
            part = ET.SubElement(link, kind, name=kind)
            cylinder = ET.SubElement(ET.SubElement(part, "geometry"), "cylinder")
            ET.SubElement(cylinder, "radius").text = repr(float(ob["radius"]))
            ET.SubElement(cylinder, "length").text = repr(height)
        sensor = ET.SubElement(link, "sensor", name="contact", type="contact")
        contact = ET.SubElement(sensor, "contact")
        ET.SubElement(contact, "collision").text = "collision"
        topics[name] = CONTACT_PREFIX + name
        ET.SubElement(contact, "topic").text = topics[name]  # inside <contact>: Gazebo ignores it under <sensor> (C6)
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "100"
        plugin = ET.SubElement(model, "plugin", filename="gz-sim-python-system-loader-system",
                               name="gz::sim::systems::PythonSystemLoader")
        ET.SubElement(plugin, "module_name").text = MODULE
    return topics


def add_p4_contact_sensor(world, name):
    """Give a static box the contact sensor exactly as the accepted P4 worlds write it (`p4_worlds._box`), with its topic
    under `<sensor>`. C6b uses it to show whether that sensor ever delivers."""
    link = next(m for m in world.findall("model") if m.get("name") == name).find("link")
    sensor = ET.SubElement(link, "sensor", name="contact", type="contact")
    ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "collision"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "100"
    ET.SubElement(sensor, "topic").text = "/gwm/p4/contacts/" + name
    default = "/world/%s/model/%s/link/obstacle_link/sensor/contact/contact" % (world.get("name"), name)
    return ["/gwm/p4/contacts/" + name, default]


def trajectories(obstacles):
    """The JSON text `GWM_P9_OBSTACLES` names."""
    return json.dumps({ob["id"]: {"height": ob["height"], "legs": ob["legs"]} for ob in obstacles}, sort_keys=True) + "\n"
