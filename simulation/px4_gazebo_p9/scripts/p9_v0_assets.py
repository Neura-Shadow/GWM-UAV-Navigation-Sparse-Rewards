"""P9 V0 assets (plan `configs/p9_v0_plan.json`): the composed depth + lidar model, the ground world, the bridge.

Everything here is a pure function of the plan and the pinned PX4 base files, so the same plan always yields the same
bytes (their SHA-256 go in the run summary).
* **Model:** `p9_x500_depth_lidar_<hz>hz` is PX4's `x500_depth` (x500 + OakD-Lite + CameraJoint, unchanged) plus one
  `lidar_link` that carries `lidar_2d_v2`'s inertia, collisions, mesh and `gpu_lidar` sensor. Only the link name, its
  pose, the explicit topic and the update rate differ from PX4's `x500_lidar_2d`.
* **World:** the pinned PX4 `default.sdf`, renamed, with the static boxes of the plan and the vehicle included at the
  origin. As in P4, no world plugin is added (PX4's server.config supplies the systems).
* **Bridge:** `ros_gz` parameter_bridge entries for the depth image (as P3) and, in C1/C2, the LaserScan.
"""
import math
import xml.etree.ElementTree as ET

import p9_worlds

LIDAR_TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="{name}">
    <include merge="true">
      <uri>model://x500</uri>
    </include>
    <include merge="true">
      <uri>model://OakD-Lite</uri>
      <pose>.12 .03 .242 0 0 0</pose>
    </include>
    <joint name="CameraJoint" type="fixed">
      <parent>base_link</parent>
      <child>camera_link</child>
      <pose relative_to="base_link">.12 .03 .242 0 0 0</pose>
    </joint>
    <link name="{link}">
      <pose>{link_pose}</pose>
      <inertial>
        <pose>0 0 0.0435 0 0 0</pose>
        <mass>0.37</mass>
        <inertia>
          <ixx>0.00034437749999999994</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.00034437749999999994</iyy>
          <iyz>0</iyz>
          <izz>0.00022199999999999998</izz>
        </inertia>
      </inertial>
      <collision name="lidar_collision_base">
        <pose>0 0 0.0205 0 0 0</pose>
        <geometry><box><size>0.06 0.06 0.041</size></box></geometry>
      </collision>
      <collision name="lidar_collision_mid">
        <pose>0 0 0.055 0 0 0</pose>
        <geometry><cylinder><radius>0.025</radius><length>0.028</length></cylinder></geometry>
      </collision>
      <collision name="lidar_collision_top">
        <pose>0 0 0.078 0 0 0</pose>
        <geometry><box><size>0.056 0.056 0.018</size></box></geometry>
      </collision>
      <visual name="lidar_visual">
        <geometry><mesh><uri>model://lidar_2d_v2/meshes/lidar_2d_v2.dae</uri></mesh></geometry>
      </visual>
      <sensor name="{sensor}" type="gpu_lidar">
        <gz_frame_id>{link}</gz_frame_id>
        <pose>{sensor_pose}</pose>
        <topic>{topic}</topic>
        <ray>
          <scan>
            <horizontal>
              <samples>{samples}</samples>
              <resolution>1</resolution>
              <min_angle>{min_angle}</min_angle>
              <max_angle>{max_angle}</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>{range_min}</min>
            <max>{range_max}</max>
            <resolution>{resolution}</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>{noise}</stddev>
          </noise>
        </ray>
        <always_on>0</always_on>
        <update_rate>{hz}</update_rate>
        <visualize>false</visualize>
      </sensor>
    </link>
    <joint name="LidarJoint" type="fixed">
      <parent>base_link</parent>
      <child>{link}</child>
    </joint>
  </model>
</sdf>
"""

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>P9 V0 measurement model: PX4 x500_depth plus lidar_2d_v2 at {hz} Hz (configs/p9_v0_plan.json)</description>
</model>
"""

BRIDGE_ENTRY = """- ros_topic_name: {ros}
  gz_topic_name: {gz}
  ros_type_name: {ros_type}
  gz_type_name: {gz_type}
  direction: GZ_TO_ROS
  publisher_queue: 8
  subscriber_queue: 8
  qos_profile: SENSOR_DATA
  lazy: false
"""


def _num(v):
    return repr(float(v))


def _pose(values):
    return " ".join(_num(v) for v in values)


def configuration(plan, name):
    if name not in plan["configurations"]:
        raise ValueError("unknown V0 configuration: %r" % (name,))
    return plan["configurations"][name]


def lidar_spec(plan, name):
    """The plan's lidar parameters with the configuration's own overrides (V0b: samples, angles)."""
    return dict(plan["lidar"], **configuration(plan, name).get("lidar", {}))


def lidar_model(plan, name):
    """(model_name, {relative path: text}) for a lidar configuration; ({...}) is empty for one without lidar, which
    uses PX4's x500_depth."""
    config = configuration(plan, name)
    if config["lidar_hz"] is None:
        if config["model"] != "x500_depth":
            raise ValueError("a configuration without lidar must use PX4's x500_depth")
        return config["model"], {}
    hz = int(config["lidar_hz"])
    stem = "p9_x500_depth_lidar_%dhz" % hz
    if config["model"] != stem and not config["model"].startswith(stem + "_"):
        raise ValueError("model name must state the lidar rate")
    lidar = lidar_spec(plan, name)
    text = LIDAR_TEMPLATE.format(
        name=config["model"], link=lidar["link"], link_pose=_pose(lidar["link_pose_model"]), sensor=lidar["sensor"],
        sensor_pose=_pose(lidar["sensor_pose_link"]), topic=lidar["gz_topic"], samples=int(lidar["samples"]),
        min_angle=_num(lidar["min_angle_rad"]), max_angle=_num(lidar["max_angle_rad"]),
        range_min=_num(lidar["range_min_m"]), range_max=_num(lidar["range_max_m"]),
        resolution=_num(lidar["range_resolution_m"]), noise=_num(lidar["noise_stddev_m"]), hz=hz)
    ET.fromstring(text.encode())  # well-formed or raise
    folder = config["model"]
    return config["model"], {folder + "/model.sdf": text, folder + "/model.config": MODEL_CONFIG.format(name=folder, hz=hz)}


def world(plan, base_world_text, name):
    """(sdf_text, declaration): the pinned default world, renamed, with the plan's boxes and the vehicle."""
    config = configuration(plan, name)
    spec = plan["world"]
    root = ET.fromstring(base_world_text)
    w = root.find("world")
    if w is None or w.get("name") != "default":
        raise ValueError("unexpected pinned base world structure")
    if w.find("plugin") is not None:
        raise ValueError("the pinned base world must not declare plugins; PX4 server.config supplies the systems")
    w.set("name", spec["name"])
    boxes = []
    for b in spec["boxes"]:
        model = ET.SubElement(w, "model", name=b["name"])
        ET.SubElement(model, "static").text = "true"
        center = [float(b["center"][0]), float(b["center"][1]), float(spec["box_center_height_m"])]
        ET.SubElement(model, "pose").text = _pose(center + [0, 0, 0])
        link = ET.SubElement(model, "link", name="obstacle_link")
        dims = _pose([b["size"][0], b["size"][1], spec["box_height_m"]])
        for kind in ("visual", "collision"):
            part = ET.SubElement(link, kind, name=kind)
            ET.SubElement(ET.SubElement(ET.SubElement(part, "geometry"), "box"), "size").text = dims
        boxes.append({"name": b["name"], "center_m": center,
                      "size_m": [float(b["size"][0]), float(b["size"][1]), float(spec["box_height_m"])]})
    obstacles = config.get("obstacles") or []  # P9-C6: moving obstacles, declared by the plan
    contact_topics = p9_worlds.add_obstacles(w, obstacles)
    p4_topics = [t for name in config.get("p4_contact_boxes", ()) for t in p9_worlds.add_p4_contact_sensor(w, name)]
    include = ET.SubElement(w, "include")
    ET.SubElement(include, "uri").text = "model://" + config["model"]
    ET.SubElement(include, "name").text = spec["vehicle_name"]
    ET.SubElement(include, "pose").text = _pose(spec["vehicle_pose_world"])
    declaration = {"contract": "p9-v0-world-declaration-v1", "world": spec["name"], "configuration": name,
                   "model": config["model"], "vehicle_name": spec["vehicle_name"],
                   "vehicle_pose_world": spec["vehicle_pose_world"], "frame": spec["frame"], "boxes": boxes}
    if obstacles:
        declaration.update(obstacles=[o["id"] for o in obstacles], contact_topics=contact_topics, p4_contact_topics=p4_topics)
    return ET.tostring(root, encoding="unicode"), declaration


def bridge(plan, name):
    config = configuration(plan, name)
    depth = plan["depth"]
    text = BRIDGE_ENTRY.format(ros=depth["ros_topic"], gz=depth["gz_topic"], ros_type="sensor_msgs/msg/Image",
                               gz_type="gz.msgs.Image")
    if config["lidar_hz"] is not None:
        lidar = lidar_spec(plan, name)
        text += BRIDGE_ENTRY.format(ros=lidar["ros_topic"], gz=lidar["gz_topic"], ros_type="sensor_msgs/msg/LaserScan",
                                    gz_type="gz.msgs.LaserScan")
    return text


def beam_angles(lidar_info):
    """World-frame-free beam angles from the scan's own angle_min/angle_step/count."""
    return [lidar_info["angle_min"] + i * lidar_info["angle_step"] for i in range(int(lidar_info["count"]))]


def ray_box(origin, angle, box):
    """Distance along a horizontal ray from `origin` (x, y) at `angle` to an axis-aligned box, or None."""
    dx, dy = math.cos(angle), math.sin(angle)
    (cx, cy), (sx, sy) = box["center_m"][:2], box["size_m"][:2]
    t0, t1 = -math.inf, math.inf
    for o, d, lo, hi in ((origin[0], dx, cx - sx / 2, cx + sx / 2), (origin[1], dy, cy - sy / 2, cy + sy / 2)):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return None
            continue
        a, b = (lo - o) / d, (hi - o) / d
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    if t0 > t1 or t1 <= 0:
        return None
    return t0 if t0 > 0 else 0.0


def yaw_of(q_wxyz):
    w, x, y, z = q_wxyz
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def expected_box_hits(origin, yaw, angles, boxes):
    """{box name: [(beam index, analytic range)]} for every beam whose ray meets the box first among all boxes."""
    hits = {}
    for i, a in enumerate(angles):
        best = None
        for box in boxes:
            r = ray_box(origin, yaw + a, box)
            if r is not None and (best is None or r < best[1]):
                best = (box["name"], r)
        if best is not None:
            hits.setdefault(best[0], []).append((i, best[1]))
    return hits
