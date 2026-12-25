"""P9 V0 geometry check (offline): the lidar mount, field of view and occlusion against the vehicle's own visuals.

Independent of the asset generator: it reads the composed model SDF as Gazebo would (merge includes, the included
model's own pose when the include gives none, link and visual poses), takes every visual of the vehicle from the
pinned PX4 meshes (COLLADA and STL vertices, with their node transforms and units) and primitives, and reports, in the
model frame:
* the beam plane height of the declared `gpu_lidar`, and every visual's vertical extent and horizontal distance from
  the sensor axis;
* a visual is **clear** when its vertical extent misses the beam plane, or when it lies wholly inside the sensor's
  minimum range (the lidar's own housing); for each clear visual outside the minimum range, the tilt at which a beam
  would first reach it;
* every plan box lies wholly inside the scan's angular field from the declared sensor position, and no two boxes share
  a bearing (no box occludes another).
The `gpu_lidar` renders visuals, so visuals (not collisions) are what a beam can hit.

  p9_v0_geometry.py MODEL_SDF --plan PLAN --models PX4_MODELS_DIR     prints the JSON report; exit 0 when all clear
"""
import argparse
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

COLLADA = "{http://www.collada.org/2005/11/COLLADASchema}"


def pose_matrix(text):
    v = [float(x) for x in (text or "0 0 0 0 0 0").split()]
    x, y, z, roll, pitch, yaw = v + [0.0] * (6 - len(v))
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


def transform(m, points):
    return points @ m[:3, :3].T + m[:3, 3]


# ---- meshes -----------------------------------------------------------------------------------------------------------
def stl_points(path):
    data = Path(path).read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:1000]:
        return np.array([[float(t) for t in line.split()[1:4]] for line in data.decode().splitlines()
                         if line.strip().startswith("vertex")])
    n = struct.unpack("<I", data[80:84])[0]
    rows = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rows["v"].reshape(-1, 3).astype(np.float64)


def dae_points(path):
    root = ET.parse(path).getroot()
    unit = root.find(COLLADA + "asset/" + COLLADA + "unit")
    meter = float(unit.get("meter")) if unit is not None else 1.0
    up = root.findtext(COLLADA + "asset/" + COLLADA + "up_axis") or "Z_UP"
    if up != "Z_UP":
        raise ValueError("unsupported COLLADA up axis %s in %s" % (up, path))
    geometries = {}
    for g in root.iter(COLLADA + "geometry"):
        mesh = g.find(COLLADA + "mesh")
        if mesh is None:
            continue
        sources = {s.get("id"): s for s in mesh.findall(COLLADA + "source")}
        ref = mesh.find(COLLADA + "vertices/" + COLLADA + "input[@semantic='POSITION']").get("source").lstrip("#")
        values = [float(t) for t in sources[ref].findtext(COLLADA + "float_array").split()]
        geometries[g.get("id")] = np.array(values).reshape(-1, 3)
    out = []

    def walk(node, parent):
        m = parent.copy()
        for t in node:
            if t.tag == COLLADA + "matrix":
                m = m @ np.array([float(v) for v in t.text.split()]).reshape(4, 4)
            elif t.tag in (COLLADA + "translate", COLLADA + "rotate", COLLADA + "scale"):
                raise ValueError("unsupported COLLADA transform %s in %s" % (t.tag, path))
        for inst in node.findall(COLLADA + "instance_geometry"):
            out.append(transform(m, geometries[inst.get("url").lstrip("#")]))
        if node.find(COLLADA + "instance_node") is not None:
            raise ValueError("unsupported COLLADA instance_node in %s" % path)
        for child in node.findall(COLLADA + "node"):
            walk(child, m)

    for scene in root.iter(COLLADA + "visual_scene"):
        for node in scene.findall(COLLADA + "node"):
            walk(node, np.eye(4))
    return np.vstack(out) * meter


def geometry_points(geometry, models):
    if geometry.find("box") is not None:
        sx, sy, sz = (float(v) for v in geometry.findtext("box/size").split())
        return np.array([[a * sx / 2, b * sy / 2, c * sz / 2] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    if geometry.find("cylinder") is not None:
        r, h = float(geometry.findtext("cylinder/radius")), float(geometry.findtext("cylinder/length"))
        t = np.linspace(0, 2 * math.pi, 73)
        ring = np.stack([r * np.cos(t), r * np.sin(t)], axis=1)
        return np.vstack([np.c_[ring, np.full(len(t), z)] for z in (-h / 2, h / 2)])
    if geometry.find("sphere") is not None:
        r = float(geometry.findtext("sphere/radius"))
        return np.array([[a * r, b * r, c * r] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    if geometry.find("plane") is not None:
        if [float(v) for v in (geometry.findtext("plane/normal") or "0 0 1").split()] != [0.0, 0.0, 1.0]:
            raise ValueError("unsupported plane normal")
        sx, sy = (float(v) for v in geometry.findtext("plane/size").split())
        return np.array([[a * sx / 2, b * sy / 2, 0.0] for a in (-1, 1) for b in (-1, 1)])
    mesh = geometry.find("mesh")
    if mesh is None:
        raise ValueError("unsupported visual geometry")
    uri = mesh.findtext("uri").strip()
    if not uri.startswith("model://"):
        raise ValueError("unsupported mesh uri %s" % uri)
    path = Path(models) / uri[len("model://"):]
    points = stl_points(path) if path.suffix.lower() == ".stl" else dae_points(path)
    scale = [float(v) for v in (mesh.findtext("scale") or "1 1 1").split()]
    return points * np.array(scale)


# ---- the composed model -----------------------------------------------------------------------------------------------
def resolve(uri, models, here):
    name = uri.strip()[len("model://"):] if uri.strip().startswith("model://") else uri.strip()
    for base in (Path(models), Path(here).parent):
        if (base / name / "model.sdf").exists():
            return base / name / "model.sdf"
    raise FileNotFoundError(uri)


def compose(model_sdf, models):
    """(visuals [(name, points in the model frame)], sensors {name: (link, 4x4 in the model frame, element)})."""
    visuals, sensors, links = [], {}, {}

    def load(path, frame):
        model = ET.parse(path).getroot().find("model")
        for child in model:
            if child.tag == "include":
                if child.get("merge") != "true":
                    raise ValueError("only merge includes are expected inside the vehicle model")
                sub = resolve(child.findtext("uri"), models, path)
                pose = child.find("pose")
                if pose is None:
                    pose = ET.parse(sub).getroot().find("model").find("pose")
                load(sub, frame @ pose_matrix(pose.text if pose is not None else None))
            elif child.tag == "link":
                p = child.find("pose")
                rel = p.get("relative_to") if p is not None else None
                base = links[rel] if rel else frame
                m = base @ pose_matrix(p.text if p is not None else None)
                links[child.get("name")] = m
                for v in child.findall("visual"):
                    vm = m @ pose_matrix(v.findtext("pose"))
                    visuals.append((child.get("name") + "/" + v.get("name"), transform(vm, geometry_points(v.find("geometry"), models))))
                for s in child.findall("sensor"):
                    sensors[s.get("name")] = (child.get("name"), m @ pose_matrix(s.findtext("pose")), s)

    load(Path(model_sdf), np.eye(4))
    return visuals, sensors


def check(model_sdf, plan, models):
    lidar = plan["lidar"]
    visuals, sensors = compose(model_sdf, models)
    link, sm, element = sensors[lidar["sensor"]]
    origin = sm[:3, 3]
    level = np.allclose(sm[:3, :3], np.eye(3), atol=1e-12)
    rmin, rmax = float(element.findtext("ray/range/min")), float(element.findtext("ray/range/max"))
    amin = float(element.findtext("ray/scan/horizontal/min_angle"))
    amax = float(element.findtext("ray/scan/horizontal/max_angle"))
    rows, clear = [], True
    for name, pts in visuals:
        zlo, zhi = float(pts[:, 2].min()), float(pts[:, 2].max())
        d = np.hypot(pts[:, 0] - origin[0], pts[:, 1] - origin[1])
        row = {"visual": name, "z_m": [zlo, zhi], "horizontal_m": [float(d.min()), float(d.max())]}
        if zlo <= origin[2] <= zhi:
            row["in_beam_plane"] = True
            row["clear"] = float(d.max()) < rmin
            row["reason"] = "inside the minimum range" if row["clear"] else "crosses the beam plane outside the minimum range"
        else:
            gap = (origin[2] - zhi) if zhi < origin[2] else (zlo - origin[2])
            near = max(float(d.min()), rmin)
            row.update(in_beam_plane=False, clear=True, vertical_clearance_m=gap,
                       tilt_to_reach_rad=math.atan2(gap, near), reason="misses the beam plane")
        clear = clear and row["clear"]
        rows.append(row)
    outside = [r for r in rows if not r["in_beam_plane"]]
    tightest = min(outside, key=lambda r: r["tilt_to_reach_rad"]) if outside else None
    # Field of view and occlusion of the plan boxes from the declared sensor position (vehicle at the origin, yaw 0).
    vx, vy = plan["world"]["vehicle_pose_world"][:2]
    sx, sy = vx + origin[0], vy + origin[1]
    bearings = []
    for b in plan["world"]["boxes"]:
        (cx, cy), (w, h) = b["center"], b["size"]
        corners = [math.atan2(cy + j * h / 2 - sy, cx + i * w / 2 - sx) for i in (-1, 1) for j in (-1, 1)]
        if max(corners) - min(corners) > math.pi:
            raise ValueError("a box straddles the rear bearing")
        bearings.append((b["name"], min(corners), max(corners)))
    in_field = {n: amin < lo and hi < amax for n, lo, hi in bearings}
    ordered = sorted(bearings, key=lambda t: t[1])
    overlaps = [(a[0], b[0]) for a, b in zip(ordered, ordered[1:]) if b[1] <= a[2]]
    return {"contract": "p9-v0-geometry-check-v1", "model_sdf": str(model_sdf), "sensor_link": link,
            "sensor_origin_model_m": origin.tolist(), "sensor_level": bool(level), "range_m": [rmin, rmax],
            "angles_rad": [amin, amax], "visuals": rows, "all_visuals_clear": bool(clear),
            "tightest": tightest and {k: tightest[k] for k in ("visual", "vertical_clearance_m", "tilt_to_reach_rad")},
            "boxes": [{"name": n, "bearing_rad": [lo, hi], "in_field": in_field[n]} for n, lo, hi in bearings],
            "all_boxes_in_field": all(in_field.values()), "box_bearing_overlaps": overlaps,
            "passed": bool(clear and level and all(in_field.values()) and not overlaps)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("model_sdf", type=Path)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    args = parser.parse_args(argv)
    out = check(args.model_sdf, json.loads(args.plan.read_text()), args.models)
    print(json.dumps(out, indent=1))
    return 0 if out["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
