"""Heading study (finding F-HD-1): PX4's heading estimate against Gazebo truth in the retained SITL flights, and its cause.
Offline and read-only.

**Why it exists.** The P9 V2 flights showed the stack's heading about -0.10 rad (ENU) off truth (V2 design §9, F-V2-3),
also in P7 and P8 flights. This tool measures that offset in every retained flight that kept its PX4 log and its truth,
and tests one explanation against it.

**The explanation tested.** In the pinned stack (PX4 v1.17.0, Gazebo Harmonic gz-sim 8):
* gz-sim 8's Magnetometer system computes the field from its own table at the world's latitude and longitude and, by
  default (`use_earth_frame_ned` true), puts the north, east and down components on the world's x, y, z axes, which are
  east, north, up (gz-sim PR 2460, "Magnetometer: correct field calculation");
* PX4's `gz_bridge` maps the sensor's output as x = -y, y = -x, z = z (`GZBridge::magnetometerCallback`).

Together the vehicle senses, at every heading, a field whose east component is reversed: declination -D_gz
(`apparent_field`). EKF2 (`EKF2_DECL_TYPE` 3) takes +D_px4 from PX4's own table, so its heading is off truth by
D_px4 + D_gz in NED (clockwise), that is -(D_px4 + D_gz) in ENU yaw.

**Per run** with `rootfs/log/**/*.ulg` and `source/poses.jsonl`:
* EKF2's declination and magnetometer settings, and the GPS position, from the log;
* on the ground after alignment (truth at rest, from 10 s to takeoff): the declination of the logged `sensor_mag` field
  turned by the true heading, and the logged attitude's heading minus truth;
* airborne (truth z >= 1 m): the heading minus truth;
* `estimator_status.mag_inclination_ref_deg` (PX4's table inclination, to show which table EKF2 used);
* the SHA-256 of the log and the truth, and that no file read changed (size and mtime).

**The tables:** PX4's is read from the pinned tree (`geo_magnetic_tables.hpp`) and interpolated by PX4's rule. gz-sim 8's
is not on disk (a binary install); its four corner values around the world's location are quoted from
`src/systems/magnetometer/Magnetometer.cc` on the gz-sim8 branch (int8 degrees, 10° cells) and interpolated by the same
bilinear rule.

It is not part of any candidate, changes no run, no frozen file and no accepted record, and sets or relaxes no threshold.
The record is written once (exclusive create).

Usage (WSL): /usr/bin/python3 -B p9_heading_study.py [--root SIM_ROOT] [--px4-tree DIR] [--out PATH]
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import struct

import numpy as np

REPO = Path(__file__).resolve().parents[2]
CONTRACT = "p9-heading-study-v1"
VEHICLE = "x500_depth_71"
GROUND_FROM_S, AIRBORNE_Z_M, REST_Z_M = 10.0, 1.0, 0.05
GZ_SIM8_SOURCE = ("https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/systems/magnetometer/Magnetometer.cc "
                  "(declination_table, int8 degrees, rows lat -60..60, columns lon -180..180, 10 degree cells)")
GZ_SIM8_DECLINATION_CORNERS = {(40, 0): 0.0, (40, 10): 3.0, (50, 0): 0.0, (50, 10): 3.0}  # quoted, see GZ_SIM8_SOURCE
TOPICS = ("sensor_mag", "vehicle_attitude", "sensor_gps", "estimator_status")


# ---- a minimal ULog reader ---------------------------------------------------------------------------------------------
BASIC = {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i", "uint32_t": "I",
         "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d", "bool": "?", "char": "c"}


def _fields(spec):
    out = []
    for part in spec.split(";"):
        if part.strip():
            typ, name = part.strip().split(" ")
            n = None
            if "[" in typ:
                typ, rest = typ.split("[")
                n = int(rest.rstrip("]"))
            out.append((typ, n, name))
    return out


class ULog:
    """Parameters (first and last value) and the top-level fields of the instance-0 messages of `topics`."""

    def __init__(self, data, topics):
        if data[:7] != b"ULog\x01\x12\x35":
            raise ValueError("not a ULog file")
        self.formats, self.params, self.data, subs, sizes = {}, {}, {t: [] for t in topics}, {}, {}
        pos = 16
        while pos + 3 <= len(data):
            size, kind = struct.unpack_from("<HB", data, pos)
            body = data[pos + 3:pos + 3 + size]
            pos += 3 + size
            if kind == 0x44:  # 'D'
                name = subs.get(struct.unpack_from("<H", body, 0)[0])
                if name is not None:
                    self.data[name].append(self._decode(name, body[2:], sizes))
            elif kind == 0x46:  # 'F'
                name, spec = body.decode().split(":", 1)
                self.formats[name] = _fields(spec)
            elif kind == 0x50:  # 'P'
                klen = body[0]
                typ, name = body[1:1 + klen].decode().split(" ")
                value = struct.unpack_from("<f" if typ == "float" else "<i", body, 1 + klen)[0]
                self.params.setdefault(name, {"first": value})["last"] = value
            elif kind == 0x41:  # 'A'
                multi, msg_id = struct.unpack_from("<BH", body, 0)
                name = body[3:].decode()
                if name in self.data and multi == 0:
                    subs[msg_id] = name

    def _size(self, typ, sizes):
        if typ in BASIC:
            return struct.calcsize("<" + BASIC[typ])
        if typ not in sizes:
            sizes[typ] = sum(self._size(t, sizes) * (n or 1) for t, n, _ in self.formats[typ])
        return sizes[typ]

    def _decode(self, name, raw, sizes):
        out, off = {}, 0
        for typ, n, field in self.formats[name]:
            if typ in BASIC and not field.startswith("_padding"):
                values = struct.unpack_from("<%d%s" % (n or 1, BASIC[typ]), raw, off)
                out[field] = list(values) if n else values[0]
            off += self._size(typ, sizes) * (n or 1)
        return out


# ---- the tables ----------------------------------------------------------------------------------------------------------
def bilinear(corner, lat, lon, res=10.0):
    """PX4's and gz-sim's `get_table_data` rule; `corner(lat0, lon0)` gives a table value at a grid point."""
    lat0, lon0 = math.floor(lat / res) * res, math.floor(lon / res) * res
    a = min(max((lat - lat0) / res, 0.0), 1.0)
    b = min(max((lon - lon0) / res, 0.0), 1.0)
    low = b * (corner(lat0, lon0 + res) - corner(lat0, lon0)) + corner(lat0, lon0)
    high = b * (corner(lat0 + res, lon0 + res) - corner(lat0 + res, lon0)) + corner(lat0 + res, lon0)
    return a * (high - low) + low


def px4_tables(text):
    """{name: (rows, scale to degrees)} from PX4's `geo_magnetic_tables.hpp`; rows from latitude -90, columns from -180."""
    out = {}
    for name, scale in (("declination_table", "WMM_DECLINATION_SCALE_TO_DEGREES"),
                        ("inclination_table", "WMM_INCLINATION_SCALE_TO_DEGREES")):
        body = text.split("int16_t %s[19][37] {" % name, 1)[1].split("};", 1)[0]
        rows = [[int(v) for v in r.replace(" ", "").strip(",").split(",")]
                for r in re.findall(r"/\* LAT:\s*-?\d+ \*/\s*\{([^}]*)\}", body)]
        out[name] = (rows, float(re.search(r"%s\s*=\s*([0-9.eE+-]+)f" % scale, text).group(1)))
    out["date"] = re.search(r"Date: ([0-9.]+)", text).group(1)
    return out


def px4_degrees(tables, name, lat, lon):
    rows, scale = tables[name]
    return bilinear(lambda la, lo: rows[int((la + 90) / 10)][int((lo + 180) / 10)], lat, lon) * scale


def gz_sim8_declination(lat, lon):
    return bilinear(lambda la, lo: GZ_SIM8_DECLINATION_CORNERS[(int(la), int(lo))], lat, lon)


# ---- the mechanism -------------------------------------------------------------------------------------------------------
def gz_harmonic_body(declination_deg, inclination_deg, strength, yaw_enu):
    """gz-sim 8 (`use_earth_frame_ned` true): (north, east, down) on the world's (x, y, z), turned into a level body (FLU)."""
    d, i = math.radians(declination_deg), math.radians(inclination_deg)
    h = strength * math.cos(i)
    world = np.array([h * math.cos(d), h * math.sin(d), h * math.tan(i)])
    c, s = math.cos(yaw_enu), math.sin(yaw_enu)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) @ world


def px4_bridge(body):
    """`GZBridge::magnetometerCallback`: x = -y, y = -x, z = z."""
    return np.array([-body[1], -body[0], body[2]])


def apparent_field(m_frd, heading_ned):
    """The sensed field turned into north-east-down by a heading (level vehicle): (declination, inclination) in degrees."""
    c, s = math.cos(heading_ned), math.sin(heading_ned)
    n, e = c * m_frd[0] - s * m_frd[1], s * m_frd[0] + c * m_frd[1]
    return math.degrees(math.atan2(e, n)), math.degrees(math.atan2(m_frd[2], math.hypot(n, e)))


def predicted_offset_deg(d_px4, d_gz):
    """EKF2 heading minus truth (NED, clockwise): EKF2 assumes +D_px4 where the sensed field shows -D_gz."""
    return d_px4 + d_gz


# ---- one run -------------------------------------------------------------------------------------------------------------
def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def stats(values):
    v = np.asarray(values, dtype=float)
    return {"n": int(v.size), "mean": round(float(v.mean()), 4), "sd": round(float(v.std()), 4),
            "min": round(float(v.min()), 4), "max": round(float(v.max()), 4)} if v.size else None


def truth_of(run):
    rows = [json.loads(line) for line in (run / "source/poses.jsonl").read_text().splitlines() if line.strip()]
    rows = [r for r in rows if VEHICLE in r["poses"]]
    t = np.array([r["stamp_ns"] / 1e9 for r in rows])
    yaw = np.unwrap([yaw_of(r["poses"][VEHICLE]["q_wxyz"]) for r in rows])
    z = np.array([r["poses"][VEHICLE]["position"][2] for r in rows])
    return t, yaw, z


def measure(run, ulg):
    t, yaw_enu, z = truth_of(run)
    log = ULog(Path(ulg).read_bytes(), TOPICS)
    rest = z <= z[0] + REST_Z_M
    takeoff = float(t[np.argmax(~rest)]) if (~rest).any() else float(t[-1])

    def heading(ts):  # true NED heading at PX4 times (lockstep: PX4 microseconds = simulation time)
        return math.pi / 2 - np.interp(ts, t, yaw_enu)
    att = log.data["vehicle_attitude"]
    ta = np.array([a["timestamp"] / 1e6 for a in att])
    off = np.array([wrap_deg(math.degrees(yaw_of(a["q"]) - h)) for a, h in zip(att, heading(ta))]) if att else np.array([])
    za = np.interp(ta, t, z) if att else np.array([])
    ground = (ta >= GROUND_FROM_S) & (ta < takeoff)
    airborne = za >= AIRBORNE_Z_M
    mags = [m for m in log.data["sensor_mag"] if GROUND_FROM_S <= m["timestamp"] / 1e6 < takeoff]
    fields = [apparent_field((m["x"], m["y"], m["z"]), float(heading(m["timestamp"] / 1e6))) for m in mags]
    gps = log.data["sensor_gps"]
    if gps:
        lat = float(np.median([g.get("latitude_deg", g.get("lat", 0) / 1e7) for g in gps]))
        lon = float(np.median([g.get("longitude_deg", g.get("lon", 0) / 1e7) for g in gps]))
    else:
        lat = lon = None
    status = log.data["estimator_status"]
    return {"takeoff_sim_s": takeoff, "gps_lat_lon": [lat, lon] if gps else None,
            "params": {k: log.params[k] for k in ("EKF2_DECL_TYPE", "EKF2_MAG_DECL", "EKF2_MAG_TYPE", "SYS_HAS_MAG")
                       if k in log.params},
            "mag_inclination_ref_deg": round(status[-1]["mag_inclination_ref_deg"], 4)
            if status and "mag_inclination_ref_deg" in status[-1] else None,
            "ground_field_declination_deg": stats([f[0] for f in fields]),
            "ground_field_inclination_deg": stats([f[1] for f in fields]),
            "ground_heading_offset_deg": stats(off[ground]), "airborne_heading_offset_deg": stats(off[airborne])}


def phase(name):
    m = re.search(r"Z-(p\d+[a-z0-9]*)-", name)
    return m.group(1) if m else "other"


def candidates(runs):
    out = []
    for run in sorted(p for p in Path(runs).iterdir() if p.is_dir()):
        logs = sorted((run / "rootfs/log").rglob("*.ulg")) if (run / "rootfs/log").is_dir() else []
        if len(logs) == 1 and (run / "source/poses.jsonl").is_file():
            out.append((run, logs[0]))
    return out


def study(runs, px4_tree):
    tables_path = Path(px4_tree) / "src/lib/world_magnetic_model/geo_magnetic_tables.hpp"
    tables = px4_tables(tables_path.read_text())
    rows = []
    for run, ulg in candidates(runs):
        files = [ulg, run / "source/poses.jsonl"]
        before = [(p.stat().st_size, p.stat().st_mtime_ns) for p in files]
        row = {"run": run.name, "phase": phase(run.name), "ulog": str(ulg.relative_to(run)),
               "ulog_sha256": sha256(ulg), "truth_sha256": sha256(files[1])}
        try:
            row.update(measure(run, ulg))
        except Exception as exc:  # recorded, never hidden
            row["error"] = type(exc).__name__ + ":" + str(exc)[:300]
        row["unchanged"] = before == [(p.stat().st_size, p.stat().st_mtime_ns) for p in files]
        if row.get("gps_lat_lon") and row["gps_lat_lon"][0] is not None:
            lat, lon = row["gps_lat_lon"]
            d_px4, d_gz = px4_degrees(tables, "declination_table", lat, lon), gz_sim8_declination(lat, lon)
            row["prediction"] = {"px4_declination_deg": round(d_px4, 4), "gz_sim8_declination_deg": round(d_gz, 4),
                                 "px4_inclination_deg": round(px4_degrees(tables, "inclination_table", lat, lon), 4),
                                 "heading_offset_deg": round(predicted_offset_deg(d_px4, d_gz), 4)}
            g = row.get("ground_heading_offset_deg")
            row["ground_residual_deg"] = round(g["mean"] - row["prediction"]["heading_offset_deg"], 4) if g else None
        rows.append(row)
    return {"contract": CONTRACT, "px4_tables": {"path": str(tables_path), "sha256": sha256(tables_path),
                                                 "date": tables["date"]},
            "gz_sim8_table": {"source": GZ_SIM8_SOURCE, "corners_deg": {"%d,%d" % k: v for k, v in
                                                                         GZ_SIM8_DECLINATION_CORNERS.items()}},
            "rows": rows, "summary": summarise(rows)}


def summarise(rows):
    good = [r for r in rows if "error" not in r and r.get("ground_heading_offset_deg")]
    by = {}
    for r in good:
        by.setdefault(r["phase"], []).append(r)

    def agg(rs, key):
        return stats([r[key]["mean"] for r in rs if r.get(key)])
    return {"runs_read": len(rows), "runs_measured": len(good), "errors": [r["run"] for r in rows if "error" in r],
            "files_unchanged": all(r["unchanged"] for r in rows),
            "decl_types": sorted({r["params"].get("EKF2_DECL_TYPE", {}).get("last") for r in good}),
            "predicted_heading_offset_deg": sorted({r["prediction"]["heading_offset_deg"] for r in good if r.get("prediction")}),
            "ground_residual_deg": stats([r["ground_residual_deg"] for r in good if r.get("ground_residual_deg") is not None]),
            "by_phase": {p: {"runs": len(rs), "ground_heading_offset_deg": agg(rs, "ground_heading_offset_deg"),
                             "airborne_heading_offset_deg": agg(rs, "airborne_heading_offset_deg"),
                             "ground_field_declination_deg": agg(rs, "ground_field_declination_deg")}
                         for p, rs in sorted(by.items())}}


def px4_run_tree(root):
    """The PX4 tree the selected MC-trace build runs from (its own `rootfs/gz_env.sh`, as `p9_manifest.px4_gz_dirs`)."""
    build = json.loads((Path(root) / "state/px4-mc-trace-built.json").read_text())["build"]
    text = (Path(build) / "rootfs/gz_env.sh").read_text()
    models = [line.split("=", 1)[1] for line in text.splitlines() if line.startswith("export PX4_GZ_MODELS=")]
    return Path(models[0]).parents[3]  # <tree>/Tools/simulation/gz/models


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path.home() / "uav_autonomy")
    parser.add_argument("--px4-tree", type=Path, help="default: the tree of the selected MC-trace build")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    record = study(args.root / "runs", args.px4_tree or px4_run_tree(args.root))
    record["tool_sha256"] = sha256(Path(__file__))
    text = json.dumps(record, indent=1, sort_keys=True, allow_nan=False) + "\n"
    if args.out:
        with args.out.open("x") as stream:
            stream.write(text)
    print(json.dumps(record["summary"], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
