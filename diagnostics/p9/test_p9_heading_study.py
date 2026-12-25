"""Heading study (`p9_heading_study.py`) on synthetic inputs: the ULog reader, the table rule, the mechanism and one run."""
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_heading_study as H  # noqa: E402


def message(kind, body):
    return struct.pack("<HB", len(body), ord(kind)) + body


def ulog(formats, params, series):
    """A ULog v1 byte string: formats {name: spec}, params {name: float}, series {name: [field tuples]} (instance 0)."""
    out = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 0)
    for name, spec in formats.items():
        out += message("F", ("%s:%s" % (name, spec)).encode())
    for name, value in params.items():
        key = ("float " + name).encode()
        out += message("P", bytes([len(key)]) + key + struct.pack("<f", value))
    for msg_id, name in enumerate(series):
        out += message("A", struct.pack("<BH", 0, msg_id) + name.encode())
        out += message("A", struct.pack("<BH", 1, msg_id + 100) + name.encode())  # instance 1 is ignored
    for msg_id, (name, rows) in enumerate(series.items()):
        for fmt, values in rows:
            out += message("D", struct.pack("<H", msg_id) + struct.pack("<" + fmt, *values))
            out += message("D", struct.pack("<H", msg_id + 100) + struct.pack("<" + fmt, *values))
    return out


FORMATS = {"vehicle_attitude": "uint64_t timestamp;float[4] q;uint8_t[4] _padding0",
           "sensor_mag": "uint64_t timestamp;float x;float y;float z",
           "sensor_gps": "uint64_t timestamp;double latitude_deg;double longitude_deg",
           "estimator_status": "uint64_t timestamp;float mag_inclination_ref_deg"}


def test_the_ulog_reader_keeps_parameters_and_instance_0_fields():
    data = ulog(FORMATS, {"EKF2_MAG_DECL": 1.5},
                {"sensor_mag": [("Qfff", (10_000_000, 0.1, -0.2, 0.4))],
                 "vehicle_attitude": [("Q4f4B", (20_000_000, 1.0, 0.0, 0.0, 0.0, 0, 0, 0, 0))]})
    log = H.ULog(data, ("sensor_mag", "vehicle_attitude"))
    assert log.params["EKF2_MAG_DECL"] == {"first": 1.5, "last": 1.5}
    assert len(log.data["sensor_mag"]) == 1 and log.data["sensor_mag"][0]["timestamp"] == 10_000_000
    assert log.data["sensor_mag"][0]["y"] == pytest.approx(-0.2)
    assert log.data["vehicle_attitude"][0]["q"] == [1.0, 0.0, 0.0, 0.0] and "_padding0" not in log.data["vehicle_attitude"][0]
    with pytest.raises(ValueError):
        H.ULog(b"nope" + data[4:], ())


def test_the_table_rule_is_bilinear_and_the_gz_value_at_the_world():
    assert H.bilinear(lambda la, lo: 2 * la + lo, 47.4, 8.5) == pytest.approx(2 * 47.4 + 8.5)
    assert H.gz_sim8_declination(47.397971, 8.546163) == pytest.approx(2.5638, abs=1e-4)
    rows = "".join("/* LAT: %d */ { %s },\n" % (lat, ", ".join(str(lat * 10 + lon) for lon in range(-180, 181, 10)))
                   for lat in range(-90, 91, 10))
    text = ("// Date: 2024.5,\nstatic constexpr const int16_t declination_table[19][37] {\n%s};\n"
            "static constexpr float WMM_DECLINATION_SCALE_TO_DEGREES = 0.5f;\n"
            "static constexpr const int16_t inclination_table[19][37] {\n%s};\n"
            "static constexpr float WMM_INCLINATION_SCALE_TO_DEGREES = 1.0f;\n") % (rows, rows)
    tables = H.px4_tables(text)
    assert tables["date"] == "2024.5"
    assert H.px4_degrees(tables, "declination_table", 47.4, 8.5) == pytest.approx(0.5 * (474 + 8.5))


@pytest.mark.parametrize("yaw_enu", np.linspace(-math.pi, math.pi, 13))
def test_gz_harmonic_and_the_px4_bridge_sense_the_declination_reversed_at_every_heading(yaw_enu):
    body = H.gz_harmonic_body(2.56, 63.2, 0.48, yaw_enu)
    declination, inclination = H.apparent_field(H.px4_bridge(body), math.pi / 2 - yaw_enu)
    assert declination == pytest.approx(-2.56, abs=1e-9) and inclination == pytest.approx(63.2, abs=1e-9)
    # a field in true ENU, sensed in a correct FRD body, keeps its sign
    d, i = math.radians(2.56), math.radians(63.2)
    enu = np.array([math.sin(d), math.cos(d), -math.tan(i)]) * math.cos(i)
    c, s = math.cos(yaw_enu), math.sin(yaw_enu)
    flu = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ enu
    assert H.apparent_field(np.array([flu[0], -flu[1], -flu[2]]), math.pi / 2 - yaw_enu)[0] == pytest.approx(2.56)


def test_an_ekf_that_assumes_the_px4_declination_is_off_by_their_sum():
    true_heading = math.radians(90.0)  # facing east, as the vehicles start
    m = H.px4_bridge(H.gz_harmonic_body(2.5638, 63.2, 0.48, math.pi / 2 - true_heading))
    grid = np.radians(np.arange(80.0, 100.0, 0.0005))  # the heading at which the field shows EKF2's declination
    best = grid[np.argmin([abs(H.apparent_field(m, h)[0] - 3.406) for h in grid])]
    assert math.degrees(best - true_heading) == pytest.approx(H.predicted_offset_deg(3.406, 2.5638), abs=1e-3)


def test_one_synthetic_run_is_measured_on_the_ground_and_airborne(tmp_path):
    run = tmp_path / "20261205T000000Z-p9v2-V2-D1-abc"
    (run / "source").mkdir(parents=True)
    (run / "rootfs/log/2026-12-05").mkdir(parents=True)
    true_yaw = 0.0  # ENU, facing east
    poses = []
    for k in range(0, 400):
        t = k * 0.1
        z = -0.014 if t < 20.0 else 2.0
        poses.append({"stamp_ns": int(round(t * 1e9)), "poses": {H.VEHICLE: {"position": [0.0, 0.0, z],
                     "q_wxyz": [math.cos(true_yaw / 2), 0.0, 0.0, math.sin(true_yaw / 2)]}}})
    (run / "source/poses.jsonl").write_text("".join(json.dumps(p) + "\n" for p in poses))
    offset = math.radians(5.97)
    ekf_heading = math.pi / 2 - true_yaw + offset  # NED
    q = (math.cos(ekf_heading / 2), 0.0, 0.0, math.sin(ekf_heading / 2))
    m = H.px4_bridge(H.gz_harmonic_body(2.5638, 63.2, 0.48, true_yaw))
    times = [int(t * 1e6) for t in np.arange(5.0, 39.0, 0.5)]
    data = ulog(FORMATS, {"EKF2_DECL_TYPE": 3.0},
                {"vehicle_attitude": [("Q4f4B", (t,) + q + (0, 0, 0, 0)) for t in times],
                 "sensor_mag": [("Qfff", (t,) + tuple(m)) for t in times],
                 "sensor_gps": [("Qdd", (t, 47.397971, 8.546163)) for t in times],
                 "estimator_status": [("Qf", (t, 63.157)) for t in times]})
    (run / "rootfs/log/2026-12-05/10_00_00.ulg").write_bytes(data)
    assert H.candidates(tmp_path) == [(run, run / "rootfs/log/2026-12-05/10_00_00.ulg")]
    out = H.measure(run, run / "rootfs/log/2026-12-05/10_00_00.ulg")
    assert out["takeoff_sim_s"] == pytest.approx(20.0)
    assert out["ground_heading_offset_deg"]["mean"] == pytest.approx(5.97, abs=1e-3)
    assert out["airborne_heading_offset_deg"]["mean"] == pytest.approx(5.97, abs=1e-3)
    assert out["ground_field_declination_deg"]["mean"] == pytest.approx(-2.5638, abs=1e-3)
    assert out["mag_inclination_ref_deg"] == pytest.approx(63.157, abs=1e-3)
    assert H.phase(run.name) == "p9v2"
