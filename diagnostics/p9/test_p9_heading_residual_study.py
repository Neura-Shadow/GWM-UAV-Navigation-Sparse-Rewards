"""Heading residual study (`p9_heading_residual_study.py`) on synthetic inputs: the code checks, EKF2's windows and
flags, the consistency rule, turning tracks back and the single write."""
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import p9_heading_residual_study as HR  # noqa: E402
import p9_heading_study as H  # noqa: E402


def message(kind, body):
    return struct.pack("<HB", len(body), ord(kind)) + body


def ulog(formats, params, series):
    """A ULog v1 byte string (instance 0 only): formats {name: spec}, params {name: float}, series {name: [(fmt, values)]}."""
    out = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 0)
    for name, spec in formats.items():
        out += message("F", ("%s:%s" % (name, spec)).encode())
    for name, value in params.items():
        key = ("float " + name).encode()
        out += message("P", bytes([len(key)]) + key + struct.pack("<f", value))
    for msg_id, name in enumerate(series):
        out += message("A", struct.pack("<BH", 0, msg_id) + name.encode())
    for msg_id, (name, rows) in enumerate(series.items()):
        for fmt, values in rows:
            out += message("D", struct.pack("<H", msg_id) + struct.pack("<" + fmt, *values))
    return out


FORMATS = {"vehicle_attitude": "uint64_t timestamp;float[4] q",
           "sensor_mag": "uint64_t timestamp;float x;float y;float z",
           "estimator_states": "uint64_t timestamp;uint64_t timestamp_sample;float[25] states;uint8_t n_states;"
                               "float[24] covariances",
           "estimator_status_flags": "uint64_t timestamp;bool cs_yaw_align;bool cs_in_air;bool cs_mag_aligned_in_flight"}


def synthetic_run(root, sensed_decl=2.5638):
    """Truth: facing east, on the ground to 20 s, at 2 m from 20 to 60 s. EKF2: field-state declination 0.3 deg before
    the in-flight alignment at 25 s and 1.9 deg after; its heading agrees with that field state."""
    run = root / "run"
    (run / "source").mkdir(parents=True)
    (run / "rootfs/log/x").mkdir(parents=True)
    poses = [{"stamp_ns": int(round(k * 0.1 * 1e9)),
              "poses": {H.VEHICLE: {"position": [0.0, 0.0, -0.014 if k * 0.1 < 20.0 or k * 0.1 >= 60.0 else 2.0],
                                    "q_wxyz": [1.0, 0.0, 0.0, 0.0]}}} for k in range(700)]
    (run / "source/poses.jsonl").write_text("".join(json.dumps(p) + "\n" for p in poses))
    m = H.px4_bridge(H.gz_harmonic_body(sensed_decl, 63.2, 0.48, 0.0))
    att, states, mags, flags = [], [], [], []
    for t in np.arange(5.0, 70.0, 0.5):
        field = 0.3 if t < 25.0 else 1.9
        ekf_heading = math.pi / 2 + math.radians(field + sensed_decl)  # NED: true heading 90 deg plus the offset
        att.append(("Q4f", (int(t * 1e6), math.cos(ekf_heading / 2), 0.0, 0.0, math.sin(ekf_heading / 2))))
        s = [0.0] * 25
        s[16], s[17] = 0.2 * math.cos(math.radians(field)), 0.2 * math.sin(math.radians(field))
        states.append(("QQ25fB24f", (int(t * 1e6), int(t * 1e6), *s, 24, *([0.0] * 24))))
        mags.append(("Qfff", (int(t * 1e6), *m)))
        flags.append(("Q???", (int(t * 1e6), t >= 6.0, 18.0 <= t < 62.0, 25.0 <= t < 62.0)))
    (run / "rootfs/log/x/a.ulg").write_bytes(ulog(FORMATS, {"EKF2_DECL_TYPE": 0.0, "EKF2_MAG_DECL": -2.564},
                                                  {"vehicle_attitude": att, "estimator_states": states,
                                                   "sensor_mag": mags, "estimator_status_flags": flags}))
    return run


def test_ekf2_windows_flags_and_the_consistency_rule(tmp_path):
    run = synthetic_run(tmp_path)
    out = HR.ekf(run, run / "rootfs/log/x/a.ulg")
    assert out["takeoff_sim_s"] == pytest.approx(20.0) and out["landing_sim_s"] == pytest.approx(59.9)
    assert out["yaw_align_sim_s"] == pytest.approx(6.0) and out["in_flight_alignment_sim_s"] == pytest.approx(25.0)
    assert [c[1:] for c in out["flag_changes"]][:3] == [["cs_yaw_align", True], ["cs_in_air", True],
                                                         ["cs_mag_aligned_in_flight", True]]
    assert out["sensed_declination_deg"] == pytest.approx(-2.5638, abs=1e-3)
    by = {w["window"]: w for w in out["windows"]}
    assert list(by) == ["ground", "climb", "aligned+0-10", "aligned+10-35"]
    assert by["ground"]["field_declination_deg"] == pytest.approx(0.3, abs=1e-3)
    assert by["ground"]["heading_offset_deg"] == pytest.approx(2.8638, abs=1e-3)
    assert by["aligned+10-35"]["heading_offset_deg"] == pytest.approx(4.4638, abs=1e-3)
    assert all(abs(w["consistency_deg"]) < 1e-3 for w in out["windows"])
    assert out["params"]["EKF2_DECL_TYPE"]["last"] == 0.0


def test_without_an_in_flight_alignment_the_flight_is_one_window():
    assert [w[0] for w in HR.windows(20.0, None, 60.0)] == ["ground", "airborne"]
    labels = [w[0] for w in HR.windows(20.0, 22.0, 200.0)]
    assert labels[:3] == ["ground", "climb", "aligned+0-10"] and labels[-1] == "aligned+170-178"


class FixedTruth:
    def __init__(self, yaw):
        self._yaw = yaw

    def yaw(self, t):
        return self._yaw


def test_turning_back_returns_a_rotated_track_to_truth():
    true_yaw, err = 0.4, -0.06
    v, p, u = np.array([1.0, 2.0]), np.array([6.0, 1.0]), np.array([0.0, -0.4])
    c, s = math.cos(err), math.sin(err)
    rot = np.array([[c, -s], [s, c]])
    rec = {"sim_s": 80.0, "vehicle": list(v), "vehicle_yaw": true_yaw + err,
           "tracks": [{"position": list(v + rot @ (p - v)), "velocity": list(rot @ u)}]}
    plain = {"sim_s": 80.1, "vehicle": list(v), "tracks": [{"position": [9.0, 9.0], "velocity": [0.0, 0.0]}]}
    out = HR.turned_back([rec, plain], FixedTruth(true_yaw))
    assert out[0]["tracks"][0]["position"] == pytest.approx(list(p)) and out[0]["tracks"][0]["velocity"] == pytest.approx(list(u))
    assert out[1] == plain and rec["tracks"][0]["position"] != pytest.approx(list(p))  # inputs untouched


def test_code_checks_find_each_passage_and_report_a_missing_one(tmp_path):
    mag = tmp_path / "src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp"
    yaml = tmp_path / "src/modules/ekf2/params_magnetometer.yaml"
    mag.parent.mkdir(parents=True)
    text = """
if (global_origin().isInitialized()) { x = updateWorldMagneticModel(lat, lon); }
_control_status.flags.mag_3D = common_conditions_passing
    && (_params.ekf2_mag_type == MagFuseType::AUTO) && a;
_control_status.flags.mag_hdg = common_conditions_passing
    && ((_params.ekf2_mag_type == MagFuseType::HEADING) || b);
if ((checkHaglYawResetReq() && (_control_status.flags.mag_hdg || _control_status.flags.mag_3D || c)) || d) {
    resetMagStates(_mag_lpf.getState(), reset_heading);
}
} else if ((_params.ekf2_decl_type & GeoDeclinationMask::SAVE_GEO_DECL)
       && PX4_ISFINITE(_params.ekf2_mag_decl) && e) {
    fuseDeclination(math::radians(_params.ekf2_mag_decl), R_DECL, f, g);
} else {
    float declination_rad = 0.f;
    fuseDeclination(declination_rad, R_DECL);
}
void Ekf::resetMagStates(const Vector3f &mag, bool reset_heading)
{
    if (_wmm_earth_field_gauss.longerThan(0.f) && _wmm_earth_field_gauss.isAllFinite()) {
        const Vector3f mag_I = _wmm_earth_field_gauss;
    }
}
void Ekf::resetMagHeading(const Vector3f &mag)
{
    const float declination = getMagDeclination();
}
float Ekf::getMagDeclination()
{
    if (_control_status.flags.mag_aligned_in_flight) {
        return atan2f(_state.mag_I(1), _state.mag_I(0));
    } else if ((_params.ekf2_decl_type & GeoDeclinationMask::USE_GEO_DECL) && h) {
        return _wmm_declination_rad;
    } else if ((_params.ekf2_decl_type & GeoDeclinationMask::SAVE_GEO_DECL) && i) {
        return math::radians(_params.ekf2_mag_decl);
    }
    return 0.f;
}
"""
    mag.write_text(text)
    yaml.write_text("long: 'when the GPS position\n  becomes available, set to false to always use the EKF2_MAG_DECL value.'\n")
    out = HR.code_checks(tmp_path)
    assert set(out) == {name for _, name, _ in HR.CODE_CHECKS} and all(v["found"] for v in out.values())
    mag.write_text(text.replace("return 0.f;", "return math::radians(_params.ekf2_mag_decl);"))
    assert not HR.code_checks(tmp_path)["declination_bit0_wmm_bit1_parameter_else_0"]["found"]


def test_it_is_written_once(tmp_path):
    out = tmp_path / "out.json"
    out.write_text("{}")
    with pytest.raises(SystemExit, match="written once"):
        HR.main(["--root", str(tmp_path), "--out", str(out)])
