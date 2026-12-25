"""Configuration without simulation constants (M1 §7).

The navigation values and every limit come from the accepted files, which `accepted.verify` pins by hash. A deployment
file may set only the mode, the vehicle link, the topics, the sensors and the recording. Any other key is refused.
"""
import json
from pathlib import Path

from gwm_dynamic_navigation import params as p9_params
from gwm_obstacle_avoidance.contracts import load_config as load_p4
from gwm_px4_control.contracts import load_config as load_p2
from gwm_px4_control.execution_timing import controller_transport_env
from gwm_sensor_adapter.contracts import load_config as load_p3

from . import accepted

SCHEMA = "gwm-onboard-config-v1"
MODES = ("replay", "sitl", "vehicle")
REPLAY_PREFIX = "/gwm_replay"  # a replay never uses the topics of a PX4 that could fly
KEYS = {
    "vehicle": ("ros_prefix", "vehicle_system", "vehicle_component", "source_system", "source_component"),
    "topics": ("image", "camera_info", "scan", "local_map", "health", "graph"),
    "sensors": ("width", "height", "sensor_hz", "near_m", "far_m", "horizontal_fov_rad",
                "horizontal_fov_declared_resolution_rad", "raw_frame", "optical_frame", "extrinsic_id",
                "base_origin_model_m", "optical_origin_model_m", "optical_origin_base_flu_m"),
    "recording": ("frames", "frame_buffer_s", "fsync_interval_s", "test_stall")}


class ModeRefused(ValueError):
    pass


class Settings:
    def __init__(self, mode, p2, timing, sensors, p4, p9, topics, recording):
        self.mode, self.p2, self.timing, self.sensors, self.p4, self.p9 = mode, p2, timing, sensors, p4, p9
        self.topics, self.recording = topics, recording
        self.rehearse = None  # seconds; only `__main__` sets it


def load(path, mode):
    """`mode` is what the operator typed; it must match the file. Nothing is assumed when it is missing."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("schema") != SCHEMA:
        raise ValueError("unsupported_onboard_configuration")
    if mode not in MODES or data.get("mode") != mode:
        raise ModeRefused("mode_not_given_or_different:%s:%s" % (mode, data.get("mode")))
    if mode == "vehicle":
        raise ModeRefused("p10_never_controls_a_real_vehicle")
    unknown = [k for k in data if k not in ("schema", "mode", *KEYS)]
    unknown += [s + "." + k for s in KEYS for k in data.get(s, {}) if k not in KEYS[s]]
    if unknown:
        raise ValueError("not_a_deployment_setting:" + ",".join(sorted(unknown)))
    missing = [s + "." + k for s in ("vehicle", "topics") for k in KEYS[s] if k not in data.get(s, {})]
    if missing:
        raise ValueError("missing_deployment_setting:" + ",".join(missing))
    prefix = data["vehicle"]["ros_prefix"]
    if (prefix == REPLAY_PREFIX) != (mode == "replay"):
        raise ModeRefused("replay_and_live_topics_must_not_mix:" + prefix)
    timing = json.loads(accepted.config_path("timing").read_text(encoding="utf-8"))
    controller_transport_env(timing)  # refuses any changed P2 timing value
    p4 = load_p4(accepted.config_path("p4"))
    recording = {"frames": True, "frame_buffer_s": 3.0, "fsync_interval_s": 2.0, "test_stall": None, **data.get("recording", {})}
    if recording["test_stall"] and mode != "replay":
        raise ModeRefused("a_storage_stall_is_injected_only_in_replay")
    return Settings(mode, {**load_p2(accepted.config_path("p2")), **data["vehicle"]}, timing,
                    {**load_p3(accepted.config_path("sensors")), **data.get("sensors", {})}, p4,
                    p9_params.load(accepted.config_path("stack"), accepted.config_path("impl")), dict(data["topics"]), recording)
