"""The accepted P2, P3, P4 and P9 code and parameters: imported in place, never copied, checked by hash (M1 §1.4).

`accepted_sha256.json` lists every accepted file this package uses. `verify` refuses a changed file, and also a module
that Python found somewhere else, such as an older build in a ROS workspace.
"""
import hashlib
import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[2]
LIST = Path(__file__).with_name("accepted_sha256.json")
PATHS = ("simulation/px4_gazebo/ros2_ws/src/gwm_px4_control", "simulation/px4_gazebo/ros2_ws/src/gwm_sensor_adapter",
         "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance",
         "simulation/px4_gazebo_p9/ros2_ws/src/gwm_dynamic_navigation", "tools/evidence_recorder")
PACKAGES = ("gwm_px4_control", "gwm_sensor_adapter", "gwm_obstacle_avoidance", "gwm_dynamic_navigation",
            "gws_format", "gws_codecs", "recorder")
CONFIGS = {"p2": "simulation/px4_gazebo/configs/p2_control.yaml", "timing": "simulation/px4_gazebo/configs/p2_timing.yaml",
           "sensors": "simulation/px4_gazebo/configs/p3_sensors.yaml",
           "p4": "simulation/px4_gazebo_p4/configs/p4_avoidance.yaml",
           "stack": "simulation/px4_gazebo_p9/configs/p9_stack_params.json",
           "impl": "simulation/px4_gazebo_p9/configs/p9_impl_params.json"}


class AcceptedCodeChanged(RuntimeError):
    pass


def add_paths():
    for path in reversed(PATHS):
        path = str(REPO / path)
        if path in sys.path:
            sys.path.remove(path)
        sys.path.insert(0, path)


def digest(path):
    """SHA-256 of the text with Unix line ends, so that a Windows checkout gives the same value."""
    return hashlib.sha256(Path(path).read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def loaded_files():
    """The repository-relative path of every accepted module loaded now; a module from elsewhere is refused."""
    found = set()
    for name, module in list(sys.modules.items()):
        if name.split(".")[0] not in PACKAGES or not getattr(module, "__file__", None):
            continue
        path = Path(module.__file__).resolve()
        if REPO not in path.parents:
            raise AcceptedCodeChanged("module_from_another_place:%s:%s" % (name, path))
        found.add(path.relative_to(REPO).as_posix())
    return found


def verify():
    """Return the number of accepted files in use, all unchanged; raise if any differs or is not listed."""
    listed = json.loads(LIST.read_text(encoding="utf-8"))["files"]
    changed = sorted(p for p, sha in listed.items() if not (REPO / p).is_file() or digest(REPO / p) != sha)
    if changed:
        raise AcceptedCodeChanged("accepted_files_changed:" + ",".join(changed))
    unlisted = sorted(loaded_files() - set(listed))
    if unlisted:
        raise AcceptedCodeChanged("accepted_files_not_listed:" + ",".join(unlisted))
    return len(listed)


def config_path(name):
    return REPO / CONFIGS[name]
