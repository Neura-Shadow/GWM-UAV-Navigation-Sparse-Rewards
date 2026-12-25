"""The monitor: once per second, who publishes to PX4, and how the board is doing (M1 §2, §8). No ROS here.

It only reports facts. Control judges them (`control.graph_state`) and checks their age.
"""
import glob
import os
from pathlib import Path


def _number(path):
    try:
        return float(Path(path).read_text())
    except (OSError, ValueError):
        return None


class Board:
    """Processor load, memory, temperatures and power from Linux's own files; a value the board lacks is left out."""

    def __init__(self):
        self.last = self._cpu()

    @staticmethod
    def _cpu():
        out = {}
        for line in Path("/proc/stat").read_text().splitlines():
            if line.startswith("cpu"):
                name, *v = line.split()
                v = [int(x) for x in v[:8]]
                out[name] = (sum(v), v[3] + v[4])
        return out

    def sample(self):
        now, load = self._cpu(), {}
        for name, (total, idle) in now.items():
            t0, i0 = self.last.get(name, (0, 0))
            load[name] = None if total == t0 else round(1 - (idle - i0) / (total - t0), 3)
        self.last = now
        memory = dict(line.split()[:2] for line in Path("/proc/meminfo").read_text().splitlines())
        zones = {}
        for zone in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
            value = _number(zone + "/temp")
            if value is not None:
                zones[os.path.basename(zone) + ":" + (Path(zone + "/type").read_text().strip())] = value / 1000
        power = {}
        for folder in sorted(glob.glob("/sys/bus/i2c/drivers/ina3221*/*/hwmon/hwmon*")):  # Jetson boards
            for k in (1, 2, 3):
                volt, amp = _number("%s/in%d_input" % (folder, k)), _number("%s/curr%d_input" % (folder, k))
                if volt is not None and amp is not None:
                    label = Path("%s/in%d_label" % (folder, k))
                    power[label.read_text().strip() if label.exists() else "rail%d" % k] = round(volt * amp / 1e6, 3)
        clocks = [_number(p) for p in sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"))]
        return {"cpu_load": load, "load_1min": os.getloadavg()[0], "memory_available_mb": int(memory["MemAvailable:"]) / 1024,
                "memory_total_mb": int(memory["MemTotal:"]) / 1024, "temperature_c": zones, "power_w": power,
                "cpu_mhz": [None if c is None else c / 1000 for c in clocks]}


def loaded_libraries():
    """The files of program code that this process has loaded, from Linux's own list."""
    parts = (line.split(None, 5) for line in Path("/proc/self/maps").read_text().splitlines())
    return sorted({p[5] for p in parts if len(p) == 6 and "x" in p[1] and p[5].startswith("/")})


def graph_facts(node, topics, wall):
    """`topics`: {key: full topic name}. The answer carries the time the question was asked."""
    types = dict(node.get_topic_names_and_types())
    name = lambda info: info.node_namespace.rstrip("/") + "/" + info.node_name
    return {"checked_wall_s": wall, "topics": {
        key: {"topic": topic, "types": types.get(topic, []),
              "publishers": [name(i) for i in node.get_publishers_info_by_topic(topic)],
              "subscribers": len(node.get_subscriptions_info_by_topic(topic))} for key, topic in topics.items()}}
