"""The sealed onboard computer, as the simulator's side sees it (P10-M4A, scope amendment §4.2).

`Box` starts `inside.py` in an environment of its own: its own network with only the cable, its own processes and its own disk
(`image.py`). It sees nothing of the simulator's side except one folder for its records. The caller gives it the limits of the
small computer (`tools/limits.py`) and the permission variables; without them the runtime refuses to fly.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

LIMITS = {"processors": 6, "memory_bytes": 4 * 1024 ** 3}  # the profile "small computer" of M3A
ROS = ["/px4_msgs", "/opt/ros/jazzy"]
ENVIRONMENT = {
    "PATH": "/usr/bin", "HOME": "/tmp", "PYTHONDONTWRITEBYTECODE": "1", "ROS_DISTRO": "jazzy", "ROS_DOMAIN_ID": "71",
    "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "AMENT_PREFIX_PATH": ":".join(ROS),
    "PYTHONPATH": ":".join(p + "/lib/python3.12/site-packages" for p in ROS),
    "LD_LIBRARY_PATH": "/px4_msgs/lib:/opt/ros/jazzy/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu"}


def command(image, records, enter, wanted, permissions):
    """The whole command line. `enter` changes into the onboard network. `setpriv` then gives up the rights that this needed."""
    root, disk = Path(image) / "root", []
    for name, place in (("root/usr", "/usr"), ("root/etc", "/etc"), ("root/opt", "/opt"), ("px4_msgs", "/px4_msgs"),
                        ("agent", "/agent"), ("runtime", "/runtime"), ("side", "/side")):
        disk += ["--ro-bind", str(Path(image) / name), place]
    disk += [x for link in ("bin", "lib", "lib64", "sbin") if (root / link).is_symlink() for x in ("--symlink", "usr/" + link, "/" + link)]
    names = [x for k, v in {**ENVIRONMENT, **permissions}.items() for x in ("--setenv", k, v)]
    return [*enter, "setpriv", "--inh-caps=-all", "--ambient-caps=-all",
            "bwrap", "--unshare-all", "--share-net", "--die-with-parent", *disk, "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp",
            "--bind", str(records), "/records", "--clearenv", *names,
            "/usr/bin/python3", "-B", "/side/inside.py", json.dumps(wanted)]


class Box:
    def __init__(self, image, records, cable, wanted, permissions, output, limited=()):
        """`records` is a new folder. `limited`: the words of `limits.Groups.prefix`, which put the new process under its limits."""
        self.records = Path(records)
        self.records.mkdir()
        self.command = [*limited, *command(image, self.records, cable.enter, wanted, permissions)]
        self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=output, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.pid, self.seen, self.position = self.process.pid, [], 0

    def events(self):
        """Everything that `inside.py` has written so far."""
        path = self.records / "side.jsonl"
        if path.exists():
            with path.open("rb") as stream:
                stream.seek(self.position)
                text = stream.read()
            whole = text[:text.rfind(b"\n") + 1]
            self.position += len(whole)
            self.seen += [json.loads(line) for line in whole.splitlines()]
        return self.seen

    def event(self, name):
        return next((e for e in self.events() if e["event"] == name), None)

    def _write(self, text):
        try:
            self.process.stdin.write(text)
            self.process.stdin.flush()
        except (BrokenPipeError, ValueError):
            pass  # it has already ended

    def stop_runtime(self, limit_s):
        """Ask for an orderly end of the three processes; the DDS agent stays. Returns the event, or None if it takes too long."""
        self._write(b"stop\n")
        end = time.monotonic() + limit_s
        while time.monotonic() < end and self.event("runtime_ended") is None and self.process.poll() is None:
            time.sleep(0.05)
        return self.event("runtime_ended")

    def shut_down(self):
        """The end of the input: `inside.py` ends the agent, then itself. The caller waits for the process."""
        try:
            self.process.stdin.close()
        except BrokenPipeError:
            pass

    def kill(self):
        """Every onboard process dies at the same moment, as when the board loses its power. Returns when that was."""
        children = Path("/proc/%d/task/%d/children" % (self.pid, self.pid)).read_text().split()
        if len(children) != 1:
            raise RuntimeError("the onboard side has %d first processes" % len(children))
        moment = time.monotonic()
        os.kill(int(children[0]), signal.SIGKILL)  # Linux then kills everything in that group of processes
        return moment
