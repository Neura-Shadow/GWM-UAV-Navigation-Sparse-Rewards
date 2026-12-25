"""Processor and memory limits for the onboard processes, with Linux control groups (P10-M3A, scope amendment §3.2).

No Docker, no administrator rights and no host setting: systemd gives every user a part of the group tree for the time of one
command. `enter` starts the calling script again inside such a part. `Groups` then makes one group for each process and one
around all of them, and reads what the kernel counted.

**A limited PC processor is not a Jetson.** It runs at full speed in short bursts. Memory speed, heat and ARM64 arithmetic are
those of the PC.
"""
import os
from pathlib import Path
import sys

PERIOD_US = 10000  # a slowed process gets its share in slices this long; the kernel's default of 100 ms would add long stops
ROOT = "/sys/fs/cgroup"


def enter(argv):
    """Start this script again in a group tree of its own, unless that has been done. Returns only inside it."""
    if os.environ.get("GWM_ONBOARD_SCOPE") == "1":
        return
    os.environ["GWM_ONBOARD_SCOPE"] = "1"
    os.execvp("systemd-run", ["systemd-run", "--user", "--scope", "--quiet", "--collect", "-p", "Delegate=yes",
                              sys.executable, "-B", *argv])


def own_group():
    return Path(ROOT + Path("/proc/self/cgroup").read_text().strip().split("::", 1)[1])


def step_aside():
    """Move this process out of the way: a group with subgroups may hold no process itself. `Groups` does it too, but a script
    that enters another process namespace first must do it before that."""
    own = own_group()
    (own / "outside").mkdir()
    (own / "outside/cgroup.procs").write_text("0")


def numbers(path):
    """{name: number} of a control group file with one "name number" per line."""
    return {k: int(v) for k, v in (line.split() for line in Path(path).read_text().splitlines())}


class Groups:
    """`processors` and `memory_bytes` hold for all onboard processes together. `slower` = N gives each process 1/N of one
    processor (N = 1: one whole processor, for all its threads together). The caller (the test player) stays outside, on the
    other processors."""

    def __init__(self, names, processors, memory_bytes, slower=None):
        if own_group().name != "outside":
            step_aside()
        own = own_group().parent
        if os.environ.get("GWM_ONBOARD_SCOPE") != "1" or not own.name.endswith(".scope"):
            raise RuntimeError("the limits need limits.enter() first: " + str(own))
        self.processors, self.all, self.slower = set(range(processors)), own / "onboard", slower
        others = os.sched_getaffinity(0) - self.processors
        if not others or not self.processors <= os.sched_getaffinity(0):
            raise RuntimeError("this machine has too few processors for the limit and the test player")
        os.sched_setaffinity(0, others)
        (own / "cgroup.subtree_control").write_text("+cpu +memory")
        self.all.mkdir()
        (self.all / "cgroup.subtree_control").write_text("+cpu +memory")
        (self.all / "memory.max").write_text(str(memory_bytes))
        (self.all / "memory.swap.max").write_text("0")
        self.groups = {}
        for name in names:
            self.groups[name] = self.all / name
            self.groups[name].mkdir()
            if slower:
                (self.groups[name] / "cpu.max").write_text("%d %d" % (PERIOD_US / slower, PERIOD_US))

    def join(self, name):
        """For `subprocess.Popen(preexec_fn=...)`: the new process enters its group before it runs anything."""
        def run():
            (self.groups[name] / "cgroup.procs").write_text("0")
            os.sched_setaffinity(0, self.processors)
        return run

    def prefix(self, name):
        """The same for a program that has threads of its own: words to put before the command, so that nothing of Python runs
        between the start of the new process and its command."""
        cores = ",".join(map(str, sorted(self.processors)))
        return ["sh", "-c", 'echo 0 > "$0/cgroup.procs" && exec taskset --cpu-list ' + cores + ' "$@"', str(self.groups[name])]

    def sample(self):
        """Processor time and memory now. `own_bytes` is the process's own memory; the rest of `total_bytes` is mostly file
        contents that the kernel keeps and gives back when needed."""
        out = {}
        for name, group in self.groups.items():
            cpu, memory = numbers(group / "cpu.stat"), numbers(group / "memory.stat")
            out[name] = {"cpu_s": cpu["usage_usec"] / 1e6, "own_bytes": memory["anon"],
                         "total_bytes": int((group / "memory.current").read_text())}
        return out

    def result(self):
        out = {}
        for name, group in {**self.groups, "all": self.all}.items():
            cpu, events = numbers(group / "cpu.stat"), numbers(group / "memory.events")
            out[name] = {"cpu_s": cpu["usage_usec"] / 1e6, "stopped_by_the_limit": cpu.get("nr_throttled", 0),
                         "stopped_s": cpu.get("throttled_usec", 0) / 1e6,
                         "memory_peak_bytes": int((group / "memory.peak").read_text()), "killed_for_memory": events["oom_kill"]}
        return {"processors": len(self.processors), "memory_max_bytes": int((self.all / "memory.max").read_text()),
                "slower": self.slower, "groups": out}
