"""The virtual network cable between the simulator's side and the onboard side (P10-M4A, scope amendment §4.2).

Linux gives the onboard side a network of its own. A `veth` pair joins it to the simulator's side: what enters one end leaves
the other. Whoever runs this must own the network it runs in (`run.sh` makes a private one), so the host's network is never
touched. The onboard side's network lives as long as this object, also when every onboard process is dead.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

SIM_END, BOARD_END = "sim0", "brd0"
SIM_ADDRESS, BOARD_ADDRESS = "10.71.0.1", "10.71.0.2"
HOLDER = "import os; os.unshare(os.CLONE_NEWNET); print('ready', flush=True); input()"
COUNTERS = ("bytes_in", "packets_in", "errors_in", "dropped_in", None, None, None, None,
            "bytes_out", "packets_out", "errors_out", "dropped_out")


def ip(*words, enter=()):
    done = subprocess.run([*enter, "ip", *words], capture_output=True, text=True)
    if done.returncode:
        raise RuntimeError("ip %s: %s" % (" ".join(words), done.stderr.strip()))
    return done.stdout


def counters(end=SIM_END, table="/proc/net/dev"):
    """What the kernel counted at one end of the cable; None without a cable."""
    for line in Path(table).read_text().splitlines():
        name, _, values = line.partition(":")
        if name.strip() == end:
            return {k: int(v) for k, v in zip(COUNTERS, values.split()) if k}
    return None


class Cable:
    def __init__(self, record=lambda event: None):
        """`record` receives one dictionary per event, with the monotonic time that all processes share."""
        self.record = record
        holder = subprocess.Popen([sys.executable, "-c", HOLDER], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        if holder.stdout.readline().strip() != "ready":
            raise RuntimeError("no network for the onboard side")
        self.board = os.open("/proc/%d/ns/net" % holder.pid, os.O_RDONLY)  # keeps that network without its first process
        holder.communicate("\n")
        self.path = "/proc/%d/fd/%d" % (os.getpid(), self.board)
        self.enter = ["nsenter", "--net=" + self.path]
        ip("link", "add", SIM_END, "type", "veth", "peer", "name", BOARD_END)
        ip("link", "set", BOARD_END, "netns", self.path)
        for enter, end, address in (((), SIM_END, SIM_ADDRESS), (self.enter, BOARD_END, BOARD_ADDRESS)):
            ip("address", "add", address + "/24", "dev", end, enter=enter)
            ip("link", "set", end, "up", "multicast", "on", enter=enter)
        ip("link", "set", "lo", "up", "multicast", "on", enter=self.enter)
        # With a fixed hardware address for PX4's side, a message sent into a cut cable is lost at once. Without it Linux keeps
        # such messages for up to about 3 s and delivers the old setpoints when the cable comes back. A real board needs this too.
        hardware = json.loads(ip("-j", "link", "show", SIM_END))[0]["address"]
        ip("neighbour", "replace", SIM_ADDRESS, "lladdr", hardware, "dev", BOARD_END, "nud", "permanent", enter=self.enter)
        self.note("cable_connected")

    def note(self, event):
        self.record({"event": event, "monotonic_s": time.monotonic(), "simulator_end": counters()})

    def cut(self):
        ip("link", "set", SIM_END, "down")
        self.note("cable_cut")

    def restore(self):
        ip("link", "set", SIM_END, "up")
        self.note("cable_restored")

    def close(self):
        self.note("cable_removed")
        ip("link", "delete", SIM_END)
        os.close(self.board)
