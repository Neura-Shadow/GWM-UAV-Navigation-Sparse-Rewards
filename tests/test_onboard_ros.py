"""P10-M2: the real onboard processes over ROS 2, offline (M1 §1, §2). Needs ROS 2 Jazzy with px4_msgs; skipped elsewhere.

A helper node plays PX4 and the clock in a ROS domain of its own that only this machine can see. No PX4, no simulator.
"""
from importlib.util import find_spec
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "onboard"), str(ROOT / "tests")]
if find_spec("rclpy") is None or find_spec("px4_msgs") is None:
    pytest.skip("needs ROS 2 with px4_msgs", allow_module_level=True)

import gwm_onboard  # noqa: E402,F401
from gwm_onboard import accepted  # noqa: E402
from gwm_px4_control.contracts import TOPICS, topic_name  # noqa: E402
from gwm_px4_control.execution_timing import controller_transport_env  # noqa: E402
from test_onboard_runtime import Rig  # noqa: E402

SITL = ROOT / "onboard/configs/sitl.json"
ENV = {"GWM_ALLOW_OPTIONAL_RUNTIME": "1", "GWM_RUN_GAZEBO_PX4_TESTS": "1", "GWM_ALLOW_PX4_LAUNCH": "1",
       "GWM_ALLOW_SITL_COMMANDS": "1", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "PYTHONDONTWRITEBYTECODE": "1",
       **controller_transport_env(json.loads(accepted.config_path("timing").read_text()))}


def message_class(key):
    import px4_msgs.msg
    return getattr(px4_msgs.msg, TOPICS[key][1])


class FakePx4:
    """The offline rig's vehicle, its answers sent as real messages. It records everything that reaches PX4's inputs."""

    def __init__(self, tmp_path, env=ENV, processes=("monitor", "control"), more=()):
        import rclpy  # here, not above: other tests check that nothing has imported it
        self.domain = random.randint(150, 220)
        self.context = rclpy.Context()
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        rclpy.init(args=None, context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node("fake_px4", context=self.context)
        self.executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        from rosgraph_msgs.msg import Clock
        self.Clock, self.vehicle, self.inputs, self.extra = Clock, Rig(), [], None
        self.qos = rclpy.qos.QoSProfile(depth=50, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT)
        self.clock = self.node.create_publisher(Clock, "/clock", self.qos)
        self.out, self.tmp = {}, tmp_path
        for key, (direction, _) in TOPICS.items():
            cls = message_class(key)
            if direction == "out":
                self.out[key] = (cls, self.node.create_publisher(cls, self.topic(key), self.qos))
            else:
                self.node.create_subscription(cls, self.topic(key), lambda m, k=key: self.receive(k, m), self.qos)
        self.process = {}
        for name in processes:
            self.process[name] = subprocess.Popen(
                [sys.executable, "-m", "gwm_onboard", name, "--mode", "sitl", "--config", str(SITL), "--records", str(tmp_path / "r"),
                 *(more if name == "control" else ())],
                cwd=ROOT / "onboard", env={**os.environ, **env, "ROS_DOMAIN_ID": str(self.domain)},
                stdout=open(tmp_path / (name + ".log"), "w"), stderr=subprocess.STDOUT)

    def topic(self, key):
        return topic_name("/px4_71", key, TOPICS[key][0], getattr(message_class(key), "MESSAGE_VERSION", 0))

    def receive(self, key, m):
        self.inputs.append(key)
        v = self.vehicle
        if key == "vehicle_command":
            v.publishers["vehicle_command"] = ["/gwm/onboard_control"]
            v.publish(key, {"command": m.command})

    def step(self):
        v = self.vehicle
        v.sim = round(v.sim + 0.02, 6)
        stamp = self.Clock()
        stamp.clock.sec, stamp.clock.nanosec = divmod(int(round(v.sim * 1e9)), 1000000000)
        self.clock.publish(stamp)
        data = v.messages()
        if v.ack and v.ack["timestamp"] <= v.sim * 1e6:
            data["vehicle_command_ack"], v.ack = v.ack, None
        for key, fields in data.items():
            cls, publisher = self.out[key]
            m = cls()
            for name, value in fields.items():
                kind = type(getattr(m, name))
                setattr(m, name, kind(value) if kind in (bool, int, float) else value)
            publisher.publish(m)
        until = time.monotonic() + 0.02
        while time.monotonic() < until:
            self.executor.spin_once(timeout_sec=0.002)

    def until(self, test, limit_s=40.0):
        end = time.monotonic() + limit_s
        while time.monotonic() < end:
            self.step()
            if test():
                return True
        return False

    def commands(self):
        path = self.tmp / "r/control/control_events.jsonl"
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        return [r["fields"]["command"] for r in rows if r["event"] == "command_sent"]

    def ended(self, name="control"):
        return self.process[name].poll() is not None

    def result(self, name="control"):
        return json.loads((self.tmp / "r" / name / "result.json").read_text())

    def close(self):
        for p in self.process.values():
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in self.process.values():
            try:
                p.wait(20)
            except subprocess.TimeoutExpired:
                p.kill()
        self.node.destroy_node()
        self.context.shutdown()


@pytest.fixture
def fake(tmp_path):
    made = []

    def make(**kwargs):
        made.append(FakePx4(tmp_path, **kwargs))
        return made[-1]
    yield make
    for f in made:
        f.close()


def test_the_processes_pass_the_gate_take_off_and_land_when_the_monitor_dies(fake, tmp_path):
    f = fake()
    assert f.until(lambda: f.vehicle.position[2] < -0.5 or f.vehicle.armed == 2), (tmp_path / "control.log").read_text()
    assert f.inputs.index("vehicle_command") > f.inputs.index("trajectory_setpoint")
    f.vehicle.landed = False
    f.process["monitor"].send_signal(signal.SIGINT)
    assert f.until(lambda: f.vehicle.nav == 18, 10)
    f.vehicle.position[2] = -0.2
    assert f.until(f.ended, 60)
    result = f.result()
    assert result["outcome"] == "failed" and result["failure"] == "stale_or_invalid_graph"
    assert f.commands() == [176, 400, 21] and f.vehicle.armed == 1
    assert result["records_complete"] and result["step_max_s"] < 0.05
    assert not any("ground_truth" in t or "truth" in t for t in result["subscriptions"])
    board = [json.loads(line) for line in (tmp_path / "r/monitor/board.jsonl").read_text().splitlines()]
    assert len(board) > 3 and f.result("monitor")["records_complete"]


def test_a_rehearsal_ends_by_itself_and_px4_receives_nothing(fake, tmp_path):
    f = fake(env={**ENV, "GWM_ALLOW_SITL_COMMANDS": "0"}, more=("--rehearse", "3"))
    assert f.until(f.ended), (tmp_path / "control.log").read_text()
    result = f.result()
    assert f.process["control"].returncode == 0 and result["outcome"] == "rehearsed" and f.inputs == [] and f.vehicle.armed == 1
    assert all(f.node.count_publishers(f.topic(k)) == 0 for k, v in TOPICS.items() if v[0] == "in")
    started = json.loads((tmp_path / "r/control/process.json").read_text())  # written at the start: a killed process leaves it
    assert started["subscriptions"] == result["subscriptions"] and len(started["subscriptions"]) == 11
    assert any("libfastrtps" in p for p in started["libraries"]) and not any("gz" in Path(p).name for p in started["libraries"])


def test_an_armed_vehicle_is_left_alone(fake):
    f = fake()
    f.vehicle.armed, f.vehicle.nav, f.vehicle.landed = 2, 14, False
    assert f.until(f.ended)
    assert f.process["control"].returncode == 2 and f.inputs == [] and f.result()["refused"] == "vehicle_is_armed"


def test_another_node_that_publishes_to_px4_stops_the_start(fake):
    f = fake()
    f.extra = f.node.create_publisher(message_class("trajectory_setpoint"), f.topic("trajectory_setpoint"), f.qos)
    assert f.until(f.ended)
    assert f.process["control"].returncode == 2 and f.inputs == []
    assert f.result()["refused"].startswith("another_node_publishes_to_px4:/px4_71/fmu/in/trajectory_setpoint")


def test_control_needs_the_explicit_permissions(fake, tmp_path):
    f = fake(env={**ENV, "GWM_ALLOW_SITL_COMMANDS": "0"}, processes=("control",))
    assert f.process["control"].wait(30) not in (0, 2)
    assert "GWM_ALLOW_SITL_COMMANDS" in (tmp_path / "control.log").read_text() and not (tmp_path / "r").exists()
