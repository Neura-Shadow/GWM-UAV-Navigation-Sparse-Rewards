"""Control without ROS: the accepted P9 mission, sent to PX4 through the accepted P2 checks (M1 §2, §9, §10).

`tick` is one 20 Hz control step. Neither it nor the message callbacks touch a file, compress anything or query the ROS
graph. Who publishes to PX4 is answered by the monitor process, and that answer may be at most 1.5 s old.

Two differences from the accepted node, both about a dead monitor, which did not exist before:
* LAND is also sent when the monitor's answer is too old. Otherwise losing the monitor could never land the vehicle.
* A too old answer stops setpoints, but it does not disturb a landing that has begun.
No command is ever sent while another node is seen publishing to PX4, as today.
"""
import json
import math
import time

from gwm_dynamic_navigation.mission9 import LEDGER, P9Mission
from gwm_dynamic_navigation.p9_control_node import outcome
from gwm_px4_control.contracts import TOPICS, encode_wire, offboard_mode, position_setpoint
from gwm_px4_control.estimator_reference import FAULTS, FIXED, FIXED_SOURCES, SOURCE_FALSE
from gwm_px4_control.execution_timing import DispatchGuard, PublicationCoverage, transport_allowed
from gwm_px4_control.timing import StateCache

from .gate import StartGate, StartRefused

LAND, OFFBOARD = 21, 176
UNNAMED = "_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_"  # ROS lists a publisher before it knows its node's name
# The message fields that the mission reads. Copying only these keeps the callbacks short.
FIELDS = {
    "vehicle_local_position": ("timestamp", "x", "y", "z", "vx", "vy", "vz", "xy_valid", "z_valid", "v_xy_valid", "v_z_valid",
                               "heading", "heading_good_for_control", "delta_heading", "heading_reset_counter", *FIXED),
    "vehicle_attitude": ("timestamp", "q", "delta_q_reset", "quat_reset_counter"),
    "vehicle_status": ("timestamp", "arming_state", "nav_state", "system_id", "component_id", "failsafe",
                       "pre_flight_checks_pass"),
    "vehicle_land_detected": ("timestamp", "landed"),
    "estimator_status_flags": ("timestamp", "cs_tilt_align", "cs_yaw_align", "cs_mag", "cs_mag_hdg", "cs_mag_3d",
                               "cs_mag_aligned_in_flight", "cs_in_air", "cs_vehicle_at_rest", *SOURCE_FALSE, *FAULTS,
                               *FIXED_SOURCES),
    "failsafe_flags": ("timestamp", "local_position_invalid", "local_altitude_invalid", "attitude_invalid",
                       "angular_velocity_invalid"),
    "vehicle_command_ack": ("timestamp", "command", "result", "target_system", "target_component", "from_external")}


def graph_state(facts, own_node, started):
    """Judge the monitor's facts by P2's rules: PX4's outputs have one publisher, its inputs have a reader, and nobody
    else publishes to the inputs. Before the start gate passes, this node does not publish there either. Right after it,
    ROS may list this node's publishers up to a second before their name: a single one without a name means "not ready"."""
    competing, valid = [], True
    for key, (direction, class_name) in TOPICS.items():
        t = facts["topics"][key]
        if t["types"] != ["px4_msgs/msg/" + class_name]:
            valid = False
        if direction == "out":
            valid = valid and len(t["publishers"]) == 1
            continue
        own = [own_node] if started else []
        unnamed = started and t["publishers"] == [UNNAMED]
        if len(t["publishers"]) > len(own) or (any(p not in own for p in t["publishers"]) and not unnamed):
            competing.append(t["topic"])
        valid = valid and t["publishers"] == own and t["subscribers"] >= 1
    return {"valid": valid and not competing, "competing": competing, "checked_wall_s": facts["checked_wall_s"]}


class ControlCore:
    def __init__(self, settings, publish, record, clock=time.monotonic, own_node="/gwm/onboard_control", on_start=None):
        c, t = settings.p2, settings.timing
        self.config, self.publish, self.record, self.clock = c, publish, record, clock
        self.own_node, self.on_start = own_node, on_start
        self.start_wall = clock()
        self.cache = StateCache(c)
        self.mission = P9Mission(c, settings.p4, settings.p9, self.cache, self.start_wall, True, False,
                                 t["ground_prestream_sim_s"])
        self.guard = DispatchGuard(t["dispatch_budget_wall_s"], t["graph_fresh_wall_s"])
        self.coverage = PublicationCoverage(c["max_sample_gap_sim_s"])
        self.gate = StartGate(c, t["graph_fresh_wall_s"], self.start_wall) if settings.mode == "sitl" else None
        self.sim = 0.0
        self.graph = self.recovery_request = self.refused = self.last_entry = None
        self.rehearse, self.rehearsal_end = settings.rehearse, None
        self.steps = self.max_step_s = self.max_gap_s = 0
        self.received = {"local_map": 0, "health": 0}
        record("decisions", {"ledger": LEDGER, "kind": "header", "params_sha256": settings.p9["sha256"]})

    @property
    def started(self):
        """May this node send to PX4? Never in a rehearsal."""
        return self.gate is None or (self.gate.passed and self.rehearse is None)

    @property
    def done(self):
        return self.refused is not None or self.mission.done or self.rehearsed

    @property
    def rehearsed(self):
        return self.rehearsal_end is not None and self.sim >= self.rehearsal_end

    # Inputs -----------------------------------------------------------------------------------------------------
    def on_clock(self, sim):
        try:
            self.cache.clock(sim, self.clock())
            self.sim = sim
        except ValueError as exc:
            self.fail(str(exc))

    def on_px4(self, key, data):
        wall = self.clock()
        try:
            if key == "vehicle_command_ack":
                self.mission.ack(data, self.sim, wall)
            else:
                self.cache.update(key, data, wall)
        except (ValueError, KeyError) as exc:
            self.fail(str(exc))

    def on_map(self, text):
        self.received["local_map"] += 1
        try:
            self.mission.on_snapshot(json.loads(text))
        except (ValueError, KeyError) as exc:
            self.fail("local_map_invalid:" + str(exc))

    def on_health(self, text):
        self.received["health"] += 1
        try:
            self.mission.on_adapter_health(json.loads(text))
        except ValueError as exc:
            self.fail("adapter_health_invalid:" + str(exc))

    def on_graph(self, text):
        try:
            self.graph = graph_state(json.loads(text), self.own_node, self.started)
        except (ValueError, KeyError, TypeError) as exc:
            self.graph = None
            self._event({"event": "monitor_message_invalid", "reason": str(exc)})

    # Failure ----------------------------------------------------------------------------------------------------
    def fail(self, reason):
        """Before the start gate passes: refuse, and never send anything. Afterwards: P2's abort, with at most one LAND."""
        if not self.started:
            self._refuse(reason)
            return
        request = self.mission.abort(reason, self.sim, self.clock())
        if request:
            self.recovery_request = request

    def _refuse(self, reason):
        if self.refused is None:
            self.refused = reason
            self._event({"event": "start_refused", "reason": reason})

    def _pass_gate(self, entry):
        try:
            if not self.gate.check(self.cache, self.sim, entry, self.graph):
                return
        except StartRefused as exc:
            self._refuse(str(exc))
            return
        if self.rehearsal_end is not None:
            return
        self._event({"event": "start_gate_passed"})
        if self.rehearse is not None:
            self.rehearsal_end = self.sim + self.rehearse
            return
        if self.on_start:
            self.on_start()  # only now do publishers to PX4 exist; the mission waits until the monitor has seen them

    # Output -----------------------------------------------------------------------------------------------------
    def _check(self, landing=False):
        wall = self.clock()
        if self.graph and self.graph["competing"]:
            raise ValueError("competing_control_publisher:" + ",".join(self.graph["competing"]))
        if landing:
            self.guard.check(wall, wall, True)
        else:
            self.guard.check(wall, self.graph and self.graph["checked_wall_s"], bool(self.graph and self.graph["valid"]))
        return self.cache.validate(self.sim, self.clock())

    def _send(self, key, fields, landing=False):
        transport_allowed(key, True, False)
        sample = self._check(landing)
        entry = self.clock()
        self.publish(key, fields)
        return {"entry_sim_s": self.sim, "entry_wall_s": entry, "return_wall_s": self.clock(), "state_sim_s": sample["t"]}

    def _send_command(self, request):
        c, command = self.config, request["command"]
        fields = {"timestamp": int(self.sim * 1e6), "command": command, "target_system": c["vehicle_system"],
                  "target_component": c["vehicle_component"], "source_system": c["source_system"],
                  "source_component": c["source_component"], "from_external": True, "confirmation": 0}
        fields.update(("param%d" % (i + 1), v) for i, v in enumerate(request["params"]))
        if command == OFFBOARD:
            self.coverage.require(c["prestream_sim_s"])
        publication = self._send("vehicle_command", fields, landing=command == LAND)
        self._event({"event": "command_sent", "phase": self.mission.state, "fields": fields, "publication": publication})

    def _graph_ok(self, entry):
        g = self.graph
        if g and g["competing"]:
            raise ValueError("competing_control_publisher:" + ",".join(g["competing"]))
        fresh = bool(g) and entry - g["checked_wall_s"] <= self.guard.graph_fresh
        return bool(g) and g["valid"] and (fresh or self.mission.state not in self.mission.order[:2])

    def tick(self):
        entry = self.clock()
        if self.done:
            return
        if not self.started:
            self._pass_gate(entry)
            return
        m = self.mission
        self.guard.begin(entry)
        try:
            action = m.tick(self.sim, self.clock(), self._graph_ok(entry))
            if action["heartbeat_only"]:
                self._send("offboard_control_mode", offboard_mode(int(self.sim * 1e6)))
            if action["setpoint"]:
                s = action["setpoint"]
                fields = position_setpoint(s["position"], s["yaw"], int(self.sim * 1e6), s["mode"])
                self._send("offboard_control_mode", offboard_mode(fields["timestamp"]))
                publication = self._send("trajectory_setpoint", fields)
                if m.state in ("PRESTREAM_SAFE_SETPOINTS", "REQUEST_OFFBOARD"):
                    self.coverage.record(publication["entry_sim_s"])
                wire = encode_wire(fields, s["mode"])["fields"]
                self._event({"event": "setpoint", "phase": m.state, "publication": publication, "mode": s["mode"],
                             "yaw_phase": s["yaw_phase"], "fields": {k: wire[k] for k in ("timestamp", "position", "yaw")}})
            if action["command"]:
                self._send_command(action["command"])
            if self.recovery_request:
                request, self.recovery_request = self.recovery_request, None
                self._send_command(request)
            if action["setpoint"] or action["command"]:
                self._check(landing=bool(action["command"]) and action["command"]["command"] == LAND)
        except Exception as exc:  # every failure ends in P2's abort, as in the accepted node
            self.fail(str(exc))
        finally:
            self.guard.end()
        self._record_step(entry)

    # Records: memory only -----------------------------------------------------------------------------------------
    def _event(self, record):
        self.record("control_events", {"sim_s": self.sim, "wall_s": self.clock(), **record})

    def _record_step(self, entry):
        m = self.mission
        events, m.events[:] = list(m.events), []
        for event in events:
            if event["event"] != "p4_decision":  # the decision record below holds the same and more
                self.record("control_events", event)
        ledger, m.ledger[:] = list(m.ledger), []
        for decision in ledger:
            self.record("decisions", decision)
        gap = 0.0 if self.last_entry is None else entry - self.last_entry
        self.last_entry = entry
        step = self.clock() - entry
        self.steps += 1
        self.max_step_s, self.max_gap_s = max(self.max_step_s, step), max(self.max_gap_s, gap)
        self.record("control_steps", {"sim_s": self.sim, "wall_s": entry, "step_s": step, "gap_s": gap, "phase": m.state})

    def result(self):
        m = self.mission
        ended = "refused" if self.refused else "rehearsed" if self.rehearsed else outcome(m, True)
        return {"outcome": ended, "refused": self.refused, "failure": m.failure,
                "final_state": m.state, "origin_ned": m.origin, "initial_yaw_ned": m.initial_yaw, "windows": m.windows,
                "transitions": m.transitions, "transactions": m.transactions.records, "mission": m.summary(),
                "reference": m.reference.summary() if m.reference else None, "handover": m.handover,
                "max_initialization_drift_deg": math.degrees(m.max_initialization_drift), "received": self.received,
                "px4_topics": self.cache.stats, "steps": self.steps, "step_max_s": self.max_step_s,
                "step_gap_max_s": self.max_gap_s,
                "prestream": {"first_sim_s": self.coverage.first, "last_sim_s": self.coverage.last, "count": self.coverage.count}}
