"""P9 mission (contract §5, S9): the accepted P4 mission with `Supervisor9` in TRANSIT and a decision ledger.

Everything outside TRANSIT is the unchanged P4 mission, imported and never edited: the P2 state machine and per-tick
safety checks, MAP_SCAN, the goal rule, GOAL_HOVER, and the abort landing (one LAND through P2's nominal sequence).
P9 replaces only:
* **the inputs:** the fused grid, the tracks and the lidar health of the P9 snapshot;
* **the decision:** `Supervisor9` is installed at MAP_SCAN -> TRANSIT, at the same simulation time as P4's;
* **the record:** one ledger record per decision, with everything H10 needs to re-check it. The records wait in
  `ledger` until the node has dispatched the tick's setpoint and writes them.
"""
import math
import time

from gwm_obstacle_avoidance import planner as P4
from gwm_obstacle_avoidance import supervisor as P4S
from gwm_obstacle_avoidance.mission import ABORT_PREFIX, P4Abort, P4Mission, enu_from_ned, yaw_enu_from_ned
from gwm_px4_control.frames import wrap

from . import supervisor9

LEDGER = "p9-decision-ledger-v1"


class P9Mission(P4Mission):
    def __init__(self, p2_config, p4_config, params, cache, start_wall, flight, ground_diagnostic=False, ground_duration=3.0):
        super().__init__(p2_config, p4_config, cache, start_wall, flight, ground_diagnostic, ground_duration)
        self.p9 = params
        self.tracks, self.lidar_health = [], None
        self.ledger, self.positions_logged = [], 0
        self.max_step_wall_s = 0.0

    def on_snapshot(self, snapshot):
        super().on_snapshot(snapshot)
        self.lidar_health = snapshot.get("lidar_health")
        if snapshot.get("usable"):
            self.tracks = snapshot.get("tracks") or []

    def _inputs(self, sim, sample):
        return {**super()._inputs(sim, sample), "tracks": self.tracks, "lidar_health": self.lidar_health}

    def transition(self, next_state, sim, wall, **evidence):
        result = super().transition(next_state, sim, wall, **evidence)
        if next_state == "TRANSIT":
            self.supervisor = supervisor9.Supervisor9(self.p4, self.p9, sim)
        return result

    def _transit(self, sim, sample, dt):
        before = len(self.supervisor.transitions)
        inputs = self._inputs(sim, sample)
        entry = time.monotonic()
        decision = self.supervisor.step(inputs)
        wall = time.monotonic() - entry
        self.max_step_wall_s = max(self.max_step_wall_s, wall)
        for record in self.supervisor.transitions[before:]:
            self.events.append({"event": "p4_supervisor_transition", **record})
        for event in decision["events"]:
            self.events.append(dict(event))
        self.events.append({"event": "p4_decision", "sim_s": sim, "state": decision["state"], "action": decision["action"],
                            "heading": decision["heading"], "end": decision["end"], "frozen_yaw": decision["frozen_yaw"],
                            "reason": decision["reason"], "stale": decision["stale"], "target_enu": inputs["target"],
                            "vehicle_enu": inputs["vehicle"],
                            "snapshot_acquisition_sim_s": (self.snapshot or {}).get("acquisition_sim_s")})
        self._record(sim, inputs, decision, wall)
        if decision["state"] == supervisor9.ABORT:
            raise P4Abort(ABORT_PREFIX + str(decision["reason"]))
        target, yaw = P4S.apply_action(inputs["target"], yaw_enu_from_ned(self.yaw_target), decision,
                                       self.p4["mission"]["transit_speed_m_s"],
                                       math.radians(self.config["yaw_ramp_deg_s"]), dt, self.goal_enu)
        self._set_target_enu(target)
        self.yaw_target = wrap(math.pi / 2 - yaw)
        m = self.p4["mission"]
        speed = math.sqrt(sum(v * v for v in sample["velocity"]))
        if decision["state"] == supervisor9.NORMAL and math.dist(enu_from_ned(self.target), self.goal_enu) < 1e-6 \
                and math.dist(inputs["vehicle"], self.goal_enu) <= m["goal_tolerance_m"] and speed <= m["settled_speed_m_s"]:
            self.goal_reached_sim = sim
            self.transition("GOAL_HOVER", sim, self._wall, goal_enu=self.goal_enu)

    def _record(self, sim, inputs, decision, wall):
        s = self.snapshot or {}
        self.ledger.append({
            "ledger": LEDGER, "kind": "decision", "sim_s": sim, "step_wall_s": wall,
            "snapshot": {"observation_id": s.get("observation_id"), "acquisition_sim_s": s.get("acquisition_sim_s")},
            "vehicle": list(inputs["vehicle"]), "vehicle_yaw": inputs["vehicle_yaw"], "target": list(inputs["target"]),
            "goal": list(inputs["goal"]), "origin": list(inputs["origin"]), "still_since_sim_s": self.supervisor.still_since,
            "lidar_health": inputs["lidar_health"], "tracks": inputs["tracks"],
            "positions_added": [list(p) for p in self.positions[self.positions_logged:]],
            "decision": {k: decision[k] for k in ("state", "action", "heading", "end", "length", "frozen_yaw", "reason",
                                                  "stale", "kind", "s2", "hold_s2", "events")}})
        self.positions_logged = len(self.positions)

    def summary(self):
        return {**super().summary(), "sidesteps": getattr(self.supervisor, "sidesteps", None),
                "decision_max_wall_s": self.max_step_wall_s}


assert P4.HOLD and P4.TRANSLATE  # the frozen action names that the ledger and H10 rely on
