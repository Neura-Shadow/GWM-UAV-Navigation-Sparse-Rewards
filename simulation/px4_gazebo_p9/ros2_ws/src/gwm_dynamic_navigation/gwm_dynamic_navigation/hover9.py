"""P9 V2 mission (the V2 design `docs/v3_sim_p9_v2_plan.md` §2, approved 2026-12-05): the passive hover and the braking
probe of the five V2 world-validation flights.

The P4 mission is unchanged before TRANSIT (takeoff, the 360° map scan, the P2 checks) and after it (the goal rule,
GOAL_HOVER, the landing). `P9Mission._transit` runs unchanged too: the ledger record, the events, the frozen
`apply_action` and the goal rule. Only the decision differs: in TRANSIT, `V2Script` takes the place of `Supervisor9`.

* **OBSERVE**, until `OBSERVE_END_SIM_S`: HOLD at the start. The vehicle does not move while an obstacle can be in Z_c
  (the last inflated footprint of the five worlds leaves at 133.6 s, in V2-D3).
* **PROBE:** `PROBE_STOPS` legs of `PROBE_LEG_M` along +x at the transit speed, each followed by a HOLD of
  `PROBE_HOLD_S`. Each HOLD directly after NORMAL is a braking event for E-11 (the M1 braking rule).
* **FINISH:** the last leg ends at the goal. There it is NORMAL with a HOLD, as `Supervisor9`'s `at_goal`, so the
  inherited goal rule starts GOAL_HOVER and the landing.

Every tick also does what `Supervisor9` does before it decides: the 150 s transit deadline, the inherited staleness rule
(a frozen HOLD; `p9_safety_unverified_stale` with a track within 2.4 m; ABORT after `stale_abort_sim_s`), the body-margin
clearance abort, and the S2 check of holding at the target (`hold_s2`; descriptive in V2). A stale tick never advances
a leg; the stop timer keeps running.
"""
import math

from gwm_obstacle_avoidance import planner as P4
from gwm_obstacle_avoidance import supervisor as P4S

from . import safety
from .mission9 import P9Mission
from .supervisor9 import ABORT, HOLD, NORMAL

OBSERVE_END_SIM_S = 140.0
PROBE_LEG_M = 2.0
PROBE_STOPS = 3
PROBE_HOLD_S = 6.0
HEADING_ENU = 0.0  # +x, the mission heading of E-8
OBSERVE, LEG, STOP, AT_GOAL = "observe", "leg", "stop", "at_goal"


class V2Script:
    """The V2 decision, one per TRANSIT tick, in `Supervisor9`'s output form (the ledger and H10's fields)."""

    def __init__(self, p4_config, params, start_sim, origin, goal):
        self.p4, self.params = p4_config, params
        self.p4gate = P4S.Supervisor(p4_config, start_sim)  # only for its stale_reason (frozen)
        self.state, self.transit_start, self.since = HOLD, start_sim, start_sim
        self.phase, self.leg, self.stop_since, self.stale_since = OBSERVE, 0, None, None
        self.sidesteps, self.transitions, self.events, self.abort_reason = 0, [], [], None
        self.tau, self.terms = safety.taus(params), safety.flight_terms(params)
        self.still_target, self.still_since = None, start_sim
        self.origin, self.goal = tuple(origin), tuple(goal)

    def leg_end(self, k):
        """Leg k (1-based) ends 2 m further along +x from the start; leg `PROBE_STOPS` + 1 ends at the goal."""
        return self.goal if k > PROBE_STOPS else (self.origin[0] + PROBE_LEG_M * k, self.origin[1])

    def _go(self, state, sim, reason):
        if state != self.state:
            self.transitions.append({"from": self.state, "to": state, "sim_s": sim, "reason": reason})
            self.state, self.since = state, sim
            if state == ABORT:
                self.abort_reason = reason

    def _abort(self, out, sim, reason):
        self._go(ABORT, sim, reason)
        out.update(state=ABORT, reason=self.abort_reason, frozen_yaw=True)
        return out

    def _advance(self, sim, target):
        if self.phase == OBSERVE and sim >= OBSERVE_END_SIM_S:
            self.phase, self.leg = LEG, 1
        if self.phase == LEG and math.dist(target, self.leg_end(self.leg)) < 1e-6:
            if self.leg > PROBE_STOPS:
                self.phase = AT_GOAL
            else:
                self.phase, self.stop_since = STOP, sim
        if self.phase == STOP and sim - self.stop_since >= PROBE_HOLD_S - 1e-9:
            self.phase, self.leg = LEG, self.leg + 1

    def step(self, inputs):
        sim, c = inputs["sim"], self.params["contract"]
        out = {"state": None, "action": P4.HOLD, "heading": None, "end": None, "length": None, "frozen_yaw": False,
               "reason": None, "stale": None, "kind": None, "s1": None, "s2": None, "hold_s2": None, "events": [],
               "tracks_used": [t["id"] for t in inputs.get("tracks") or []], "phase": self.phase, "leg": self.leg}
        if self.state == ABORT:
            out.update(state=ABORT, reason=self.abort_reason, frozen_yaw=True)
            return out
        if sim - self.transit_start > c["mission"]["transit_deadline_sim_s"]:
            return self._abort(out, sim, "transit_deadline")
        tracks = inputs.get("tracks") or []
        stale = self.p4gate.stale_reason(inputs)
        lh = inputs.get("lidar_health") or {}
        if not stale and (lh.get("status") != "fresh" or lh.get("sim_s") is None
                          or sim - lh["sim_s"] > c["freshness"]["snapshot_max_age_sim_s"]):
            stale = "lidar_not_fresh"
        out["stale"] = stale
        if stale:
            self.stale_since = sim if self.stale_since is None else self.stale_since
            if safety.near_obstacle(inputs["vehicle"], tracks, 2.4):
                out["events"].append({"event": "p9_safety_unverified_stale", "sim_s": sim, "stale": stale})
            if sim - self.stale_since > c["freshness"]["stale_abort_sim_s"]:
                return self._abort(out, sim, "stale_inputs:" + stale)
            self._go(HOLD, sim, "stale_inputs:" + stale)
            out.update(state=HOLD, reason=stale, frozen_yaw=True, kind="stale")
            return out
        self.stale_since = None
        limit = self.p4["envelope"]["r_body_m"] + self.p4["supervisor"]["min_clearance_margin_m"]
        if inputs["grid"].occupied_distance(inputs["vehicle"], inputs["vehicle"], limit) is not None:
            return self._abort(out, sim, "clearance_below_body_margin")
        target = tuple(inputs["target"])
        if self.still_target is None or math.dist(target, self.still_target) > 1e-3:
            self.still_target, self.still_since = target, sim
        hold = safety.Predictions(tracks, self.tau, self.params, sim, self.terms, sim - self.still_since).hold(target)
        out["hold_s2"] = hold
        self._advance(sim, target)
        out.update(phase=self.phase, leg=self.leg)
        if self.phase in (OBSERVE, STOP):
            self._go(HOLD, sim, "v2_" + self.phase)
            out.update(state=HOLD, kind="v2_" + self.phase, s2=hold, reason="v2_" + self.phase)
        elif self.phase == AT_GOAL:
            self._go(NORMAL, sim, "at_goal")
            out.update(state=NORMAL, kind="at_goal", s2=hold, reason="at_goal")
        else:
            end = self.leg_end(self.leg)
            self._go(NORMAL, sim, "v2_leg")
            out.update(state=NORMAL, action=P4.TRANSLATE, heading=HEADING_ENU, end=end, length=math.dist(target, end),
                       kind="v2_leg", reason="v2_leg_%d" % self.leg)
        return out


class P9V2Mission(P9Mission):
    """`P9Mission` with `V2Script` installed at MAP_SCAN -> TRANSIT, at the same simulation time."""

    def transition(self, next_state, sim, wall, **evidence):
        result = super().transition(next_state, sim, wall, **evidence)
        if next_state == "TRANSIT":
            self.supervisor = V2Script(self.p4, self.p9, sim, self.origin_enu, self.goal_enu)
        return result

    def summary(self):
        script = self.supervisor if isinstance(self.supervisor, V2Script) else None
        return {**super().summary(), "p9_mode": "v2",
                "v2": {"phase": script.phase, "leg": script.leg} if script else None}
