"""P9 supervisor (contract §4 S1–S5, S8; §5): NORMAL, YIELD, SIDESTEP, HOLD, ABORT.

One deterministic decision per tick of the TRANSIT phase. Inputs are those of the frozen P4 supervisor (fused grid as
its tri-state snapshot, traversed mask, health, poses, target, goal), plus `tracks` and `lidar_health`.

Order, every tick:
1. ABORT stays ABORT. The 150 s transit deadline aborts.
2. **Staleness (S5):** the frozen P4 stale reasons, or a lidar health that is not fresh, give a frozen HOLD. After
   `stale_abort_sim_s` it aborts. A track within R + 1.0 m during staleness raises `safety_unverified_stale`.
3. The frozen P4 body-margin clearance abort.
4. **At the goal** with a clear HOLD, it stays NORMAL, as the P4 goal rule expects.
5. **Progress:** the best P4 progress candidate that is authorised and clears S2 is translated (NORMAL).
6. Otherwise, if S1 allows progress but S2 blocks every progress candidate, it is a dynamic conflict. It YIELDs (a
   HOLD) if the HOLD plan clears S2, else it SIDESTEPs.
7. Otherwise (static: no S1-valid progress), the frozen P4 decision (SCAN, YAW_TO or HOLD) applies, gated by the S2
   HOLD check (in-place yaw holds position). It SIDESTEPs if the HOLD fails.
8. **SIDESTEP (S4):** the best evasive candidate. If none passes S2, it raises `no_safe_action` (a safety event) and
   takes the action with the largest S2 margin, holding included (A2-4).
* **Timers:** YIELD beyond `yield_timeout_s` aborts (`yield_timeout`). A static HOLD beyond the P4
  `hover_timeout_sim_s` aborts (`hover_timeout`). SIDESTEP episodes beyond `sidestep_budget_per_flight` raise
  `sidestep_budget_exceeded`; it is recorded and never blocks an evasion.
"""
import math

from gwm_obstacle_avoidance import planner as P4
from gwm_obstacle_avoidance import supervisor as P4S

from . import planner9, safety

NORMAL, YIELD, SIDESTEP, HOLD, ABORT = "NORMAL", "YIELD", "SIDESTEP", "HOLD", "ABORT"


class Supervisor9:
    def __init__(self, p4_config, params, start_sim, s2_terms=None):
        self.p4 = p4_config
        self.params = params
        self.p4gate = P4S.Supervisor(p4_config, start_sim)  # only for its stale_reason (frozen)
        self.state = NORMAL
        self.transit_start = start_sim
        self.since = start_sim
        self.stale_since = None
        self.sidesteps = 0
        self.transitions = []
        self.events = []
        self.abort_reason = None
        self.max_age = p4_config["perception"]["snapshot_max_age_sim_s"]
        self.tau = safety.taus(params)
        self.still_target, self.still_since = None, start_sim
        self.s2_terms = safety.flight_terms(params) if s2_terms is None else s2_terms  # given only by the V1 study

    def _go(self, state, sim, reason, **evidence):
        if state == self.state:
            return
        self.transitions.append({"from": self.state, "to": state, "sim_s": sim, "reason": reason, **evidence})
        if state == SIDESTEP:
            self.sidesteps += 1
            if self.sidesteps > self.params["impl"]["supervisor"]["sidestep_budget_per_flight"]:
                self.events.append({"event": "p9_sidestep_budget_exceeded", "sim_s": sim, "count": self.sidesteps})
        self.state, self.since = state, sim
        if state == ABORT:
            self.abort_reason = reason

    def _abort(self, out, sim, reason):
        self._go(ABORT, sim, reason)
        out.update(state=ABORT, reason=self.abort_reason, frozen_yaw=True)
        return out

    def step(self, inputs):
        sim, c, sup = inputs["sim"], self.params["contract"], self.params["impl"]["supervisor"]
        out = {"state": None, "action": P4.HOLD, "heading": None, "end": None, "length": None, "frozen_yaw": False,
               "reason": None, "stale": None, "kind": None, "s1": None, "s2": None, "hold_s2": None, "events": [],
               "tracks_used": [t["id"] for t in inputs.get("tracks") or []]}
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
            out.update(state=self.state, reason=stale, frozen_yaw=True, kind="stale")
            return out
        self.stale_since = None
        grid, traversed = inputs["grid"], inputs["traversed"]
        limit = self.p4["envelope"]["r_body_m"] + self.p4["supervisor"]["min_clearance_margin_m"]
        if grid.occupied_distance(inputs["vehicle"], inputs["vehicle"], limit) is not None:
            return self._abort(out, sim, "clearance_below_body_margin")
        age = sim - inputs["snapshot"]["acquisition_sim_s"]
        ctx = P4.Context(inputs["target"], inputs["vehicle"], inputs["vehicle_yaw"], inputs["goal"], inputs["origin"],
                         age, inputs["geofence"])
        pl = self.p4["planner"]
        if self.still_target is None or math.dist(ctx.target, self.still_target) > 1e-3:
            self.still_target, self.still_since = tuple(ctx.target), sim
        pred = safety.Predictions(tracks, self.tau, self.params, sim, self.s2_terms, sim - self.still_since)
        hold = pred.hold(ctx.target)
        out["hold_s2"] = hold
        if math.dist(ctx.target, ctx.goal) < 1e-6 and hold["clear"]:
            self._go(NORMAL, sim, "at_goal")
            out.update(state=NORMAL, action=P4.HOLD, kind="at_goal", s2=hold, reason="at_goal")
            return out
        rows = planner9.progress_rows(grid, traversed, ctx, pl, self.max_age)
        best, records = planner9.best_progress(rows, ctx, pred, self.params, pl, grid.resolution)
        if best is not None:
            s2 = next(s for r, s in records if r is best)
            self._go(NORMAL, sim, "progress_clear")
            out.update(state=NORMAL, action=P4.TRANSLATE, heading=best["heading"], end=best["end"], length=best["length"],
                       kind="progress", s1=True, s2=s2)
            return out
        if rows:  # S1 allows progress; S2 blocks it: a dynamic conflict
            if hold["clear"]:
                if self.state == YIELD and sim - self.since > sup["yield_timeout_s"]:
                    return self._abort(out, sim, "yield_timeout")
                self._go(YIELD, sim, "dynamic_conflict")
                out.update(state=YIELD, action=P4.HOLD, kind="yield", s1=True, s2=hold, reason="dynamic_conflict")
                return out
            return self._sidestep(out, ctx, grid, traversed, pred, sim, "hold_unsafe_in_conflict")
        decision = P4.plan(grid, traversed, ctx, pl, self.p4["envelope"], self.max_age)
        if not hold["clear"]:
            return self._sidestep(out, ctx, grid, traversed, pred, sim, "hold_unsafe_static")
        if self.state == HOLD and sim - self.since > self.p4["supervisor"]["hover_timeout_sim_s"]:
            return self._abort(out, sim, "hover_timeout")
        self._go(HOLD, sim, decision["reason"] or "no_progress_candidate")
        out.update(state=HOLD, action=decision["action"], heading=decision["heading"], end=decision["end"],
                   kind="static", s1=decision["action"] != P4.HOLD, s2=hold, reason=decision["reason"])
        return out

    def _sidestep(self, out, ctx, grid, traversed, pred, sim, why):
        ev = planner9.evasive(grid, traversed, ctx, pred, self.params, self.p4["planner"], self.max_age)
        if ev is None or not ev["s2"]["clear"]:
            out["events"].append({"event": "p9_no_safe_action", "sim_s": sim, "why": why})
            if ev is not None and self.s2_terms["last_resort_best"] \
                    and ev["s2"]["margin"] > pred.hold(ctx.target, moving=True)["margin"] \
                    + self.params["impl"]["planner"]["last_resort_gain_m"]:  # moving for less would only unsettle the hold
                self._go(SIDESTEP, sim, "no_safe_action")
                out.update(state=SIDESTEP, action=P4.TRANSLATE, heading=ev["heading"], end=ev["end"], length=ev["length"],
                           kind="no_safe_action", s1=True, s2=ev["s2"], reason="no_safe_action")
                return out
            self._go(HOLD, sim, "no_safe_action")
            out.update(state=HOLD, action=P4.HOLD, kind="no_safe_action", reason="no_safe_action", s1=None,
                       s2=out["hold_s2"])
            return out
        self._go(SIDESTEP, sim, why)
        out.update(state=SIDESTEP, action=P4.TRANSLATE, heading=ev["heading"], end=ev["end"], length=ev["length"],
                   kind="evasive", s1=True, s2=ev["s2"], reason=why)
        return out
