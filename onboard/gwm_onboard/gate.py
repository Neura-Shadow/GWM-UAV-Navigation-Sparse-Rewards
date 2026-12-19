"""The start gate (M1 §1): what must hold before this runtime may send anything to PX4.

`check` is called once per control step until it passes. It either waits, or refuses for good. A refusal ends the process
without one message to PX4. It never lands or takes over a vehicle that somebody else is flying.
"""


class StartRefused(RuntimeError):
    pass


class StartGate:
    def __init__(self, p2_config, graph_fresh_wall_s, start_wall):
        self.config, self.graph_fresh, self.start_wall = p2_config, graph_fresh_wall_s, start_wall
        self.passed_sim = None
        self.first_clock = None
        self.waiting = "no_clock"

    @property
    def passed(self):
        return self.passed_sim is not None

    def check(self, cache, sim, wall, graph):
        if self.passed:
            return True
        if wall - self.start_wall > self.config["startup_wall_s"]:
            raise StartRefused("startup_timeout:" + self.waiting)
        if graph and graph["competing"]:
            raise StartRefused("another_node_publishes_to_px4:" + ",".join(graph["competing"]))
        if cache.data.get("vehicle_status", {}).get("arming_state") == 2:
            raise StartRefused("vehicle_is_armed")
        if cache.data.get("vehicle_land_detected", {}).get("landed") is False:
            raise StartRefused("vehicle_is_in_the_air")
        self.waiting = self._waiting_for(cache, sim, wall, graph)
        if self.waiting is None:
            self.passed_sim = sim
        return self.passed

    def _waiting_for(self, cache, sim, wall, graph):
        if cache.sim is None:
            return "no_clock"
        self.first_clock = cache.sim if self.first_clock is None else self.first_clock
        if cache.sim <= self.first_clock:
            return "clock_not_advancing"
        if not graph or not graph["valid"] or wall - graph["checked_wall_s"] > self.graph_fresh:
            return "px4_connection_not_confirmed"
        try:
            sample = cache.validate(sim, wall)
        except ValueError as exc:
            return str(exc)
        if abs(sim - sample["t"]) > self.config["clock_offset_tolerance_s"]:
            return "px4_time_differs_from_the_clock"
        if sample["landed"] is not True or sample["arming_state"] != 1:
            return "not_landed_and_disarmed"
        return None
