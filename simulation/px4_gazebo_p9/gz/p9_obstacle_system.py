"""P9 moving obstacle (P9-C6 candidate): a model-scoped Gazebo system that puts its model on a scripted trajectory.

Gazebo loads it inside each obstacle's own model (`gz-sim-python-system-loader-system`), never in the world: PX4's
`server.config` supplies the world's systems. At every simulation step the model's pose is set to the trajectory's
value at that step's simulation time, so the motion depends on simulation time alone (E-5) and never on forces, on the
vehicle or on wall time. The trajectories come from the JSON file named by `GWM_P9_OBSTACLES`:
`{"<model>": {"height": m, "legs": [{"t0", "p0", "v0", "a", "dur"}, ...]}}`, the legs of `specs/p9_envelope.py`.
"""
import json
import os


def position(legs, t):
    """(x, y) at simulation time t: p0 + v0 τ + ½ a τ² on the current leg; after the last leg, its final velocity."""
    leg = legs[0]
    for candidate in legs:
        if t >= candidate["t0"]:
            leg = candidate
    tau = min(t - leg["t0"], leg["dur"])
    over = t - leg["t0"] - tau
    return tuple(leg["p0"][k] + leg["v0"][k] * tau + 0.5 * leg["a"][k] * tau * tau + (leg["v0"][k] + leg["a"][k] * tau) * over
                 for k in (0, 1))


class ObstacleSystem:
    def __init__(self):
        self.model = self.spec = None

    def configure(self, entity, _sdf, ecm, _events):
        from gz.sim8 import Model
        model = Model(entity)
        with open(os.environ["GWM_P9_OBSTACLES"], encoding="utf-8") as stream:
            self.spec = json.load(stream)[model.name(ecm)]
        self.model = model

    def pre_update(self, info, ecm):
        if info.paused or self.model is None:
            return
        from gz.math7 import Pose3d
        x, y = position(self.spec["legs"], info.sim_time.total_seconds())
        self.model.set_world_pose_cmd(ecm, Pose3d(x, y, self.spec["height"] / 2, 0, 0, 0))


def get_system():
    return ObstacleSystem()
