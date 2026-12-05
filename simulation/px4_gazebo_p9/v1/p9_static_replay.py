"""P9 V1 item 3: does the fusion grid ever erase a static box? (contract §6 V1; risk RR-P9-3)

It replays the recorded depth of accepted static P8 flights through the fusion grid, exactly as the perception core
would: the frames the flight's own perception processed, with the vehicle state that flight associated with them, the
frozen `extract_scan`, then `FusionGrid.integrate`. Those worlds are static, so every return belongs to a box or to the
ground plane's limit.

* **Erased:** a return whose place (its cell and the 8 around it) had an OCCUPIED cell continuously for at least 1.0 s
  before this frame, and has none after it. The box is in view, and the map lost it. **The gate requires zero.**
* **D7 (descriptive):** P8 carried no lidar, so the replay is the depth-only variant. Its final grid is compared with the
  one the accepted P4 perception built in that flight.

  p9_static_replay.py [--runs DIR] [--limit N] [--jobs J] [--out PATH]
"""
import argparse
import hashlib
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import zlib

import numpy as np

P9 = Path(__file__).resolve().parents[1]
REPO = P9.parents[1]
sys.path[:0] = [str(P9 / "ros2_ws/src/gwm_dynamic_navigation"), str(REPO / "simulation/px4_gazebo/ros2_ws/src/gwm_sensor_adapter"),
                str(REPO / "simulation/px4_gazebo_p4/ros2_ws/src/gwm_obstacle_avoidance"),
                str(REPO / "simulation/px4_gazebo/ros2_ws/src/gwm_px4_control")]
from gwm_dynamic_navigation import params as PR  # noqa: E402
from gwm_dynamic_navigation.fusion import FusionGrid  # noqa: E402
from gwm_dynamic_navigation.perception9 import P9Processor  # noqa: E402
from gwm_obstacle_avoidance.local_map import FREE, OCCUPIED, Grid  # noqa: E402
from gwm_sensor_adapter.geometry import Extrinsic  # noqa: E402

HELD_S = 1.0


class Replay(P9Processor):
    """The perception core's own depth fusion, fed from disk."""

    def __init__(self, sensors, p4, params, calibration, extrinsic):
        super().__init__(sensors, p4, params, "replay")
        self.extrinsic = extrinsic
        self.calibration.calibration = calibration


def replay(run):
    run = Path(run)
    sensors = json.loads((REPO / "simulation/px4_gazebo/configs/p3_sensors.yaml").read_text())
    p4 = json.loads((run / "p4_avoidance.yaml").read_text())
    params = PR.load()
    info = json.loads((run / "source/camera-info.json").read_text())
    k = info.get("k") or info.get("K") or info["fields"]["k"]
    calibration = {"fx": k[0], "fy": k[4], "cx": k[2], "cy": k[5], "identity": "replay"}
    index = {r["receipt_id"]: r for r in map(json.loads, (run / "sensors/depth-index.jsonl").open()) if r.get("accepted")}
    maps = [m for m in map(json.loads, (run / "p4/local_map.jsonl").open()) if m.get("usable") and m.get("grid")]
    proc = Replay(sensors, p4, params, calibration, Extrinsic(sensors["optical_origin_base_flu_m"]))
    first = maps[0]
    proc.ground_up = first["ground_up_m"]
    g = proc.fused = FusionGrid.around(tuple(first["anchor_enu"]), p4["geofence"], p4["perception"]["grid_margin_m"], params["impl"])
    since = np.full((g.nx, g.ny), np.inf)  # since when some cell of the 3x3 block has been occupied
    out = {"run": run.name, "frames": 0, "returns": 0, "held_returns": 0, "erased": 0, "erased_at_sim_s": []}
    with (run / "sensors/depth.bin").open("rb") as raw:
        for m in maps:
            rec = index.get(m["receipt_id"])
            if rec is None:
                continue
            raw.seek(rec["offset"])
            data = zlib.decompress(raw.read(rec["stored_bytes"]))
            if hashlib.sha256(data).hexdigest() != rec["raw_sha256"]:
                raise ValueError("frame %d of %s is damaged" % (m["receipt_id"], run.name))
            image = np.frombuffer(data, dtype="<f4").reshape(rec["height"], rec["width"])
            sim = rec["acquisition_stamp_ns"] / 1e9
            ends = []
            integrate = g.integrate
            g.integrate = lambda o, e, h, s: (ends.append((np.asarray(e).reshape(-1, 2), np.asarray(h, dtype=bool))), integrate(o, e, h, s))
            proc._fuse_depth({"image": image, "stamp_ns": rec["acquisition_stamp_ns"]}, m["position_ned"], m["q_wxyz"])
            del g.integrate
            e, h = ends[0]
            i, j, inside = g.index(e[h])
            i, j = i[inside], j[inside]
            held = sim - since[i, j] >= HELD_S
            occ = np.pad(g.L >= g.occupied_threshold, 1)
            block = np.zeros((g.nx, g.ny), dtype=bool)
            for a in range(3):
                for b in range(3):
                    block |= occ[a:a + g.nx, b:b + g.ny]
            lost = held & ~block[i, j]
            since = np.where(block, np.minimum(since, sim), np.inf)
            out["frames"] += 1
            out["returns"] += int(h.sum())
            out["held_returns"] += int(held.sum())
            out["erased"] += int(lost.sum())
            if lost.any() and len(out["erased_at_sim_s"]) < 20:
                out["erased_at_sim_s"].append(round(sim, 3))
    mine, theirs = g.tri_state().cells, Grid.decode(maps[-1]["grid"]).cells
    both = (mine != 0) & (theirs != 0)
    near = np.pad(mine == OCCUPIED, 1)
    reach = np.zeros_like(mine, dtype=bool)
    for a in range(3):
        for b in range(3):
            reach |= near[a:a + g.nx, b:b + g.ny]
    p4_occ = theirs == OCCUPIED
    out["d7_depth_only"] = {"cells_known_to_both": int(both.sum()), "agree": float((mine == theirs)[both].mean()),
                            "p4_occupied_cells": int(p4_occ.sum()), "p4_occupied_without_an_occupied_neighbour": int((p4_occ & ~reach).sum()),
                            "p4_free": int((theirs == FREE).sum()), "p9_free": int((mine == FREE).sum())}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--runs", type=Path, default=Path.home() / "uav_autonomy/runs")
    parser.add_argument("--limit", type=int)
    parser.add_argument("--jobs", type=int, default=12)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args(argv)
    runs = sorted(r for r in args.runs.glob("*-p8-p8_*") if (r / "sensors/depth.bin").exists() and (r / "p4/local_map.jsonl").exists())
    with Pool(args.jobs) as pool:
        rows = []
        for r in pool.imap(replay, runs[:args.limit], chunksize=1):
            rows.append(r)
            if r["erased"]:
                print("%s erased %d at %s" % (r["run"], r["erased"], r["erased_at_sim_s"]), flush=True)
    agree = [r["d7_depth_only"]["agree"] for r in rows]
    lost = sum(r["d7_depth_only"]["p4_occupied_without_an_occupied_neighbour"] for r in rows)
    out = {"contract": "p9-v1-static-replay-v1", "flights": len(rows), "frames": sum(r["frames"] for r in rows),
           "held_returns": sum(r["held_returns"] for r in rows), "erased": sum(r["erased"] for r in rows),
           "passed": all(r["erased"] == 0 for r in rows) and bool(rows),
           "d7_depth_only": {"agreement_with_p4_grid_min": min(agree), "agreement_median": float(np.median(agree)),
                             "p4_occupied_cells_with_none_of_ours_nearby": lost},
           "source_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (
               Path(__file__), P9 / "ros2_ws/src/gwm_dynamic_navigation/gwm_dynamic_navigation/fusion.py",
               P9 / "ros2_ws/src/gwm_dynamic_navigation/gwm_dynamic_navigation/perception9.py", PR.IMPL, PR.STACK)},
           "runs": rows}
    print(json.dumps({k: v for k, v in out.items() if k not in ("runs", "source_sha256")}, indent=1))
    if args.out:
        args.out.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n")
    return 0 if out["passed"] else 1


if __name__ == "__main__":
    assert math.isfinite(HELD_S)
    raise SystemExit(main())
