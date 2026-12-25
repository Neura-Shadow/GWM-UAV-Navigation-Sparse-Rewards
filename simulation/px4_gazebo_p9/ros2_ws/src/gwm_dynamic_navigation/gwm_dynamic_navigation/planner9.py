"""P9 candidate selection (contract §5 planner, S1, S2).

* **Progress candidates** are the frozen P4 lattice (`planner.evaluate_candidates`). S1, the L2 check with `r_infl`
  and the fence margin, is unchanged.
* **Evasive candidates** go around 360° (`evasive_heading_step_deg`, `evasive_lengths_m`), each checked by the same
  frozen L2 `collision_check`.
* **Translation authority:** the heading must lie within `translation_authority_half_angle_deg` of the vehicle yaw.
  The fused grid is observed by the 270° lidar, so P4's forward-only cone is widened to the lidar coverage, less a
  margin; the rear blind sector stays excluded (S3).
* Every candidate's plan (the segment at the transit speed, then a hold at its end) must pass S2 over T_h.
* Among the clear progress candidates, those with `preferred_extra_clearance_m` beyond `r_infl` come first. A vehicle
  that stops exactly at `r_infl` is drifted inside it, and S1 then refuses every way out.
* A progress candidate must also survive an obstacle that stops now (`safety.stop_clear`).
"""
import math

from gwm_obstacle_avoidance import planner as P4


def authorised(heading, vehicle_yaw, impl):
    return abs(P4.wrap(heading - vehicle_yaw)) <= math.radians(impl["planner"]["translation_authority_half_angle_deg"])


def progress_rows(grid, traversed, ctx, p4_planner, max_age):
    rows = P4.evaluate_candidates(grid, traversed, ctx, p4_planner, max_age)
    goal_end = lambda r: math.dist(r["end"], ctx.goal) < 1e-9 and r["progress"] > 0  # noqa: E731
    return [r for r in rows if r["valid"] and (r["progress"] > p4_planner["min_progress_m"] or goal_end(r))]


def best_progress(rows, ctx, predictions, params, p4_planner, resolution):
    """The P4-scored best progress row that is authorised and S2-clear, with its S2 record; or (None, records)."""
    records, clear = [], []
    for r in rows:
        if not authorised(r["heading"], ctx.vehicle_yaw, params["impl"]):
            continue
        res = predictions.segment(ctx.target, r["end"])
        records.append((r, res))
        if res["clear"] and predictions.stop_clear(ctx.target, r["end"], params["impl"]["planner"]["stop_commit_s"]):
            clear.append(r)
    if not clear:
        return None, records
    room = p4_planner["r_infl_m"] + params["impl"]["planner"]["preferred_extra_clearance_m"] - 1e-9
    best = P4.select([r for r in clear if r["clearance"] >= room] or clear, p4_planner, resolution)
    return best, records


def evasive(grid, traversed, ctx, predictions, params, p4_planner, max_age):
    """The authorised, S1-valid evasive segment with the largest S2 margin (then progress, then shorter). It is S2-clear
    unless none is; then the caller decides (`clear` in its S2 record)."""
    impl = params["impl"]["planner"]
    step = math.radians(impl["evasive_heading_step_deg"])
    best, n = None, int(round(2 * math.pi / step))
    for k in range(n):
        heading = P4.wrap(k * step)
        if not authorised(heading, ctx.vehicle_yaw, params["impl"]):
            continue
        for length in impl["evasive_lengths_m"]:
            end = P4.endpoint(ctx.target, heading, length)
            valid, reason, _, _ = P4.collision_check(grid, traversed, ctx.target, end, ctx, p4_planner, max_age)
            if not valid:
                continue
            res = predictions.segment(ctx.target, end)
            progress = math.dist(ctx.target, ctx.goal) - math.dist(end, ctx.goal)
            key = (round(res["margin"] if res["margin"] is not None else 99.0, 3), round(progress, 3), -length, -k)
            if best is None or key > best[0]:
                best = (key, {"heading": heading, "length": length, "end": end, "s2": res, "progress": progress})
    return None if best is None else best[1]
