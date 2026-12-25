"""P9-M1 oracle (contract §6): a truth-informed space-time reference, used only by the evaluator (N3, N4).

Safe-interval path planning (SIPP) on the E-9 free space of `p9_envelope` (0.1 m cells, 16-connected moves at
`v_v` = 0.2 m/s, waiting allowed, time quantised to 0.05 s and rounded up). A move is allowed only if its source,
destination and every cell its segment crosses stay free for the whole traversal. From the transit start at the
start cell, it returns the earliest arrival at the goal cell: the oracle transit time T* and path length L*.
Rounding move durations up makes T* at most 6 % pessimistic on diagonal moves. 16-connectivity keeps L* within
about 3 % of the Euclidean any-angle length.
"""
import heapq
import math

import numpy as np

import p9_envelope as E

DT = 0.05
MOVES = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1),
         (2, 1), (2, -1), (-2, 1), (-2, -1), (1, 2), (1, -2), (-1, 2), (-1, -2)]


def margin_check(scenario):
    """A3-1 (E-9): the oracle also reaches the goal with every obstacle radius `a3_margin` larger. That is the smallest
    S2 term of a settled hold (0.15 m) plus the allowed hold error (0.15 m)."""
    larger = dict(scenario, obstacles=[dict(ob, radius=ob["radius"] + E.C["a3_margin"]) for ob in scenario["obstacles"]])
    res = plan(larger)
    return {"passed": bool(res["reached"]), "extra_radius_m": E.C["a3_margin"], "transit_s": res.get("transit_s")}


def swept(i, j, di, dj):
    """Cells crossed by the segment from cell (i, j) to (i + di, j + dj), endpoints included."""
    n = 8
    out = set()
    for k in range(n + 1):
        f = k / n
        out.add((int(round(i + di * f)), int(round(j + dj * f))))
    return sorted(out)


def plan(scenario):
    xs, ys = E.grid()
    t0 = scenario["transit_start_s"]
    times = np.round(t0 + np.arange(0, int(round(E.C["deadline"] / DT)) + 1) * DT, 6)
    sfree = E.static_free(scenario, xs, ys)
    if scenario["obstacles"]:
        free = E.dynamic_free(scenario, xs, ys, times) & sfree[None]
    else:
        free = np.broadcast_to(sfree[None], (len(times),) + sfree.shape)
    nt = len(times)
    start = (int(np.argmin(np.abs(xs - E.C["start"][0]))), int(np.argmin(np.abs(ys - E.C["start"][1]))))
    goal = (int(np.argmin(np.abs(xs - E.C["goal"][0]))), int(np.argmin(np.abs(ys - E.C["goal"][1]))))
    if not free[0][start]:
        return {"reached": False, "reason": "start_not_free"}
    intervals = {}

    def safe(c):
        if c not in intervals:
            intervals[c] = [(a, b - 1) for a, b in E.runs(free[:, c[0], c[1]])]  # inclusive index intervals
        return intervals[c]

    def clear(cells, a, b):
        return all(free[a:b + 1, ci, cj].all() for ci, cj in cells)

    def h(c):
        return math.hypot(xs[c[0]] - xs[goal[0]], ys[c[1]] - ys[goal[1]]) / E.C["v_v"] / DT

    start_iv = next(k for k, (a, b) in enumerate(safe(start)) if a <= 0 <= b)
    best = {(start, start_iv): 0}
    parent = {(start, start_iv): None}
    heap = [(h(start), 0, start, start_iv)]
    shape = sfree.shape
    while heap:
        _, g, c, iv = heapq.heappop(heap)
        if best.get((c, iv), math.inf) < g:
            continue
        if c == goal:
            path, node, length = [], (c, iv), 0.0
            while node is not None:
                path.append((node[0], best[node]))
                node = parent[node]
            path.reverse()
            for (a, _), (b, _) in zip(path, path[1:]):
                length += math.hypot(xs[a[0]] - xs[b[0]], ys[a[1]] - ys[b[1]])
            return {"reached": True, "transit_s": g * DT, "length_m": length,
                    "path": [[float(xs[p[0]]), float(ys[p[1]]), round(k * DT, 3)] for p, k in path],
                    "expanded_states": len(best)}
        lo, hi = safe(c)[iv]
        for di, dj in MOVES:
            n = (c[0] + di, c[1] + dj)
            if not (0 <= n[0] < shape[0] and 0 <= n[1] < shape[1]) or not sfree[n]:
                continue
            dur = math.ceil(math.hypot(di, dj) * E.C["grid"] / E.C["v_v"] / DT - 1e-9)
            cells = swept(c[0], c[1], di, dj)
            if any(not sfree[x] for x in cells):
                continue
            for k, (a2, b2) in enumerate(safe(n)):
                arrive = max(g + dur, a2)
                while arrive <= b2 and arrive - dur <= hi and arrive < nt:
                    depart = arrive - dur
                    if depart >= g and clear(cells, depart, arrive):
                        if arrive < best.get((n, k), math.inf):
                            best[(n, k)] = arrive
                            parent[(n, k)] = (c, iv)
                            heapq.heappush(heap, (arrive + h(n), arrive, n, k))
                        break
                    arrive += 1
    return {"reached": False, "reason": "no_path_within_deadline", "expanded_states": len(best)}
