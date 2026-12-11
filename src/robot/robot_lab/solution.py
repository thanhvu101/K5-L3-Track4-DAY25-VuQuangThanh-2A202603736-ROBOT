"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)
    return np.array([x, y], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r = math.hypot(x, y)
    if r < abs(l1 - l2) - 1e-9 or r > l1 + l2 + 1e-9:
        return None
    if r < 1e-12:
        q2 = math.pi if not elbow_up else -math.pi
        return np.array([0.0, float(wrap(q2))], dtype=float)
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    c2 = max(-1.0, min(1.0, c2))
    q2 = -math.acos(c2) if elbow_up else math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, dtype=bool)
    if radius <= 0.0:
        return g.copy()
    out = g.copy()
    nx, ny = g.shape
    r_cells = int(math.floor(radius / res + 1e-9))
    r2 = radius * radius + 1e-12
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if (di == 0 and dj == 0) or (di * res) ** 2 + (dj * res) ** 2 > r2:
                continue
            sx0, sx1 = max(0, -di), nx - max(0, di)
            sy0, sy1 = max(0, -dj), ny - max(0, dj)
            dx0, dx1 = max(0, di), nx - max(0, -di)
            dy0, dy1 = max(0, dj), ny - max(0, -dj)
            if sx0 < sx1 and sy0 < sy1:
                out[dx0:dx1, dy0:dy1] |= g[sx0:sx1, sy0:sy1]
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    r_arr = np.asarray(ranges, dtype=float)
    a_arr = np.asarray(angles, dtype=float)
    valid = r_arr < max_range
    if np.any(valid):
        ang = yaw + a_arr[valid]
        xs = x + r_arr[valid] * np.cos(ang)
        ys = y + r_arr[valid] * np.sin(ang)
        for px, py in zip(xs, ys):
            cell = (int(math.floor((float(px) - spec.x0) / spec.res + 1e-9)),
                    int(math.floor((float(py) - spec.y0) / spec.res + 1e-9)))
            if spec.inside(cell):
                hits[cell] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    g_grid = np.asarray(occ, dtype=bool)
    nx, ny = g_grid.shape
    start = (int(start[0]), int(start[1]))
    goal = (int(goal[0]), int(goal[1]))
    if not (0 <= start[0] < nx and 0 <= start[1] < ny and 0 <= goal[0] < nx and 0 <= goal[1] < ny):
        return None, 0
    if g_grid[start] or g_grid[goal]:
        return None, 0

    def h(a, b):
        dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
        return max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)

    g_score = {start: 0.0}
    came_from = {}
    pq = [(h(start, goal), 0.0, start)]
    n_expanded = 0
    moves = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)))

    while pq:
        _, g_cur, u = heapq.heappop(pq)
        if g_cur > g_score.get(u, math.inf) + 1e-12:
            continue
        n_expanded += 1
        if u == goal:
            path = [u]
            while u in came_from:
                u = came_from[u]
                path.append(u)
            path.reverse()
            return path, n_expanded
        ui, uj = u
        for di, dj, step_cost in moves:
            vi, vj = ui + di, uj + dj
            if not (0 <= vi < nx and 0 <= vj < ny) or g_grid[vi, vj]:
                continue
            if di != 0 and dj != 0 and (g_grid[ui + di, uj] or g_grid[ui, uj + dj]):
                continue
            v = (vi, vj)
            ng = g_cur + step_cost
            if ng < g_score.get(v, math.inf) - 1e-12:
                g_score[v] = ng
                came_from[v] = u
                heapq.heappush(pq, (ng + h(v, goal), ng, v))

    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)
    nodes = [start_pt.copy()]
    parent = [-1]
    cost = [0.0]
    children = [set()]
    first_iter = None

    def propagate_cost(idx, delta):
        stack = list(children[idx])
        while stack:
            c = stack.pop()
            cost[c] += delta
            stack.extend(children[c])

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        pts = np.asarray(nodes, dtype=float)
        dists = np.linalg.norm(pts - sample, axis=1)
        nearest_idx = int(np.argmin(dists))
        nearest_pt = pts[nearest_idx]
        d_near = float(dists[nearest_idx])
        if d_near > step:
            new_pt = nearest_pt + (step / d_near) * (sample - nearest_pt)
        else:
            new_pt = sample.copy()

        if not is_free(nearest_pt, new_pt):
            continue

        d_to_new = np.linalg.norm(pts - new_pt, axis=1)
        near_indices = np.flatnonzero(d_to_new <= radius)

        best_parent = nearest_idx
        best_cost = cost[nearest_idx] + float(np.linalg.norm(new_pt - nearest_pt))
        for j in near_indices:
            cand_cost = cost[j] + float(d_to_new[j])
            if cand_cost < best_cost - 1e-12 and is_free(pts[j], new_pt):
                best_cost = cand_cost
                best_parent = int(j)

        new_idx = len(nodes)
        nodes.append(new_pt)
        parent.append(best_parent)
        cost.append(best_cost)
        children.append(set())
        children[best_parent].add(new_idx)

        for j in near_indices:
            j = int(j)
            if j == best_parent:
                continue
            cand_cost = best_cost + float(d_to_new[j])
            if cand_cost < cost[j] - 1e-12 and is_free(new_pt, pts[j]):
                old_p = parent[j]
                if old_p >= 0:
                    children[old_p].discard(j)
                parent[j] = new_idx
                children[new_idx].add(j)
                delta = cand_cost - cost[j]
                cost[j] = cand_cost
                propagate_cost(j, delta)

        if first_iter is None and float(np.linalg.norm(new_pt - goal_pt)) <= goal_tol and is_free(new_pt, goal_pt):
            first_iter = it

    pts = np.asarray(nodes, dtype=float)
    d_goal = np.linalg.norm(pts - goal_pt, axis=1)
    goal_cands = np.flatnonzero(d_goal <= goal_tol)
    best_last = None
    best_total = math.inf
    for j in goal_cands:
        j = int(j)
        total = cost[j] + float(d_goal[j])
        if total < best_total and is_free(pts[j], goal_pt):
            best_total = total
            best_last = j

    if best_last is None:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": first_iter}

    chain = []
    cur = best_last
    while cur != -1:
        chain.append(nodes[cur])
        cur = parent[cur]
    chain.reverse()
    if float(np.linalg.norm(chain[-1] - goal_pt)) > 1e-9:
        chain.append(goal_pt.copy())
    else:
        chain[-1] = goal_pt.copy()
    path = np.asarray(chain, dtype=float)
    return path, {"n_nodes": len(nodes), "cost": float(best_total), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = np.asarray(path, dtype=float).copy()
    for _ in range(n_iter):
        n = len(pts)
        if n <= 2:
            break
        i, j = rng.integers(0, n, size=2)
        if i > j:
            i, j = j, i
        if j - i < 2:
            continue
        if is_free(pts[i], pts[j]):
            pts = np.vstack([pts[:i + 1], pts[j:]])
    return pts
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a = p[:-2]
    b = p[1:-1]
    c = p[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    lab = np.linalg.norm(ab, axis=1)
    lbc = np.linalg.norm(bc, axis=1)
    lca = np.linalg.norm(ca, axis=1)
    denom = lab * lbc * lca
    cross = ab[:, 0] * (c[:, 1] - a[:, 1]) - ab[:, 1] * (c[:, 0] - a[:, 0])
    k = np.zeros(len(a), dtype=float)
    ok = denom > 1e-12
    k[ok] = 2.0 * cross[ok] / denom[ok]
    return k
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    pts = np.asarray(path, dtype=float)
    n = len(pts)
    idx = max(0, min(int(idx), n - 1))
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])

    max_win = 2.0 * float(lookahead)
    cum = 0.0
    end_idx = idx
    while end_idx + 1 < n:
        step_d = float(np.hypot(pts[end_idx + 1, 0] - pts[end_idx, 0], pts[end_idx + 1, 1] - pts[end_idx, 1]))
        if cum + step_d > max_win and end_idx > idx:
            break
        cum += step_d
        end_idx += 1

    win = pts[idx:end_idx + 1]
    d_win = np.hypot(win[:, 0] - x, win[:, 1] - y)
    idx = idx + int(np.argmin(d_win))

    target = pts[-1]
    for k in range(idx, n):
        if math.hypot(float(pts[k, 0]) - x, float(pts[k, 1]) - y) >= lookahead:
            target = pts[k]
            break

    dx = float(target[0]) - x
    dy = float(target[1]) - y
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max) * (1.0 if alpha >= 0.0 else -1.0)
    elif L < 1e-9:
        v = 0.0
        w = 0.0
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            scale = w_max / abs(w)
            w *= scale
            v *= scale

    return float(v), float(w), int(idx), np.asarray(target, dtype=float)
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    dense = resample(path, 0.05)
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    goal = dense[-1]
    n_steps = int(round(max_time / DT))
    status = "timeout"

    for _ in range(n_steps):
        dist = math.hypot(float(state[0]) - float(goal[0]), float(state[1]) - float(goal[1]))
        if dist <= goal_tol:
            status = "goal"
            break
        v_cmd_ref = v_ref if dist >= lookahead else max(0.1, v_ref * dist / max(lookahead, 1e-6))
        v, w, idx, _ = pure_pursuit(state[:3], dense, idx, lookahead, v_ref=v_cmd_ref)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(float(state[0]) - float(goal[0]), float(state[1]) - float(goal[1])) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, int(math.ceil((x1 - x0) / res)), int(math.ceil((y1 - y0) / res)))
    hits = np.zeros(spec.shape, dtype=bool)
    rng = np.random.default_rng(seed)

    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    goal = np.asarray(world.goal, dtype=float)[:2]

    replan_steps = max(1, int(round(replan_every / DT)))
    n_steps = int(round(max_time / DT))
    n_replans = 0
    dense = None
    idx = 0
    status = "timeout"

    def clear_disc(grid, center_xy):
        ci, cj = spec.to_cell(center_xy)
        r_cells = int(math.ceil(inflate / spec.res)) + 1
        for di in range(-r_cells, r_cells + 1):
            for dj in range(-r_cells, r_cells + 1):
                if (di * spec.res) ** 2 + (dj * spec.res) ** 2 <= inflate * inflate + 1e-12:
                    c = (ci + di, cj + dj)
                    if spec.inside(c):
                        grid[c] = False

    for step_k in range(n_steps):
        dist = math.hypot(float(state[0]) - float(goal[0]), float(state[1]) - float(goal[1]))
        if dist <= goal_tol:
            status = "goal"
            break

        if dense is None or step_k % replan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            occ_plan = occ.copy()
            s_cell = spec.to_cell(state[:2])
            g_cell = spec.to_cell(goal)
            if spec.inside(s_cell) and occ_plan[s_cell]:
                clear_disc(occ_plan, state[:2])
            if spec.inside(g_cell) and occ_plan[g_cell]:
                clear_disc(occ_plan, goal)
            cells, _ = astar(occ_plan, s_cell, g_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            raw_path = spec.to_xy(np.array(cells))
            raw_path[0] = state[:2]
            raw_path[-1] = goal
            dense = resample(raw_path, 0.05)
            idx = 0

        v_cmd_ref = v_ref if dist >= lookahead else max(0.1, v_ref * dist / max(lookahead, 1e-6))
        v, w, idx, _ = pure_pursuit(state[:3], dense, idx, lookahead, v_ref=v_cmd_ref)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if math.hypot(float(state[0]) - float(goal[0]), float(state[1]) - float(goal[1])) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr,
            "n_replans": int(n_replans), "map_hits": int(hits.sum())}
    # END BONUS
