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
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2_abs = math.acos(cos_q2)
    q2 = -q2_abs if elbow_up else q2_abs
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    q1 = float(wrap(q1))
    q2 = float(wrap(q2))
    return np.array([q1, q2], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    grid = np.asarray(occ, dtype=bool)
    if radius <= 0.0 or not np.any(grid):
        return grid.copy()
    nx, ny = grid.shape
    out = np.zeros_like(grid, dtype=bool)
    r_cells = int(math.floor(radius / res + 1e-9))
    r2 = radius * radius + 1e-12
    for di in range(-r_cells, r_cells + 1):
        src_x0 = max(0, -di)
        src_x1 = min(nx, nx - di)
        dst_x0 = max(0, di)
        dst_x1 = min(nx, nx + di)
        if src_x0 >= src_x1:
            continue
        dx2 = (di * res) ** 2
        for dj in range(-r_cells, r_cells + 1):
            if dx2 + (dj * res) ** 2 > r2:
                continue
            src_y0 = max(0, -dj)
            src_y1 = min(ny, ny - dj)
            dst_y0 = max(0, dj)
            dst_y1 = min(ny, ny + dj)
            if src_y0 < src_y1:
                out[dst_x0:dst_x1, dst_y0:dst_y1] |= grid[src_x0:src_x1, src_y0:src_y1]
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
    r = np.asarray(ranges, dtype=float)
    ang = np.asarray(angles, dtype=float)
    mask = r < max_range
    if np.any(mask):
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        theta = yaw + ang[mask]
        hx = x + r[mask] * np.cos(theta)
        hy = y + r[mask] * np.sin(theta)
        ci = np.floor((hx - spec.x0) / spec.res).astype(int)
        cj = np.floor((hy - spec.y0) / spec.res).astype(int)
        inside = (ci >= 0) & (ci < spec.nx) & (cj >= 0) & (cj < spec.ny)
        hits[ci[inside], cj[inside]] = True
    occ_inflated = inflate_grid(hits, spec.res, inflate)
    return hits, occ_inflated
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
    grid = np.asarray(occ, dtype=bool)
    nx, ny = grid.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if grid[si, sj] or grid[gi, gj]:
        return None, 0
    if (si, sj) == (gi, gj):
        return [(si, sj)], 1

    sqrt2 = math.sqrt(2.0)
    d_oct = sqrt2 - 1.0

    def h(i: int, j: int) -> float:
        dx = abs(i - gi)
        dy = abs(j - gj)
        return (dx if dx > dy else dy) + d_oct * (dy if dx > dy else dx)

    g_score = np.full((nx, ny), math.inf, dtype=float)
    closed = np.zeros((nx, ny), dtype=bool)
    parent = {}
    g_score[si, sj] = 0.0
    open_heap = [(h(si, sj), si, sj)]
    n_expanded = 0

    neighbors = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (-1, -1, sqrt2),
    )

    while open_heap:
        _, ci, cj = heapq.heappop(open_heap)
        if closed[ci, cj]:
            continue
        closed[ci, cj] = True
        n_expanded += 1
        if ci == gi and cj == gj:
            path = [(gi, gj)]
            cur = (gi, gj)
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded

        gc = g_score[ci, cj]
        for di, dj, step_cost in neighbors:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < nx and 0 <= nj < ny):
                continue
            if closed[ni, nj] or grid[ni, nj]:
                continue
            if di != 0 and dj != 0 and (grid[ci + di, cj] or grid[ci, cj + dj]):
                continue
            ng = gc + step_cost
            if ng < g_score[ni, nj]:
                g_score[ni, nj] = ng
                parent[(ni, nj)] = (ci, cj)
                heapq.heappush(open_heap, (ng + h(ni, nj), ni, nj))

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
    start_arr = np.asarray(start, dtype=float)[:2]
    goal_arr = np.asarray(goal, dtype=float)[:2]
    xmin, ymin, xmax, ymax = (float(b) for b in bounds)

    nodes = np.empty((n_iter + 1, 2), dtype=float)
    parent = np.full(n_iter + 1, -1, dtype=int)
    cost = np.full(n_iter + 1, math.inf, dtype=float)
    children: list[list[int]] = [[] for _ in range(n_iter + 1)]

    nodes[0] = start_arr
    cost[0] = 0.0
    n_nodes = 1
    first_iter: int | None = None
    goal_candidates: list[tuple[int, float]] = []

    d0 = float(np.linalg.norm(start_arr - goal_arr))
    if d0 <= goal_tol and is_free(start_arr, goal_arr):
        goal_candidates.append((0, d0))
        first_iter = 0

    r2 = radius * radius

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal_arr
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diffs = nodes[:n_nodes] - sample
        d2 = diffs[:, 0] * diffs[:, 0] + diffs[:, 1] * diffs[:, 1]
        nearest_idx = int(np.argmin(d2))
        dist = math.sqrt(float(d2[nearest_idx]))
        if dist <= 1e-12:
            continue
        nearest = nodes[nearest_idx]
        if dist > step:
            new_pt = nearest + (step / dist) * (sample - nearest)
            step_dist = step
        else:
            new_pt = sample.copy()
            step_dist = dist

        if not is_free(nearest, new_pt):
            continue

        ndiffs = nodes[:n_nodes] - new_pt
        nd2 = ndiffs[:, 0] * ndiffs[:, 0] + ndiffs[:, 1] * ndiffs[:, 1]
        near_idxs = np.flatnonzero(nd2 <= r2)
        near_dists = np.sqrt(nd2[near_idxs])

        best_parent = nearest_idx
        best_cost = float(cost[nearest_idx] + step_dist)
        for k_idx, d_k in zip(near_idxs, near_dists):
            k_i = int(k_idx)
            if k_i == nearest_idx:
                continue
            cand_cost = float(cost[k_i] + d_k)
            if cand_cost < best_cost and is_free(nodes[k_i], new_pt):
                best_parent = k_i
                best_cost = cand_cost

        new_idx = n_nodes
        nodes[new_idx] = new_pt
        parent[new_idx] = best_parent
        cost[new_idx] = best_cost
        children[best_parent].append(new_idx)
        n_nodes += 1

        for k_idx, d_k in zip(near_idxs, near_dists):
            k_i = int(k_idx)
            if k_i == best_parent:
                continue
            new_k_cost = best_cost + float(d_k)
            if new_k_cost + 1e-12 < cost[k_i] and is_free(new_pt, nodes[k_i]):
                old_p = int(parent[k_i])
                if old_p != -1:
                    children[old_p].remove(k_i)
                parent[k_i] = new_idx
                children[new_idx].append(k_i)
                delta = new_k_cost - float(cost[k_i])
                stack = [k_i]
                while stack:
                    u = stack.pop()
                    cost[u] += delta
                    stack.extend(children[u])

        d_goal = float(np.linalg.norm(new_pt - goal_arr))
        if d_goal <= goal_tol and is_free(new_pt, goal_arr):
            goal_candidates.append((new_idx, d_goal))
            if first_iter is None:
                first_iter = it

    if not goal_candidates:
        return None, {"n_nodes": int(n_nodes), "cost": math.inf, "first_iter": None}

    best_idx, best_dg = min(goal_candidates, key=lambda item: float(cost[item[0]] + item[1]))
    chain = []
    cur = best_idx
    while cur != -1:
        chain.append(nodes[cur])
        cur = int(parent[cur])
    chain.reverse()
    if best_dg > 1e-12:
        chain.append(goal_arr.copy())
    else:
        chain[-1] = goal_arr.copy()
    path = np.asarray(chain, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) if len(path) > 1 else 0.0
    return path, {"n_nodes": int(n_nodes), "cost": total_cost, "first_iter": first_iter}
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
    if len(pts) <= 2:
        return pts
    for _ in range(n_iter):
        m = len(pts)
        if m <= 2:
            break
        i = int(rng.integers(0, m - 2))
        j = int(rng.integers(i + 2, m))
        if is_free(pts[i], pts[j]):
            pts = np.vstack((pts[:i + 1], pts[j:]))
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
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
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
    p = np.asarray(path, dtype=float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    pos = np.array([x, y], dtype=float)
    idx = max(0, min(int(idx), len(p) - 1))

    best_idx = idx
    best_d2 = float(np.sum((p[idx] - pos) ** 2))
    s_acc = 0.0
    max_window = 2.0 * lookahead + 1e-9
    for j in range(idx + 1, len(p)):
        s_acc += float(np.linalg.norm(p[j] - p[j - 1]))
        if s_acc > max_window:
            break
        d2 = float(np.sum((p[j] - pos) ** 2))
        if d2 < best_d2:
            best_d2 = d2
            best_idx = j
    idx = best_idx

    target = p[-1]
    l2_req = lookahead * lookahead
    for k in range(idx, len(p)):
        if float(np.sum((p[k] - pos) ** 2)) >= l2_req:
            target = p[k]
            break

    dx = float(target[0] - x)
    dy = float(target[1] - y)
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return 0.0, 0.0, idx, target

    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = w_max if alpha >= 0.0 else -w_max
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > w_max:
            w_clipped = math.copysign(w_max, w)
            v = v * (w_clipped / w)
            w = w_clipped
    return float(v), float(w), int(idx), target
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
    p = resample(path, 0.05)
    goal = p[-1]
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    n_steps = int(round(max_time / DT))
    status = "timeout"

    if world.collides(state[:2]):
        status = "collision"
    elif float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
        status = "goal"
    else:
        for _ in range(n_steps):
            d_goal = float(np.linalg.norm(state[:2] - goal))
            if d_goal < lookahead:
                v_use = max(0.1, v_ref * (d_goal / lookahead))
            else:
                v_use = v_ref
            v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_ref=v_use)
            state = unicycle_step(state, v_cmd, w_cmd, DT)
            traj.append(state.copy())
            if world.collides(state[:2]):
                status = "collision"
                break
            if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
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
    rng = np.random.default_rng(seed)
    state = np.array([float(world.start[0]), float(world.start[1]), float(world.start[2]), 0.0, 0.0], dtype=float)
    goal = np.asarray(world.goal, dtype=float)
    hits = np.zeros(spec.shape, dtype=bool)
    traj = [state.copy()]

    replan_steps = max(1, int(round(replan_every / DT)))
    n_steps = int(round(max_time / DT))
    n_replans = 0
    path = None
    idx = 0
    status = "timeout"

    def _clear_disc(grid, center_xy, radius):
        cx, cy = spec.to_cell(center_xy)
        r_cells = int(math.ceil(radius / spec.res))
        i0, i1 = max(0, cx - r_cells), min(spec.nx, cx + r_cells + 1)
        j0, j1 = max(0, cy - r_cells), min(spec.ny, cy + r_cells + 1)
        if i0 < i1 and j0 < j1:
            ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
            px = spec.x0 + (ii + 0.5) * spec.res
            py = spec.y0 + (jj + 0.5) * spec.res
            mask = (px - center_xy[0]) ** 2 + (py - center_xy[1]) ** 2 <= radius * radius + 1e-12
            grid[i0:i1, j0:j1][mask] = False
        if spec.inside((cx, cy)):
            grid[cx, cy] = False

    if world.collides(state[:2]):
        status = "collision"
    elif float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
        status = "goal"
    else:
        for step in range(n_steps):
            if step % replan_steps == 0:
                ranges, angles = lidar_scan(world, state[:3], n_beams=n_beams, noise_std=noise_std, rng=rng)
                hits, occ_inf = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
                occ_plan = occ_inf.copy()
                s_cell = spec.to_cell(state[:2])
                g_cell = spec.to_cell(goal)
                if spec.inside(s_cell) and occ_plan[s_cell]:
                    _clear_disc(occ_plan, state[:2], inflate)
                if spec.inside(g_cell) and occ_plan[g_cell]:
                    _clear_disc(occ_plan, goal, inflate)
                cells, _ = astar(occ_plan, s_cell, g_cell)
                n_replans += 1
                if cells is None:
                    status = "no_path"
                    break
                raw_path = spec.to_xy(np.array(cells))
                raw_path[0] = state[:2]
                raw_path[-1] = goal
                path = resample(raw_path, 0.05)
                idx = 0

            d_goal = float(np.linalg.norm(state[:2] - goal))
            v_use = max(0.1, v_ref * (d_goal / lookahead)) if d_goal < lookahead else v_ref
            v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_ref=v_use)
            state = unicycle_step(state, v_cmd, w_cmd, DT)
            traj.append(state.copy())
            if world.collides(state[:2]):
                status = "collision"
                break
            if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
                status = "goal"
                break

    traj_arr = np.asarray(traj, dtype=float)
    return {
        "status": status,
        "time": float((len(traj_arr) - 1) * DT),
        "traj": traj_arr,
        "n_replans": int(n_replans),
        "map_hits": int(hits.sum()),
    }
    # END BONUS
