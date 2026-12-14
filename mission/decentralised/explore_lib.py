"""
Frontier exploration building blocks: occupancy map, frontiers, path planning, goal choice.

Pure NumPy / SciPy, no ROS. Lives next to the scripts that use it (explore_agent.py on every drone,
swarm_dashboard.py on the laptop), so both build the map with exactly the same code and edits need
no rebuild. Ported from the centralised frontier_explore.py (same tuned values).

Decentralised idea in one paragraph: every drone keeps its OWN copy of one shared occupancy grid
and feeds it every scan, its own and its peers' (they arrive on /swarm/<id>/scan with the pose they
were taken at). Log-odds updates just add up, so the order does not matter: all copies converge to
the same map. Each drone then picks a frontier for itself; drones announce their pick (a "claim"
with its path cost) and a drone backs off a frontier that a peer can reach more cheaply. Nobody is
in charge: every drone runs the same rules on the same information.

Full reference: explore.md (this folder)
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra


@dataclass
class ExploreConfig:
    """All tuning values (defaults = the centralised frontier_explore.py)."""
    res: float = 0.1                # m per map cell
    bounds: tuple = (-6.0, 16.0, -6.0, 18.0)   # xmin, xmax, ymin, ymax of the map (world frame, m)
    max_range: float = 5.0          # m of each LiDAR ray used for mapping
    clearance: float = 0.6          # m, hard minimum distance from walls for planned paths
    soft_clearance: float = 1.0     # m, paths prefer to stay at least this far from walls
    drone_block: float = 1.2        # m, a live peer blocks the grid within this radius
    stale_block: float = 2.0        # m, a SILENT peer blocks its last known position within this radius
    ignore_radius: float = 0.6      # m, LiDAR hits this close to a drone are not mapped as walls
    min_cluster: int = 6            # cells, smallest frontier cluster worth visiting
    gain: float = 0.15              # m of path cost saved per frontier cell (prefers bigger frontiers)
    crowd_dist: float = 3.0         # m, frontiers this close to a peer's claimed goal belong to that peer
    outbid_margin: float = 2.0      # m, take over a peer's frontier only with a path this much shorter

    goal_tol: float = 0.5           # m, goal reached
    goal_timeout: float = 45.0      # s, give up on a goal and blacklist it
    yield_dist: float = 1.8         # m, give way when this close to a peer with right of way
    abort_sep: float = 0.8          # m, horizontal separation to an airborne peer that aborts (lands)
    lookahead: float = 0.9          # m, carrot distance along the path


# =============================================================================
# Occupancy grid
# =============================================================================
class OccupancyMap:
    """Log-odds grid indexed [ix, iy] (ix along world x)."""
    L_HIT, L_MISS, L_MIN, L_MAX, L_OCC, L_FREE = 0.9, -0.4, -4.0, 4.0, 0.7, -0.7

    def __init__(self, xmin, xmax, ymin, ymax, res):
        self.res, self.x0, self.y0 = res, xmin, ymin
        self.nx = int(math.ceil((xmax - xmin) / res))
        self.ny = int(math.ceil((ymax - ymin) / res))
        self.L = np.zeros((self.nx, self.ny), np.float32)

    def cell(self, x, y):
        return (np.floor((np.asarray(x) - self.x0) / self.res).astype(int),
                np.floor((np.asarray(y) - self.y0) / self.res).astype(int))

    def center(self, ix, iy):
        return self.x0 + (np.asarray(ix) + 0.5) * self.res, self.y0 + (np.asarray(iy) + 0.5) * self.res

    def inside(self, ix, iy):
        return (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)

    def occupied(self):
        return self.L > self.L_OCC

    def free(self):
        return self.L < self.L_FREE

    def unknown(self):
        return ~(self.occupied() | self.free())

    def known_area(self) -> float:
        """m^2 mapped (free or occupied)."""
        return float((self.occupied() | self.free()).sum()) * self.res ** 2

    def _bump(self, ix, iy, delta):
        ok = self.inside(ix, iy)
        lin = np.unique(ix[ok] * self.ny + iy[ok])
        if delta < 0:
            # rays skimming along a thin wall pass through its partly-free edge cells; don't let
            # them erase cells that are already confidently walls
            lin = lin[self.L.flat[lin] < 2.0 * self.L_OCC]
        self.L.flat[lin] += delta

    def integrate(self, ox, oy, yaw, scan, max_range, ignore_xy=(), ignore_radius=0.6):
        """Ray-trace one scan taken at world (ox, oy) with heading yaw.

        `scan` needs: ranges, angle_min, angle_increment, range_min, range_max (a LaserScan or
        the ScanData that drone_api_new delivers). `ignore_xy`: other drones' positions, so they
        are not mapped as walls."""
        r = np.asarray(scan.ranges, float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + yaw
        rmax = min(float(scan.range_max), max_range)
        valid = ~np.isnan(r) & (~np.isfinite(r) | (r >= scan.range_min))
        hit = valid & np.isfinite(r) & (r < rmax)
        length = np.where(hit, r, rmax)
        ca, sa = np.cos(a), np.sin(a)

        t = np.arange(0.0, rmax, self.res * 0.5)[None, :]
        m = valid[:, None] & (t < length[:, None] - self.res)
        fx, fy = (ox + t * ca[:, None])[m], (oy + t * sa[:, None])[m]
        self._bump(*self.cell(fx, fy), self.L_MISS)

        hx, hy = ox + length[hit] * ca[hit], oy + length[hit] * sa[hit]
        for px, py in ignore_xy:
            keep = np.hypot(hx - px, hy - py) > ignore_radius
            hx, hy = hx[keep], hy[keep]
        self._bump(*self.cell(hx, hy), self.L_HIT)
        np.clip(self.L, self.L_MIN, self.L_MAX, out=self.L)

    def to_image(self) -> np.ndarray:
        """Grey image (rows = y from TOP = max y): 0 wall, 205 unknown, 254 free."""
        img = np.full(self.L.shape, 205, np.uint8)
        img[self.free()], img[self.occupied()] = 254, 0
        return np.flipud(img.T)

    def save(self, stem):
        """Save as a ROS map_server map: <stem>.pgm + <stem>.yaml."""
        img = self.to_image()
        with open(stem + ".pgm", "wb") as f:
            f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
            f.write(img.tobytes())
        with open(stem + ".yaml", "w") as f:
            f.write(f"image: {os.path.basename(stem)}.pgm\nresolution: {self.res}\n"
                    f"origin: [{self.x0}, {self.y0}, 0.0]\nnegate: 0\n"
                    f"occupied_thresh: 0.65\nfree_thresh: 0.196\n")


# =============================================================================
# Frontiers
# =============================================================================
def frontier_cells(m: OccupancyMap) -> np.ndarray:
    """Free cells next to unknown cells (bool grid)."""
    unk = m.unknown()
    near_unknown = np.zeros_like(unk)
    near_unknown[1:, :] |= unk[:-1, :]
    near_unknown[:-1, :] |= unk[1:, :]
    near_unknown[:, 1:] |= unk[:, :-1]
    near_unknown[:, :-1] |= unk[:, 1:]
    fr = m.free() & near_unknown
    fr[0, :] = fr[-1, :] = fr[:, 0] = fr[:, -1] = False
    return fr


def frontier_clusters(m: OccupancyMap, fr, trav, min_cluster: int = 6):
    """List of (goal_cell, size) per frontier cluster; goal = traversable cell near its centre."""
    lab, n = ndimage.label(fr, structure=np.ones((3, 3), int))
    if n == 0:
        return []
    cells = np.argwhere(fr)
    labs = lab[fr]
    order = np.argsort(labs, kind="stable")
    cells, labs = cells[order], labs[order]
    splits = np.flatnonzero(np.diff(labs)) + 1
    out = []
    # traversable cells near frontier cells (frontier cells themselves are often too close to walls)
    near = ndimage.binary_dilation(fr, iterations=int(round(0.5 / m.res)))
    for group in np.split(cells, splits):
        if len(group) < min_cluster:
            continue
        c = group.mean(axis=0)
        x0, y0 = group.min(axis=0) - 6
        x1, y1 = group.max(axis=0) + 7
        x0, y0 = max(x0, 0), max(y0, 0)
        sub = np.argwhere(trav[x0:x1, y0:y1] & near[x0:x1, y0:y1]) + [x0, y0]
        if len(sub) == 0:
            continue
        d_c = np.hypot(*(sub - c).T)
        d_g = np.min(np.hypot(sub[:, None, 0] - group[None, :, 0], sub[:, None, 1] - group[None, :, 1]), axis=1) \
            if len(sub) * len(group) < 400000 else d_c
        ok = d_g * m.res <= 0.55
        if not ok.any():
            continue
        best = sub[ok][np.argmin(d_c[ok])]
        out.append(((int(best[0]), int(best[1])), len(group)))
    return out


# =============================================================================
# Path planning
# =============================================================================
class Planner:
    """Shortest paths on the grid (SciPy Dijkstra) with a soft wall-clearance cost."""

    def __init__(self, m: OccupancyMap, cfg: ExploreConfig):
        self.m, self.cfg = m, cfg
        self.base_trav = self.cost = None

    def update(self):
        """Recompute traversable cells and costs from the current map (call before search)."""
        m, c = self.m, self.cfg
        dist = ndimage.distance_transform_edt(~m.occupied()) * m.res
        self.base_trav = m.free() & (dist >= c.clearance)
        self.cost = 1.0 + 4.0 * np.clip((c.soft_clearance - dist) / (c.soft_clearance - c.clearance), 0.0, 1.0)

    def _disc(self, trav, x, y, radius, value):
        m = self.m
        r = int(math.ceil(radius / m.res))
        cx, cy = m.cell(x, y)
        xs, ys = np.arange(cx - r, cx + r + 1), np.arange(cy - r, cy + r + 1)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        inside = m.inside(X, Y) & (np.hypot(X - cx, Y - cy) * m.res <= radius)
        trav[X[inside], Y[inside]] = value

    def search(self, start_xy, blockers):
        """Dijkstra from start. blockers: [(x, y, radius)] areas to keep out of (peers).

        Returns (dist grid in m, path_to(cell) -> cells or None, traversable grid),
        or (None, None, None) if the start is outside the map."""
        m = self.m
        trav = self.base_trav.copy()
        for bx, by, br in blockers:
            self._disc(trav, bx, by, br, False)
        # let the drone leave its own spot even if it is a bit too close to a wall
        start_ok = trav.copy()
        self._disc(start_ok, *start_xy, 0.45, True)
        trav = (start_ok & ~m.occupied()) | trav
        sx, sy = m.cell(*start_xy)
        if not m.inside(sx, sy):
            return None, None, None
        trav[sx, sy] = True

        ids = -np.ones(trav.shape, int)
        ids[trav] = np.arange(trav.sum())
        src, dst, w = [], [], []
        nx, ny = trav.shape
        for dx, dy in [(1, 0), (0, 1), (1, 1), (1, -1)]:
            a = (slice(max(0, -dx), nx - max(0, dx)), slice(max(0, -dy), ny - max(0, dy)))
            b = (slice(max(0, dx), nx - max(0, -dx)), slice(max(0, dy), ny - max(0, -dy)))
            both = trav[a] & trav[b]
            ia, ib = ids[a][both], ids[b][both]
            wt = m.res * math.hypot(dx, dy) * 0.5 * (self.cost[a][both] + self.cost[b][both])
            src += [ia, ib]
            dst += [ib, ia]
            w += [wt, wt]
        n = int(trav.sum())
        G = csr_matrix((np.concatenate(w), (np.concatenate(src), np.concatenate(dst))), shape=(n, n))
        d, pred = dijkstra(G, indices=ids[sx, sy], return_predecessors=True)
        dist = np.full(trav.shape, np.inf)
        dist[trav] = d
        coords = np.argwhere(trav)                         # id -> cell (same order as ids)

        def path_to(cell):
            i = ids[cell]
            if i < 0 or not np.isfinite(d[i]):
                return None
            out = []
            while i >= 0:
                out.append(coords[i])
                i = pred[i]
            out.reverse()
            return np.array(out)
        return dist, path_to, trav


def path_length(path: np.ndarray) -> float:
    return float(np.hypot(*np.diff(path, axis=0).T).sum()) if len(path) > 1 else 0.0


# =============================================================================
# Following a path
# =============================================================================
def clear_line(p, q, m: OccupancyMap, trav, peers_xy, block: float) -> bool:
    """Straight segment p -> q stays on traversable cells and does not approach a nearby peer."""
    n = max(2, int(np.hypot(*(np.asarray(q) - p)) / (m.res * 0.5)) + 1)
    xs, ys = np.linspace(p[0], q[0], n), np.linspace(p[1], q[1], n)
    if trav is not None:
        ix, iy = m.cell(xs, ys)
        if not m.inside(ix, iy).all() or not trav[ix, iy].all():
            return False
    for ox, oy in peers_xy:
        # only forbid getting closer to a drone that is already near the line
        if np.min(np.hypot(xs - ox, ys - oy)) < block and \
           np.hypot(q[0] - ox, q[1] - oy) < np.hypot(p[0] - ox, p[1] - oy):
            return False
    return True


def carrot(pos, path, lookahead, m: OccupancyMap, trav, peers_xy, block: float):
    """Farthest point up to `lookahead` m along the path reachable in a straight, clear line."""
    if len(path) == 0:
        return None
    p = np.asarray(pos, float)
    i = int(np.argmin(np.hypot(*(path - p).T)))
    rest = path[i:]
    cum = np.r_[0.0, np.cumsum(np.hypot(*np.diff(rest, axis=0).T))] if len(rest) > 1 else np.zeros(1)
    for q in rest[cum <= lookahead][::-1]:
        if clear_line(p, q, m, trav, peers_xy, block):
            return float(q[0]), float(q[1])
    return float(rest[0][0]), float(rest[0][1])


# =============================================================================
# Decentralised decisions (same rules on every drone)
# =============================================================================
def beats(rival_cost: float, rival_id: str, my_cost: float, my_id: str) -> bool:
    """Plain comparison: the cheaper path wins; equal costs -> lower drone id."""
    if abs(rival_cost - my_cost) > 1e-6:
        return rival_cost < my_cost
    return rival_id < my_id


def rival_owns(rival_cost, rival_age, rival_id, my_cost, my_age, me, cfg: ExploreConfig) -> bool:
    """Does the rival own a frontier we both want? (same answer on both drones)

    1. A much shorter path takes it over (by more than outbid_margin), whoever came first.
    2. Otherwise the drone that committed EARLIER keeps it.
    3. Committed at the same moment (within 1 s): shorter path, then lower drone id."""
    if my_cost + cfg.outbid_margin < rival_cost:
        return False
    if rival_cost + cfg.outbid_margin < my_cost:
        return True
    if abs(rival_age - my_age) > 1.0:
        return rival_age > my_age
    return beats(rival_cost, rival_id, my_cost, me)


def _owned(wx, wy, cost, my_age, me, cfg, rival_claims) -> bool:
    return any(math.hypot(wx - gx, wy - gy) < cfg.crowd_dist and rival_owns(rc, ra, rid, cost, my_age, me, cfg)
               for rid, (gx, gy), rc, ra in rival_claims)


def choose_goal(m: OccupancyMap, cfg: ExploreConfig, me: str, dist, clusters, blacklist, rival_claims):
    """Best frontier for this drone: (goal_xy, path_cost, size, waiting).

    rival_claims: [(drone_id, (gx, gy), cost, committed_for)] from peers.
    Frontiers within crowd_dist of a goal a peer OWNS (see rival_owns) are never chosen.
    If every reachable frontier is owned, goal is None and waiting=True: the drone holds and
    waits for work instead of following a peer (and must NOT treat this as "exploration done")."""
    best, best_score, best_cost, best_size, waiting = None, np.inf, np.inf, 0, False
    for cell, size in clusters:
        cost = dist[cell]
        if not np.isfinite(cost):
            continue
        wx, wy = (float(v) for v in m.center(*cell))
        if any(math.hypot(wx - bx, wy - by) < 0.8 for bx, by in blacklist):
            continue
        if _owned(wx, wy, float(cost), 0.0, me, cfg, rival_claims):    # a new pick has held nothing yet
            waiting = True
            continue
        score = cost - cfg.gain * size
        if score < best_score:
            best, best_score, best_cost, best_size = (wx, wy), score, float(cost), size
    return best, best_cost, best_size, (best is None and waiting)


def lost_to_rival(goal, my_cost, my_age, me, cfg: ExploreConfig, rival_claims) -> bool:
    """True if a peer owns (almost) the same frontier as our current goal."""
    return _owned(goal[0], goal[1], my_cost, my_age, me, cfg, rival_claims)


def has_right_of_way(rival_cost: float, rival_id: str, my_cost: float, me: str) -> bool:
    """Traffic rule when two drones meet: the one closer to its goal goes first (no fixed ranks).
    A drone with no goal (cost = inf) gives way to everyone."""
    return beats(rival_cost, rival_id, my_cost, me)