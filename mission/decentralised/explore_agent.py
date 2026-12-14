#!/usr/bin/env python3
"""
Decentralised frontier exploration. ONE process per drone, no leader.

  ros2 launch swarm sim.launch.py world:=maze num_drones:=3 y_spacing:=1.0
  python3 explore_agent.py --id 0 --num-drones 3        # one terminal per drone
  python3 explore_agent.py --id 1 --num-drones 3
  python3 explore_agent.py --id 2 --num-drones 3
  python3 swarm_dashboard.py --num-drones 3             # live map on the laptop

Each drone, 10 times a second (Explorer.step):
  1. map    feed every new scan (its own and its peers') into its copy of the shared map
  2. choose every 1.5 s: pick the cheapest frontier no peer owns, plan a path, announce it
  3. yield  near a peer that is closer to its goal: hold while the next step would approach it
  4. fly    towards a point a little way along the path
It lands when no reachable frontier is left (map saved as explore_map_drone<ID>.pgm/.yaml).
Same file in Gazebo and on the real drones (real: export SWARM_REAL_HW=1 first).
How it works and every tuning value: explore.md (this folder).
"""
import math
import sys
import time

import numpy as np

from swarm.drone_api_new import MissionAbort, Status, mission_parser, run_mission
from explore_lib import (ExploreConfig, OccupancyMap, Planner, carrot, choose_goal, frontier_cells,
                         frontier_clusters, has_right_of_way, lost_to_rival)

# --- arguments: the generic ones (--id, --num-drones, --no-rc) are built in; add this mission's own
parser = mission_parser("Decentralised frontier exploration (one drone per process)")
parser.add_argument("--alt", type=float, default=0.8, help="flight height of drone0 above takeoff (m)")
parser.add_argument("--alt-step", type=float, default=0.2, help="extra height per drone id (m)")
parser.add_argument("--range", type=float, default=5.0, help="LiDAR range used for mapping (m)")
parser.add_argument("--res", type=float, default=0.1, help="map resolution (m); same on every drone")
parser.add_argument("--bounds", type=float, nargs=4, default=[-6.0, 16.0, -6.0, 18.0],
                    metavar=("XMIN", "XMAX", "YMIN", "YMAX"), help="map area, world frame (m); same everywhere")
parser.add_argument("--lookahead", type=float, default=0.9, help="carrot distance along the path (m)")
parser.add_argument("--time-limit", type=float, default=900.0, help="land after this many seconds of exploring")
parser.add_argument("--wall-top", type=float, default=1.48, help="wall height, for the altitude check (m)")
parser.add_argument("--save", default="explore_map", help="saved map file stem; _drone<ID> is appended")
args = parser.parse_args()

HEIGHT = args.alt + args.id * args.alt_step          # staggered, so the LiDAR planes differ
TIME_LIMIT = args.time_limit
SAVE_AS = f"{args.save}_drone{args.id}"
CFG = ExploreConfig(res=args.res, bounds=tuple(args.bounds), max_range=args.range, lookahead=args.lookahead)
if args.alt + (args.num_drones - 1) * args.alt_step + 0.08 >= args.wall_top - 0.05:
    sys.exit("The highest drone's LiDAR plane would reach the wall tops: lower --alt / --alt-step.")

LOOP_HZ = 10.0           # step() rate
REPLAN_PERIOD = 1.5      # s between frontier / path updates
DONE_TIME = 6.0          # s without any reachable frontier before this drone is finished
CLAIM_MAX_AGE = 4.0      # s, ignore peers' claims older than this


class Explorer:
    """Everything one drone needs to explore: its map, its goal, its path."""

    def __init__(self, drone, cfg: ExploreConfig, height: float):
        self.d, self.cfg, self.height = drone, cfg, height
        self.me = drone.name
        self.map = OccupancyMap(*cfg.bounds, cfg.res)
        self.planner = Planner(self.map, cfg)
        self.yaw = drone.get_rpy()[2]                 # keep the takeoff heading (the LiDAR sees 360 deg)
        self.goal, self.goal_cost, self.goal_size, self.goal_since = None, math.inf, 0, 0.0
        self.path, self.trav = np.zeros((0, 2)), None
        self.frontiers = np.zeros((self.map.nx, self.map.ny), bool)
        self.blacklist, self.waiting, self.holding = [], False, False
        self.t0 = time.monotonic()
        self.last_replan, self.no_frontier_since = -1e9, None
        self.done = False

    def now(self) -> float:
        return time.monotonic() - self.t0

    # ------------------------------------------------------------------ one control cycle
    def step(self):
        x, y, _ = self.d.get_pos()
        live, silent = self.peers()
        self.update_map(x, y)
        rivals = self.rival_claims()
        if self.now() - self.last_replan >= REPLAN_PERIOD:
            self.last_replan = self.now()
            self.replan(x, y, live, silent, rivals)
        priority = self.peers_with_right_of_way(x, y, live)
        self.fly(x, y, live, priority)

    # ------------------------------------------------------------------ 0. who is around
    def peers(self):
        """(live, silent): flying peers we hear from, and peers that went quiet while armed."""
        timeout = self.d.link.peer_timeout
        known = [p for p in self.d.peers.all() if p.pose_valid]
        live = [p for p in known if p.age() <= timeout and p.armed]
        silent = [p for p in known if p.age() > timeout and p.armed and p.status != Status.DONE]
        return live, silent

    # ------------------------------------------------------------------ 1. map
    def update_map(self, x, y):
        """Every scan received since last time, own and peers'; other drones are not walls."""
        everyone = {self.me: (x, y), **{p.drone_id: (p.x, p.y) for p in self.d.peers.all() if p.pose_valid}}
        for s in self.d.drain_scans():
            others = [xy for name, xy in everyone.items() if name != s.drone_id]
            self.map.integrate(s.x, s.y, s.yaw, s, self.cfg.max_range, others, self.cfg.ignore_radius)

    def rival_claims(self):
        """Peers' goals as [(id, (gx, gy), cost, committed_for)], committed_for brought up to date."""
        now = time.monotonic()
        return [(c.drone_id, c.goal, c.cost, c.committed_for + (now - c.rx))
                for c in self.d.peer_claims(CLAIM_MAX_AGE) if c.has_goal]

    # ------------------------------------------------------------------ 2. choose
    def replan(self, x, y, live, silent, rivals):
        m, cfg, now = self.map, self.cfg, self.now()
        self.planner.update()
        self.frontiers = frontier_cells(m)
        clusters = frontier_clusters(m, self.frontiers, self.planner.base_trav, cfg.min_cluster)
        blockers = [(p.x, p.y, cfg.drone_block) for p in live] + [(p.x, p.y, cfg.stale_block) for p in silent]
        dist, path_to, self.trav = self.planner.search((x, y), blockers)
        if dist is None:
            raise MissionAbort(f"drone at ({x:.1f}, {y:.1f}) is outside the map --bounds")

        if not self.keep_goal(dist, rivals, now):
            new, self.goal_cost, self.goal_size, self.waiting = choose_goal(
                m, cfg, self.me, dist, clusters, self.blacklist, rivals)
            if new != self.goal:
                self.goal_since = now
            self.goal = new

        self.path = np.zeros((0, 2))
        if self.goal is not None:
            cells = path_to(tuple(m.cell(*self.goal)))
            if cells is not None:
                cx, cy = m.center(cells[:, 0], cells[:, 1])
                self.path = np.c_[cx, cy]
        self.d.publish_claim(self.goal, self.goal_cost if self.goal else 0.0, self.goal_size, self.path[::5],
                             committed_for=now - self.goal_since if self.goal else 0.0)

        if self.goal is None and not self.waiting:      # nothing left at all (not just: all taken)
            self.no_frontier_since = self.no_frontier_since if self.no_frontier_since is not None else now
            self.done = now - self.no_frontier_since > DONE_TIME
        else:
            self.no_frontier_since = None

    def keep_goal(self, dist, rivals, now) -> bool:
        """Keep the current goal while it still borders unknown space, is reachable, has not timed
        out, and no peer owns it."""
        if self.goal is None:
            return False
        m, cfg = self.map, self.cfg
        gx, gy = m.cell(*self.goal)
        r = int(round(0.7 / m.res))
        if not self.frontiers[max(gx - r, 0):gx + r + 1, max(gy - r, 0):gy + r + 1].any():
            return False                                # explored already
        if now - self.goal_since > cfg.goal_timeout:
            self.say(f"goal ({self.goal[0]:.1f}, {self.goal[1]:.1f}) timed out, skipping it")
            self.blacklist.append(self.goal)
            return False
        if not np.isfinite(dist[gx, gy]):
            return False                                # unreachable now
        self.goal_cost = float(dist[gx, gy])
        if lost_to_rival(self.goal, self.goal_cost, now - self.goal_since, self.me, cfg, rivals):
            self.say(f"({self.goal[0]:.1f}, {self.goal[1]:.1f}) belongs to a peer, choosing another")
            return False
        return True

    # ------------------------------------------------------------------ 3. yield
    def peers_with_right_of_way(self, x, y, live):
        """Nearby peers we must not approach. Too close to any flying peer -> abort (this drone lands)."""
        claims = {c.drone_id: c for c in self.d.peer_claims(CLAIM_MAX_AGE)}
        my_cost = self.goal_cost if self.goal else math.inf
        out = []
        for p in live:
            sep = math.hypot(p.x - x, p.y - y)
            if sep < self.cfg.abort_sep:
                raise MissionAbort(f"{p.drone_id} only {sep:.2f} m away")
            c = claims.get(p.drone_id)
            their_cost = c.cost if c is not None and c.has_goal else math.inf
            if sep < self.cfg.yield_dist and has_right_of_way(their_cost, p.drone_id, my_cost, self.me):
                out.append((p.x, p.y))
        return out

    # ------------------------------------------------------------------ 4. fly
    def fly(self, x, y, live, priority):
        cfg = self.cfg
        target = carrot((x, y), self.path, cfg.lookahead, self.map, self.trav,
                        [(p.x, p.y) for p in live], cfg.drone_block)
        if self.goal is not None and math.hypot(x - self.goal[0], y - self.goal[1]) < cfg.goal_tol:
            target = None                                       # arrived: hover until the next replan
        self.holding = target is not None and any(
            math.hypot(target[0] - hx, target[1] - hy) < math.hypot(x - hx, y - hy) for hx, hy in priority)
        tx, ty = target if (target is not None and not self.holding) else (x, y)
        self.d.goto(tx, ty, self.height, self.yaw)

    # ------------------------------------------------------------------ output
    def say(self, text):
        print(f"\n[{self.me}] {text}")

    def status_line(self) -> str:
        if self.holding:
            what = "giving way"
        elif self.goal is not None:
            what = f"-> ({self.goal[0]:.1f}, {self.goal[1]:.1f})"
        else:
            what = "waiting (all frontiers taken)" if self.waiting else "idle"
        return (f"[{self.me}] t={self.now():5.0f}s  mapped {self.map.known_area():6.1f} m^2  "
                f"frontier cells {int(self.frontiers.sum()):4d}  {what}")


def mission(drone):                       # <- the part you edit
    drone.wait_for_peers()
    drone.takeoff(HEIGHT)
    ex = Explorer(drone, CFG, HEIGHT)
    print(f"[{drone.name}] exploring at {HEIGHT:.2f} m. Ctrl+C lands.")
    try:
        last_print = 0.0
        while not ex.done:
            tick = time.monotonic()
            if ex.now() > TIME_LIMIT:
                raise MissionAbort(f"time limit ({TIME_LIMIT:.0f} s) reached")
            ex.step()
            if tick - last_print >= 0.5:
                last_print = tick
                print("\r" + ex.status_line() + "      ", end="", flush=True)
            drone.wait(max(0.0, 1.0 / LOOP_HZ - (time.monotonic() - tick)))
        ex.say("no reachable frontier left: exploration complete")
    finally:                              # save the map even if the flight is cut short
        if ex.map.free().any():
            ex.map.save(SAVE_AS)
            ex.say(f"map saved: {SAVE_AS}.pgm / {SAVE_AS}.yaml ({ex.map.known_area():.1f} m^2)")
    # returning lands the drone


if __name__ == "__main__":
    run_mission(mission, args)            # connect, placement, safety, landing: all handled