#!/usr/bin/env python3
"""
Every drone flies its own VERTICAL rectangle, side by side and in step. One process per drone.

        height                                        seen from above (2 drones)
          h  2 -------------> 3
             ^                |                        drone1  ===============  (its lane)
             |                v                           |  OFFSET metres apart
       base  1 <------------- 4                        drone0  ===============  (its lane)
             |
       (0,0,0) takeoff       (x,0)                        ---> HEADING (the x direction)

  python3 rectangle.py --id 0 --num-drones 2 --x 10 --height 6          # on drone0
  python3 rectangle.py --id 1 --num-drones 2 --x 10 --height 6          # on drone1, SAME numbers
  python3 rectangle.py --num-drones 1 --x 10 --height 6                 # one drone alone (do this first)

PLACE THE DRONES with a tape measure: OFFSET metres apart, in a line SQUARE to the heading. With the
default heading (90 = East) that means one drone north of the other. Each drone's (0,0,0) is its own
takeoff point, so the lanes are as far apart as you placed the drones.

In Gazebo, ISOLATED (each drone in its own ROS domain, linked only by the zenoh bridges):
  ros2 launch swarm sim.launch.py num_drones:=2 y_spacing:=8.0 isolated:=true
  ROS_DOMAIN_ID=10 python3 rectangle.py --id 0 --num-drones 2 --x 10 --height 6
  ROS_DOMAIN_ID=11 python3 rectangle.py --id 1 --num-drones 2 --x 10 --height 6

The lowest edge is flown at --base metres, not 0: height 0 is the ground.

How the drones coordinate (no leader, no shared clock): each one broadcasts how far along the path it
is, on its /swarm/<id>/claim topic. A drone that gets more than MAX_LEAD ahead of a peer waits for it.

It lands by itself if: drones get closer than --min-sep, a peer goes silent, a peer aborts or is taken
over by its pilot, or the drone cannot follow the path. Each drone lands straight down in its own lane.
"""
import math
import time
import zlib

from swarm.drone_api_new import MissionAbort, Status, mission_parser, run_mission

# --- arguments: the generic ones (--id, --num-drones, --no-rc) are built in; add this mission's own
parser = mission_parser("Vertical rectangles, side by side")
parser.add_argument("--x", type=float, default=10.0, help="length of the rectangle (m)")
parser.add_argument("--height", type=float, default=6.0, help="height of the top edge above takeoff (m)")
parser.add_argument("--base", type=float, default=2.0, help="height of the bottom edge above takeoff (m)")
parser.add_argument("--offset", type=float, default=8.0, help="distance between the drones' lanes, as placed (m)")
parser.add_argument("--heading", type=float, default=90.0, help="compass direction of x (deg: 0 = North, 90 = East)")
parser.add_argument("--speed", type=float, default=1.0, help="speed along the rectangle (m/s)")
parser.add_argument("--laps", type=int, default=1, help="number of laps")
parser.add_argument("--min-sep", type=float, default=4.0, help="land if a peer is horizontally closer than this (m)")
args = parser.parse_args()

X, HEIGHT, BASE = args.x, args.height, args.base
OFFSET, MIN_SEP = args.offset, args.min_sep
SPEED, LAPS = args.speed, args.laps

GPS_TOL = 3.0          # m, how far the measured lane distance may be below --offset (standard GPS error)
MAX_LEAD = 1.0         # m along the path a drone may be ahead of the slowest peer
MAX_LAG = 1.5 + SPEED  # m behind its moving target before the target waits for the drone
LINK_HOLD = 1.5        # s without news from a peer: stop and hold
LINK_LOST = 5.0        # s without news from a peer: land
STALL_TIMEOUT = 30.0   # s without any progress: land

if not (X >= 1.0 and BASE >= 1.5 and HEIGHT >= BASE + 1.0):
    parser.error("need --x >= 1, --base >= 1.5 and --height at least 1 m above --base")
if not (0.1 <= SPEED <= 1.5 and LAPS >= 1):
    parser.error("need --speed between 0.1 and 1.5, and --laps >= 1")
if not (MIN_SEP >= 2.0 and OFFSET >= MIN_SEP + GPS_TOL):
    parser.error(f"need --min-sep >= 2 and --offset >= --min-sep + {GPS_TOL:g} (room for GPS error)")

# unit vectors in the world frame (x = East, y = North): along the rectangle, and across the lanes
ALONG = (math.sin(math.radians(args.heading)), math.cos(math.radians(args.heading)))
ACROSS = (-ALONG[1], ALONG[0])

# the rectangle as (distance along x, height), starting above the takeoff point
CORNERS = [(0.0, BASE), (0.0, HEIGHT), (X, HEIGHT), (X, BASE)]
SIDES = [HEIGHT - BASE, X, HEIGHT - BASE, X]
TOTAL = LAPS * sum(SIDES)

# fingerprint of the settings: drones started with different numbers refuse to take off together
PLAN_ID = zlib.crc32(repr((X, HEIGHT, BASE, OFFSET, MIN_SEP, args.heading % 360, SPEED, LAPS)).encode())


def point_at(progress):
    """Path position after `progress` metres: (distance along x, height, next corner's distance along x)."""
    left = min(progress, TOTAL) % sum(SIDES) if progress < TOTAL else 0.0
    for i, side in enumerate(SIDES):
        (d0, h0), (d1, h1) = CORNERS[i], CORNERS[(i + 1) % 4]
        if left <= side:
            f = left / side
            return d0 + f * (d1 - d0), h0 + f * (h1 - h0), d1
        left -= side
    return (*CORNERS[0], 0.0)


def check_peers(drone):
    """Land if a peer is too close, in trouble or lost. Returns the peers still flying the path, or
    None if one of them has been quiet for a moment (then: hold)."""
    x, y, _ = drone.get_pos()
    flying, quiet = [], False
    for pid in drone.peer_ids:
        p = drone.peers.get(pid)
        if p is None:
            raise MissionAbort(f"never heard from {pid}")
        if p.status in (Status.FAULT, Status.OVERRIDDEN):
            raise MissionAbort(f"{pid} is {Status(p.status).name}")
        if p.status == Status.DONE:
            continue                                      # on the ground, finished
        if p.age() <= LINK_HOLD:
            gap = math.hypot(p.x - x, p.y - y)
            if gap < MIN_SEP:
                raise MissionAbort(f"{pid} is only {gap:.1f} m away (limit {MIN_SEP:g} m)")
        if p.status == Status.LANDING:
            continue                                      # finished the path: do not wait for it
        if p.age() > LINK_LOST:
            raise MissionAbort(f"no news from {pid} for {p.age():.1f} s")
        if p.age() > LINK_HOLD:
            quiet = True
        flying.append(pid)
    return None if quiet else flying


def agree_on_the_ground(drone, home):
    """Before arming: every peer has the same settings, and the lanes are far enough apart."""
    t0 = time.monotonic()
    agreed_at = None
    while agreed_at is None or time.monotonic() - agreed_at < 2.0:    # keep telling late peers for 2 s more
        drone.publish_claim(home, cost=0.0, size=PLAN_ID)
        plans = {c.drone_id: c.size for c in drone.peer_claims(LINK_HOLD)}
        for pid, plan in plans.items():
            if plan != PLAN_ID:
                raise MissionAbort(f"{pid} was started with different settings: use the same numbers on every drone")
        if agreed_at is None and all(pid in plans for pid in drone.peer_ids):
            agreed_at = time.monotonic()
        if agreed_at is None and time.monotonic() - t0 > 60.0:
            raise MissionAbort("some peers never sent their settings")
        drone.wait(0.1)

    for pid in drone.peer_ids:
        p = drone.peers.get(pid)
        dx, dy = p.x - home[0], p.y - home[1]
        lanes = abs(dx * ACROSS[0] + dy * ACROSS[1])
        print(f"[{drone.name}] lane distance to {pid}: {lanes:.1f} m (should be a multiple of {OFFSET:g} m)")
        if lanes < OFFSET - GPS_TOL:
            raise MissionAbort(f"the lanes of {drone.name} and {pid} are only {lanes:.1f} m apart: place the drones "
                               f"{OFFSET:g} m apart, square to heading {args.heading:g} deg")


def mission(drone):                       # <- the part you edit
    drone.wait_for_peers()                # wait until every drone is connected
    home_x, home_y, _ = drone.get_pos()   # this drone's (0, 0): everything below is relative to it
    yaw = drone.get_rpy()[2]              # keep the nose where it points now
    agree_on_the_ground(drone, (home_x, home_y))

    drone.takeoff(BASE)

    def fly_to(progress):
        """Send the target for this point of the path, tell the peers, return our distance to it."""
        d, height, next_d = point_at(progress)
        x, y = home_x + d * ALONG[0], home_y + d * ALONG[1]
        drone.goto(x, y, height, yaw)
        next_corner = (home_x + next_d * ALONG[0], home_y + next_d * ALONG[1])
        drone.publish_claim(next_corner, cost=progress, size=PLAN_ID)
        return math.dist(drone.get_pos(), (x, y, height))

    # 1. hover at the first corner until every peer is up too
    t0 = time.monotonic()
    while True:
        fly_to(0.0)
        flying = check_peers(drone)
        if flying is not None and all(drone.peers.get(pid).status == Status.FLYING for pid in flying):
            break
        if time.monotonic() - t0 > 60.0:
            raise MissionAbort("a peer did not take off")
        drone.wait(0.1)

    # 2. move the target along the rectangle; it only advances when everybody keeps up
    print(f"[{drone.name}] flying {LAPS} lap(s): {X:g} m long, {BASE:g} to {HEIGHT:g} m high, {SPEED:g} m/s")
    progress = 0.0
    last = last_progress = time.monotonic()
    while True:
        lag = fly_to(progress)
        if progress >= TOTAL and lag < 0.5:
            break                                         # back above the takeoff point

        flying = check_peers(drone)
        peer_progress = {c.drone_id: c.cost for c in drone.peer_claims(LINK_HOLD)}
        in_step = (flying is not None
                   and all(progress <= peer_progress.get(pid, -math.inf) + MAX_LEAD for pid in flying))

        now = time.monotonic()
        if in_step and lag < MAX_LAG and progress < TOTAL:
            progress = min(TOTAL, progress + SPEED * min(now - last, 0.2))
            last_progress = now
        elif now - last_progress > STALL_TIMEOUT:
            raise MissionAbort(f"no progress for {STALL_TIMEOUT:.0f} s ({lag:.1f} m from the target)")
        last = now
        drone.wait(0.1)
    print(f"[{drone.name}] rectangle finished, landing")
    # returning lands the drone


if __name__ == "__main__":
    run_mission(mission, args)            # connect, placement, safety, landing: all handled
