#!/usr/bin/env python3
"""
BOILERPLATE: copy this file to start a new mission.

It shows, step by step inside mission(), how to pull the basic data you need from the drone API
and keep it in easy-to-remember variables. Read it top to bottom; you do not need to read
drone_api_new.py itself (the full list is in docs/api.md).

What it does: take off, look around, fly 1 m forward and back, land.

  python3 boilerplate.py --num-drones 1
  python3 boilerplate.py --id 0 --num-drones 2        (and --id 1 in a second terminal)
  python3 boilerplate.py -h                           (every argument)

Same file in Gazebo and on the real drones (real: export SWARM_REAL_HW=1 first).
"""
import math

from swarm.drone_api_new import MissionAbort, mission_parser, run_mission

# --- arguments: the generic ones (--id, --num-drones, --no-rc) are built in; add this mission's own
parser = mission_parser("Boilerplate mission")
parser.add_argument("--alt", type=float, default=1.0, help="flight height above the takeoff point (m)")
args = parser.parse_args()

ALT = args.alt


def mission(drone):                       # <- the part you edit

    # ============================================================================================
    # 1. GET READY AND TAKE OFF
    # ============================================================================================
    drone.wait_for_peers()                # wait until every drone in --num-drones is connected
    drone.takeoff(ALT)                    # GUIDED + arm + climb to ALT metres above the takeoff point

    # ============================================================================================
    # 2. WHERE AM I?
    # All positions are in the WORLD frame, shared by every drone (metres, x = East, y = North).
    # Heights are metres above this drone's takeoff point.
    # ============================================================================================
    x, y, height = drone.get_pos()                  # world position + height
    roll, pitch, yaw = drone.get_rpy()              # radians (drone.get_rpy(deg=True) for degrees)
    yaw_deg = math.degrees(yaw)
    print(f"I am at x={x:.2f} y={y:.2f}, {height:.2f} m up, facing {yaw_deg:.0f} deg")

    start_x, start_y = x, y                         # keep the start point to come back to later

    # ============================================================================================
    # 3. WHAT IS THE FLIGHT CONTROLLER DOING?
    # ============================================================================================
    mode = drone.state.mode                         # "GUIDED", "LOITER", "LAND", ...
    armed = drone.state.armed                       # True / False
    print(f"mode {mode}, armed {armed}")

    # ============================================================================================
    # 4. WHAT DOES THE LIDAR SEE?
    # Angles are degrees from the nose: 0 = front, 90 = left, -90 = right, 180 = behind.
    # ============================================================================================
    front = drone.min_dist(-30, 30)                 # nearest thing within 30 deg of the nose (m)
    left = drone.min_dist(60, 120)
    right = drone.min_dist(-120, -60)
    nearest = drone.min_dist()                      # nearest thing in any direction
    print(f"obstacles: front {front:.2f} m, left {left:.2f} m, right {right:.2f} m, nearest {nearest:.2f} m")

    scan = drone.get_scan()                         # the latest raw scan (sensor_msgs/LaserScan) or None
    if scan is not None:
        ranges = scan.ranges                        # one distance per beam (m)
        print(f"latest scan: {len(ranges)} beams")

    # Scans shared by the whole swarm: every scan since the last call, own AND peers', each with
    # the world position it was taken from. Useful for mapping (see explore_agent.py).
    scans = drone.drain_scans()
    for s in scans:
        who = s.drone_id                            # "drone0", "drone1", ...
        where = (s.x, s.y)                          # world position the scan was taken from
        beams = s.ranges                            # distances (m), angles from s.angle_min, s.angle_increment
    print(f"{len(scans)} scans received from the swarm so far")

    # ============================================================================================
    # 5. WHERE ARE THE OTHER DRONES?
    # ============================================================================================
    peers = drone.peers.fresh(max_age=1.5)          # drones heard from in the last 1.5 s
    for p in peers:
        name = p.drone_id                           # "drone1", ...
        px, py, p_height = p.x, p.y, p.height       # world position + height above ITS takeoff point
        distance = math.hypot(px - x, py - y)
        print(f"{name} is {distance:.2f} m away, mode {p.mode}, armed {p.armed}")

    # ============================================================================================
    # 6. MOVE: the simple, blocking way
    # move_to() flies to a WORLD position and returns True when there (False on timeout, or when
    # safe_dist is set and something gets closer than that ahead).
    # ============================================================================================
    target_x = start_x + 1.0                        # 1 m further along +x (East)
    arrived = drone.move_to(target_x, start_y, ALT, safe_dist=0.8)
    if not arrived:
        raise MissionAbort("could not reach the first point")   # stops the mission AND lands

    drone.wait(2.0)                                 # pause; use drone.wait(), NEVER time.sleep()

    # ============================================================================================
    # 7. MOVE: the non-blocking way, when you want to check things while flying
    # goto() sends ONE target and returns at once, so you call it in a loop (about 10 times a
    # second) and decide what to do each time round.
    # ============================================================================================
    steps = 0
    while True:
        steps += 1
        if steps > 300:                             # 300 x 0.1 s = 30 s
            raise MissionAbort("took too long to get back")
        x, y, height = drone.get_pos()              # read the position again: it has changed
        distance_left = math.hypot(start_x - x, start_y - y)
        if distance_left < 0.3:
            break                                   # back at the start
        if drone.min_dist(-45, 45) < 0.8:
            drone.goto(x, y, ALT)                   # something ahead: hold where we are
        else:
            drone.goto(start_x, start_y, ALT)       # keep heading for the start point
        drone.wait(0.1)

    # ============================================================================================
    # 8. FINISH
    # Just return: the drone lands by itself. A pilot moving the sticks or the mode switch at
    # any point stops this function immediately and gives the pilot control.
    # ============================================================================================
    print("done, landing")


if __name__ == "__main__":
    run_mission(mission, args)            # connect, placement, safety, landing: all handled