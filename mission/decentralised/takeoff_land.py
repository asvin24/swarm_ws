#!/usr/bin/env python3
"""
Take off, hover, land. One process per drone: every copy waits for the others, then all take off.

  python3 takeoff_land.py --num-drones 1                       # one drone
  python3 takeoff_land.py --id 1 --num-drones 3 --alt 2        # drone1 of 3 (one terminal per drone)
  python3 takeoff_land.py -h                                   # every argument

Same file in Gazebo and on the real drones (real: export SWARM_REAL_HW=1 first).
"""
from swarm.drone_api_new import mission_parser, run_mission

# --- arguments: the generic ones (--id, --num-drones, --no-rc) are built in; add this mission's own
parser = mission_parser("Take off, hover, land")
parser.add_argument("--alt", type=float, default=1.0, help="hover height above the takeoff point (m)")
parser.add_argument("--hover", type=float, default=10.0, help="hover time (s)")
args = parser.parse_args()

ALT = args.alt
HOVER = args.hover
if ALT <= 0.0 or HOVER < 0.0:
    parser.error("need --alt > 0 and --hover >= 0")


def mission(drone):                       # <- the part you edit
    drone.wait_for_peers()                # wait until every drone is connected
    drone.takeoff(ALT)                    # metres above the takeoff point
    drone.wait(HOVER)                     # like time.sleep(), but a pilot override still stops it
    # returning lands the drone


if __name__ == "__main__":
    run_mission(mission, args)            # connect, placement, safety, landing: all handled