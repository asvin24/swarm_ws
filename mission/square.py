#!/usr/bin/env python3
"""
Simple mission: take off, fly a 10 m x 10 m square, land.
Manual override (RC sticks or an external mode change) aborts the mission and
leaves the drone with the pilot; Ctrl+C or any error lands it. Run: python3 square.py
"""
import time
import traceback

import rclpy
from swarm.drone_api import Swarm, Drone, ManualOverride

ALT = 1.2      # flight altitude (m)
SIDE = 10.0    # square side length (m)

# (x = East, y = North, height) in metres from the takeoff point
WAYPOINTS = [
    (SIDE, 0.0, ALT),
    (SIDE, SIDE, ALT),
    (0.0, SIDE, ALT),
    (0.0, 0.0, ALT),
]


def land_safely(drone: Drone):
    """Land if airborne and the pilot hasn't taken over. Safe to call in any state."""
    if drone.is_overridden():
        drone.override_handled.wait(timeout=5.0)
        print(f"Pilot has control (mode={drone.state.mode}). Not sending commands.")
        return
    if not drone.state.armed:
        return
    print("Landing...")
    try:
        if drone.land(wait=True):
            print("Landed and disarmed.")
            return
        if drone.state.armed and drone.state.mode != "LAND":
            drone.set_mode("LAND")  # fallback if the land command was rejected
        print("Landing not confirmed. PILOT: be ready to take over.")
    except ManualOverride as e:
        print(f"Pilot took over during landing: {e}")
    except KeyboardInterrupt:
        print("Stopped waiting; the FCU stays in LAND mode.")


def main():
    swarm = Swarm(names=["drone0"], mapping=False)
    drone = swarm["drone0"]

    try:
        drone.connect()

        # Wait for the first pose so altitude checks are meaningful
        while rclpy.ok() and drone.pose_msg.header.stamp.sec == 0:
            time.sleep(0.2)

        if not drone.takeoff(alt=ALT):
            print("Takeoff failed. Aborting.")
            return

        hx, hy, hz = drone.home               # the takeoff point, in the drone's local frame
        for i, (x, y, z) in enumerate(WAYPOINTS, start=1):
            print(f"Leg {i}/{len(WAYPOINTS)}: moving to ({x}, {y}, {z})")
            if not drone.move_to(hx + x, hy + y, hz + z, tol=0.5, timeout=40.0):
                print(f"Could not reach waypoint {i}. Aborting.")
                break
            drone.wait(1.0)

    except ManualOverride as e:
        print(f"\nMANUAL OVERRIDE: {e}")
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    except Exception:
        traceback.print_exc()

    finally:
        land_safely(drone)
        swarm.close()


if __name__ == "__main__":
    main()