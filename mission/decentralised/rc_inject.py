#!/usr/bin/env python3
"""
Virtual transmitters for SITL: ONE terminal for ALL drones. Sends RC_CHANNELS_OVERRIDE through
MAVROS, so the full real chain is exercised: FCU -> MAVLink -> MAVROS -> /droneN/mavros/rc/in -> watchdog.

  python3 rc_inject.py --num-drones 2              # drone0 and drone1
  python3 rc_inject.py --ids 0 2                   # only drone0 and drone2
  python3 rc_inject.py --num-drones 3 --isolated   # sim.launch.py isolated:=true (one ROS domain per drone)

Not needed for normal sim flights: without it SITL uses its built-in RC values and the drones fly.
Use it for the override tests. Run only ONE rc_inject (it refuses to start if another is already
sending to one of the drones). Start it before the mission scripts and keep it running.

At the rc> prompt, start each command with the drone id, or `all`:
  1 c2 1700     drone1: set channel 2 (pitch) to 1700 us        (any channel 1-10, 800-2200)
  0 mode 4      drone0: flight-mode switch to position 4       (positions 1-6, on --mode-channel)
  all rest      every drone back to rest (sticks 1500, throttle LOW 1000, mode position 3)
  1 off         drone1: stop sending, like switching that transmitter OFF (the FCU keeps the
                last value for RC_OVERRIDE_TIME, then falls back to its normal RC input)
  1 release     drone1: send "release the override" (zeros) until `1 on` or `1 rest`
  1 on          drone1: start sending again
  show          print every drone's current values
  quit

Things to try while a mission is hovering (see docs/sim_testing.md): `1 c2 1700` (stick -> LOITER handover),
`1 c3 1900` (throttle: nothing), `1 mode 5` (mode change: mission stops, mode kept),
`1 off` (RC lost -> LAND once the data really stops).
"""
import argparse
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from mavros_msgs.msg import OverrideRCIn

MODE_PWM = [1165, 1295, 1425, 1555, 1685, 1815]     # centre of each of the 6 ArduPilot flight-mode bands
NOCHANGE = 65535                                     # RC_CHANNELS_OVERRIDE: 65535 = leave this channel alone, 0 = release
HELP = "  ?  <id|all> c<N> <pwm> | <id|all> mode <1-6> | <id|all> rest|off|release|on | show | quit"


def rest_values(mode_channel: int, mode_pos: int) -> list:
    v = [1500] * 10
    v[2] = 1000                                      # ch3: throttle LOW, like a real transmitter on the ground (the FCU refuses to arm with 1500)
    v[4] = 1000                                      # ch5: arm/disarm switch low (overwritten if it is the mode channel)
    v[mode_channel - 1] = MODE_PWM[mode_pos - 1]
    return v


def parse_args():
    p = argparse.ArgumentParser(description="Virtual transmitters for SITL (all drones, one terminal)")
    p.add_argument("--num-drones", type=int, default=2, help="Drive drone0 .. drone<N-1> (default 2)")
    p.add_argument("--ids", type=int, nargs="+", default=None, help="Drive only these drone ids (overrides --num-drones)")
    p.add_argument("--mode-channel", type=int, default=5, help="FLTMODE_CH of the FCU (SITL: 5; check with "
                   "`ros2 param get /drone0/mavros/param FLTMODE_CH`)")
    p.add_argument("--mode-pos", type=int, default=3, help="Initial flight-mode switch position 1-6")
    p.add_argument("--isolated", action="store_true", help="sim.launch.py isolated:=true: drone i is in ROS_DOMAIN_ID 10+i")
    p.add_argument("--hz", type=float, default=10.0, help="Send rate per drone (RC_OVERRIDE_TIME is 3 s by default)")
    return p.parse_args()


def main():
    args = parse_args()
    ids = args.ids if args.ids is not None else list(range(args.num_drones))
    if not ids or not (1 <= args.mode_channel <= 10 and 1 <= args.mode_pos <= 6):
        raise SystemExit("need at least one drone, --mode-channel 1-10 and --mode-pos 1-6")
    # One ROS context per drone domain in isolated mode (a drone's topics exist only in its own domain);
    # otherwise one node for all drones.
    nodes = {}
    if args.isolated:
        from rclpy.context import Context
        for i in ids:
            ctx = Context()
            rclpy.init(context=ctx, domain_id=10 + i)
            nodes[i] = Node(f"rc_inject_drone{i}", context=ctx)
    else:
        rclpy.init()
        node = Node("rc_inject")
        nodes = {i: node for i in ids}
    topics = {i: f"/drone{i}/mavros/rc/override" for i in ids}

    def shutdown_all():
        for n in set(nodes.values()):
            n.destroy_node()
        for n in set(nodes.values()):
            if n.context.ok():
                rclpy.shutdown(context=n.context)

    # Refuse if another rc_inject (or anything else) already sends to one of these drones:
    # two senders fight each other and the pre-arm check sees an unstable channel.
    time.sleep(1.0)                                  # give ROS discovery a moment
    busy = [topics[i] for i in ids if nodes[i].count_publishers(topics[i]) > 0]
    if busy:
        shutdown_all()
        raise SystemExit(f"Something already publishes to {', '.join(busy)}. Close the other rc_inject "
                         f"(or run `pkill -f rc_inject`) and start this one again.")

    pubs = {i: nodes[i].create_publisher(OverrideRCIn, topics[i], QoSProfile(depth=10)) for i in ids}
    lock = threading.Lock()
    chan = {i: rest_values(args.mode_channel, args.mode_pos) for i in ids}
    mode = {i: "send" for i in ids}                  # send | off | release
    stop = threading.Event()

    def sender():
        while not stop.is_set():
            with lock:
                todo = [(i, mode[i], list(chan[i])) for i in ids]
            for i, m, values in todo:
                if m != "off":
                    msg = OverrideRCIn()
                    msg.channels = ([0] * 18) if m == "release" else values + [NOCHANGE] * 8
                    pubs[i].publish(msg)
            time.sleep(1.0 / args.hz)

    threading.Thread(target=sender, daemon=True).start()

    def show(which=None):
        with lock:
            for i in (which or ids):
                print(f"  drone{i} [{mode[i]}] " + " ".join(f"ch{c + 1}={v}" for c, v in enumerate(chan[i])))

    print(__doc__.split("At the rc> prompt")[1].split("Things to try")[0])
    show()
    try:
        while True:
            try:
                parts = input("rc> ").lower().split()
            except EOFError:
                break
            if not parts:
                continue
            if parts[0] in ("quit", "q", "exit"):
                break
            if parts[0] == "show":
                show()
                continue
            if len(parts) < 2:
                print(HELP)
                continue
            target, cmd, rest = parts[0], parts[1], parts[2:]
            if target == "all":
                which = list(ids)
            elif target.isdigit() and int(target) in ids:
                which = [int(target)]
            else:
                print(f"  ?  unknown drone '{target}' (driving: {ids})")
                continue
            with lock:
                if cmd == "rest" and not rest:
                    for i in which:
                        chan[i][:] = rest_values(args.mode_channel, args.mode_pos)
                        mode[i] = "send"
                elif cmd in ("off", "release", "on") and not rest:
                    for i in which:
                        mode[i] = "send" if cmd == "on" else cmd
                elif cmd == "mode" and len(rest) == 1 and rest[0].isdigit() and 1 <= int(rest[0]) <= 6:
                    for i in which:
                        chan[i][args.mode_channel - 1] = MODE_PWM[int(rest[0]) - 1]
                elif cmd.startswith("c") and cmd[1:].isdigit() and 1 <= int(cmd[1:]) <= 10 \
                        and len(rest) == 1 and rest[0].isdigit() and 800 <= int(rest[0]) <= 2200:
                    for i in which:
                        chan[i][int(cmd[1:]) - 1] = int(rest[0])
                else:
                    print(HELP)
                    continue
            show(which)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        time.sleep(0.2)
        shutdown_all()


if __name__ == "__main__":
    main()