#!/usr/bin/env python3
"""
Live view of the swarm link. No drone, no MAVROS, no flight: it only LISTENS to /swarm/*.

  python3 peer_monitor.py --num-drones 2
  python3 peer_monitor.py --ids drone0 drone2

Use it to check, before flying anything:
  * every drone is publishing (age stays below ~0.2 s, state ~10 Hz, scan ~5 Hz)
  * positions are in the SAME world frame (two drones spawned 1 m apart along y differ by 1 m in y)
  * packet loss ("lost" counts gaps in the sender's sequence numbers) and staleness on a real link
  * overrides / aborts announced by peers appear in the event list

Run it on any machine on the same network, e.g. a laptop next to the drones.
"""
import argparse
import collections
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from swarm_msgs.msg import Claim, Event, PeerState, ScanFrame
from swarm.drone_api_new import EventType, PeerTable, Status

STALE_AFTER = 1.5      # s without a state message before a peer is shown as STALE


class RateMeter:
    """Messages per second over the last `window` seconds."""

    def __init__(self, window: float = 2.0):
        self.window = window
        self._t = collections.deque()

    def tick(self, now: float):
        self._t.append(now)

    def rate(self, now: float) -> float:
        while self._t and now - self._t[0] > self.window:
            self._t.popleft()
        return len(self._t) / self.window


def parse_args():
    p = argparse.ArgumentParser(description="Live swarm link monitor")
    p.add_argument("--num-drones", type=int, default=2, help="Watch drone0..drone<N-1>")
    p.add_argument("--ids", nargs="+", default=None, help="Watch these ids instead, e.g. drone0 drone2")
    return p.parse_args()


def render(ids, table, meters, claims, events, now):
    lines = [f"peer_monitor  watching: {' '.join(ids)}   (Ctrl+C quits)", "",
             f"{'id':8s} {'age':>6s} {'x':>8s} {'y':>8s} {'height':>7s} {'mode':9s} {'status':10s} "
             f"{'armed':5s} {'state':>6s} {'scan':>6s} {'lost':>5s}  claim"]
    for pid in ids:
        p = table.get(pid)
        sm, cm = meters[(pid, "state")], meters[(pid, "scan")]
        if p is None:
            lines.append(f"{pid:8s} {'never heard':>6s}")
            continue
        age = p.age(now)
        try:
            status = Status(p.status).name
        except ValueError:
            status = str(p.status)
        c = claims.get(pid)
        claim = "-" if c is None else ("no goal" if not c[0] else f"({c[1]:.1f}, {c[2]:.1f})")
        flag = "  STALE" if age > STALE_AFTER else ""
        lines.append(f"{pid:8s} {age:5.2f}s {p.x:8.2f} {p.y:8.2f} {p.height:7.2f} {p.mode:9s} {status:10s} "
                     f"{str(p.armed):5s} {sm.rate(now):5.1f}/s {cm.rate(now):5.1f}/s {p.lost:5d}  {claim}{flag}")
    lines += ["", "events:"] + ([f"  {e}" for e in events] or ["  (none)"])
    sys.stdout.write("\033[H\033[J" + "\n".join(lines) + "\n")
    sys.stdout.flush()


def main():
    args = parse_args()
    ids = args.ids or [f"drone{i}" for i in range(args.num_drones)]

    rclpy.init()
    node = Node("peer_monitor")
    table = PeerTable()
    meters = collections.defaultdict(RateMeter)
    claims = {}                                   # id -> (has_goal, x, y)
    events = collections.deque(maxlen=8)

    best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
    latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

    def on_state(msg):
        now = time.monotonic()
        table.update(msg, now)
        meters[(msg.drone_id, "state")].tick(now)

    def on_scan(msg):
        meters[(msg.drone_id, "scan")].tick(time.monotonic())

    def on_claim(msg):
        claims[msg.drone_id] = (msg.has_goal, msg.goal_x, msg.goal_y)

    def on_event(msg):
        try:
            kind = EventType(msg.type).name
        except ValueError:
            kind = str(msg.type)
        events.append(f"{time.strftime('%H:%M:%S')}  {msg.drone_id}: {kind} {msg.detail}")

    for pid in ids:
        node.create_subscription(PeerState, f"/swarm/{pid}/state", on_state, best_effort)
        node.create_subscription(ScanFrame, f"/swarm/{pid}/scan", on_scan, best_effort)
        node.create_subscription(Claim, f"/swarm/{pid}/claim", on_claim, best_effort)
        node.create_subscription(Event, f"/swarm/{pid}/event", on_event, latched)

    last = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now - last >= 0.5:
                last = now
                render(ids, table, meters, claims, events, now)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()