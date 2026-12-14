#!/usr/bin/env python3
"""
Swarm dashboard: a window on the LAPTOP that shows every drone. It only LISTENS to /swarm/*,
never sends anything, and the drones do not need it (close it any time).

  python3 swarm_dashboard.py --num-drones 2
  python3 swarm_dashboard.py --ids drone0 drone2

What it shows
  * Table, one row per drone:
      link    - age of the last state message, state / scan rate, lost packets (sequence gaps)
      flight  - status, mode, armed, height, world x / y
      RC      - rc/in rate, ch1 / ch2, pre-arm verdict, watchdog on/off   (from /swarm/<id>/health)
      scan lag- delay between a LiDAR scan being taken and the drone receiving it (each scan is
                mapped at the pose of the moment it was TAKEN, so lag no longer distorts the map)
      PC      - load average of the drone's computer
    Rows turn grey when a drone goes silent (STALE) and red after a manual override.
  * Map, seen from ABOVE (bird's-eye): right = +x (East), up the screen = +y (North). Altitude is NOT
    shown by position, only as the number next to each drone. Heading line, claimed frontier goal (x)
    and planned path. Underneath: the occupancy map, built HERE on the laptop from the scans the
    drones share (same code as on the drones, explore_lib.py), so it costs the drones nothing:
      fused          every drone's scans together = what every drone's own map converges to
      seen by droneN only that drone's scans = where it has looked
    white = free, black = wall, grey = unknown, orange = frontier (fused view).
    Use the same --bounds / --res as explore_agent.py.
  * Event log: READY / OVERRIDE / ABORT / DONE announced by the drones.

Needs tkinter (sudo apt install python3-tk) and a display. In Docker, run the container with
access to your X server (the same way you run RViz).
"""
import argparse
import collections
import math
import signal
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

import numpy as np

from swarm.drone_api_new import decode_ranges
from explore_lib import OccupancyMap, frontier_cells        # next to this script
from swarm_msgs.msg import Claim, Event, Health, PeerState, ScanFrame

STALE_AFTER = 1.5          # s without a state message -> STALE
HEALTH_STALE_AFTER = 3.0   # s without a health message -> RC columns shown as "?"
REFRESH_MS = 250
MAP_REDRAW_S = 1.0         # s between map image updates
STATUS_NAMES = {PeerState.STATUS_INIT: "INIT", PeerState.STATUS_READY: "READY", PeerState.STATUS_TAKEOFF: "TAKEOFF",
                PeerState.STATUS_FLYING: "FLYING", PeerState.STATUS_DONE: "DONE", PeerState.STATUS_LANDING: "LANDING",
                PeerState.STATUS_OVERRIDDEN: "OVERRIDDEN", PeerState.STATUS_FAULT: "FAULT"}
EVENT_NAMES = {Event.TYPE_READY: "READY", Event.TYPE_OVERRIDE: "OVERRIDE", Event.TYPE_ABORT: "ABORT",
               Event.TYPE_DONE: "DONE"}
COLUMNS = [("id", 70), ("age", 55), ("state/s", 60), ("scan/s", 55), ("lost", 45), ("status", 90),
           ("mode", 80), ("armed", 50), ("height", 60), ("x", 60), ("y", 60), ("rc/s", 50),
           ("ch1", 50), ("ch2", 50), ("pre-arm", 200), ("watchdog", 75), ("scan lag", 70), ("load", 50)]
DRONE_COLOURS = ["#1D9E75", "#534AB7", "#D85A30", "#185FA5", "#BA7517", "#993556"]


# ============================================================================ data (ROS thread)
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


class DroneView:
    """Everything the dashboard knows about one drone."""

    def __init__(self):
        self.state = None          # last PeerState
        self.state_rx = None       # local receive time
        self.health = None         # last Health
        self.health_rx = None
        self.claim = None          # last Claim
        self.last_seq = None
        self.lost = 0
        self.state_rate = RateMeter()
        self.scan_rate = RateMeter()


class _Scan:
    """ScanFrame -> what OccupancyMap.integrate() reads."""

    def __init__(self, msg):
        self.ranges = decode_ranges(msg.ranges_mm)
        self.angle_min, self.angle_increment = msg.angle_min, msg.angle_increment
        self.range_min, self.range_max = msg.range_min, msg.range_max


class SwarmListener(Node):
    def __init__(self, ids, bounds, res, max_range):
        super().__init__("swarm_dashboard")
        self.lock = threading.Lock()
        self.drones = {i: DroneView() for i in ids}
        # maps: fused (all scans) + one per drone (its own scans only). Guarded by map_lock.
        self.map_lock = threading.Lock()
        self.max_range = max_range
        self.fused = OccupancyMap(*bounds, res)
        self.seen = {i: OccupancyMap(*bounds, res) for i in ids}
        self.map_version = 0
        self.events = collections.deque(maxlen=200)
        best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                                 history=HistoryPolicy.KEEP_LAST, depth=10)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        for i in ids:
            self.create_subscription(PeerState, f"/swarm/{i}/state", self._on_state, best_effort)
            self.create_subscription(ScanFrame, f"/swarm/{i}/scan", self._on_scan, best_effort)
            self.create_subscription(Claim, f"/swarm/{i}/claim", self._on_claim, best_effort)
            self.create_subscription(Health, f"/swarm/{i}/health", self._on_health, best_effort)
            self.create_subscription(Event, f"/swarm/{i}/event", self._on_event, latched)

    def _view(self, drone_id):
        return self.drones.get(drone_id)

    def _on_state(self, msg):
        now = time.monotonic()
        with self.lock:
            d = self._view(msg.drone_id)
            if d is None:
                return
            if d.last_seq is not None:
                if msg.seq > d.last_seq:
                    d.lost += msg.seq - d.last_seq - 1       # gap in the sequence = lost packets
                elif now - d.state_rx > 1.0:
                    d.lost = 0                               # the drone's script restarted (seq starts again)
                else:
                    return                                   # duplicate or out-of-order: ignore
            d.last_seq = msg.seq
            d.state, d.state_rx = msg, now
            d.state_rate.tick(now)

    def _on_scan(self, msg):
        with self.lock:
            d = self._view(msg.drone_id)
            if d is None:
                return
            d.scan_rate.tick(time.monotonic())
            others = [(v.state.x, v.state.y) for k, v in self.drones.items()
                      if k != msg.drone_id and v.state is not None and v.state.pose_valid]
        scan = _Scan(msg)
        with self.map_lock:
            for m in (self.fused, self.seen[msg.drone_id]):
                m.integrate(msg.x, msg.y, msg.yaw, scan, self.max_range, others)
            self.map_version += 1

    def _on_claim(self, msg):
        with self.lock:
            d = self._view(msg.drone_id)
            if d is not None:
                d.claim = msg

    def _on_health(self, msg):
        with self.lock:
            d = self._view(msg.drone_id)
            if d is not None:
                d.health, d.health_rx = msg, time.monotonic()

    def _on_event(self, msg):
        kind = EVENT_NAMES.get(msg.type, str(msg.type))
        with self.lock:
            self.events.append((time.strftime("%H:%M:%S"), msg.drone_id, kind, msg.detail))


# ============================================================================ window (main thread)
class Dashboard:
    def __init__(self, root, listener, ids):
        self.root, self.listener, self.ids = root, listener, ids
        self.n_events_shown = 0
        root.title("Swarm dashboard")
        root.geometry("1280x820")

        top = ttk.Frame(root, padding=6)
        top.pack(fill="x")
        self.table = ttk.Treeview(top, columns=[c for c, _ in COLUMNS], show="headings", height=max(3, len(ids)))
        for name, width in COLUMNS:
            self.table.heading(name, text=name)
            self.table.column(name, width=width, anchor="w" if name in ("id", "pre-arm") else "center")
        for i in ids:
            self.table.insert("", "end", iid=i, values=[i] + ["-"] * (len(COLUMNS) - 1))
        self.table.tag_configure("stale", foreground="#888780")
        self.table.tag_configure("override", background="#F7C1C1")
        self.table.tag_configure("problem", background="#FAEEDA")
        self.table.pack(fill="x")

        bottom = ttk.Frame(root, padding=6)
        bottom.pack(fill="both", expand=True)
        left = ttk.Frame(bottom)
        left.pack(side="left", fill="both", expand=False)
        bar = ttk.Frame(left)
        bar.pack(fill="x")
        ttk.Label(bar, text="Map: ").pack(side="left")
        self.view = tk.StringVar(value="fused")
        ttk.Combobox(bar, textvariable=self.view, state="readonly", width=18,
                     values=["fused"] + [f"seen by {i}" for i in ids]).pack(side="left")
        self.map_info = ttk.Label(bar, foreground="#5F5E5A")
        self.map_info.pack(side="left", padx=8)
        self.map = tk.Canvas(left, width=560, height=520, background="white", highlightthickness=1,
                             highlightbackground="#B4B2A9")
        self.map.pack(fill="both", expand=False)
        self._photo = None
        self._photo_key = None
        self._photo_t = 0.0
        right = ttk.Frame(bottom, padding=(8, 0))
        right.pack(side="left", fill="both", expand=True)
        ttk.Label(right, text="Events").pack(anchor="w")
        self.log = tk.Text(right, height=20, wrap="word", state="disabled", font=("TkFixedFont", 10))
        self.log.pack(fill="both", expand=True)
        self.log.tag_configure("OVERRIDE", foreground="#A32D2D")
        self.log.tag_configure("ABORT", foreground="#854F0B")
        self.footer = ttk.Label(root, padding=6, foreground="#5F5E5A")
        self.footer.pack(fill="x")

        root.after(REFRESH_MS, self.refresh)

    # ------------------------------------------------------------------ table
    def _row(self, i, d, now):
        s, h = d.state, d.health
        if s is None:
            return [i, "never"] + ["-"] * (len(COLUMNS) - 2), ("stale",)
        age = now - d.state_rx
        health_ok = h is not None and now - d.health_rx < HEALTH_STALE_AFTER
        if h is None:
            rc = ["?", "?", "?", "no health msg yet", "?", "?", "?"]
        else:
            if not h.rc_watched:
                prearm = "RC NOT WATCHED (--no-rc)"
            elif h.prearm_ok:
                prearm = "ok"
            else:
                prearm = h.prearm_problem or "refused"
            rc = [f"{h.rc_hz:.0f}", h.ch1 or "-", h.ch2 or "-", prearm,
                  "ON" if h.watchdog_active else "off",
                  f"{h.scan_lag * 1000:.0f} ms" + (f" ({h.scans_dropped} drop)" if h.scans_dropped else ""),
                  f"{h.cpu_load:.2f}" if h.cpu_load >= 0 else "-"]
        height = "-" if math.isnan(s.height) else f"{s.height:.2f}"
        values = [i, f"{age:.2f}s", f"{d.state_rate.rate(now):.1f}", f"{d.scan_rate.rate(now):.1f}", d.lost,
                  STATUS_NAMES.get(s.status, str(s.status)), s.mode or "-", "yes" if s.armed else "no",
                  height, f"{s.x:.2f}", f"{s.y:.2f}"] + rc
        overridden = s.status == PeerState.STATUS_OVERRIDDEN or (health_ok and h.overridden)
        if age > STALE_AFTER:
            tags = ("stale",)
            values[1] = f"STALE {age:.0f}s"
        elif overridden:
            tags = ("override",)
            if health_ok and h.override_reason:
                values[14] = f"OVERRIDE {h.override_reason}"
        elif health_ok and (not h.prearm_ok or not h.fcu_connected):
            tags = ("problem",)
            if not h.fcu_connected:
                values[14] = "FCU not connected"
        else:
            tags = ()
        return values, tags

    # ------------------------------------------------------------------ map
    def _map_image(self, now):
        """Re-render the occupancy map as a Tk image (at most every MAP_REDRAW_S, or on view change)."""
        L = self.listener
        view = self.view.get()
        key = (view, L.map_version)
        if self._photo is not None and (key == self._photo_key or (now - self._photo_t < MAP_REDRAW_S
                                                                    and view == self._photo_key[0])):
            return
        with L.map_lock:
            m = L.fused if view == "fused" else L.seen[view.replace("seen by ", "")]
            occ, free = m.occupied(), m.free()
            fr = frontier_cells(m) if view == "fused" else None
            area = m.known_area()
        rgb = np.full(occ.shape + (3,), 215, np.uint8)            # unknown: light grey
        rgb[free] = 255
        rgb[occ] = 30
        if fr is not None:
            rgb[fr] = (240, 150, 40)                               # frontier: orange
        rgb = np.flipud(np.transpose(rgb, (1, 0, 2)))              # rows = y, top = max y
        ppm = f"P6 {rgb.shape[1]} {rgb.shape[0]} 255\n".encode() + rgb.tobytes()
        try:
            img = tk.PhotoImage(data=ppm, format="PPM")
        except tk.TclError as e:
            self.map_info.configure(text=f"cannot draw map: {e}")
            return
        c = self.map
        w, h = max(int(c.winfo_width()), 50), max(int(c.winfo_height()), 50)
        k = min(w // m.nx, h // m.ny)
        if k >= 1:
            img = img.zoom(k)
            self._ppm_scale = k
        else:
            sub = int(math.ceil(max(m.nx / w, m.ny / h)))
            img = img.subsample(sub)
            self._ppm_scale = 1.0 / sub
        self._photo, self._photo_key, self._photo_t = img, key, now
        self._map_geom = (m.x0, m.y0, m.nx, m.ny, m.res)
        self.map_info.configure(text=f"{area:.0f} m\u00b2 mapped")

    def _draw_map(self, snap, now):
        c = self.map
        c.delete("all")
        w, h = int(c.winfo_width()), int(c.winfo_height())
        self._map_image(now)
        if self._photo is None:
            return
        x0, y0, nx, ny, res = self._map_geom
        k = self._ppm_scale
        iw, ih = nx * k, ny * k
        ox, oy = (w - iw) / 2, (h - ih) / 2
        c.create_image(ox, oy, anchor="nw", image=self._photo)
        scale = k / res                                                # pixels per metre
        y_top = y0 + ny * res

        def to_px(x, y):
            return ox + (x - x0) * scale, oy + (y_top - y) * scale     # world +y is up on the screen

        # metre labels along the edges, faint lines every `step` m
        step = 1.0 if scale >= 12 else 2.0 if scale >= 6 else 5.0
        gx = math.ceil(x0 / step) * step
        while gx <= x0 + nx * res:
            px, _ = to_px(gx, 0)
            c.create_line(px, oy, px, oy + ih, fill="#9C9A92" if abs(gx) < 1e-6 else "#DDDBD3", dash=(2, 4))
            c.create_text(px + 2, oy + ih - 8, anchor="w", text=f"{gx:g}", fill="#5F5E5A")
            gx += step
        gy = math.ceil(y0 / step) * step
        while gy <= y_top:
            _, py = to_px(0, gy)
            c.create_line(ox, py, ox + iw, py, fill="#9C9A92" if abs(gy) < 1e-6 else "#DDDBD3", dash=(2, 4))
            c.create_text(ox + 3, py - 7, anchor="w", text=f"{gy:g}", fill="#5F5E5A")
            gy += step
        c.create_text(w - 6, h - 6, anchor="e", fill="#5F5E5A",
                      text=f"top-down, +x right, +y up, metres (lines every {step:g} m)")

        for idx, (i, (s, claim, stale)) in enumerate(snap.items()):
            if s is None or not s.pose_valid:
                continue
            colour = "#B4B2A9" if stale else DRONE_COLOURS[idx % len(DRONE_COLOURS)]
            px, py = to_px(s.x, s.y)
            if claim is not None and claim.has_goal and not stale:
                pts = list(claim.path_xy)
                if len(pts) >= 4:
                    xy = [v for j in range(0, len(pts) - 1, 2) for v in to_px(pts[j], pts[j + 1])]
                    c.create_line(px, py, *xy, fill=colour, width=2)
                gx_, gy_ = to_px(claim.goal_x, claim.goal_y)
                if len(pts) < 4:
                    c.create_line(px, py, gx_, gy_, fill=colour, dash=(4, 3))
                c.create_line(gx_ - 6, gy_ - 6, gx_ + 6, gy_ + 6, fill=colour, width=3)
                c.create_line(gx_ - 6, gy_ + 6, gx_ + 6, gy_ - 6, fill=colour, width=3)
            r = 7
            c.create_oval(px - r, py - r, px + r, py + r, fill=colour, outline="white")
            c.create_line(px, py, px + 18 * math.cos(s.yaw), py - 18 * math.sin(s.yaw), fill=colour, width=2)
            label = i + (" (stale)" if stale else "") + ("" if math.isnan(s.height) else f"  {s.height:.1f} m")
            c.create_text(px + 10, py - 12, anchor="w", text=label, fill=colour)

    # ------------------------------------------------------------------ refresh loop
    def refresh(self):
        now = time.monotonic()
        with self.listener.lock:
            rows = {i: self._row(i, d, now) for i, d in self.listener.drones.items()}
            snap = {i: (d.state, d.claim, d.state is None or now - d.state_rx > STALE_AFTER)
                    for i, d in self.listener.drones.items()}
            events = list(self.listener.events)
        for i, (values, tags) in rows.items():
            self.table.item(i, values=values, tags=tags)
        self._draw_map(snap, now)
        if len(events) != self.n_events_shown:
            new = events[self.n_events_shown:] if len(events) > self.n_events_shown else events
            self.log.configure(state="normal")
            for t, who, kind, detail in new:
                self.log.insert("end", f"{t}  {who:8s} {kind:8s} {detail}\n", kind)
            self.log.see("end")
            self.log.configure(state="disabled")
            self.n_events_shown = len(events)
        heard = sum(1 for _, s in snap.items() if s[0] is not None)
        self.footer.configure(text=f"watching {len(self.ids)} drones, {heard} heard from   |   "
                                   f"grey = silent > {STALE_AFTER:g} s, amber = pre-arm problem, red = manual override")
        self.root.after(REFRESH_MS, self.refresh)


def parse_args():
    p = argparse.ArgumentParser(description="Swarm dashboard (listens only)")
    p.add_argument("--num-drones", type=int, default=2, help="Watch drone0 .. drone<N-1>")
    p.add_argument("--ids", nargs="+", default=None, help="Watch these ids instead, e.g. drone0 drone2")
    p.add_argument("--bounds", type=float, nargs=4, default=[-6.0, 16.0, -6.0, 18.0],
                   metavar=("XMIN", "XMAX", "YMIN", "YMAX"), help="Map area (m); same as explore_agent.py")
    p.add_argument("--res", type=float, default=0.1, help="Map resolution (m); same as explore_agent.py")
    p.add_argument("--range", type=float, default=5.0, help="LiDAR range used for mapping (m); same as explore_agent.py")
    return p.parse_args()


def main():
    args = parse_args()
    ids = args.ids or [f"drone{i}" for i in range(args.num_drones)]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C closes the window (below)
    listener = SwarmListener(ids, args.bounds, args.res, args.range)
    executor = SingleThreadedExecutor()
    executor.add_node(listener)
    threading.Thread(target=executor.spin, daemon=True).start()   # ROS in the background, tkinter in front

    root = tk.Tk()
    Dashboard(root, listener, ids)
    signal.signal(signal.SIGINT, lambda *_: root.after(0, root.destroy))
    try:
        root.mainloop()
    finally:
        executor.shutdown()
        listener.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()