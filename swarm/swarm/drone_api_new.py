"""
drone_api_new.py - flight, safety and swarm API for ONE drone per process.

A mission script imports only this file (plus explore_lib for exploration):

    from swarm.drone_api_new import run_mission

    def mission(drone):                      # <- the part you edit
        drone.takeoff(2.0)                   # metres above the takeoff point
        drone.move_to(5.0, 0.0, 2.0)         # world x, y and height above takeoff

    if __name__ == "__main__":
        run_mission(mission, name="drone0")  # connect, safety, landing: all handled

Layout of this file
  1. Exceptions, Status, EventType
  2. Geometry helpers
  3. Config dataclasses (OverrideConfig, LinkConfig)
  4. OverrideMonitor   - the manual-override LOGIC (pure Python, no ROS, unit-tested)
  5. Swarm data        - PeerTable, ScanData, range codec
  6. Drone             - telemetry, flight control, safety node, peer sharing
  7. run_mission()     - the wrapper that owns connect / override / Ctrl+C / landing

Conventions
  * Positions are in the shared WORLD frame (ENU metres) = local position + this drone's origin.
  * Every "height" is metres ABOVE THE TAKEOFF POINT. Local z is only used internally.
  * After a manual override every command raises ManualOverride. It is latched: restart the script.

MANUAL OVERRIDE (see OverrideMonitor and Drone._fire)
  Detectors (any ONE triggers):
    - RC channel 1 or 2 (roll, pitch) moves away from its pre-arm baseline
    - (optional, mode_channel=N) that RC channel changes position
    - the FCU flight mode (MAVROS /state) changes to something this script did not request
    - NO RC data for rc_timeout, or invalid RC values       -> treated as RC LOST -> LAND
    - NO state / heartbeat from the FCU for state_timeout   -> treated as FCU LINK LOST
  They run in a separate ROS node with its own thread, plus a plain Python watchdog thread
  that does not depend on ROS time, so nothing a mission does can delay or silence them.
"""
from __future__ import annotations

import argparse
import itertools
import math
import os
import random
import statistics
import sys
import threading
import time
import traceback
from collections import deque
from dataclasses import dataclass, field, replace
from enum import IntEnum
from typing import Callable, NamedTuple, Optional, Sequence

import numpy as np

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
from mavros_msgs.msg import RCIn, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from sensor_msgs.msg import Imu, LaserScan, NavSatFix
from std_msgs.msg import Bool

from swarm_msgs.msg import Claim, Event, Health, PeerState, ScanFrame


# =============================================================================
# 1. EXCEPTIONS, STATUS
# =============================================================================
class ManualOverride(BaseException):
    """The safety pilot took over (or the RC / FCU link was lost).

    Derives from BaseException on purpose: a mission's `except Exception:` must NOT be able
    to swallow it. Catch it explicitly if you really need to (run_mission does).
    """


class MissionAbort(Exception):
    """Mission stopped for a non-override reason (failed takeoff, timeout, too close...)."""


class Status(IntEnum):
    """What this drone tells its peers it is doing. Values mirror PeerState.STATUS_*."""
    INIT = 0
    READY = 1
    TAKEOFF = 2
    FLYING = 3
    DONE = 4
    LANDING = 5
    OVERRIDDEN = 6
    FAULT = 7


class EventType(IntEnum):
    """Values mirror Event.TYPE_*."""
    READY = 0
    OVERRIDE = 1
    ABORT = 2
    DONE = 3


# =============================================================================
# 2. GEOMETRY HELPERS
# =============================================================================
def quat_to_euler(q: Quaternion) -> tuple[float, float, float]:
    """Quaternion -> (roll, pitch, yaw) in radians."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def yaw_to_quat(yaw: float) -> Quaternion:
    """Yaw (rad) -> level Quaternion."""
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def wrap_angle(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def gps_to_enu(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """(lat, lon) in degrees -> (east, north) metres from the datum (lat0, lon0).

    Small-area approximation, fine within a few km."""
    r = 6378137.0
    north = math.radians(lat - lat0) * r
    east = math.radians(lon - lon0) * r * math.cos(math.radians(lat0))
    return east, north


# =============================================================================
# 3. CONFIG
# =============================================================================
@dataclass
class OverrideConfig:
    """Tuning of the manual-override watchdog. The defaults are meant to be safe."""
    rc_required: bool = True              # False = DO NOT watch RC (sim without RC only!)
    monitored: tuple = (1, 2)             # RC channels whose movement hands control to the pilot: roll, pitch
    ignore: tuple = ()                    # channels deliberately not watched
    mode_channel: Optional[int] = None    # OPTIONAL extra: also watch this RC channel as the flight-mode switch.
                                          # The flight MODE itself is always watched through MAVROS /state.
    stick_channels: tuple = (1, 2)        # analog sticks (finer deadband than switches)
    centred_channels: tuple = (1, 2)      # must rest near 1500 before arming
    stick_deadband: int = 50              # us from baseline before a stick counts as moved
    stick_instant: int = 250              # a deflection this big triggers on ONE sample
    aux_deadband: int = 100               # same for switches / pots
    aux_instant: int = 400
    confirm_samples: int = 2              # consecutive samples beyond the deadband
    rc_timeout: float = 0.5               # s without RC data while armed -> RC lost
    state_timeout: float = 2.5            # s without FCU state while armed -> FCU link lost
    prearm_window: float = 1.5            # s of RC history used for the pre-arm check
    prearm_min_rate: float = 5.0          # Hz of rc/in required before arming
    prearm_centre_tol: int = 80           # us from 1500 for the centred channels
    prearm_jitter: int = 30               # us peak-to-peak allowed on a resting channel
    handover_modes: tuple = ("LOITER", "POSHOLD", "BRAKE")
    handover_timeout: float = 30.0        # s to keep retrying the handover mode


@dataclass
class LinkConfig:
    """Swarm data sharing. drop/delay are for TESTING the algorithms against a bad WiFi link."""
    state_hz: float = 10.0
    scan_hz: float = 5.0
    scan_max_tilt: float = 0.12           # rad; scans taken while tilted more are not shared
    peer_timeout: float = 1.5             # s; a peer older than this is "stale"
    drop: float = 0.0                     # probability of dropping each RECEIVED message
    delay: float = 0.0                    # mean delay (s) added to each RECEIVED message


# =============================================================================
# 4. OVERRIDE MONITOR  (pure logic: no ROS, no threads of its own)
# =============================================================================
class Trigger(NamedTuple):
    """Why an override fired. kind decides what the Drone does next:
      pilot_input  - an RC channel moved      -> switch to LOITER (handover)
      mode_switch  - flight-mode switch moved -> do nothing, keep the pilot's mode
      mode_change  - FCU mode changed         -> do nothing, keep that mode
      rc_lost      - RC silent / invalid      -> LAND
      fcu_link     - FCU silent               -> nothing can be sent; the FCU's own failsafe applies
    """
    kind: str
    text: str


class PrearmResult(NamedTuple):
    ok: bool
    baseline: dict
    watch: list
    lines: list


VALID_PWM = (800, 2200)
MODE_BOUNDARIES = (1230, 1360, 1490, 1620, 1749)   # ArduPilot flight-mode PWM bands


def mode_switch_bucket(pwm: int) -> int:
    """Which of the 6 ArduPilot flight-mode positions a PWM value belongs to (0-5)."""
    return sum(pwm > b for b in MODE_BOUNDARIES)


class OverrideMonitor:
    """Decides WHEN a manual override has happened. Feed it RC messages, FCU states and ticks.

    Every method that can detect something returns a Trigger the first time and None afterwards
    (the first trigger is latched in `.trigger`). Thread-safe.
    """

    def __init__(self, cfg: OverrideConfig):
        self.cfg = cfg
        self._lock = threading.Lock()
        self.active = False
        self.trigger: Optional[Trigger] = None
        self._baseline: dict[int, int] = {}
        self._watch: list[int] = []
        self._mode_ch: Optional[int] = None
        self._count: dict[int, int] = {}
        self._bad: dict[int, int] = {}
        self._last_rc = 0.0
        self._last_state = 0.0
        self._mode: Optional[str] = None
        self._intended: Optional[str] = None
        self._armed_seen = False

    # ------------------------------------------------------------------ pre-arm
    def prearm_check(self, samples: Sequence, mode_channel: Optional[int], now: float) -> PrearmResult:
        """Can we start watching? `samples` = [(time, channels_tuple), ...] of recent rc/in.

        Returns the per-channel baseline to watch against, or the list of problems to fix."""
        cfg = self.cfg
        if not cfg.rc_required:
            return PrearmResult(True, {}, [], ["RC monitoring is DISABLED (rc_required=False): "
                                               "sticks and mode switch are NOT watched."])
        samples = list(samples)
        if len(samples) < 3:
            return PrearmResult(False, {}, [], [
                "PROBLEM: no RC data from the FCU. Is the transmitter ON and bound to the receiver? "
                "Is the RC_CHANNELS stream enabled?"])
        problems: list[str] = []
        notes: list[str] = []
        if now - samples[-1][0] > cfg.rc_timeout:
            problems.append(f"RC data stopped arriving ({now - samples[-1][0]:.1f} s ago)")
        span = samples[-1][0] - samples[0][0]
        rate = (len(samples) - 1) / span if span > 0 else 0.0
        if rate < cfg.prearm_min_rate:
            problems.append(f"RC data arrives at only {rate:.1f} Hz (need >= {cfg.prearm_min_rate:g} Hz)")

        required = set(cfg.centred_channels)
        if mode_channel is not None:
            required.add(mode_channel)
        n_min = min(len(c) for _, c in samples)
        baseline: dict[int, int] = {}
        watch: list[int] = []
        for ch in sorted(set(cfg.monitored) | required):
            if ch in cfg.ignore and ch not in required:
                continue
            if ch > n_min:
                (problems if ch in required else notes).append(
                    f"ch{ch}: not provided by the receiver" + ("" if ch not in required else " (REQUIRED)"))
                continue
            vals = [c[ch - 1] for _, c in samples]
            if any(not VALID_PWM[0] <= v <= VALID_PWM[1] for v in vals):
                (problems if ch in required else notes).append(
                    f"ch{ch}: no valid signal ({vals[-1]})" + (" (REQUIRED)" if ch in required else ", not watched"))
                continue
            jitter = max(vals) - min(vals)
            if jitter > cfg.prearm_jitter:
                problems.append(f"ch{ch} is unstable ({jitter} us peak-to-peak); fix it, "
                                f"or add {ch} to OverrideConfig.ignore if it is an unused channel")
                continue
            base = int(statistics.median(vals))
            baseline[ch] = base
            watch.append(ch)

        for ch in cfg.centred_channels:
            if ch in baseline and abs(baseline[ch] - 1500) > cfg.prearm_centre_tol:
                problems.append(f"ch{ch} is {baseline[ch]}, not centred: centre the sticks")
        if mode_channel is not None and mode_channel in baseline:
            if min(abs(baseline[mode_channel] - b) for b in MODE_BOUNDARIES) < 10:
                problems.append(f"mode switch (ch{mode_channel}) reads {baseline[mode_channel]}, "
                                f"right on a mode boundary: move the switch to a clear position")

        lines = [f"PROBLEM: {p}" for p in problems] + [f"note: {x}" for x in notes]
        if not problems:
            lines.append("RC ok: watching " + ", ".join(f"ch{c}={baseline[c]}" for c in watch)
                         + (f"; mode switch = ch{mode_channel}" if mode_channel else ""))
        return PrearmResult(not problems, baseline, watch, lines)

    # ------------------------------------------------------------------ control
    def activate(self, baseline: dict, watch: list, mode_channel: Optional[int],
                 mode: Optional[str], now: float):
        """Start watching. Call right before arming, with the baseline from prearm_check()."""
        with self._lock:
            self._baseline = dict(baseline)
            self._watch = list(watch)
            self._mode_ch = mode_channel
            self._count = {c: 0 for c in watch}
            self._bad = {c: 0 for c in watch}
            self._last_rc = now
            self._last_state = now
            self._mode = (mode or "").upper() or None
            self._intended = self._mode
            self._armed_seen = False
            self.active = True

    def deactivate(self):
        with self._lock:
            self.active = False

    def intend(self, mode: str):
        """The SCRIPT is about to request this flight mode: not an override. Call BEFORE sending."""
        with self._lock:
            self._intended = mode.upper()

    # ------------------------------------------------------------------ inputs
    def _fire(self, kind: str, text: str) -> Trigger:
        self.trigger = Trigger(kind, text)
        return self.trigger

    def _bump(self, ch: int, cond: bool) -> bool:
        self._count[ch] = self._count.get(ch, 0) + 1 if cond else 0
        return self._count[ch] >= self.cfg.confirm_samples

    def on_rc(self, channels: Sequence[int], now: float) -> Optional[Trigger]:
        cfg = self.cfg
        with self._lock:
            if not self.active or self.trigger is not None or not cfg.rc_required:
                return None
            self._last_rc = now
            for ch in self._watch:
                v = channels[ch - 1] if ch - 1 < len(channels) else None
                if v is None or not VALID_PWM[0] <= v <= VALID_PWM[1]:
                    self._bad[ch] = self._bad.get(ch, 0) + 1
                    if self._bad[ch] >= cfg.confirm_samples:
                        return self._fire("rc_lost", f"RC channel {ch} invalid ({v})")
                    continue
                self._bad[ch] = 0
                base = self._baseline[ch]
                if ch == self._mode_ch:
                    if self._bump(ch, mode_switch_bucket(v) != mode_switch_bucket(base)):
                        return self._fire("mode_switch", f"flight-mode switch (ch{ch}) moved {base} -> {v}")
                    continue
                stick = ch in cfg.stick_channels
                dev = abs(v - base)
                if dev > (cfg.stick_instant if stick else cfg.aux_instant):
                    return self._fire("pilot_input", f"RC ch{ch} moved {base} -> {v}")
                if self._bump(ch, dev > (cfg.stick_deadband if stick else cfg.aux_deadband)):
                    return self._fire("pilot_input", f"RC ch{ch} moved {base} -> {v}")
        return None

    def on_state(self, mode: Optional[str], connected: bool, armed: bool, now: float) -> Optional[Trigger]:
        with self._lock:
            if not self.active or self.trigger is not None:
                return None
            self._last_state = now
            if armed:
                self._armed_seen = True
            elif self._armed_seen:
                self.active = False          # disarmed after flying: the flight is over
                return None
            if not connected:
                return self._fire("fcu_link", "MAVROS lost the FCU heartbeat")
            new = (mode or "").upper()
            prev, self._mode = self._mode, (new or self._mode)
            if new and prev and new != prev and new != self._intended:
                return self._fire("mode_change", f"flight mode changed externally: {prev} -> {new}")
        return None

    def tick(self, now: float) -> Optional[Trigger]:
        """Call often (20 Hz) from a thread that does not depend on ROS time."""
        cfg = self.cfg
        with self._lock:
            if not self.active or self.trigger is not None:
                return None
            if cfg.rc_required and now - self._last_rc > cfg.rc_timeout:
                return self._fire("rc_lost", f"no RC data for {now - self._last_rc:.1f} s")
            if now - self._last_state > cfg.state_timeout:
                return self._fire("fcu_link", f"no FCU state for {now - self._last_state:.1f} s")
        return None


# =============================================================================
# 5. SWARM DATA
# =============================================================================
@dataclass
class PeerInfo:
    drone_id: str
    x: float
    y: float
    z: float
    height: float
    vx: float
    vy: float
    yaw: float
    pose_valid: bool
    armed: bool
    mode: str
    status: int
    seq: int
    lost: int          # packets missed so far (from seq gaps)
    rx: float          # local monotonic receive time

    def age(self, now: Optional[float] = None) -> float:
        return (time.monotonic() if now is None else now) - self.rx


class PeerTable:
    """Latest known state of every peer. Thread-safe. Staleness uses LOCAL receive time."""

    def __init__(self):
        self._lock = threading.Lock()
        self._peers: dict[str, PeerInfo] = {}

    def update(self, msg, now: float):
        with self._lock:
            old = self._peers.get(msg.drone_id)
            lost = 0
            if old is not None:
                if msg.seq <= old.seq:
                    if now - old.rx < 1.0:
                        return                  # duplicate / reordered packet: arrives right after the last one
                    # otherwise the sender restarted (its seq counter began again): accept, reset the loss count
                else:
                    lost = old.lost + (msg.seq - old.seq - 1)
            self._peers[msg.drone_id] = PeerInfo(
                msg.drone_id, msg.x, msg.y, msg.z, msg.height, msg.vx, msg.vy, msg.yaw,
                bool(msg.pose_valid), bool(msg.armed), msg.mode, int(msg.status), int(msg.seq), lost, now)

    def get(self, drone_id: str) -> Optional[PeerInfo]:
        with self._lock:
            return self._peers.get(drone_id)

    def all(self) -> list[PeerInfo]:
        with self._lock:
            return list(self._peers.values())

    def fresh(self, max_age: float, now: Optional[float] = None) -> list[PeerInfo]:
        t = time.monotonic() if now is None else now
        return [p for p in self.all() if t - p.rx <= max_age]

    def positions(self, max_age: float) -> list[tuple[float, float]]:
        """World (x, y) of every peer heard from within max_age seconds."""
        return [(p.x, p.y) for p in self.fresh(max_age) if p.pose_valid]


@dataclass
class ClaimInfo:
    drone_id: str
    has_goal: bool
    goal: Optional[tuple[float, float]]
    cost: float
    size: int
    path: np.ndarray       # (N, 2) world
    rx: float
    committed_for: float = 0.0   # s the peer had held this goal when it sent the claim


@dataclass
class ScanData:
    """One LiDAR scan plus the pose it was taken at (own scans and peers' scans look the same).

    Has the attributes OccupancyMap.integrate() reads: ranges, angle_min, angle_increment,
    range_min, range_max."""
    drone_id: str
    seq: int
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray      # float32 metres; inf = no return, nan = invalid
    own: bool = False


SIM_LAYOUT_FILE = "/tmp/swarm_sim_layout.json"   # written by sim.launch.py: what it really spawned


def is_real_hardware() -> bool:
    """True on a real drone (export SWARM_REAL_HW=1), False in simulation."""
    return os.environ.get("SWARM_REAL_HW", "0") == "1"


def _swarm_yaml() -> dict:
    """config/swarm.yaml of the installed swarm package ({} if it cannot be read)."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        with open(os.path.join(get_package_share_directory("swarm"), "config", "swarm.yaml")) as f:
            return yaml.safe_load(f) or {}
    except Exception:
        return {}


def _auto_placement(drone_id: int) -> dict:
    """Where this drone sits in the shared world frame; mission scripts never deal with it.

    Sim:  drone i was spawned at (0, i * y_spacing): the spacing comes from what sim.launch.py
          really spawned (so it can never disagree with Gazebo).
    Real: GPS position relative to the shared datum in swarm.yaml (real: datum: [lat, lon]),
          the same file on every drone."""
    if is_real_hardware():
        datum = (_swarm_yaml().get("real") or {}).get("datum")
        try:
            lat, lon = (float(v) for v in datum)
        except (TypeError, ValueError):
            raise SystemExit("swarm.yaml has no valid `real: datum: [lat, lon]`: set it to a point near the "
                             "launch site (same file on every drone), rebuild, and try again.")
        return {"origin": "gps", "datum": (lat, lon)}
    spacing = None
    try:
        import json
        with open(SIM_LAYOUT_FILE) as f:
            spacing = float(json.load(f)["y_spacing"])
    except (OSError, ValueError, KeyError):
        spacing = float((_swarm_yaml().get("swarm") or {}).get("y_spacing", 1.0))
        if drone_id > 0:
            print(f"[drone{drone_id}] note: {SIM_LAYOUT_FILE} not found (sim.launch.py not running?); "
                  f"assuming the drones were spawned {spacing} m apart")
    return {"origin": (0.0, drone_id * spacing)}


def interp_pose(hist, t: float, max_gap: float = 0.5):
    """Pose (x, y, z, yaw) at time t, interpolated from [(t, x, y, z, yaw), ...] (oldest first).

    None if t is outside the history by more than a small margin, or the samples around t are
    more than max_gap apart."""
    if not hist:
        return None
    if t >= hist[-1][0]:
        return hist[-1][1:] if t - hist[-1][0] <= 0.05 else None
    if t < hist[0][0]:
        return None
    for i in range(len(hist) - 1, 0, -1):
        t0, t1 = hist[i - 1][0], hist[i][0]
        if t0 <= t <= t1:
            if t1 - t0 > max_gap:
                return None
            a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            p0, p1 = hist[i - 1], hist[i]
            dyaw = math.atan2(math.sin(p1[4] - p0[4]), math.cos(p1[4] - p0[4]))
            return (p0[1] + a * (p1[1] - p0[1]), p0[2] + a * (p1[2] - p0[2]),
                    p0[3] + a * (p1[3] - p0[3]), p0[4] + a * dyaw)
    return None


def encode_ranges(r) -> np.ndarray:
    """float metres -> uint16 mm. inf -> 65535 (no return), nan / <=0 -> 0 (invalid)."""
    r = np.asarray(r, np.float32)
    out = np.zeros(r.shape, np.uint16)
    out[np.isposinf(r)] = 65535
    ok = np.isfinite(r) & (r > 0)
    out[ok] = np.clip(np.rint(r[ok] * 1000.0), 1, 65534).astype(np.uint16)
    return out


def decode_ranges(a) -> np.ndarray:
    """uint16 mm -> float32 metres (inverse of encode_ranges)."""
    a = np.asarray(a, np.uint16)
    out = np.full(a.shape, np.nan, np.float32)
    out[a == 65535] = np.inf
    mid = (a > 0) & (a < 65535)
    out[mid] = a[mid].astype(np.float32) / 1000.0
    return out


# =============================================================================
# 6. DRONE
# =============================================================================
class Drone:
    """One drone: telemetry, flight control, manual-override safety and swarm sharing.

    name        namespace, e.g. "drone1" (MAVROS lives at /<name>/mavros)
    peers       ids of ALL drones in the swarm, e.g. ["drone0", "drone1", "drone2"] (own id is skipped)
    origin      (x, y) of this drone's local origin in the shared world frame, or "gps" with `datum`
    datum       (lat, lon) shared reference point, used with origin="gps"
    share       publish own state / scans and listen to peers
    override    OverrideConfig (defaults are safe), link  LinkConfig
    """

    def __init__(self, name: str = "drone0", *, peers: Optional[Sequence[str]] = None,
                 origin=(0.0, 0.0), datum: Optional[tuple[float, float]] = None,
                 sim_time: Optional[bool] = None, share: bool = True,
                 mavros_prefix: Optional[str] = None,
                 override: Optional[OverrideConfig] = None, link: Optional[LinkConfig] = None,
                 service_timeout: float = 10.0, on_override: Optional[Callable[[str], None]] = None):
        if sim_time is None:
            sim_time = os.environ.get("SWARM_REAL_HW", "0") != "1"
        if isinstance(origin, str):
            if origin != "gps" or datum is None:
                raise ValueError('origin must be (x, y) or "gps" together with datum=(lat, lon)')
            self._gps_origin = True
            origin = (0.0, 0.0)
        else:
            self._gps_origin = False
        self.name = name
        self.sim_time = bool(sim_time)
        self.datum = datum
        self.offset_x, self.offset_y = float(origin[0]), float(origin[1])
        self.share = bool(share)
        self.service_timeout = float(service_timeout)
        self.on_override = on_override
        self.peer_ids = [p for p in (peers or []) if p != name]
        cfg = override or OverrideConfig()
        self.override_cfg = cfg
        self.link = link or LinkConfig()
        self.prefix = mavros_prefix or f"/{name}/mavros"
        self.mode_channel: Optional[int] = self.override_cfg.mode_channel
        self.monitor = OverrideMonitor(self.override_cfg)
        self.status = Status.INIT
        self.peers = PeerTable()

        # --- telemetry (guarded by _lock) ---
        self._lock = threading.Lock()
        self._pos = [0.0, 0.0, 0.0]          # local x, y, z
        self._vel = [0.0, 0.0]
        self._rpy = [0.0, 0.0, 0.0]
        self._pose_msg = PoseStamped()
        self._pose_msg.pose.orientation.w = 1.0
        self._pose_valid = False
        self._imu = Imu()
        self._imu.orientation.w = 1.0
        self._has_imu = False
        self._gps = NavSatFix()
        self._scan: Optional[LaserScan] = None
        self.home_z: Optional[float] = None  # local z of the ground at takeoff

        # --- safety state (guarded by _safe_lock; never held for long) ---
        self._safe_lock = threading.Lock()
        self._state = State()
        self._rc_samples: deque = deque(maxlen=300)
        self._handover_done = threading.Event()
        self._closing = threading.Event()

        # --- swarm sharing ---
        self._scan_q: deque = deque(maxlen=400)
        self._claims: dict[str, ClaimInfo] = {}
        self._claims_lock = threading.Lock()
        self._peer_events: deque = deque(maxlen=100)
        self._seq = {k: itertools.count(1) for k in ("state", "scan", "claim", "event", "health")}
        self._last_scan_share = 0.0
        self._pose_hist: deque = deque(maxlen=300)   # (t, x, y, z, yaw) at arrival, node clock
        self.scan_lag = 0.0                          # s, recent scan delay (header stamp -> arrival)
        self.scans_dropped = 0

        if not rclpy.ok():
            # No rclpy SIGINT handler: Ctrl+C raises KeyboardInterrupt in the main thread while
            # the executors keep spinning, so cleanup (landing) can still talk to MAVROS.
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

        self.node = Node(f"{name}_node",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, self.sim_time)])
        self._snode = Node(f"{name}_safety")      # RC + state + handover only: nothing heavy lives here
        self.log = self.node.get_logger()
        self._setup_qos()
        self._setup_flight_interfaces()
        self._setup_safety_interfaces()
        self._setup_swarm_interfaces()

        self._exec = MultiThreadedExecutor(num_threads=4)
        self._exec.add_node(self.node)
        self._sexec = SingleThreadedExecutor()
        self._sexec.add_node(self._snode)
        for target in (self._exec.spin, self._sexec.spin, self._watchdog_loop):
            threading.Thread(target=target, daemon=True).start()

    # ------------------------------------------------------------------ setup
    def _setup_qos(self):
        def qos(rel, dur, depth):
            return QoSProfile(reliability=rel, durability=dur, history=HistoryPolicy.KEEP_LAST, depth=depth)
        R, B = ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT
        V, T = DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL
        self.sensor_qos = qos(B, V, 10)
        self.reliable_qos = qos(R, V, 10)
        self.latched_qos = qos(R, T, 1)
        self.event_qos = qos(R, T, 10)

    def _setup_flight_interfaces(self):
        n, p, cb = self.node, self.prefix, ReentrantCallbackGroup()
        self._cb = cb
        self._arm_client = n.create_client(CommandBool, f"{p}/cmd/arming", callback_group=cb)
        self._mode_client = n.create_client(SetMode, f"{p}/set_mode", callback_group=cb)
        self._takeoff_client = n.create_client(CommandTOL, f"{p}/cmd/takeoff", callback_group=cb)
        self._land_client = n.create_client(CommandTOL, f"{p}/cmd/land", callback_group=cb)
        self._stream_client = n.create_client(StreamRate, f"{p}/set_stream_rate", callback_group=cb)
        n.create_subscription(PoseStamped, f"{p}/local_position/pose", self._on_pose, self.sensor_qos, callback_group=cb)
        n.create_subscription(TwistStamped, f"{p}/local_position/velocity_local", self._on_vel, self.sensor_qos, callback_group=cb)
        n.create_subscription(Imu, f"{p}/imu/data", self._on_imu, self.sensor_qos, callback_group=cb)
        n.create_subscription(NavSatFix, f"{p}/global_position/global", self._on_gps, self.sensor_qos, callback_group=cb)
        n.create_subscription(LaserScan, f"/{self.name}/scan", self._on_scan, self.sensor_qos, callback_group=cb)
        self._setpoint_pub = n.create_publisher(PoseStamped, f"{p}/setpoint_position/local", self.reliable_qos, callback_group=cb)

    def _setup_safety_interfaces(self):
        s, p = self._snode, self.prefix
        s.create_subscription(RCIn, f"{p}/rc/in", self._on_rc, self.sensor_qos)
        s.create_subscription(State, f"{p}/state", self._on_state, self.reliable_qos)
        self._mode_client_safety = s.create_client(SetMode, f"{p}/set_mode")
        self._override_pub = s.create_publisher(Bool, f"/{self.name}/manual_override", self.latched_qos)

    def _setup_swarm_interfaces(self):
        n, cb = self.node, self._cb
        me = self.name
        self._pub_state = n.create_publisher(PeerState, f"/swarm/{me}/state", self.sensor_qos, callback_group=cb)
        self._pub_scan = n.create_publisher(ScanFrame, f"/swarm/{me}/scan", self.sensor_qos, callback_group=cb)
        self._pub_claim = n.create_publisher(Claim, f"/swarm/{me}/claim", self.sensor_qos, callback_group=cb)
        self._pub_event = n.create_publisher(Event, f"/swarm/{me}/event", self.event_qos, callback_group=cb)
        self._pub_health = n.create_publisher(Health, f"/swarm/{me}/health", self.sensor_qos, callback_group=cb)
        for pid in self.peer_ids:
            n.create_subscription(PeerState, f"/swarm/{pid}/state", self._rx(self._on_peer_state), self.sensor_qos, callback_group=cb)
            n.create_subscription(ScanFrame, f"/swarm/{pid}/scan", self._rx(self._on_peer_scan), self.sensor_qos, callback_group=cb)
            n.create_subscription(Claim, f"/swarm/{pid}/claim", self._rx(self._on_peer_claim), self.sensor_qos, callback_group=cb)
            n.create_subscription(Event, f"/swarm/{pid}/event", self._rx(self._on_peer_event), self.event_qos, callback_group=cb)
        if self.share:
            n.create_timer(1.0 / self.link.state_hz, self._publish_state, callback_group=cb)
            n.create_timer(1.0, self._publish_health, callback_group=cb)

    def _rx(self, handler):
        """Wrap a peer-message handler with the optional drop / delay used to test a bad link."""
        drop, delay = self.link.drop, self.link.delay
        if drop <= 0.0 and delay <= 0.0:
            return handler

        def wrapped(msg):
            if random.random() < drop:
                return
            if delay > 0.0:
                threading.Timer(delay * (0.5 + random.random()), handler, args=(msg,)).start()
            else:
                handler(msg)
        return wrapped

    # ------------------------------------------------------------------ safety: callbacks
    def _on_rc(self, msg: RCIn):
        now = time.monotonic()
        ch = tuple(int(c) for c in msg.channels)
        with self._safe_lock:
            self._rc_samples.append((now, ch))
        trg = self.monitor.on_rc(ch, now)
        if trg is not None:
            self._fire(trg)

    def _on_state(self, msg: State):
        now = time.monotonic()
        with self._safe_lock:
            self._state = msg
        trg = self.monitor.on_state(msg.mode, bool(msg.connected), bool(msg.armed), now)
        if trg is not None:
            self._fire(trg)

    def _watchdog_loop(self):
        """Plain thread, plain monotonic clock: independent of ROS time and of every executor."""
        last = time.monotonic()
        while not self._closing.is_set():
            now = time.monotonic()
            if now - last > 0.5:
                self.log.warn(f"[{self.name}] override watchdog was late by {now - last:.2f} s (CPU overloaded?)")
            last = now
            trg = self.monitor.tick(now)
            if trg is not None:
                self._fire(trg)
            self._closing.wait(0.05)

    # ------------------------------------------------------------------ safety: firing
    def _fire(self, trg: Trigger):
        """An override was detected. The gate is already closed (monitor.trigger is latched)."""
        self.status = Status.OVERRIDDEN
        line = f"[{self.name}] MANUAL OVERRIDE ({trg.kind}): {trg.text}"
        self.log.fatal(line)
        print(f"\n{'!' * 70}\n{line}\n{'!' * 70}", flush=True)
        try:
            with open(f"override_{self.name}.log", "a") as f:
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {trg.kind}: {trg.text}\n")
        except OSError:
            pass
        try:
            self._override_pub.publish(Bool(data=True))
            self.send_event(EventType.OVERRIDE, f"{trg.kind}: {trg.text}")
        except Exception as e:           # announcing must never block the handover
            self.log.error(f"[{self.name}] could not announce override: {e!r}")
        threading.Thread(target=self._handover, args=(trg.kind,), daemon=True).start()

    def _handover(self, kind: str):
        cfg = self.override_cfg
        modes = cfg.handover_modes if kind == "pilot_input" else ("LAND",) if kind == "rc_lost" else ()
        try:
            done = False
            deadline = time.monotonic() + cfg.handover_timeout
            while modes and not done and time.monotonic() < deadline and not self._closing.is_set():
                for mode in modes:
                    if self._set_mode_confirmed(mode, 2.5, handover=True):
                        self.log.warn(f"[{self.name}] control handed over in {mode} mode.")
                        done = True
                        break
            if modes and not done:
                self.log.error(f"[{self.name}] could not switch to {modes}! PILOT: switch the flight mode on the transmitter NOW.")
            if not modes:
                self.log.warn(f"[{self.name}] sending nothing more; the flight mode stays as the pilot / FCU set it.")
            if self.on_override is not None:
                try:
                    self.on_override(self.monitor.trigger.text if self.monitor.trigger else "")
                except Exception as e:
                    self.log.error(f"[{self.name}] on_override callback error: {e!r}")
        finally:
            self._handover_done.set()

    # ------------------------------------------------------------------ safety: public
    def is_overridden(self) -> bool:
        return self.monitor.trigger is not None

    @property
    def override_reason(self) -> Optional[str]:
        t = self.monitor.trigger
        return None if t is None else f"{t.kind}: {t.text}"

    def rc_snapshot(self, window: Optional[float] = None) -> list:
        """Recent rc/in samples as [(monotonic_time, channels_tuple), ...], oldest first.

        window: only samples from the last `window` seconds (None = everything kept, ~300 samples)."""
        with self._safe_lock:
            samples = list(self._rc_samples)
        if window is not None:
            cutoff = time.monotonic() - window
            samples = [s for s in samples if s[0] >= cutoff]
        return samples

    def prearm_report(self) -> PrearmResult:
        """Run the RC pre-arm check on the latest samples WITHOUT arming or activating anything.

        Used by takeoff() and by override_check.py. `.ok` says whether arming would be allowed;
        `.lines` explains what to fix."""
        return self.monitor.prearm_check(self.rc_snapshot(self.override_cfg.prearm_window), self.mode_channel, time.monotonic())

    def check_override(self):
        """Raise ManualOverride if the pilot has taken over. Called by every command."""
        t = self.monitor.trigger
        if t is not None:
            raise ManualOverride(f"[{self.name}] {t.kind}: {t.text}")

    _gate = check_override

    # ------------------------------------------------------------------ telemetry callbacks
    def _on_pose(self, msg: PoseStamped):
        p = msg.pose.position
        r, pitch, y = quat_to_euler(msg.pose.orientation)
        with self._lock:
            self._pose_msg = msg
            self._pos = [p.x, p.y, p.z]
            self._pose_valid = True
            if not self._has_imu:
                self._rpy = [r, pitch, y]
            self._pose_hist.append((self._now_s(), p.x, p.y, p.z, y))

    def _on_vel(self, msg: TwistStamped):
        with self._lock:
            self._vel = [msg.twist.linear.x, msg.twist.linear.y]

    def _on_imu(self, msg: Imu):
        r, pitch, y = quat_to_euler(msg.orientation)
        with self._lock:
            self._imu = msg
            self._rpy = [r, pitch, y]
            self._has_imu = True

    def _on_gps(self, msg: NavSatFix):
        with self._lock:
            self._gps = msg

    def _now_s(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg: LaserScan):
        t_scan = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_now = self._now_s()
        with self._lock:
            self._scan = msg
            roll, pitch, _ = self._rpy
            valid = self._pose_valid
            # The pose AT THE TIME THE SCAN WAS TAKEN, not the latest one: a scan can arrive
            # 0.1-0.5 s late (busy sim, slow USB), and a drone moving at 1 m/s would otherwise
            # draw every wall 10-50 cm in the wrong place (doubled, smeared walls).
            pose = interp_pose(self._pose_hist, t_scan)
            latest = (*self._pos, self._rpy[2])
        lag = t_now - t_scan
        if abs(lag) > 5.0:
            # the LiDAR stamps with a different clock (e.g. 0 or wall time): cannot match times
            if not getattr(self, "_warned_scan_clock", False):
                self._warned_scan_clock = True
                self.log.warn(f"[{self.name}] LiDAR stamps are {lag:.0f} s off this node's clock: "
                              f"using the latest pose for each scan (walls may smear while moving)")
            pose = latest
        self.scan_lag = 0.9 * self.scan_lag + 0.1 * min(abs(lag), 5.0)
        if not (self.share and valid):
            return
        if pose is None:
            self.scans_dropped += 1          # too old / too new to match a pose: better no scan than a wrong one
            return
        x, y, z, yaw = pose
        now = time.monotonic()
        if now - self._last_scan_share < 1.0 / self.link.scan_hz:
            return
        if abs(roll) > self.link.scan_max_tilt or abs(pitch) > self.link.scan_max_tilt:
            return                               # scan plane not level: would map floor / miss walls
        self._last_scan_share = now
        data = ScanData(self.name, next(self._seq["scan"]), x + self.offset_x, y + self.offset_y, z,
                        roll, pitch, yaw, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                        np.asarray(msg.ranges, np.float32), own=True)
        self._scan_q.append(data)
        self._pub_scan.publish(self._scan_to_msg(data))

    # ------------------------------------------------------------------ telemetry getters
    @property
    def state(self) -> State:
        """Latest FCU state (armed, mode, connected...)."""
        with self._safe_lock:
            return self._state

    def get_pos(self) -> tuple[float, float, float]:
        """(world x, world y, height above takeoff)."""
        with self._lock:
            x, y, z = self._pos
            hz = self.home_z
        return x + self.offset_x, y + self.offset_y, z - (hz if hz is not None else 0.0)

    def get_local_pos(self) -> tuple[float, float, float]:
        """Raw MAVROS local position (x, y, z) in this drone's own frame."""
        with self._lock:
            return tuple(self._pos)

    def get_rpy(self, deg: bool = False) -> tuple[float, float, float]:
        with self._lock:
            r, p, y = self._rpy
        return (math.degrees(r), math.degrees(p), math.degrees(y)) if deg else (r, p, y)

    def get_scan(self) -> Optional[LaserScan]:
        with self._lock:
            return self._scan

    def min_dist(self, min_deg: float = -180.0, max_deg: float = 180.0) -> float:
        """Nearest valid LiDAR return between two bearings (deg, 0 = nose). inf if none / no LiDAR."""
        scan = self.get_scan()
        if scan is None:
            return float("inf")
        r = np.asarray(scan.ranges, np.float32)
        ang = np.degrees(scan.angle_min + np.arange(len(r), dtype=np.float32) * scan.angle_increment)
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max) & (ang >= min_deg) & (ang <= max_deg)
        return float(np.min(r[ok])) if np.any(ok) else float("inf")

    # ------------------------------------------------------------------ service plumbing
    def _call(self, client, req, timeout: Optional[float] = None, *, handover: bool = False):
        """Call a MAVROS service. Refused after an override, except for the handover itself."""
        if not handover:
            self.check_override()
        timeout = self.service_timeout if timeout is None else timeout
        done = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            self.log.warn(f"[{self.name}] service {client.srv_name} timed out")
            return None
        return future.result()

    def set_stream_rate(self, rate: int = 20):
        if self._stream_client.wait_for_service(timeout_sec=5.0):
            self._call(self._stream_client, StreamRate.Request(stream_id=0, message_rate=rate, on_off=True))

    # ------------------------------------------------------------------ connect
    def connect(self, timeout: float = 120.0):
        """Wait for MAVROS, the FCU heartbeat and a position; resolve the world origin; announce READY."""
        self.log.info(f"[{self.name}] connecting to MAVROS ({self.prefix})...")
        t0 = time.monotonic()
        for cli in (self._arm_client, self._mode_client, self._takeoff_client, self._land_client, self._stream_client):
            while rclpy.ok() and not cli.wait_for_service(timeout_sec=1.0):
                self.log.info(f"[{self.name}]   waiting for {cli.srv_name}...")
                self.check_override()
        while rclpy.ok() and not self.state.connected:
            self.log.info(f"[{self.name}]   waiting for FCU heartbeat...")
            time.sleep(0.5)
        self.set_stream_rate(20)
        while rclpy.ok() and not self._pose_valid:
            if time.monotonic() - t0 > timeout:
                raise MissionAbort("no local position from MAVROS")
            self.log.info(f"[{self.name}]   waiting for local position...")
            time.sleep(0.5)
        with self._lock:
            self.home_z = self._pos[2]
        if self._gps_origin:
            self._resolve_gps_origin()
        self.status = Status.READY
        self.send_event(EventType.READY, "")
        self.log.info(f"[{self.name}] connected. origin=({self.offset_x:.2f}, {self.offset_y:.2f}) "
                      f"peers={self.peer_ids} RC watchdog={'ON' if self.override_cfg.rc_required else 'DISABLED'}")

    def _resolve_gps_origin(self, seconds: float = 3.0, timeout: float = 180.0):
        lat0, lon0 = self.datum
        t0 = time.monotonic()
        offs: list[tuple[float, float]] = []
        t_fix = None
        while rclpy.ok():
            self.check_override()
            with self._lock:
                g, (lx, ly, _) = self._gps, self._pos
            if g.status.status >= 0 and math.isfinite(g.latitude) and (g.latitude or g.longitude):
                t_fix = t_fix or time.monotonic()
                e, n = gps_to_enu(g.latitude, g.longitude, lat0, lon0)
                offs.append((e - lx, n - ly))
                if time.monotonic() - t_fix >= seconds:
                    break
            elif time.monotonic() - t0 > timeout:
                raise MissionAbort("no GPS fix to place this drone in the shared world frame")
            time.sleep(0.1)
        ox = [o[0] for o in offs]
        oy = [o[1] for o in offs]
        self.offset_x, self.offset_y = float(np.mean(ox)), float(np.mean(oy))
        spread = max(float(np.std(ox)), float(np.std(oy)))
        self.log.info(f"[{self.name}] GPS origin = ({self.offset_x:.2f}, {self.offset_y:.2f}) m from the datum "
                      f"(+-{spread:.2f} m over {len(offs)} samples)")

    # ------------------------------------------------------------------ flight control
    def set_mode(self, mode: str) -> bool:
        """Request a flight mode. Returns True if the FCU accepted the request."""
        self.monitor.intend(mode)
        res = self._call(self._mode_client, SetMode.Request(custom_mode=mode.upper()))
        return bool(res and res.mode_sent)

    def _set_mode_confirmed(self, mode: str, timeout: float = 2.5, *, handover: bool = False) -> bool:
        self.monitor.intend(mode)
        client = self._mode_client_safety if handover else self._mode_client
        res = self._call(client, SetMode.Request(custom_mode=mode.upper()), timeout=timeout, handover=handover)
        return bool(res and res.mode_sent) and self._wait_mode(mode, timeout)

    def _wait_mode(self, mode: str, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (self.state.mode or "").upper() == mode.upper():
                return True
            time.sleep(0.05)
        return False

    def arm(self) -> bool:
        res = self._call(self._arm_client, CommandBool.Request(value=True))
        return bool(res and res.success)

    def disarm(self) -> bool:
        res = self._call(self._arm_client, CommandBool.Request(value=False))
        return bool(res and res.success)

    def stop(self) -> bool:
        """Emergency BRAKE (refused after an override: the pilot owns the aircraft)."""
        self.log.warn(f"[{self.name}] BRAKE")
        return self.set_mode("BRAKE")

    def takeoff(self, alt: float = 1.0, wait: bool = True, tol: float = 0.35,
                ready_timeout: float = 180.0, climb_timeout: float = 30.0) -> bool:
        """GUIDED, RC pre-arm check, arm, climb to `alt` metres above the takeoff point.

        Raises MissionAbort if anything fails (so a script cannot carry on by accident).
        Returns True when the target height is reached (wait=True) or the command was accepted.
        """
        self.check_override()
        self.status = Status.TAKEOFF
        self.set_stream_rate(20)
        t0 = time.monotonic()

        while not self._set_mode_confirmed("GUIDED", 2.5):                       # 1. GUIDED
            self.check_override()
            if not rclpy.ok() or time.monotonic() - t0 > ready_timeout:
                raise MissionAbort(f"[{self.name}] could not enter GUIDED within {ready_timeout:.0f} s")
            self.log.info(f"[{self.name}] waiting for GUIDED (position estimate not ready?)...")
            time.sleep(1.0)

        with self._lock:
            self.home_z = self._pos[2]
            z0 = self.home_z
        self._arm_with_watchdog(t0, ready_timeout)                               # 2. RC check + arm

        if not self._send_takeoff(alt, z0):                                      # 3. takeoff command
            raise MissionAbort(f"[{self.name}] takeoff command rejected")
        self.log.info(f"[{self.name}] taking off to {alt:.1f} m above the takeoff point...")
        if not wait:
            return True

        t1 = time.monotonic()                                                    # 4. wait for the climb
        while rclpy.ok() and time.monotonic() - t1 < climb_timeout:
            self.check_override()
            if abs(self.get_pos()[2] - alt) <= tol:
                self.status = Status.FLYING
                self.log.info(f"[{self.name}] hovering at {alt:.1f} m.")
                return True
            time.sleep(0.2)
        raise MissionAbort(f"[{self.name}] height {alt:.1f} m not reached in {climb_timeout:.0f} s "
                           f"(at {self.get_pos()[2]:.2f} m)")

    def _arm_with_watchdog(self, t0: float, ready_timeout: float):
        """Pre-arm RC check -> activate the watchdog -> arm. The watchdog is on BEFORE the motors spin."""
        last_print = 0.0
        while True:
            self.check_override()
            if not rclpy.ok() or time.monotonic() - t0 > ready_timeout:
                raise MissionAbort(f"[{self.name}] could not arm within {ready_timeout:.0f} s")
            now = time.monotonic()
            res = self.prearm_report()
            mode_ch = self.mode_channel
            if not res.ok:
                if now - last_print > 2.0:
                    last_print = now
                    for line in res.lines:
                        self.log.warn(f"[{self.name}] {line}")
                time.sleep(0.3)
                continue
            for line in res.lines:
                self.log.info(f"[{self.name}] {line}")
            self.monitor.activate(res.baseline, res.watch, mode_ch, self.state.mode, now)
            if self.arm() or self.state.armed:       # a slow reply can hide a successful arm
                return
            self.monitor.deactivate()                # not armed: nothing to watch yet
            self.log.info(f"[{self.name}] waiting for pre-arm checks...")
            time.sleep(1.5)

    def _climbing(self, z0: float, timeout: float, rise: float = 0.15) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.get_local_pos()[2] - z0 > rise:
                return True
            time.sleep(0.2)
        return False

    def _send_takeoff(self, alt: float, z0: float, attempts: int = 2) -> bool:
        """A slow or lost reply is OK if the drone is actually climbing; otherwise retry once."""
        for i in range(attempts):
            res = self._call(self._takeoff_client, CommandTOL.Request(altitude=float(alt)))
            if res and res.success:
                return True
            if self.state.armed and self._climbing(z0, 5.0):
                self.log.warn(f"[{self.name}] takeoff reply missing, but the drone is climbing: continuing")
                return True
            if not self.state.armed:
                return False                         # disarmed meanwhile (auto-disarm on the ground)
            self.log.warn(f"[{self.name}] takeoff not confirmed, retrying ({i + 1}/{attempts})")
        return False

    def land(self, wait: bool = True, timeout: float = 90.0) -> bool:
        """LAND; with wait=True block until the FCU disarms. False if rejected or still armed."""
        self.check_override()
        self.status = Status.LANDING
        self.monitor.intend("LAND")
        res = self._call(self._land_client, CommandTOL.Request(altitude=0.0))
        if not (res and res.success) and not self._wait_mode("LAND", 3.0):
            self.log.error(f"[{self.name}] land command rejected")
            return False
        self.log.info(f"[{self.name}] landing...")
        if not wait:
            return True
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout:
            self.check_override()
            if not self.state.armed:
                self.log.info(f"[{self.name}] landed and disarmed.")
                return True
            time.sleep(0.4)
        self.log.warn(f"[{self.name}] still armed {timeout:.0f} s after LAND")
        return False

    def land_safely(self, timeout: float = 90.0) -> bool:
        """Land if airborne and nobody has taken over. Safe to call in ANY state (use it in finally)."""
        if self.is_overridden():
            self._handover_done.wait(timeout=self.override_cfg.handover_timeout + 5.0)
            print(f"[{self.name}] override active ({self.override_reason}); mode={self.state.mode}. "
                  f"Sending no landing command.", flush=True)
            return False
        if not self.state.armed:
            return True
        try:
            if self.land(wait=True, timeout=timeout):
                return True
            if self.state.armed and self.state.mode != "LAND":
                self.set_mode("LAND")                # fallback if the land command was rejected
            print(f"[{self.name}] landing not confirmed. PILOT: be ready to take over.", flush=True)
        except ManualOverride as e:
            print(f"[{self.name}] pilot took over during landing: {e}", flush=True)
        except KeyboardInterrupt:
            print(f"[{self.name}] stopped waiting; the FCU stays in LAND mode.", flush=True)
        return False

    def goto(self, x: float, y: float, height: float, yaw: Optional[float] = None):
        """Publish ONE non-blocking position setpoint: world x, y and height above takeoff.

        Call it repeatedly (~10 Hz) to keep the target alive."""
        self.check_override()
        with self._lock:
            hz = self.home_z
            q = self._pose_msg.pose.orientation
            keep = (q.x, q.y, q.z, q.w)
        if hz is None:
            raise MissionAbort("goto() before connect()")
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x - self.offset_x)
        msg.pose.position.y = float(y - self.offset_y)
        msg.pose.position.z = float(hz + height)
        if yaw is not None:
            msg.pose.orientation = yaw_to_quat(wrap_angle(yaw))
        else:
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = keep
        self._setpoint_pub.publish(msg)

    def step_body(self, forward: float, left: float = 0.0, dz: float = 0.0, dyaw: float = 0.0,
                  max_leash: float = 2.0):
        """Move the target relative to the drone's position and heading (non-blocking)."""
        cx, cy, ch = self.get_pos()
        cyaw = self.get_rpy()[2]
        sx = forward * math.cos(cyaw) - left * math.sin(cyaw)
        sy = forward * math.sin(cyaw) + left * math.cos(cyaw)
        d = math.hypot(sx, sy)
        if d > max_leash:
            sx, sy = max_leash * sx / d, max_leash * sy / d
        self.goto(cx + sx, cy + sy, ch + dz, yaw=cyaw + dyaw)

    def move_to(self, x: float, y: float, height: float, yaw: Optional[float] = None,
                tol: float = 0.45, timeout: float = 30.0, safe_dist: float = 0.0) -> bool:
        """Blocking move to world (x, y) at `height` above takeoff. True on arrival.

        With safe_dist > 0 the drone holds and returns False if the LiDAR sees something closer
        than that within +-45 degrees of the nose."""
        t0 = time.monotonic()
        while rclpy.ok():
            self.check_override()
            if safe_dist > 0.0 and self.min_dist(-45.0, 45.0) < safe_dist:
                self.log.warn(f"[{self.name}] obstacle within {safe_dist} m: holding")
                cx, cy, ch = self.get_pos()
                self.goto(cx, cy, ch)
                return False
            self.goto(x, y, height, yaw)
            if math.dist(self.get_pos(), (x, y, height)) <= tol:
                return True
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.1)
        return False

    def wait(self, seconds: float):
        """Sleep that still honours a manual override. Use it instead of time.sleep() in missions."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            self.check_override()
            time.sleep(min(0.1, max(0.0, end - time.monotonic())))
        self.check_override()

    # ------------------------------------------------------------------ swarm: publish
    def _stamp(self):
        return self.node.get_clock().now().to_msg()

    def _publish_state(self):
        with self._lock:
            x, y, z = self._pos
            vx, vy = self._vel
            yaw = self._rpy[2]
            valid, hz = self._pose_valid, self.home_z
        st = self.state
        m = PeerState()
        m.header.stamp = self._stamp()
        m.header.frame_id = "map"
        m.drone_id = self.name
        m.seq = next(self._seq["state"])
        m.pose_valid = bool(valid)
        m.x, m.y, m.z = float(x + self.offset_x), float(y + self.offset_y), float(z)
        m.height = float(z - hz) if hz is not None else float("nan")
        m.vx, m.vy, m.yaw = float(vx), float(vy), float(yaw)
        m.armed, m.mode, m.status = bool(st.armed), st.mode or "", int(self.status)
        self._pub_state.publish(m)

    def _publish_health(self):
        """1 Hz summary of RC and watchdog for the laptop dashboard (display only)."""
        now = time.monotonic()
        recent = self.rc_snapshot(1.5)
        last = self.rc_snapshot()[-1:] if not recent else recent[-1:]
        m = Health()
        m.header.stamp = self._stamp()
        m.drone_id, m.seq = self.name, next(self._seq["health"])
        m.fcu_connected = bool(self.state.connected)
        m.rc_hz = float(len(recent) / 1.5)
        m.rc_age = float(now - last[0][0]) if last else -1.0
        ch = last[0][1] if last else ()
        m.ch1 = int(ch[0]) if len(ch) > 0 and 0 <= ch[0] <= 65535 else 0
        m.ch2 = int(ch[1]) if len(ch) > 1 and 0 <= ch[1] <= 65535 else 0
        m.rc_watched = bool(self.override_cfg.rc_required)
        res = self.prearm_report()
        m.prearm_ok = bool(res.ok)
        problems = [line[len("PROBLEM: "):] for line in res.lines if line.startswith("PROBLEM: ")]
        m.prearm_problem = problems[0] if problems else ""
        m.watchdog_active = bool(self.monitor.active)
        m.overridden = self.is_overridden()
        m.override_reason = self.override_reason or ""
        m.scan_lag = float(self.scan_lag)
        m.scans_dropped = int(self.scans_dropped)
        try:
            m.cpu_load = float(os.getloadavg()[0])
        except OSError:
            m.cpu_load = -1.0
        self._pub_health.publish(m)

    def _scan_to_msg(self, d: ScanData) -> ScanFrame:
        m = ScanFrame()
        m.header.stamp = self._stamp()
        m.header.frame_id = "map"
        m.drone_id, m.seq = d.drone_id, d.seq
        m.x, m.y, m.z, m.roll, m.pitch, m.yaw = d.x, d.y, d.z, d.roll, d.pitch, d.yaw
        m.angle_min, m.angle_increment = d.angle_min, d.angle_increment
        m.range_min, m.range_max = d.range_min, d.range_max
        m.ranges_mm = encode_ranges(d.ranges).tolist()
        return m

    def publish_claim(self, goal: Optional[tuple[float, float]], cost: float = 0.0, size: int = 0,
                      path: Optional[np.ndarray] = None, committed_for: float = 0.0):
        """Tell peers which frontier this drone is going for (goal=None: nothing to explore)."""
        m = Claim()
        m.header.stamp = self._stamp()
        m.header.frame_id = "map"
        m.drone_id, m.seq = self.name, next(self._seq["claim"])
        m.has_goal = goal is not None
        m.goal_x, m.goal_y = (float(goal[0]), float(goal[1])) if goal is not None else (0.0, 0.0)
        m.cost, m.frontier_size = float(cost), int(size)
        m.committed_for = float(committed_for)
        m.path_xy = [] if path is None else [float(v) for v in np.asarray(path, float).ravel()]
        if self.share:
            self._pub_claim.publish(m)

    def send_event(self, kind: EventType, detail: str = ""):
        m = Event()
        m.header.stamp = self._stamp()
        m.header.frame_id = "map"
        m.drone_id, m.seq, m.type, m.detail = self.name, next(self._seq["event"]), int(kind), detail
        if self.share:
            self._pub_event.publish(m)

    # ------------------------------------------------------------------ swarm: receive
    def _on_peer_state(self, msg: PeerState):
        self.peers.update(msg, time.monotonic())

    def _on_peer_scan(self, msg: ScanFrame):
        self._scan_q.append(ScanData(
            msg.drone_id, int(msg.seq), msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw,
            msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            decode_ranges(msg.ranges_mm), own=False))

    def _on_peer_claim(self, msg: Claim):
        path = np.asarray(msg.path_xy, float).reshape(-1, 2) if len(msg.path_xy) >= 2 else np.zeros((0, 2))
        info = ClaimInfo(msg.drone_id, bool(msg.has_goal),
                         (msg.goal_x, msg.goal_y) if msg.has_goal else None,
                         float(msg.cost), int(msg.frontier_size), path, time.monotonic(),
                         float(msg.committed_for))
        with self._claims_lock:
            self._claims[msg.drone_id] = info

    def _on_peer_event(self, msg: Event):
        self._peer_events.append((msg.drone_id, int(msg.type), msg.detail))
        if msg.type in (Event.TYPE_OVERRIDE, Event.TYPE_ABORT):
            self.log.warn(f"[{self.name}] peer {msg.drone_id}: {EventType(msg.type).name} {msg.detail}")

    # ------------------------------------------------------------------ swarm: public
    def drain_scans(self) -> list[ScanData]:
        """All scans (own and peers') received since the last call, oldest first."""
        out = []
        while True:
            try:
                out.append(self._scan_q.popleft())
            except IndexError:
                return out

    def peer_claims(self, max_age: float = 3.0) -> list[ClaimInfo]:
        now = time.monotonic()
        with self._claims_lock:
            return [c for c in self._claims.values() if now - c.rx <= max_age]

    def pop_peer_events(self) -> list[tuple[str, int, str]]:
        out = []
        while True:
            try:
                out.append(self._peer_events.popleft())
            except IndexError:
                return out

    def wait_for_peers(self, min_status: Status = Status.READY, timeout: float = 180.0):
        """Barrier: block until EVERY peer is heard from recently and is READY, TAKING OFF or FLYING.

        A peer that is FAULT, OVERRIDDEN or DONE does not count. Uses the 10 Hz state messages,
        so a drone started late is seen at once."""
        t0 = time.monotonic()
        last = 0.0
        while rclpy.ok():
            self.check_override()
            fresh = {p.drone_id: p for p in self.peers.fresh(self.link.peer_timeout)}
            ok = {int(st) for st in (Status.READY, Status.TAKEOFF, Status.FLYING) if st >= min_status}
            missing = [pid for pid in self.peer_ids
                       if pid not in fresh or fresh[pid].status not in ok]   # FAULT / OVERRIDDEN / DONE never count
            if not missing:
                return
            if time.monotonic() - t0 > timeout:
                raise MissionAbort(f"peers not {min_status.name} after {timeout:.0f} s: {missing}")
            if time.monotonic() - last > 3.0:
                last = time.monotonic()
                self.log.info(f"[{self.name}] waiting for peers: {missing}")
            time.sleep(0.2)

    # ------------------------------------------------------------------ shutdown
    def close(self):
        self._closing.set()
        for ex in (self._exec, self._sexec):
            try:
                ex.shutdown()
            except Exception:
                pass
        for n in (self.node, self._snode):
            try:
                n.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


# =============================================================================
# 7. RUN_MISSION
# =============================================================================
def run_mission(mission: Callable[[Drone], None], args: Optional[argparse.Namespace] = None,
                name: str = "drone0", **drone_kwargs) -> int:
    """Run `mission(drone)` with all the safety scaffolding. Returns 0 on success.

      run_mission(mission, args)            # args from mission_parser(): --id, --num-drones, --no-rc
      run_mission(mission, name="drone0")   # quick single-drone test, no arguments

    Works out the drone's name, its peers and its place in the shared world frame by itself
    (sim: from what sim.launch.py spawned; real drone: GPS + the datum in swarm.yaml), so the
    same mission file runs unchanged in Gazebo and on the real drones.

    Always, whatever happens:
      pilot override        -> the mission stops; NOTHING more is sent (except the handover itself)
      Ctrl+C / MissionAbort -> LAND and wait for disarm
      any Python error      -> print the traceback, LAND and wait for disarm
      mission returns       -> LAND and wait for disarm
    drone_kwargs go to Drone(...) and override the automatic values: peers=, origin=, datum=,
    override=, link=...
    """
    if args is not None:
        if not 0 <= args.id < args.num_drones:
            raise SystemExit(f"--id must be between 0 and {args.num_drones - 1}")
        name = f"drone{args.id}"
        drone_kwargs.setdefault("peers", [f"drone{i}" for i in range(args.num_drones)])
        if args.no_rc:
            print("!" * 60 + "\n RC monitoring DISABLED (--no-rc): ONLY for simulation!\n" + "!" * 60)
            drone_kwargs.setdefault("override", OverrideConfig(rc_required=False))
    if "origin" not in drone_kwargs:
        digits = "".join(ch for ch in name if ch.isdigit())
        drone_kwargs.update(_auto_placement(int(digits) if digits else 0))
    drone = Drone(name, **drone_kwargs)
    code = 0
    try:
        drone.connect()
        mission(drone)
        drone.send_event(EventType.DONE, "")
        drone.status = Status.DONE
    except ManualOverride as e:
        print(f"\n[{name}] MANUAL OVERRIDE: {e}", flush=True)
        code = 2
    except MissionAbort as e:
        print(f"\n[{name}] ABORT: {e}", flush=True)
        drone.status = Status.FAULT
        try:
            drone.send_event(EventType.ABORT, str(e))
        except Exception:
            pass
        code = 1
    except KeyboardInterrupt:
        print(f"\n[{name}] interrupted by user.", flush=True)
        code = 130
    except Exception:
        print()
        traceback.print_exc()
        drone.status = Status.FAULT
        code = 1
    finally:
        try:
            drone.land_safely()
            # landing sets LANDING; leave peers / the dashboard with the real final status
            drone.status = {0: Status.DONE, 2: Status.OVERRIDDEN}.get(code, Status.FAULT)
            if drone.share:
                drone._publish_state()
                drone._publish_health()
        except Exception:
            pass
        finally:
            drone.close()
    return code


# =============================================================================
# 8. COMMAND-LINE ARGUMENTS
# =============================================================================
def mission_parser(description: Optional[str] = None) -> argparse.ArgumentParser:
    """An argparse parser that already has the GENERIC arguments every mission needs:

      --id N            this process flies drone<N>                       (default 0)
      --num-drones N    the swarm is drone0 .. drone<N-1>                 (required)
      --no-rc           SIM ONLY: do not watch the RC sticks / switches

    Add your mission's own arguments with parser.add_argument(...) as usual, then
    args = parser.parse_args() and run_mission(mission, args). `-h` lists both groups."""
    p = argparse.ArgumentParser(description=description,
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p._optionals.title = "this mission's arguments"
    g = p.add_argument_group("generic arguments (every mission)")
    g.add_argument("--id", type=int, default=0, help="this process flies drone<ID>")
    g.add_argument("--num-drones", type=int, required=True, help="swarm size: drone0 .. drone<N-1>")
    g.add_argument("--no-rc", action="store_true", help="SIM ONLY: do not watch the RC sticks / switches")
    p._action_groups.remove(g)                       # list the generic group first in -h
    p._action_groups.insert(1, g)
    return p