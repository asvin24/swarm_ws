# API reference: `drone_api_new.py`

The current API, used by every script in [`mission/decentralised/`](../mission/decentralised/README.md). The older `drone_api.py` is described in [api_legacy.md](api_legacy.md).

One drone per process. A mission script imports **only** this file (plus `explore_lib.py`, next to the missions, for mapping) and never imports another mission script.

```python
from swarm.drone_api_new import mission_parser, run_mission

parser = mission_parser("Take off, hover, land")       # generic: --id, --num-drones, --no-rc
parser.add_argument("--alt", type=float, default=1.0, help="hover height above the takeoff point (m)")
args = parser.parse_args()

ALT = args.alt


def mission(drone):                      # <- the part you edit
    drone.wait_for_peers()
    drone.takeoff(ALT)                   # metres above the takeoff point
    drone.move_to(5.0, 0.0, ALT)         # world x, y and height above takeoff


if __name__ == "__main__":
    run_mission(mission, args)           # connect, placement, safety, landing: all handled
```
A step-by-step template showing how to read position, heading, mode, LiDAR, swarm scans and other drones: [`boilerplate.py`](../mission/decentralised/boilerplate.py).

## Contents
1. [Concepts](#concepts): frames, heights, override
2. [`run_mission`](#run_mission) and [`mission_parser`](#mission_parser)
3. [`Drone`](#drone): constructor, telemetry, flight control, safety, swarm
4. [`OverrideConfig`](#overrideconfig) and [`LinkConfig`](#linkconfig)
5. [Exceptions and enums](#exceptions-and-enums)
6. [Data classes](#data-classes): `PeerInfo`, `PeerTable`, `ClaimInfo`, `ScanData`
7. [`OverrideMonitor`](#overridemonitor) (the pure logic behind the watchdog)
8. [Messages](#messages-swarm_msgs)

---

## Concepts

**World frame.** ENU metres (x = East, y = North), shared by all drones: `world = local position + origin`. `run_mission` sets each drone's origin by itself, so mission files never deal with it and run unchanged in Gazebo and on real drones: in sim it is the spawn position `(0, id × spacing)`, read from what `sim.launch.py` really spawned; on real drones (`SWARM_REAL_HW=1`) it is the drone's GPS position relative to `real: datum: [lat, lon]` in `swarm.yaml` (same file on every drone). Positions you pass to or get from the API are in the world frame. Peers broadcast world positions, so nobody needs another drone's origin.

**Heights.** Every `height` argument or return value is **metres above the takeoff point**. The API adds the ground reading internally (`home_z`), so a barometer that does not read 0 on the ground does not matter.

**Manual override.** The safety pilot always wins. See [Safety](#safety).

**Threads.** `Drone` spins its ROS nodes in background threads. Your mission code runs in the main thread and calls the blocking methods below.

---

## `run_mission`

```python
run_mission(mission, args)                  # args from mission_parser().parse_args()
run_mission(mission, name="drone0")         # quick single-drone test without arguments
```
Works out the drone's name (`drone<--id>`), its peers (`--num-drones`), its place in the world frame (see [Concepts](#concepts)) and the RC watchdog (`--no-rc`), creates the `Drone`, calls `connect()`, runs `mission(drone)`, then **always** lands (unless a pilot has taken over) and shuts down. Returns:

| Event | What happens | Return code |
|---|---|---|
| `mission` returns | LAND, wait for disarm | 0 |
| `MissionAbort` (failed takeoff, timeout...) | print, tell peers, LAND | 1 |
| any other Python exception | print traceback, LAND | 1 |
| `ManualOverride` | print, send nothing more | 2 |
| Ctrl+C | LAND | 130 |

Extra keyword arguments go to `Drone(...)` and replace the automatic values (e.g. `link=LinkConfig(scan_hz=2)`, `override=OverrideConfig(mode_channel=6)`, `origin=(0.0, 0.0)`).

## `mission_parser`

```python
parser = mission_parser(description)        # an argparse.ArgumentParser
parser.add_argument("--alt", type=float, default=1.0, help="...")   # your own, plain argparse
args = parser.parse_args()
```
The parser already holds the **generic** arguments; `-h` lists them first, then the mission's own:

| Generic argument | Default | Meaning |
|---|---|---|
| `--id N` | 0 | this process flies `drone<N>` |
| `--num-drones N` | required | swarm size: `drone0 .. drone<N-1>`; they wait for each other |
| `--no-rc` | off | SIM ONLY: RC monitoring off |

Copy each argument into a plainly named variable (`ALT = args.alt`) at the top of the script: the mission reads better.

`is_real_hardware()` tells you which platform you are on (`SWARM_REAL_HW=1`), should a mission ever need it.

---

## `Drone`

```python
Drone(name="drone0", *, peers=None, origin=(0.0, 0.0), datum=None, sim_time=None, share=True,
      mavros_prefix=None, override=None, link=None, service_timeout=10.0, on_override=None)
```

| Argument | Meaning |
|---|---|
| `name` | Namespace; MAVROS is expected at `/<name>/mavros`, the LiDAR at `/<name>/scan`. |
| `peers` | Ids of **all** drones in the swarm, e.g. `["drone0","drone1","drone2"]`. Your own id is skipped. |
| `origin` | `(x, y)` of this drone's local origin in the world frame, or `"gps"` (needs `datum`). |
| `datum` | `(lat, lon)` shared reference point, used with `origin="gps"`. Averaged over ~3 s of GPS at `connect()`. |
| `sim_time` | `None` = simulation unless `SWARM_REAL_HW=1` is exported. |
| `share` | Publish own state / scans and listen to peers. `False` for tools that only observe. |
| `override`, `link` | [`OverrideConfig`](#overrideconfig), [`LinkConfig`](#linkconfig). Defaults are safe. |
| `on_override` | Optional `callback(reason: str)` run in the handover thread after an override. |

Use as a context manager (`with Drone(...) as drone:`) if you do not use `run_mission`; it closes the nodes on exit but does **not** land.

### Connecting

| Method | Does |
|---|---|
| `connect(timeout=120)` | Waits for MAVROS services, the FCU heartbeat and a position; sets the 20 Hz stream; resolves the GPS origin if requested; reads `FLTMODE_CH`; announces `READY` to peers. |
| `close()` | Stops threads and nodes. `run_mission` calls it. |

### Telemetry

| Member | Returns |
|---|---|
| `get_pos()` | `(world x, world y, height above takeoff)` |
| `get_local_pos()` | Raw MAVROS local `(x, y, z)` in this drone's own frame |
| `get_rpy(deg=False)` | `(roll, pitch, yaw)` |
| `get_scan()` | Latest `LaserScan` or `None` |
| `min_dist(min_deg=-180, max_deg=180)` | Nearest valid LiDAR return in a bearing window (0° = nose), `inf` if none |
| `state` | Latest MAVROS `State` (`.armed`, `.mode`, `.connected`) |
| `status` | What this drone tells its peers ([`Status`](#exceptions-and-enums)) |
| `home_z` | Local z of the ground at takeoff |
| `name`, `offset_x`, `offset_y`, `peer_ids` | Identity and origin |

### Flight control

All of these raise `ManualOverride` once a pilot has taken over.

| Method | Does |
|---|---|
| `takeoff(alt=1.0, wait=True, tol=0.35, ready_timeout=180, climb_timeout=30)` | GUIDED, **RC pre-arm check**, activate the watchdog, arm, climb `alt` m above the takeoff point. Raises `MissionAbort` on any failure. |
| `land(wait=True, timeout=90)` | LAND; with `wait`, blocks until the FCU disarms. `False` if rejected or still armed. |
| `land_safely(timeout=90)` | Land if airborne and nobody has taken over; safe in **any** state. For `finally:` blocks. |
| `goto(x, y, height, yaw=None)` | Publish **one** non-blocking setpoint. Call it at ~10 Hz. `yaw=None` keeps the heading. |
| `move_to(x, y, height, yaw=None, tol=0.45, timeout=30, safe_dist=0.0)` | Blocking move. `True` on arrival. With `safe_dist > 0` it holds and returns `False` if the LiDAR sees something closer within ±45° of the nose. |
| `step_body(forward, left=0, dz=0, dyaw=0, max_leash=2)` | Non-blocking target relative to the drone's own position and heading. |
| `wait(seconds)` | Sleep that still notices an override. **Use instead of `time.sleep()`.** |
| `set_mode(mode)` | Request a flight mode (the watchdog knows it was you). |
| `arm()`, `disarm()`, `stop()` | Raw arming; `stop()` = BRAKE. |
| `set_stream_rate(rate=20)` | MAVLink stream rate. |

### Safety

The watchdog runs in its own ROS node and thread, plus a plain Python thread on the monotonic clock. Nothing a mission does can delay it. Any **one** of these triggers an override:

| Trigger (`kind`) | When | What the drone does |
|---|---|---|
| `pilot_input` | RC **channel 1 or 2** (roll, pitch) moves away from its pre-arm baseline. Throttle, yaw and switches never trigger | Switch to LOITER (retries POSHOLD, BRAKE for up to 30 s) |
| `mode_switch` | *Optional extra:* only if you set `mode_channel`, that RC channel changes position | Nothing; the pilot's mode stays |
| `mode_change` | The FCU mode (from MAVROS `/state`) changes to something this script did not request, e.g. the pilot flips the mode switch. **No mode channel needed** | Nothing; that mode stays |
| `rc_lost` | No `rc/in` for 0.5 s, or invalid values (0, 65535, outside 800-2200) | **LAND** |
| `fcu_link` | No FCU state for 2.5 s, or MAVROS reports disconnected | Nothing can be sent; the FCU's own failsafe applies |

After an override: the flag is **latched** (restart the script to fly again). Every command raises `ManualOverride`, including `set_mode`, `arm` and `stop`. The event is logged to `override_<name>.log`, published on `/<name>/manual_override`, and announced to peers.

**Before arming**, `takeoff()` refuses unless RC arrives at 5 Hz or more, ch 1 and 2 are within ±80 µs of 1500 and stable. (Throttle, yaw and the other channels are not checked.) It prints what to fix and keeps waiting.

| Method | Does |
|---|---|
| `is_overridden()` | `True` once a pilot has taken over |
| `override_reason` | `"kind: text"` or `None` |
| `check_override()` | Raises `ManualOverride` if overridden |
| `rc_snapshot(window=None)` | Recent `[(monotonic_time, channels), ...]` |
| `prearm_report()` | The pre-arm RC check on the latest samples, without arming |
| `monitor` | The underlying [`OverrideMonitor`](#overridemonitor) |

### Swarm

Each drone publishes `/swarm/<id>/{state,scan,claim,event,health}` and subscribes to every peer's, except `health`, which is only for the dashboard. See [Messages](#messages-swarm_msgs).

| Member | Does |
|---|---|
| `peers` | [`PeerTable`](#data-classes) of the latest state per peer |
| `wait_for_peers(min_status=Status.READY, timeout=180)` | Barrier: every peer heard from recently with at least that status |
| `drain_scans()` | All scans received since the last call (own **and** peers'), as [`ScanData`](#data-classes), oldest first |
| `publish_claim(goal, cost=0, size=0, path=None, committed_for=0)` | Tell peers which frontier you are going for (`goal=None`: nothing to explore). `committed_for` is how long you have held this goal (s) |
| `peer_claims(max_age=3.0)` | Latest [`ClaimInfo`](#data-classes) per peer |
| `send_event(kind, detail="")` | `EventType.READY / OVERRIDE / ABORT / DONE` |
| `pop_peer_events()` | `[(drone_id, type, detail), ...]` since the last call |

Peer data older than `LinkConfig.peer_timeout` is **stale**: check `PeerInfo.age()` before trusting a position.

---

## `OverrideConfig`

| Field | Default | Meaning |
|---|---|---|
| `rc_required` | `True` | `False` = do **not** watch RC (simulation without a transmitter only; prints a banner) |
| `monitored` | `(1, 2)` | RC channels whose movement hands control to the pilot |
| `ignore` | `()` | Extra `monitored` channels you accept not watching |
| `mode_channel` | `None` | Optional extra: also watch this RC channel as the mode switch. A mode change is always caught from `/state` |
| `stick_channels` | `(1,2)` | Treated as analog sticks (finer deadband) |
| `centred_channels` | `(1,2)` | Must rest near 1500 before arming |
| `stick_deadband` / `stick_instant` | 50 / 250 µs | Movement beyond the deadband for `confirm_samples` samples triggers; beyond `instant` triggers on one sample |
| `aux_deadband` / `aux_instant` | 100 / 400 µs | Same for switches and pots |
| `confirm_samples` | 2 | Consecutive samples beyond the deadband |
| `rc_timeout` | 0.5 s | Silence that means RC lost |
| `state_timeout` | 2.5 s | Silence that means FCU link lost |
| `prearm_*` | | Rate, centring and stability limits of the pre-arm check |
| `handover_modes` | LOITER, POSHOLD, BRAKE | Tried in order after a `pilot_input` override |
| `handover_timeout` | 30 s | How long the handover keeps retrying |

## `LinkConfig`

| Field | Default | Meaning |
|---|---|---|
| `state_hz`, `scan_hz` | 10, 5 | Publish rates |
| `scan_max_tilt` | 0.12 rad | Scans taken while tilted more are not shared |
| `peer_timeout` | 1.5 s | Older than this = stale |
| `drop` | 0.0 | **Testing:** probability of dropping each *received* message |
| `delay` | 0.0 | **Testing:** mean extra delay (s) on each *received* message |

---

## Exceptions and enums

| Name | Notes |
|---|---|
| `ManualOverride(BaseException)` | The pilot took over (or RC / FCU link was lost). Derives from `BaseException` so that a beginner's `except Exception:` **cannot** swallow it. |
| `MissionAbort(Exception)` | Failed takeoff, timeout, peer problems. `run_mission` lands. |
| `Status` | `INIT, READY, TAKEOFF, FLYING, DONE, LANDING, OVERRIDDEN, FAULT`; set automatically, shown to peers. |
| `EventType` | `READY, OVERRIDE, ABORT, DONE` |

## Data classes

| Class | Fields / methods |
|---|---|
| `PeerInfo` | `drone_id, x, y, z, height, vx, vy, yaw, pose_valid, armed, mode, status, seq, lost, rx`; `age()` |
| `PeerTable` | `get(id)`, `all()`, `fresh(max_age)`, `positions(max_age)` |
| `ClaimInfo` | `drone_id, has_goal, goal, cost, size, path (N×2), rx, committed_for` |
| `ScanData` | `drone_id, seq, x, y, z, roll, pitch, yaw, angle_min, angle_increment, range_min, range_max, ranges, own` (world pose at scan time; `ranges` float32 m, `inf` = no return, `nan` = invalid) |

Helpers: `quat_to_euler`, `yaw_to_quat`, `wrap_angle`, `gps_to_enu`, `encode_ranges`, `decode_ranges`, `mode_switch_bucket`.

---

## `OverrideMonitor`

Pure Python, no ROS, fully unit-tested (`swarm/test`). You normally never touch it. `override_check.py` runs a private copy to show what would trigger.

| Method | Does |
|---|---|
| `prearm_check(samples, mode_channel, now)` | Returns `PrearmResult(ok, baseline, watch, lines)` |
| `activate(baseline, watch, mode_channel, mode, now)` / `deactivate()` | Start / stop watching |
| `intend(mode)` | The script is about to request this mode: not an override |
| `on_rc(channels, now)`, `on_state(mode, connected, armed, now)`, `tick(now)` | Inputs. Each returns a `Trigger(kind, text)` the first time, then `None`. |
| `trigger` | The latched first trigger, or `None` |

---

## Messages (`swarm_msgs`)

| Topic | Type | Rate | Content |
|---|---|---|---|
| `/swarm/<id>/state` | `PeerState` | 10 Hz, best-effort | world pose, height, velocity, yaw, armed, mode, status, `seq` |
| `/swarm/<id>/scan` | `ScanFrame` | 5 Hz, best-effort | LiDAR ranges (uint16 mm) + pose at scan time |
| `/swarm/<id>/claim` | `Claim` | on change, best-effort | current goal, cost, how long it has been held, next ~3 m of path |
| `/swarm/<id>/event` | `Event` | rare, reliable + latched | `READY, OVERRIDE, ABORT, DONE` |
| `/swarm/<id>/health` | `Health` | 1 Hz, best-effort | RC rate and values, pre-arm result, watchdog and override state, CPU load, scan delay. For display only |

Every field is explained in the files in [`swarm_msgs/msg/`](../swarm_msgs/msg/).

Peers use these to *inform*; **no safety decision depends on the network**.