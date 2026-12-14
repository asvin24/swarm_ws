# Older mission scripts

In these scripts, **one script controls every drone**. They use the older API, [`drone_api.py`](../docs/api_legacy.md), and still work.

> **For new work, use [`decentralised/`](decentralised/README.md)**, where each drone runs its own script.

**Contents:** [Scripts](#scripts) · [Running a script](#running-a-script) · [Safety](#safety) · [`takeoff_land.py`](#takeoff_landpy) · [`teleop.py`](#teleoppy) · [`square.py`](#squarepy) · [`boilerplate_gps.py`](#boilerplate_gpspy) · [`boilerplate_auto.py`](#boilerplate_autopy) · [`circle_swarm.py`](#circle_swarmpy) · [`frontier_explore.py`](#frontier_explorepy) · [`mission_utils.py`](#mission_utilspy)

## Scripts

| Script | What it does | Drones | Needs LiDAR |
|---|---|---|---|
| `takeoff_land.py` | Take off, hover, land | 1 | No |
| `teleop.py` | Fly with the keyboard | 1 | No (use `--no-map`) |
| `square.py` | Fly a 10 m square | 1 | No |
| `boilerplate_gps.py` | Template: fly a list of waypoints | 1 | No |
| `boilerplate_auto.py` | Template: wander and avoid obstacles | 1 | **Yes** |
| `circle_swarm.py` | Fly around one circle together | 2 or more | No |
| `frontier_explore.py` | Explore and map the maze together | 1 or more | **Yes** |
| `mission_utils.py` | Helper functions, not a mission | | |

## Running a script

```bash
# Terminal 1: simulation, or real.launch.py on a real drone
ros2 launch swarm sim.launch.py

# Terminal 2
cd ~/ardupilot_ws/src/swarm_ws/mission
python3 takeoff_land.py
```

Use the default shared mode of the simulation, not isolated mode. For setup and problems, see [setup_and_launch.md](../docs/setup_and_launch.md); for real drones, the [flight checklist](../docs/flight_checklist.md).

## Safety

| What happens | What the script does |
|---|---|
| Pilot moves roll or pitch | Switches to LOITER and stops sending commands |
| Pilot flips the mode switch | Stops sending commands; the pilot's mode is kept |
| Ctrl+C, the mission ends, or an error | Lands |

With several drones, a pilot override on one leaves that drone with its pilot and lands the others.

- In LOITER, a low throttle stick means descend. Have the throttle at mid before taking over.
- Unlike the decentralised missions, these scripts do **not** land when the RC signal is lost.

---

## `takeoff_land.py`

The first thing to fly on a new drone.

```bash
python3 takeoff_land.py --alt 3 --hover 30
```

| Argument | Default | Meaning |
|---|---|---|
| `--name` | `drone0` | Which drone |
| `--alt` | `1.0` | Hover height above takeoff (m) |
| `--hover` | `10` | Hover time (s) |

## `teleop.py`

```bash
python3 teleop.py --max-alt 1.3                                  # maze: stay below the walls
python3 teleop.py --alt 3 --min-alt 2 --max-alt 8 --no-map       # outdoors, no LiDAR
```

| Key | Action |
|---|---|
| `W` / `S` | Forward / backward 0.5 m |
| `A` / `D` | Left / right 0.5 m |
| `Q` / `E` | Turn left / right about 5° |
| `R` / `F` | Up / down 0.2 m |
| `Space` | Stop and hold position |
| `L`, `Esc` or Ctrl+C | Land and exit |

| Argument | Default | Meaning |
|---|---|---|
| `--name` | `drone0` | Which drone |
| `--alt` | `1.0` | Takeoff height (m) |
| `--min-alt` / `--max-alt` | `0.5` / `1.8` | Height limits for `R` and `F` (m) |
| `--no-map` | off | Turn off LiDAR mapping |

The maze walls are 1.48 m high, so the default `--max-alt` lets the drone climb above them.

## `square.py`

Flies a 10 m square at 1.2 m and lands. It has no arguments: edit `ALT` and `SIDE` at the top of the file. Corners are relative to the takeoff point (x = East, y = North).

## `boilerplate_gps.py`

A template that flies a list of waypoints. Edit the values at the top of the file:

| Value | Default | Meaning |
|---|---|---|
| `WAYPOINTS` | 5 m square | List of `(forward, left)` points (m) |
| `FLIGHT_ALT` | `3.0` | Flight height (m) |
| `ARRIVE_TOL` | `0.8` | Distance at which a point counts as reached (m) |
| `LEG_TIMEOUT` | `40` | Stop and land if a point takes longer than this (s) |
| `HOLD_AT_WP` | `2` | Hover time at each point (s) |
| `MAX_RADIUS` | `15` | Refuses to start if a point is further away than this (m) |

```python
WAYPOINTS = [
    (5.0, 0.0),   # 5 m ahead
    (5.0, 5.0),   # then 5 m to the left
    (0.0, 0.0),   # back to the start
]
```

"Forward" is where the **nose points at takeoff**, so aim the drone before starting.

## `boilerplate_auto.py`

A template for reacting to the LiDAR: fly forward while the way is clear, otherwise turn to the more open side. It runs until you press Ctrl+C.

> **Never run it without a LiDAR.** With no LiDAR data, the path always looks clear and the drone keeps flying forward.

To change the behaviour, replace `compute_command()`, which returns `(forward_m, left_m, turn_rad)`. Height and safety distances are at the top of the file.

---

## `circle_swarm.py`

Drones spread out evenly around one circle, fly around it together, and land.

```bash
ros2 launch swarm sim.launch.py num_drones:=2 y_spacing:=1.0
python3 circle_swarm.py                                  # asks for each setting
python3 circle_swarm.py --radius 6 --laps 1              # uses options, asks nothing
python3 circle_swarm.py -y                               # uses the defaults, asks nothing
```

| Argument | Default | Meaning |
|---|---|---|
| `--num-drones` | `2` | Must match the launch |
| `--spacing` | `1.0` | Must match the launch `y_spacing` (m) |
| `--alt` | `5.0` | Flight height (m) |
| `--alt-step` | `0` | Extra height for each next drone (m). Use `1.0` with 3 or more drones |
| `--radius` | `5.0` | Circle radius (m) |
| `--speed` | `1.5` | Speed (m/s), up to 5 |
| `--laps` | `2` | Number of laps |
| `--direction` | `ccw` | `ccw` or `cw` |
| `--min-sep` | `2.0` | Land everyone if two drones get closer than this (m) |
| `--names` | | Choose drones by name, instead of `--num-drones` |
| `-i` / `-y` | | Always ask / never ask |

On real drones, place them exactly `--spacing` metres apart in a line towards North.

## `frontier_explore.py`

One script explores the maze with several drones and builds one shared map, shown in RViz. The newer version is [`explore_agent.py`](decentralised/explore.md).

> **Simulation only.** It relies on near-perfect positions. GPS error on real drones would distort the map.

**Use 2 drones.** Three overloaded a 14 GB laptop.

```bash
# 1. Clear leftovers from earlier runs
cd ~/ardupilot_ws/src/swarm_ws
./swarm/scripts/stop.bash --sim --force

# 2. Terminal 1: wait for "EKF3 IMU0 is using GPS" from both drones (1 to 1.5 minutes)
ros2 launch swarm sim.launch.py world:=maze num_drones:=2 y_spacing:=1.0

# 3. Terminal 2
cd ~/ardupilot_ws/src/swarm_ws/mission
python3 frontier_explore.py --num-drones 2 --spacing 1.0

# 4. Terminal 3: once both drones are in the air
rviz2 --ros-args -p use_sim_time:=true
```

When it finishes or is stopped, the map is saved as `explore_map.pgm` and `.yaml`.

**RViz:** set the Fixed Frame to `map`, then choose **Add → By topic**:

| Topic | Type | Shows |
|---|---|---|
| `/map` | Map | The map so far |
| `/exploration/markers` | MarkerArray | Frontiers (orange) and goals |
| `/drone0/trail` | Path | Where the drone has been |
| `/drone0/plan` | Path | Where it is going |
| `/drone0/scan` | LaserScan | Live LiDAR. Set Reliability to *Best Effort* |

Repeat the last three for `drone1`. For a view from above, set the Views type to *TopDownOrtho*.

| Argument | Default | Meaning |
|---|---|---|
| `--num-drones` | `3` | Must match the launch. **Pass `2`** |
| `--spacing` | `1.0` | Must match the launch `y_spacing` (m) |
| `--alt` / `--alt-step` | `0.8` / `0.2` | Height of drone 0, and extra height for each next drone (m) |
| `--range` | `5.0` | LiDAR range used for mapping (m) |
| `--res` | `0.1` | Map cell size (m) |
| `--bounds` | `-6 16 -6 18` | Map area `XMIN XMAX YMIN YMAX` (m) |
| `--lookahead` | `0.9` | How far ahead on the path to aim (m) |
| `--time-limit` | `900` | Land after this long (s) |
| `--save` | `explore_map` | Name of the saved map |

---

## `mission_utils.py`

Helpers for scripts that control several drones.

| Function | What it does |
|---|---|
| `takeoff_all(drones, heights)` | Takes off every drone and returns each one's target z |
| `fly_to(drones, targets, ...)` | Flies each drone to its target and waits for all of them |
| `land_all_safely(drones)` | Lands every drone the pilot has not taken over. Use it in `finally:` |
| `send_world(d, x, y, z, yaw)` | Sends one target in the world frame |
| `world_pos(d)`, `min_separation(drones)` | Position, and smallest distance between drones |
| `check_all(drones)` | Stops the mission if any drone was overridden |
| `ask(...)`, `confirm(...)` | Ask the user for settings |

Targets are `(world_x, world_y, local_z, yaw)`. For a height above takeoff, use `drone.home[2] + height`. A yaw of `None` keeps the current heading.

```python
from swarm.drone_api import Swarm, ManualOverride
from mission_utils import MissionAbort, takeoff_all, fly_to, land_all_safely

swarm = Swarm(names=["drone0", "drone1"], spacing=1.0, mapping=False)
d0, d1 = swarm["drone0"], swarm["drone1"]
try:
    swarm.connect_all()
    z0, z1 = takeoff_all([d0, d1], [5.0, 5.0])

    # Move only drone1, while still watching drone0
    fly_to([d1], [(4.0, 1.0, z1, None)], watch=[d0], min_sep=2.0)
except (ManualOverride, MissionAbort, KeyboardInterrupt) as e:
    print(f"Stopping: {e}")
finally:
    land_all_safely([d0, d1])
    swarm.close()
```

- **Create the `Swarm` with every spawned drone, in order**, even if you move only one. Otherwise the world positions are wrong.
- **List the drones you are not moving in `watch`**, so overrides and separation are still checked.
- **Land every drone in `finally:`**, not just the ones you moved.
