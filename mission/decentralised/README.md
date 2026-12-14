# Decentralised missions

Each drone runs its own copy of the script and decides for itself. Drones share their position, scans and goals over `/swarm/*`; no drone commands another.

**Contents:** [Scripts](#scripts) · [Running a mission](#running-a-mission) · [Arguments](#arguments) · [`takeoff_land.py`](#takeoff_landpy) · [`rectangle.py`](#rectanglepy) · [`explore_agent.py`](#explore_agentpy) · [Tools](#tools) · [Writing your own](#writing-your-own-mission)

## Scripts

| Mission | What it does | Needs |
|---|---|---|
| `takeoff_land.py` | Take off, hover, land. **Fly this first** | MAVROS |
| `rectangle.py` | Drones fly vertical rectangles side by side, in step | MAVROS |
| `explore_agent.py` | Drones explore and map an unknown area together | MAVROS, LiDAR, SciPy |
| `boilerplate.py` | Template for a new mission | MAVROS, LiDAR |

| Tool | What it does |
|---|---|
| `swarm_dashboard.py` | Window showing every drone's state and the live map |
| `peer_monitor.py` | The link information, in a terminal |
| `override_check.py` | Checks the pilot override on the ground. Never arms |
| `rc_inject.py` | Virtual transmitter, simulation only |
| `explore_lib.py` | Not a script: mapping and planning code used by `explore_agent.py` and the dashboard |

## Running a mission

```bash
# Terminal 1
ros2 launch swarm sim.launch.py num_drones:=2

# One terminal per drone: same arguments, different --id
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
python3 takeoff_land.py --id 0 --num-drones 2
python3 takeoff_land.py --id 1 --num-drones 2

# Optional
python3 swarm_dashboard.py --num-drones 2
```

| To do this | See |
|---|---|
| Set up and launch | [setup_and_launch.md](../../docs/setup_and_launch.md) |
| Simulate separate Pis (isolated mode) | [setup_and_launch.md, section 4.3](../../docs/setup_and_launch.md#43-isolated-mode) |
| Test the override and the link | [sim_testing.md](../../docs/sim_testing.md) |
| Fly real drones | [flight_checklist.md](../../docs/flight_checklist.md) |

**How a mission ends.** When it finishes, fails or gets Ctrl+C, the drone lands. If the pilot takes over, the script stops and sends nothing more.

## Arguments

Every mission has these. `python3 <script>.py -h` lists them along with the mission's own.

| Argument | Default | Meaning |
|---|---|---|
| `--id` | `0` | Which drone this script flies |
| `--num-drones` | required | Swarm size. Each drone waits for all the others before taking off |
| `--no-rc` | off | Do not watch the transmitter. **Simulation only** |

You do not give start positions. In simulation they come from the launch file; on real drones, from GPS and the datum in `swarm.yaml`.

---

## `takeoff_land.py`

| Argument | Default | Meaning |
|---|---|---|
| `--alt` | `1.0` | Hover height above the takeoff point (m) |
| `--hover` | `10` | Hover time (s) |

## `rectangle.py`

Each drone flies an upright rectangle in its own lane. Drones share their progress, and one that gets more than 1 m ahead waits.

```bash
ros2 launch swarm sim.launch.py num_drones:=2 y_spacing:=8.0
python3 rectangle.py --id 0 --num-drones 2 --x 10 --height 6
python3 rectangle.py --id 1 --num-drones 2 --x 10 --height 6
```

| Argument | Default | Meaning |
|---|---|---|
| `--x` | `10` | Length of the rectangle (m) |
| `--height` | `6` | Height of the top edge (m) |
| `--base` | `2` | Height of the bottom edge (m) |
| `--offset` | `8` | Distance between lanes, as you placed the drones (m) |
| `--heading` | `90` | Compass direction of the rectangle (0 = North, 90 = East) |
| `--speed` | `1` | Speed (m/s), 0.1 to 1.5 |
| `--laps` | `1` | Number of laps |
| `--min-sep` | `4` | Land if another drone is closer than this (m) |

- **Use the same numbers on every drone.** They compare settings and refuse to take off if these differ.
- **Placing real drones:** put them `--offset` metres apart, in a line at right angles to the heading. For the default (East), one drone is North of the other. Measure with a tape.
- **Fly one drone alone first:** `--num-drones 1`.
- A drone lands by itself if another gets too close, aborts, is taken over or goes silent, or if it makes no progress for 30 s.

## `explore_agent.py`

```bash
ros2 launch swarm sim.launch.py world:=maze num_drones:=2 y_spacing:=1.0
python3 explore_agent.py --id 0 --num-drones 2
python3 explore_agent.py --id 1 --num-drones 2
python3 swarm_dashboard.py --num-drones 2
```

Each drone lands when nothing reachable is left to explore, and saves its map as `explore_map_drone<ID>.pgm` and `.yaml` in the current folder.

Arguments, how it works, its limits and how to improve it: [explore.md](explore.md).

---

## Tools

| Tool | Command | Notes |
|---|---|---|
| Dashboard | `python3 swarm_dashboard.py --num-drones 2` | Needs `python3-tk` and a display. For exploration, use the same `--bounds`, `--res` and `--range` as the drones |
| Link monitor | `python3 peer_monitor.py --num-drones 2` | Terminal only, useful over SSH |
| Override check | `python3 override_check.py --name drone0` | Run before every flight day |
| Virtual transmitter | `python3 rc_inject.py --num-drones 2` | Start before the missions. Add `--isolated` in isolated mode |

The dashboard and link monitor accept `--ids drone0 drone2` to watch particular drones.

## Writing your own mission

Copy `boilerplate.py`. It shows, step by step, how to read position, heading, LiDAR and the other drones, and how to fly. The smallest complete mission is:

```python
from swarm.drone_api_new import mission_parser, run_mission

parser = mission_parser("My mission")
parser.add_argument("--alt", type=float, default=1.0, help="flight height (m)")
args = parser.parse_args()


def mission(drone):
    drone.wait_for_peers()
    drone.takeoff(args.alt)
    drone.move_to(5.0, 0.0, args.alt)      # world x, world y, height above takeoff


if __name__ == "__main__":
    run_mission(mission, args)             # connects, then always lands at the end
```

- Use `drone.wait(seconds)`, never `time.sleep()`: it notices a pilot override.
- Import only from `swarm.drone_api_new` (and `explore_lib`), never from another mission.
- Positions are in the **shared world frame**, not relative to the drone. `move_to(5, 0, ...)` sends every drone to the same point, so give each its own target.
- `move_to()` returns `False` if the drone did not arrive. Check it when it matters.
- Add the new script's name to `MISSIONS` in [`stop.bash`](../../swarm/scripts/stop.bash), so that it is landed and stopped with the rest.
- Test in [isolated mode](../../docs/setup_and_launch.md#43-isolated-mode) before flying for real.

Full function list: [api.md](../../docs/api.md).
