# Decentralised exploration

Several drones explore an unknown area together and map it. Each runs its own `explore_agent.py`, builds its own copy of the map and chooses where to go. There is no leader.

> **This is a starting point, not a finished solution.** There is a lot of scope to improve the exploration from where it is now, in how drones share work, plan, map and cope with real-world errors. See [Limits and scope for improvement](#limits-and-scope-for-improvement).

**Contents:** [Running it](#running-it) · [How it works](#how-it-works) · [Limits and scope for improvement](#limits-and-scope-for-improvement) · [Arguments](#arguments) · [Tuning](#tuning) · [Checking it is decentralised](#checking-that-it-is-really-decentralised) · [Comparison with the older version](#comparison-with-the-older-version)

---

## Running it

```bash
# Terminal 1
ros2 launch swarm sim.launch.py world:=maze num_drones:=2 y_spacing:=1.0

# One terminal per drone
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
python3 explore_agent.py --id 0 --num-drones 2
python3 explore_agent.py --id 1 --num-drones 2

# Live map
python3 swarm_dashboard.py --num-drones 2
```

It needs SciPy: `sudo apt install python3-scipy`. More drones work the same way but load the PC heavily: if the simulation struggles, go back to 2.

Each drone saves `explore_map_drone<ID>.pgm` and `.yaml` when it finishes or is stopped.

---

## How it works

A **frontier** is the edge of the known area: free space next to unknown space. Flying to frontiers until none are left maps everything reachable.

Each drone repeats this 10 times a second:

**1. Map.** It adds every new LiDAR scan, its own and those from other drones, to its map. Everyone uses the same scans, so the maps end up nearly identical.

**2. Choose a goal** (every 1.5 s). It finds the frontiers, plans a path to each, and picks the best mix of short path and large frontier. It then announces this goal to the others as a **claim**.

**3. Respect other claims.** A frontier within 3 m of another drone's goal belongs to that drone. If two drones want the same one:
   - a drone with a path more than 2 m shorter takes it;
   - otherwise, whoever claimed it first keeps it;
   - if they claimed within 1 s of each other, the shorter path wins, then the lower drone id.

   Every drone applies the same rules, so they reach the same answer without a leader.

**4. Give way.** When two drones are within 1.8 m, the one closer to its goal goes first. The other holds if its next step would bring them closer. Below 0.8 m, the drone that notices lands.

**5. Fly** towards a point up to 0.9 m ahead on the path. Each drone flies at its own fixed height.

It finishes when it has had no reachable frontier for 6 s, then lands. If frontiers remain but all are claimed, it hovers and waits instead.

If another drone goes silent in flight, its last known position is avoided by 2 m.

| To change | Edit |
|---|---|
| The main loop, when to replan, when to finish | `Explorer` in `explore_agent.py` |
| Which frontier is chosen | `choose_goal()` in `explore_lib.py` |
| Who owns a contested frontier | `rival_owns()` in `explore_lib.py` |
| Path planning | `Planner` in `explore_lib.py` |
| Mapping | `OccupancyMap` in `explore_lib.py` |

`explore_lib.py` contains no ROS code, so it can be tested without a simulator, and edits need no rebuild.

---

## Limits and scope for improvement

The current version uses simple rules that are easy to follow and debug. These are the main places where it can get better.

| Area | Today | Possible improvement |
|---|---|---|
| **Goal choice** | Greedy: each drone takes the best frontier for itself right now | Look several goals ahead, or estimate how much new area each goal will reveal |
| **Sharing the work** | Drones only avoid each other's current goals. Two can end up exploring the same region | Divide the area between drones, or let them bid for groups of frontiers |
| **Idle drones** | If every frontier is claimed, a drone hovers until one is free | Send it towards where work is likely to appear, or split large frontiers |
| **Lost scans** | A scan lost over Wi-Fi leaves a hole in that drone's map until someone looks there again | Let drones compare maps and exchange the missing parts |
| **Position errors** | Scans are placed using the sender's reported position, with no correction. Good in simulation, but GPS error on real drones would blur or double the walls | Scan matching or SLAM, and aligning maps between drones |
| **2D only** | Each drone flies at a fixed height, but all scans go into one flat map. Obstacles above or below are not seen | 3D mapping, and changing height while exploring |
| **Speed** | The drone follows a point 0.9 m ahead, keeps its heading, and stops at each goal | Smooth paths, faster flight in open space, and picking the next goal before arriving |
| **Giving way** | One drone holds still when two meet | Plan around each other's shared paths, which are already in the claims |
| **Failed goals** | A goal not reached in 45 s is skipped for the rest of the flight | Try again later, when the map has changed |
| **Map area** | Fixed by `--bounds`; leaving it ends the flight | A map that grows as needed |
| **Tuning** | Values were carried over from the older centralised version | Tune them for this version, using measured runs |

**Where to start.** Measure first, so that improvements can be compared: total time, distance flown per drone, share of the area mapped, and time spent waiting. Then goal choice and sharing the work are good first changes, because they mostly affect `choose_goal()` and can be tested without flying. **Position errors matter most before relying on this on real drones.**

---

## Arguments

In addition to the [common ones](README.md#arguments):

| Argument | Default | Meaning |
|---|---|---|
| `--alt` | `0.8` | Height of drone 0 (m) |
| `--alt-step` | `0.2` | Extra height for each next drone (m) |
| `--range` | `5.0` | LiDAR range used for mapping (m) |
| `--res` | `0.1` | Map cell size (m) |
| `--bounds` | `-6 16 -6 18` | Map area: `XMIN XMAX YMIN YMAX` (m) |
| `--lookahead` | `0.9` | How far ahead on the path to aim (m) |
| `--time-limit` | `900` | Land after this long (s) |
| `--wall-top` | `1.48` | Wall height (m). The script refuses heights that would put the LiDAR above the walls |
| `--save` | `explore_map` | Name of the saved map; `_drone<ID>` is added |

`--bounds` and `--res` must be the same on every drone and on the dashboard.

## Tuning

These are in `ExploreConfig` in `explore_lib.py`. Keep them the same on every drone.

| Value | Default | Meaning |
|---|---|---|
| `clearance` | 0.6 m | Paths never go closer to walls than this |
| `soft_clearance` | 1.0 m | Paths prefer to stay this far from walls |
| `min_cluster` | 6 cells | Ignore smaller frontiers |
| `gain` | 0.15 m per cell | Higher = prefer larger frontiers over closer ones |
| `crowd_dist` | 3.0 m | Frontiers this close to another drone's goal belong to it |
| `outbid_margin` | 2.0 m | How much shorter a path must be to take over a claim |
| `goal_tol` | 0.5 m | Distance at which a goal counts as reached |
| `goal_timeout` | 45 s | Give up on a goal after this long |
| `drone_block` | 1.2 m | Paths avoid other drones by this much |
| `stale_block` | 2.0 m | Same, for a drone that has gone silent |
| `ignore_radius` | 0.6 m | LiDAR hits this close to a drone are not mapped as walls |
| `yield_dist` | 1.8 m | Give way within this distance |
| `abort_sep` | 0.8 m | Land if another drone is this close |

**Take care with `clearance`, `drone_block`, `yield_dist` and `abort_sep`:** they keep drones away from walls and each other.

---

## Checking that it is really decentralised

1. **Run it in [isolated mode](../../docs/setup_and_launch.md#43-isolated-mode).** Each drone then has only its own sensors plus `/swarm/*`.
2. **Compare the maps.** In the dashboard, switch between the `fused` view and each `seen by drone` view. The saved maps should differ in only a few cells.
3. **Stop one drone midway** with Ctrl+C. It lands, and the others keep exploring around it.

## Comparison with the older version

| | `frontier_explore.py` (older) | `explore_agent.py` |
|---|---|---|
| Scripts running | One for all drones | One per drone |
| Map | One shared map | Each drone has its own copy |
| Who chooses goals | The single script | Each drone |
| Who gives way | Fixed order by drone id | The drone further from its goal |
| Two drones too close | Every drone lands | The drone that notices lands; the others continue |
| Live view | RViz | Dashboard |
