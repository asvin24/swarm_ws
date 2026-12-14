# Swarm Workspace (`swarm_ws`)

Fly one or several ArduPilot drones with short Python scripts. The decentralised missions run unchanged in two places:

- **Simulation** on a PC: ArduPilot SITL and Gazebo Harmonic
- **Real drones:** a Raspberry Pi on each drone, connected to a Cube Orange+

Each drone runs its own script and shares its position, LiDAR scans and goals with the others. There is no central controller. A safety pilot can take over any drone at any time.

## Where to find things

| I want to... | Read |
|---|---|
| Install, launch or fix a problem | [docs/setup_and_launch.md](docs/setup_and_launch.md) |
| Test in simulation | [docs/sim_testing.md](docs/sim_testing.md) |
| Fly real drones | [docs/flight_checklist.md](docs/flight_checklist.md) |
| Run or write a decentralised mission | [mission/decentralised/README.md](mission/decentralised/README.md) |
| Understand or improve the exploration | [mission/decentralised/explore.md](mission/decentralised/explore.md) |
| Look up an API function | [docs/api.md](docs/api.md) |
| Use the older scripts | [mission/README.md](mission/README.md) and [docs/api_legacy.md](docs/api_legacy.md) |

## Quick start (simulation)

After the [one-time setup](docs/setup_and_launch.md#1-simulation-setup-pc-or-docker):

```bash
# Terminal 1: Gazebo with two drones
ros2 launch swarm sim.launch.py num_drones:=2

# Terminals 2 and 3: one script per drone
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
python3 takeoff_land.py --id 0 --num-drones 2
python3 takeoff_land.py --id 1 --num-drones 2
```

Give the simulated GPS about a minute. Both drones then take off, hover and land. Ctrl+C in a script's terminal lands that drone.

## Folder layout

```
swarm_ws/
├── docs/                    # guides and API reference
├── mission/                 # older scripts: one script controls all drones
│   └── decentralised/       # current scripts: one script per drone
├── swarm/                   # ROS 2 package
│   ├── swarm/               #   drone_api_new.py (current API), drone_api.py (older API)
│   ├── launch/              #   sim.launch.py, real.launch.py
│   ├── config/              #   swarm.yaml: drone IPs, GPS datum, spacing
│   ├── scripts/             #   stop.bash, setup_network.sh
│   └── test/                #   unit tests
└── swarm_msgs/              # ROS 2 messages the drones exchange
```

## Two APIs: which one to use

| | Current | Older |
|---|---|---|
| File | `drone_api_new.py` | `drone_api.py` |
| Scripts | `mission/decentralised/` | `mission/` |
| How it runs | One script per drone | One script controls every drone |
| Use it for | **All new work** | Keeping the existing scripts running |

## Related repositories

| Repository | Needed for |
|---|---|
| [asvin24/ardupilot_gazebo](https://github.com/asvin24/ardupilot_gazebo), branch `swarm_sim` | Simulation: Gazebo plugin, drone model and worlds |
| [ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot) | Simulation: the SITL flight controller |

## Contributing

- Do not commit build output or simulator files (`build/`, `install/`, `log/`, `*.bin`, `*.tlog`). The `.gitignore` covers them.
- Gazebo models and worlds belong in the `ardupilot_gazebo` fork, not here.
- When behaviour changes, update the matching document in the same commit.
