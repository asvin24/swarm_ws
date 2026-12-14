# Testing in simulation

A step-by-step check of the decentralised missions, the pilot override and the link between drones. Do it after changing the API or a mission, and before moving to real drones.

First complete the [simulation setup](setup_and_launch.md#1-simulation-setup-pc-or-docker). If something fails, see [troubleshooting](setup_and_launch.md#7-troubleshooting).

## Contents

1. [Start the simulation](#1-start-the-simulation)
2. [Open the dashboard](#2-open-the-dashboard)
3. [Check the watchdog](#3-check-the-watchdog)
4. [Fly two drones](#4-fly-two-drones)
5. [Test the pilot override](#5-test-the-pilot-override)
6. [Test a lost drone and a bad link](#6-test-a-lost-drone-and-a-bad-link)
7. [Repeat in isolated mode](#7-repeat-in-isolated-mode)
8. [Run the unit tests](#8-run-the-unit-tests)

Run the Python scripts from `mission/decentralised/`, each in its own terminal.

---

## 1. Start the simulation

```bash
ros2 launch swarm sim.launch.py world:=normal num_drones:=2 y_spacing:=1.0
```

For the override tests, also start the virtual transmitter **before** any mission, and leave it running:

```bash
python3 rc_inject.py --num-drones 2
```

One `rc_inject.py` controls every drone; never run two. Commands at its `rc>` prompt start with a drone id or `all`:

| Command | Effect |
|---|---|
| `1 c2 1700` | Drone 1: set channel 2 (pitch) to 1700 |
| `0 mode 4` | Drone 0: flight-mode switch to position 4 |
| `1 off` | Drone 1: stop sending RC |
| `all rest` | All drones: back to resting positions |
| `show` | Show the current values |

You do not need `rc_inject.py` for normal flights. SITL supplies resting RC values by itself.

## 2. Open the dashboard

```bash
python3 swarm_dashboard.py --num-drones 2
```

It only listens, so the drones never depend on it. In Docker it needs access to your display, as RViz does. Drones appear once their mission scripts start (step 4).

| Look at | Healthy value |
|---|---|
| `age` | Below 0.3 s |
| `state/s` and `scan/s` | About 10 and 5 |
| `lost` | Stays at 0 in simulation |
| `y` of the two drones | 1.00 m apart, matching `y_spacing` |
| `ch1` and `ch2` | Near 1500 |
| Safety | `pre-arm ok`, and `watchdog ON` while flying |

Row colours: grey = the drone went silent, amber = pre-arm problem, red = pilot override.

No display? `python3 peer_monitor.py --num-drones 2` shows the link information in the terminal.

## 3. Check the watchdog

```bash
python3 override_check.py --name drone0
```

This never arms. It should show RC data at about 10-20 Hz and `takeoff() would be ALLOWED to arm`. Type `0 c2 1700` in `rc_inject.py`: it should print `WOULD TRIGGER pilot_input`. Type `all rest` afterwards.

If there is no RC data, check `ros2 topic echo /drone0/mavros/rc/in`. If that is empty too, run the missions with `--no-rc`; the stick tests in step 5 are then not possible.

## 4. Fly two drones

```bash
python3 takeoff_land.py --id 0 --num-drones 2 --alt 2 --hover 20      # terminal A
python3 takeoff_land.py --id 1 --num-drones 2 --alt 3 --hover 20      # terminal B
```

Each waits for the other, then takes off, hovers and lands. The dashboard status should go `TAKEOFF`, `FLYING`, `LANDING`, `DONE`.

## 5. Test the pilot override

Do these one at a time while drone 1 hovers. Type `all rest` and restart the mission after each.

| Do this | Expected result |
|---|---|
| `1 c2 1700` | `MANUAL OVERRIDE (pilot_input)`, the drone goes to LOITER, the script stops without landing, and the other drone sees `OVERRIDE` |
| `1 c2 1530` | Nothing: too small a movement |
| `1 c3 1900`, `1 c4 1900` or `1 c5 2000` | No `pilot_input`: only channels 1 and 2 count. Channel 5 is SITL's mode switch, so a real mode change is still caught as `mode_change` |
| `1 mode 4` | If the mode really changes: `MANUAL OVERRIDE (mode_change)`, and that mode is kept |
| `1 off` | After about 3 s, `rc_lost` and the drone lands. SITL may instead fall back to its built-in RC values, in which case nothing happens |
| Ctrl+C in the mission terminal | The drone lands |

<details>
<summary>Testing the override without <code>rc_inject.py</code></summary>

Move drone 1's pitch stick (65535 means "leave this channel alone"). Press Ctrl+C to stop sending:

```bash
ros2 topic pub -r 10 /drone1/mavros/rc/override mavros_msgs/msg/OverrideRCIn \
  "{channels: [65535, 1700, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535, 65535]}"
```

Change the flight mode as a pilot would:

```bash
ros2 service call /drone1/mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'LOITER'}"
```

RC loss cannot be tested this way.

</details>

## 6. Test a lost drone and a bad link

**Lost drone.** Repeat step 4 and kill one drone's script midway with `kill -9 <pid>`. The dashboard should show it going stale, and the other drone should carry on normally. The killed script cannot land its drone, so relaunch the simulation afterwards.

**Bad link.** Simulate 30 % message loss and a 200 ms delay by changing the end of a mission script:

```python
from swarm.drone_api_new import LinkConfig

run_mission(mission, args, link=LinkConfig(drop=0.3, delay=0.2))
```

Remove it when you are done.

## 7. Repeat in isolated mode

Everything above shares one ROS network. Isolated mode separates the drones like real Pis, so it catches a mission that uses another drone's topics by mistake. **This is the last check before real hardware.**

```bash
ros2 launch swarm sim.launch.py num_drones:=2 isolated:=true
ROS_DOMAIN_ID=10 python3 takeoff_land.py --id 0 --num-drones 2
ROS_DOMAIN_ID=11 python3 takeoff_land.py --id 1 --num-drones 2
python3 swarm_dashboard.py --num-drones 2
python3 rc_inject.py --num-drones 2 --isolated                   # only for override tests
```

Details: [isolated mode](setup_and_launch.md#43-isolated-mode).

## 8. Run the unit tests

These need no simulator, only a sourced workspace:

```bash
cd ~/ardupilot_ws/src/swarm_ws
python3 -m pytest swarm/test/test_override_monitor.py swarm/test/test_drone_gate.py swarm/test/test_decentralised_scripts.py
```

Next: the [flight checklist](flight_checklist.md).
