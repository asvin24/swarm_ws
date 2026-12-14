# Flight checklist (real drones)

For use in the field. It assumes every Pi has been set up once: [setup_and_launch.md, section 2](setup_and_launch.md#2-real-drone-setup-raspberry-pi).

**Contents:** [Pilot override](#pilot-override-know-this-first) · [Before leaving](#before-leaving) · [At the field](#at-the-field) · [Start up](#start-up) · [In flight](#in-flight) · [After landing](#after-landing) · [First flights](#first-flights-on-a-new-drone)

---

## Pilot override: know this first

The safety pilot can take control at any time, and the script then stops sending commands.

| The pilot does this | What happens |
|---|---|
| Moves the **roll or pitch** stick | The drone switches to LOITER and the pilot has control |
| Flips the **flight-mode switch** | The drone stays in the mode the pilot chose |

- **Throttle and yaw do not trigger an override.**
- **In LOITER, a low throttle stick means descend.** Have the throttle at mid before you take over.
- The transmitter talks directly to the flight controller, so it still works if the Pi or script crashes.
- After an override, restart the script to fly autonomously again.

| Other events | What happens |
|---|---|
| Ctrl+C in the mission terminal | The drone lands |
| The mission ends or fails | The drone lands |
| RC signal is lost | The drone lands (decentralised missions) |
| Link between Pi and flight controller is lost | The script can do nothing. The flight controller's own failsafe applies |

---

## Before leaving

- [ ] The mission has passed in simulation, in [isolated mode](setup_and_launch.md#43-isolated-mode)
- [ ] The same code is on every Pi, and each has been rebuilt
- [ ] `swarm.yaml` is identical on every machine, with the right IPs
- [ ] Batteries charged: drones, transmitters, laptop, phone hotspot

## At the field

- [ ] `datum` in `swarm.yaml` is set for this site, on every drone, and rebuilt
- [ ] Drones placed as the mission needs. `rectangle.py`: measure the spacing with a tape
- [ ] Area clear, and one safety pilot ready for each drone
- [ ] All machines on the hotspot, and `swarm/scripts/check_ready.sh <drone id>` says `READY` on every Pi

Each pilot's transmitter:

- [ ] **On** before the script starts
- [ ] Roll and pitch sticks **centred**
- [ ] Throttle **low**: the flight controller can refuse to arm otherwise
- [ ] Mode switch on GUIDED, and the pilot knows which position is LOITER or STABILIZE

## Start up

Run the Pi commands inside `tmux`, so that a dropped SSH connection does not kill the mission mid-flight.

**1. On each Pi: MAVROS and the swarm link** (change the id on each drone)

```bash
ros2 launch swarm real.launch.py drone_id:=0
```

**2. On the laptop: the dashboard** (optional)

```bash
ros2 launch swarm real.launch.py ground:=true                    # terminal 1
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised             # terminal 2
python3 swarm_dashboard.py --num-drones 3
```

**3. On each Pi: check the override** (never arms)

```bash
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
python3 override_check.py --name drone0
```

- [ ] It says `takeoff() would be ALLOWED to arm`
- [ ] Moving roll or pitch prints `WOULD TRIGGER pilot_input`
- [ ] Press Ctrl+C to close it

**4. On each Pi: the mission**

```bash
python3 takeoff_land.py --id 0 --num-drones 3 --alt 3
```

Each drone waits for all the others before taking off.

> **Never use `--no-rc` on a real drone.** It turns off the RC part of the override.

## In flight

- [ ] Once the drone is hovering, move the throttle stick to **mid**, ready for a takeover
- [ ] Keep hands off roll and pitch unless you are taking over
- [ ] Watch the dashboard: grey = drone gone silent, amber = pre-arm problem, red = override

**If anything looks wrong, take over first and find out why later.**

## After landing

- [ ] Every drone has disarmed before anyone walks up
- [ ] Ctrl+C in the launch terminals, or run `./swarm/scripts/stop.bash` from the `swarm_ws` folder
- [ ] After an override, keep `override_<name>.log`, which records the reason

---

## First flights on a new drone

Fly one drone alone before flying a swarm. Use `bridge:=false` to leave out the swarm link:

```bash
ros2 launch swarm real.launch.py drone_id:=0 bridge:=false
python3 takeoff_land.py --num-drones 1 --alt 3 --hover 30
```

Test one thing per flight while it hovers:

1. Let it finish: it should hold position, land and disarm.
2. Press Ctrl+C: it should land.
3. Nudge roll or pitch: it should switch to LOITER, and the script should stop.
4. Flip the mode switch: it should stay in the mode you chose, and the script should stop.
