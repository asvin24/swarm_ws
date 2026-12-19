# Setup, launch and troubleshooting

Everything needed to install the project, start it and fix it when it does not start. Jump to the section you need.

## Contents

1. [Simulation setup (PC or Docker)](#1-simulation-setup-pc-or-docker)
   - [1.1 Install the prerequisites](#11-install-the-prerequisites)
   - [1.2 Clone the repositories](#12-clone-the-repositories)
   - [1.3 Install ArduPilot SITL](#13-install-ardupilot-sitl)
   - [1.4 Build the Gazebo plugin](#14-build-the-gazebo-plugin)
   - [1.5 Build the ROS 2 packages](#15-build-the-ros-2-packages)
   - [1.6 Check that it works](#16-check-that-it-works)
2. [Real drone setup (Raspberry Pi)](#2-real-drone-setup-raspberry-pi)
   - [2.1 Install and build](#21-install-and-build)
   - [2.2 Hardware mode and serial port](#22-hardware-mode-and-serial-port)
   - [2.3 Install the zenoh bridge](#23-install-the-zenoh-bridge)
   - [2.4 Set up the network](#24-set-up-the-network)
   - [2.5 Check that a Pi is ready](#25-check-that-a-pi-is-ready)
3. [Configuration: `swarm.yaml`](#3-configuration-swarmyaml)
4. [Launching the simulation](#4-launching-the-simulation)
   - [4.1 Arguments](#41-arguments)
   - [4.2 Shared mode](#42-shared-mode)
   - [4.3 Isolated mode](#43-isolated-mode)
   - [4.4 Simulated depth camera](#44-simulated-depth-camera)
5. [Launching on real drones](#5-launching-on-real-drones)
   - [5.1 Arguments](#51-arguments)
   - [5.2 Checks before the bridge starts](#52-checks-before-the-bridge-starts)
6. [Stopping everything](#6-stopping-everything)
7. [Troubleshooting](#7-troubleshooting)
   - [7.1 Build and install](#71-build-and-install)
   - [7.2 Connecting and taking off](#72-connecting-and-taking-off)
   - [7.3 Simulation](#73-simulation)
   - [7.4 Exploration and RViz](#74-exploration-and-rviz)
   - [7.5 Real drone](#75-real-drone)
   - [7.6 Network and swarm link](#76-network-and-swarm-link)

---

## 1. Simulation setup (PC or Docker)

You do this once. All paths assume the workspace is `~/ardupilot_ws`; the simulation launch file expects exactly that location.

### 1.1 Install the prerequisites

- Ubuntu 22.04, or a Docker container based on it
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) (`ros-humble-desktop` and `ros-dev-tools`)
- [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/). This also adds the package source that `ros-humble-ros-gzharmonic` comes from.

Then install the remaining packages:

```bash
sudo apt update

# MAVROS, plus the geoid data it needs
sudo apt install ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

# ROS <-> Gazebo bridge and model tools
sudo apt install ros-humble-ros-gzharmonic ros-humble-xacro

# Libraries used to build the Gazebo plugin
sudo apt install libgz-sim8-dev rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl

# SciPy for the exploration missions, Tk for the dashboard
sudo apt install python3-scipy python3-tk
```

To use [isolated mode](#43-isolated-mode), also [install the zenoh bridge](#23-install-the-zenoh-bridge).

### 1.2 Clone the repositories

```bash
mkdir -p ~/ardupilot_ws/src
cd ~/ardupilot_ws/src
git clone https://github.com/asvin24/swarm_ws.git
git clone -b swarm_sim https://github.com/asvin24/ardupilot_gazebo.git
```

`ardupilot_gazebo` is a fork of the official plugin. The `swarm_sim` branch holds this project's drone model and worlds.

### 1.3 Install ArduPilot SITL

SITL is the ArduPilot flight controller running as a program on your PC. This project has been used with **Copter 4.5.4**.

```bash
cd ~/ardupilot_ws/src
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout Copter-4.5.4
git submodule update --init --recursive
touch COLCON_IGNORE                      # keep colcon from trying to build it
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

Build it once now, so that several drones do not all try to compile it at launch:

```bash
./waf configure --board sitl
./waf copter
```

If `sim_vehicle.py` is not found in a new terminal, add it to your `PATH`:

```bash
echo 'export PATH=$PATH:$HOME/ardupilot_ws/src/ardupilot/Tools/autotest' >> ~/.bashrc
```

### 1.4 Build the Gazebo plugin

```bash
cd ~/ardupilot_ws/src/ardupilot_gazebo
export GZ_VERSION=harmonic
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j$(nproc)

echo 'export GZ_VERSION=harmonic' >> ~/.bashrc
echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_ws/src/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH' >> ~/.bashrc
```

The launch file finds the models and worlds by itself, so `GZ_SIM_RESOURCE_PATH` does not need to be set.

### 1.5 Build the ROS 2 packages

There are two packages: `swarm` (API and launch files) and `swarm_msgs` (the messages drones exchange). `--packages-up-to swarm` builds both, in the right order.

```bash
cd ~/ardupilot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to swarm

echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'source ~/ardupilot_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

Run the same `colcon build` command again after changing anything in `swarm/` or `swarm_msgs/`. Scripts in `mission/` are never built, so edits there take effect immediately.

### 1.6 Check that it works

```bash
# Terminal 1: one drone in the open world
ros2 launch swarm sim.launch.py

# Terminal 2: wait about a minute for GPS, then take off, hover and land
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
python3 takeoff_land.py --num-drones 1
```

Next: [sim_testing.md](sim_testing.md) for the full test sequence with several drones.

---

## 2. Real drone setup (Raspberry Pi)

You do this once per Pi. A Pi needs only this repository: no Gazebo, SITL or `ardupilot_gazebo`.

**Hardware:** a Raspberry Pi running Ubuntu 22.04, connected over USB to a Cube Orange+ (it appears as `/dev/ttyACM0`).

### 2.1 Install and build

Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) with `ros-dev-tools`, then:

```bash
sudo apt update
sudo apt install ros-humble-mavros ros-humble-mavros-extras python3-scipy
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

mkdir -p ~/ardupilot_ws/src
cd ~/ardupilot_ws/src
git clone https://github.com/asvin24/swarm_ws.git

cd ~/ardupilot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to swarm
```

### 2.2 Hardware mode and serial port

```bash
echo 'export SWARM_REAL_HW=1' >> ~/.bashrc
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'source ~/ardupilot_ws/install/setup.bash' >> ~/.bashrc

sudo usermod -aG dialout $USER           # access to the flight controller's serial port
```

Log out and back in (or reboot).

`SWARM_REAL_HW=1` tells the API that it is on a real drone: it uses the system clock instead of the simulator's, and places the drone in the world from GPS. **Never set it on the simulation PC.**

### 2.3 Install the zenoh bridge

The zenoh bridge is the Wi-Fi link between drones. Use **version 1.9.0 on every machine**, including the laptop (newer versions need Ubuntu 24.04). These commands are safe to run again.

```bash
sudo mkdir -p /etc/apt/keyrings
curl -L https://download.eclipse.org/zenoh/debian-repo/zenoh-public-key | sudo gpg --dearmor --yes --output /etc/apt/keyrings/zenoh-public-key.gpg
echo "deb [signed-by=/etc/apt/keyrings/zenoh-public-key.gpg] https://download.eclipse.org/zenoh/debian-repo/ /" | sudo tee /etc/apt/sources.list.d/zenoh.list > /dev/null
sudo apt update
sudo apt install zenoh-bridge-ros2dds=1.9.0
sudo apt-mark hold zenoh-bridge-ros2dds      # keep `apt upgrade` from replacing it
zenoh-bridge-ros2dds --version               # must say 1.9.0 everywhere
```

### 2.4 Set up the network

Each Pi keeps its own ROS 2 traffic to itself. Only the `/swarm/*` topics cross the Wi-Fi, through the bridge.

1. **Run the setup script once per machine**, then open a new terminal:
   ```bash
   sudo ~/ardupilot_ws/src/swarm_ws/swarm/scripts/setup_network.sh
   ```
   It turns on multicast for the loopback interface and adds `export ROS_LOCALHOST_ONLY=1` to `~/.bashrc`. It does not start anything that talks to other machines.

   *Laptop using Docker:* run the script on the **host** (the container must use `--net=host`), and add `export ROS_LOCALHOST_ONLY=1` to `~/.bashrc` inside the container.
2. **Connect all machines to the same phone hotspot** and `ping` each one from another. If ping fails, the phone is isolating its clients and cannot be used for this setup.
3. **Fill in the drone IPs and the GPS datum** in [`swarm.yaml`](#3-configuration-swarmyaml), rebuild, and copy the same file to every machine.

### 2.5 Check that a Pi is ready

In a new terminal on each Pi, with its own drone id:

```bash
~/ardupilot_ws/src/swarm_ws/swarm/scripts/check_ready.sh 0
```

It changes nothing. It checks the installation, the network settings, `swarm.yaml` and whether the other drones can be reached, and says how to fix what is wrong. Run it again at the field, because a hotspot can hand out new IPs.

---

## 3. Configuration: `swarm.yaml`

The file is [`swarm/config/swarm.yaml`](../swarm/config/swarm.yaml).

```yaml
swarm:
  num_drones: 3                  # default swarm size for real.launch.py
  y_spacing: 2.0                 # simulation: metres between spawned drones

network:                         # real drones only
  port: 7447                     # TCP port of the zenoh bridge
  drones:                        # drone id: its IP on the hotspot
    0: 192.168.43.101
    1: 192.168.43.102
    2: 192.168.43.103

real:                            # real drones only
  datum: [12.9716, 77.5946]      # [latitude, longitude] of the world frame's (0, 0)
```

| Setting | Change it when |
|---|---|
| `network.drones` | You add a drone or an IP changes. One line per drone |
| `real.datum` | You move to a new flying site. Pick any fixed point near the launch site |
| `swarm.num_drones` | The usual size of your real swarm changes |

- The IPs and datum above are examples. The file ships with `SET_ME` placeholders that you must replace before flying real drones.
- **The file must be identical on every drone.** Different datums put the drones in different world frames, so they misjudge where the others are.
- Rebuild after editing it.
- `sim.launch.py` does not read `num_drones` from here. Pass it on the command line.

---

## 4. Launching the simulation

```bash
ros2 launch swarm sim.launch.py world:=normal num_drones:=3
```

This starts Gazebo and, for each drone, one SITL flight controller, MAVROS and a LiDAR bridge. It does **not** start a mission: run those yourself in other terminals.

### 4.1 Arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | `normal` | `normal` (open field), `maze`, or the name of any `.sdf` file in `ardupilot_gazebo/worlds` |
| `num_drones` | `1` | Number of drones: `drone0`, `drone1`, … |
| `y_spacing` | `2.0` (from `swarm.yaml`) | Metres between spawned drones, along +y (North) |
| `isolated` | `false` | `true` gives each drone its own separate ROS network. See [4.3](#43-isolated-mode) |
| `camera` | `false` | `true` adds a simulated RealSense D435i. See [4.4](#44-simulated-depth-camera) |
| `camera_pitch` | `0.0` | Camera tilt in degrees; positive looks down |
| `lidar` | `true` | `false` removes the 2D LiDAR. The exploration scripts need it |
| `gimbal` | `true` | `false` removes the gimbal camera |

<details>
<summary>What is started for each drone (ports and names)</summary>

| Item | Value for drone `i` |
|---|---|
| Spawn position | `(0, i × y_spacing)` |
| MAVLink system id | `i + 1` |
| MAVLink UDP port | `14550 + 10i` |
| Gazebo FDM port | `9002 + 10i` |
| MAVROS topics | `/drone<i>/mavros/...` |
| LiDAR topic | `/drone<i>/scan` |
| Downward rangefinder topic | `/drone<i>/rangefinder` |
| D435i topics (`camera:=true`) | `/drone<i>/camera/...` |

The spacing used is written to `/tmp/swarm_sim_layout.json`. The decentralised missions read it, so they always agree with Gazebo on where each drone started.

</details>

### 4.2 Shared mode

This is the default. All drones are on one ROS network and every script can see every topic. It is convenient for quick tests and for the older scripts in `mission/`.

The drawback is that it can hide a mistake. A mission that reads another drone's LiDAR directly works here, but fails on real drones, where each Pi sees only its own sensors.

### 4.3 Isolated mode

Isolated mode makes the simulation behave like separate Raspberry Pis. Each drone has its own ROS domain, and the only link between them is a zenoh bridge carrying `/swarm/*`, as on the real drones. **Run every decentralised mission this way before flying it for real.**

```bash
# Terminal 1
ros2 launch swarm sim.launch.py num_drones:=3 isolated:=true

# One terminal per drone, each in its own domain (10 + drone id)
cd ~/ardupilot_ws/src/swarm_ws/mission/decentralised
ROS_DOMAIN_ID=10 python3 takeoff_land.py --id 0 --num-drones 3
ROS_DOMAIN_ID=11 python3 takeoff_land.py --id 1 --num-drones 3
ROS_DOMAIN_ID=12 python3 takeoff_land.py --id 2 --num-drones 3

# Optional: the dashboard, with no ROS_DOMAIN_ID
python3 swarm_dashboard.py --num-drones 3
```

| Simulated machine | ROS domain | Bridge port |
|---|---|---|
| Laptop (the launch terminal) | `0`, or your own `ROS_DOMAIN_ID` | 7446 |
| `drone<i>` | `10 + i` | `7447 + i` |

To confirm that the drones are separated:

```bash
ROS_DOMAIN_ID=10 ros2 topic list | grep drone1    # only /swarm/drone1/... topics
```

The bridge configs are written to `/tmp/swarm_sim_bridge_*.json5` if you want to inspect them.

### 4.4 Simulated depth camera

```bash
ros2 launch swarm sim.launch.py camera:=true gimbal:=false
```

This needs an up-to-date `swarm_sim` branch of `ardupilot_gazebo`. Turning the gimbal off leaves more computing power for the D435i. All topics are under `/drone<i>/camera/`:

| Topic | Content | Rate (simulated time) |
|---|---|---|
| `infra1/image_rect_raw`, `infra2/image_rect_raw` | Left and right infrared images, 640 × 360, 50 mm apart | 30 Hz |
| `depth/image_rect_raw` | Depth in **metres** (`32FC1`), 0.3 to 10 m | 30 Hz |
| `color/image_raw` | Colour image, 640 × 360 | 30 Hz |
| `<sensor>/camera_info` | Calibration of each of the four | 30 Hz |
| `imu` | The camera's own IMU, in frame `drone<i>/d435i_link` (x forward, y left, z up) | 200 Hz |

The launch file also publishes the fixed frames from `drone<i>/base_link` to the camera. If you move the camera in `model.sdf.xacro`, change `D435I_XYZ` in `sim.launch.py` as well.

**Differences from the real camera:** simulated depth has no noise and no holes on plain walls, and the IMU noise values are estimates. The real driver usually publishes depth as 16-bit millimetres, not metres.

**Rangefinder:** every simulated drone has one. Its readings also go to ArduPilot as `rng_1`. To use them there, set `RNGFND1_TYPE` to `100` and `RNGFND1_ORIENT` to `25`.

---

## 5. Launching on real drones

Follow the [flight checklist](flight_checklist.md) when you actually fly. This section explains the launch file.

```bash
# On each drone's Pi, with its own id
ros2 launch swarm real.launch.py drone_id:=0

# On the laptop (optional, for the dashboard)
ros2 launch swarm real.launch.py ground:=true
```

On a drone this starts MAVROS, the static transforms and the zenoh bridge. On the laptop it starts only the bridge. Nothing talks to other drones until you run it, and Ctrl+C stops it all.

### 5.1 Arguments

| Argument | Default | Meaning |
|---|---|---|
| `drone_id` | `0` | Which drone this Pi is. **Must be different on every drone** |
| `fcu_url` | `/dev/ttyACM0:921600` | Connection to the flight controller (USB or TELEM2) |
| `tgt_system` | `1` | Must match `SYSID_THISMAV` on the flight controller |
| `lidar_z` | `0.08` | LiDAR height above the drone's centre (m) |
| `num_drones` | from `swarm.yaml` | Swarm size: uses the first N IPs in the list |
| `bridge` | `true` | `false` starts MAVROS only, for single-drone tests |
| `ground` | `false` | `true` on the laptop: starts only the bridge |

### 5.2 Checks before the bridge starts

The launch checks these and explains anything that is wrong:

| Check | Fix |
|---|---|
| `zenoh-bridge-ros2dds` is installed | [2.3](#23-install-the-zenoh-bridge) |
| `ROS_LOCALHOST_ONLY=1` in this terminal | [2.4](#24-set-up-the-network), then open a new terminal |
| Multicast is on for loopback | [2.4](#24-set-up-the-network) |
| Every drone has an IP in `swarm.yaml` | [3](#3-configuration-swarmyaml) |

If one of the first three fails on a drone, MAVROS still starts but the bridge does not: the drone can fly alone, but a swarm mission will wait for peers it can never hear. A missing IP stops the launch with an error.

---

## 6. Stopping everything

**Land first.** Press Ctrl+C in each mission terminal and wait for the drone to land and disarm. Then press Ctrl+C in the launch terminal, or run:

```bash
cd ~/ardupilot_ws/src/swarm_ws
./swarm/scripts/stop.bash
```

| Option | Effect |
|---|---|
| none | Chooses sim or real from `SWARM_REAL_HW`. Refuses if it sees an armed drone |
| `--sim` / `--real` | Choose the platform yourself |
| `--force` | Skip the armed check. **Never use it while a real drone is flying** |

Use `./swarm/scripts/stop.bash --sim --force` to clear leftover processes before starting a fresh simulation.

It stops the mission scripts first and gives them up to 60 s to land, then stops everything else.

Two limits to know about:

- **Isolated mode:** the armed check sees only the current terminal's ROS domain, so it cannot tell that isolated drones are flying.
- **Your own missions:** it knows scripts by name. When you add a mission, add its name to `MISSIONS` in [`stop.bash`](../swarm/scripts/stop.bash).

---

## 7. Troubleshooting

### 7.1 Build and install

| Problem | Fix |
|---|---|
| `Package 'swarm' not found` | `source ~/ardupilot_ws/install/setup.bash` |
| `No module named 'swarm_msgs'` | Only `swarm` was built. Use `--packages-up-to swarm` ([1.5](#15-build-the-ros-2-packages)), then source the workspace again |
| `sim_vehicle.py: command not found` | Add `ardupilot/Tools/autotest` to your `PATH` ([1.3](#13-install-ardupilot-sitl)) |
| Gazebo cannot find the ArduPilot plugin | `echo $GZ_SIM_SYSTEM_PLUGIN_PATH` must include `ardupilot_gazebo/build` |
| Gazebo cannot find the drone model or world | Check that `ardupilot_gazebo` is in `~/ardupilot_ws/src` and on the `swarm_sim` branch |
| Changes in `swarm/` or `swarm.yaml` have no effect | Rebuild ([1.5](#15-build-the-ros-2-packages)) |
| `git push` asks for a password | Use a GitHub personal access token instead of your account password |

### 7.2 Connecting and taking off

| Problem | Fix |
|---|---|
| Stuck at `waiting for ...` a service | MAVROS is not running or the drone id is wrong. Check `ros2 service list \| grep arming` |
| Stuck at `waiting for FCU heartbeat` | Sim: in isolated mode, set `ROS_DOMAIN_ID=10+id`. Real: check the USB cable, `fcu_url` and `tgt_system` |
| `Waiting for GUIDED` or `waiting for pre-arm checks` repeats | No GPS or position yet. In sim, wait 1 to 1.5 minutes after launch. On a real drone, read the pre-arm messages in Mission Planner or QGroundControl. Takeoff gives up after 180 s |
| RC pre-arm check fails | The script prints the reason. Centre the roll and pitch sticks and leave them still. In sim without RC data, use `--no-rc` |
| Takeoff failed | Read the log line above it: arming timed out, the command was rejected, or the height was not reached within 30 s |
| Override triggers right after arming | The roll or pitch stick moved. Centre both before starting the script and leave them alone |
| Stuck at `waiting for peers` | Another drone's script is not running, `--num-drones` is wrong, or the link is down ([7.6](#76-network-and-swarm-link)) |

### 7.3 Simulation

| Problem | Fix |
|---|---|
| Frozen simulation or duplicate drones | Old processes are still running: `./swarm/scripts/stop.bash --sim --force`, then relaunch |
| Many service timeouts, `RTT too high for timesync`, or lost heartbeats | The PC is overloaded. Use 2 drones, close other programs and start RViz only after takeoff. Gazebo's real-time factor (bottom right) should be near 1.0 |
| Simulation slow even with one drone | Gazebo may be drawing on the CPU. Run `grep GL_RENDERER ~/.gz/rendering/ogre2.log`: `llvmpipe` means the graphics card is not being used |
| No `/drone0/camera/...` topics | Launch with `camera:=true`, and update `ardupilot_gazebo` (branch `swarm_sim`) |
| `isolated:=true needs zenoh-bridge-ros2dds` | [Install the bridge](#23-install-the-zenoh-bridge) |
| `this terminal uses ROS_DOMAIN_ID=...` | Isolated mode needs domains 10 and up for the drones. Run `unset ROS_DOMAIN_ID` and relaunch |
| Drone sinks in LOITER after an override test | SITL's throttle fell back to low. While testing LOITER, keep channel 3 at 1500 |

### 7.4 Exploration and RViz

| Problem | Fix |
|---|---|
| Walls appear twice in the map | The drones disagree about their start positions. `frontier_explore.py`: `--spacing` must match `y_spacing`. `explore_agent.py`: relaunch the sim and restart every script |
| Dashboard map differs from the drones' maps | Use the same `--bounds`, `--res` and `--range` on the dashboard and every drone |
| Drone stays idle while frontiers remain | Those gaps are too narrow for the 0.6 m wall clearance, or another drone is blocking or has claimed them |
| RViz shows no map, scans or transforms | Sim: start RViz with `--ros-args -p use_sim_time:=true`. Set the Fixed Frame to `map`, and the scan topic's Reliability to *Best Effort* |
| `min_dist()` returns `inf` | No LiDAR data (`ros2 topic hz /drone0/scan`), or nothing within range in that direction |

### 7.5 Real drone

| Problem | Fix |
|---|---|
| MAVROS dies with `error while loading shared libraries` | Some ROS packages are older than MAVROS. `sudo apt update && sudo apt upgrade`, then launch again |
| `Permission denied: /dev/ttyACM0` | Join the `dialout` group ([2.2](#22-hardware-mode-and-serial-port)), then log in again |
| Time-sync or stale-transform errors | `echo $SWARM_REAL_HW` must print `1` |
| `swarm.yaml has no valid real: datum` | Set the datum ([3](#3-configuration-swarmyaml)) and rebuild |
| No GPS fix | Move to open sky and wait longer before starting |
| Drone flies in an unexpected direction | Check which frame the mission uses: `boilerplate_gps.py` is relative to the nose at takeoff; `rectangle.py` uses the compass `--heading` |

### 7.6 Network and swarm link

| Problem | Fix |
|---|---|
| `NOT starting the swarm bridge` | Read the listed reasons and see [5.2](#52-checks-before-the-bridge-starts) |
| Error: `network.drones has no IP for drone(s)` | Replace `SET_ME` in `swarm.yaml` and rebuild |
| Drones cannot hear each other | `ping` the other drone's IP, then check the bridge output in the launch terminal. Hotspots can hand out new IPs, so check `swarm.yaml` is still right |
| Dashboard is empty | Real: is the laptop running `real.launch.py ground:=true`? Isolated sim: use the same domain as the launch terminal, normally 0 |
