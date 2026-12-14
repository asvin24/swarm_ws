#!/usr/bin/env bash
# =============================================================================
# check_ready.sh - is this Pi ready to fly a decentralised mission? Read-only: changes nothing,
# starts nothing, never talks to the flight controller.
#
#   ./check_ready.sh 0          on drone0's Pi (1 on drone1's Pi, ...)
#
# Run it in a NEW terminal after the setup, and again at the field: hotspots can hand out new IPs.
# =============================================================================
ID="$1"
case "$ID" in ''|*[!0-9]*) echo "usage: $0 <drone id>"; exit 2 ;; esac
FAILED=0
ok()   { echo "  ok    $1"; }
bad()  { echo "  FAIL  $1"; echo "        -> $2"; FAILED=1; }
note() { echo "  note  $1"; }

echo "This Pi (drone$ID)"
[ "$SWARM_REAL_HW" = "1" ] && ok "SWARM_REAL_HW=1" || bad "SWARM_REAL_HW is not 1" "add 'export SWARM_REAL_HW=1' to ~/.bashrc, open a new terminal"
[ "$ROS_LOCALHOST_ONLY" = "1" ] && ok "ROS_LOCALHOST_ONLY=1" || bad "ROS_LOCALHOST_ONLY is not 1" "run setup_network.sh with sudo, open a new terminal"
(( $(cat /sys/class/net/lo/flags) & 0x1000 )) && ok "loopback multicast on" || bad "loopback multicast is off" "run setup_network.sh with sudo"
VER=$(zenoh-bridge-ros2dds --version 2>/dev/null | grep -oE 'v[0-9]+\.[0-9]+\.[0-9]+' | tail -1)
[ "$VER" = "v1.9.0" ] && ok "zenoh bridge $VER" || bad "zenoh bridge is '${VER:-missing}', need v1.9.0" "docs/setup_and_launch.md, section 2.3"
MAVROS_LIB="$(ros2 pkg prefix mavros 2>/dev/null)/lib"
if [ ! -x "$MAVROS_LIB/mavros/mavros_node" ]; then
    bad "MAVROS not found" "sudo apt install ros-humble-mavros ros-humble-mavros-extras"
else
    MISSING=$(ldd "$MAVROS_LIB/mavros/mavros_node" "$MAVROS_LIB"/libmavros*.so 2>/dev/null | awk '/not found/{print $1}' | sort -u | tr '\n' ' ')
    [ -z "$MISSING" ] && ok "MAVROS installed, all its libraries found" || bad "MAVROS cannot start, missing: $MISSING" "outdated ROS packages: sudo apt update && sudo apt upgrade"
fi
python3 -c "import swarm.drone_api_new, swarm_msgs.msg" 2>/dev/null && ok "swarm and swarm_msgs built" || bad "swarm / swarm_msgs not importable" "colcon build --symlink-install --packages-up-to swarm, then open a new terminal"
id -nG | grep -qwE 'dialout|root' && ok "serial port permission" || bad "user is not in the dialout group" "sudo usermod -aG dialout \$USER, then log in again"
if ls /dev/ttyACM* >/dev/null 2>&1; then ok "flight controller port: $(ls /dev/ttyACM* | tr '\n' ' ')"; else note "no /dev/ttyACM*: flight controller not connected or not powered"; fi

echo "swarm.yaml (the installed copy) and the other drones"
python3 - "$ID" <<'PY' || FAILED=1
import os, socket, subprocess, sys
import yaml
from ament_index_python.packages import get_package_share_directory
me, failed = int(sys.argv[1]), False
def bad(text, fix):
    global failed
    failed = True
    print(f"  FAIL  {text}\n        -> {fix}")
try:
    share = os.path.join(get_package_share_directory("swarm"), "config", "swarm.yaml")
    cfg = yaml.safe_load(open(share))
except Exception as e:
    bad(f"cannot read swarm.yaml ({e})", "build the workspace"); sys.exit(1)
n, net = int(cfg["swarm"]["num_drones"]), cfg["network"]
drones = {int(k): str(v) for k, v in net["drones"].items()}
mine = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
print(f"  ok    swarm of {n} drones")
if me >= n or me not in drones:
    bad(f"drone{me} is not in a swarm of {n}", "check the id and swarm.yaml")
elif drones[me] in mine:
    print(f"  ok    drone{me} is {drones[me]}, the same as this Pi")
else:
    bad(f"swarm.yaml says drone{me} is {drones[me]}, but this Pi is {' '.join(mine)}",
        "wrong id, or the IP changed: fix swarm.yaml on EVERY drone and rebuild")
try:
    lat, lon = (float(v) for v in cfg["real"]["datum"])
    print(f"  ok    GPS datum {lat}, {lon}")
except (KeyError, TypeError, ValueError):
    bad("GPS datum is not set", "put [lat, lon] of a point near the launch site in swarm.yaml on EVERY drone, rebuild")
for i in range(n):
    if i == me:
        continue
    ip = drones.get(i, "SET_ME")
    if "SET_ME" in ip:
        bad(f"drone{i} has no IP", "fill it in"); continue
    def reach(port):
        try:
            socket.create_connection((ip, port), 3).close(); return True
        except ConnectionRefusedError:
            return None                       # the machine answers, nothing listens there
        except OSError:
            return False
    bridge = reach(int(net.get("port", 7447)))
    if bridge:
        print(f"  ok    drone{i} ({ip}) reachable, its bridge is running")
    elif bridge is None:
        print(f"  ok    drone{i} ({ip}) reachable (its bridge is not running yet)")
    else:
        bad(f"drone{i} ({ip}) does not answer", "is it on, on the same hotspot, and is the IP right?")
sys.exit(failed)
PY
echo
[ "$FAILED" -eq 0 ] && echo "READY" || echo "NOT READY: fix the FAIL lines above"
exit "$FAILED"
