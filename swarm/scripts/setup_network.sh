#!/usr/bin/env bash
# =============================================================================
# setup_network.sh - ONE-TIME network setup for a machine of the swarm (each Pi, and the laptop host).
#
#   sudo ./setup_network.sh            (then open a new terminal)
#
# It does NOT start anything that talks to other machines. It only makes sure that ROS 2 stays
# inside this machine, so the zenoh bridge (started by real.launch.py) is the only link:
#   1. turns multicast on for the loopback interface, now and at every boot
#      (ROS_LOCALHOST_ONLY=1 needs it)
#   2. adds `export ROS_LOCALHOST_ONLY=1` to the invoking user's ~/.bashrc
# Undo: sudo systemctl disable --now lo-multicast.service, and remove the line from ~/.bashrc.
# =============================================================================
set -e
if [ "$(id -u)" -ne 0 ]; then echo "run with sudo"; exit 1; fi
USER_HOME=$(getent passwd "${SUDO_USER:-root}" | cut -d: -f6)

cat > /etc/systemd/system/lo-multicast.service <<'UNIT'
[Unit]
Description=Enable multicast on loopback (ROS 2 with ROS_LOCALHOST_ONLY=1)
After=network-pre.target

[Service]
Type=oneshot
ExecStart=/usr/sbin/ip link set lo multicast on

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable --now lo-multicast.service
echo "[setup] loopback multicast: $(ip link show lo | grep -q MULTICAST && echo ON || echo OFF)"

if ! grep -q "ROS_LOCALHOST_ONLY=1" "$USER_HOME/.bashrc"; then
    echo 'export ROS_LOCALHOST_ONLY=1   # swarm: ROS stays on this machine; the zenoh bridge links machines' >> "$USER_HOME/.bashrc"
fi
echo "[setup] ROS_LOCALHOST_ONLY=1 is in $USER_HOME/.bashrc. Open a NEW terminal before launching."