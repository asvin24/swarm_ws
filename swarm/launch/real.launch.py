"""
Real hardware bring-up. Run ONE of these per machine:

  Drone Pi:   ros2 launch swarm real.launch.py drone_id:=1
  Laptop:     ros2 launch swarm real.launch.py ground:=true          (bridge only, for the dashboard)

On a drone it starts MAVROS, the static TFs and the zenoh bridge (Wi-Fi link to the other drones).
The bridge forwards ONLY /swarm/* topics; MAVROS, the LiDAR and everything else stay on the Pi.
Drone IPs and the swarm size come from config/swarm.yaml (`network:` section).

  bridge:=false       start without the bridge (single-drone tests, no Wi-Fi link)
  num_drones:=2       use only the first 2 drones of the list (default: swarm.num_drones)

Before the first run on a machine: scripts/setup_network.sh (once). The launch refuses to start the
bridge, with an explanation, if that setup is missing.
"""
import json
import os
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BRIDGE_EXE = 'zenoh-bridge-ros2dds'


def load_config():
    path = os.path.join(get_package_share_directory('swarm'), 'config', 'swarm.yaml')
    with open(path, 'r') as f:
        return yaml.safe_load(f) or {}, path


def network_problems():
    """Things that must be true before the bridge may run. Returns a list of explanations."""
    problems = []
    if shutil.which(BRIDGE_EXE) is None:
        problems.append(f'{BRIDGE_EXE} is not installed (see docs/setup_and_launch.md, section 2.3).')
    if os.environ.get('ROS_LOCALHOST_ONLY', '0') != '1':
        problems.append('ROS_LOCALHOST_ONLY is not 1 in this terminal: ROS would talk to the other machines directly '
                        'and bypass the bridge. Run scripts/setup_network.sh once, then open a new terminal.')
    try:
        with open('/sys/class/net/lo/flags') as f:
            if not int(f.read().strip(), 16) & 0x1000:          # IFF_MULTICAST
                problems.append('multicast is off on the loopback interface (needed by ROS_LOCALHOST_ONLY). '
                                'Run scripts/setup_network.sh once (or now: sudo ip link set lo multicast on).')
    except OSError:
        pass
    return problems


def bridge_config(me, num_drones, net, ground):
    """zenoh bridge config: listen on the port, dial every other drone, forward only /swarm/*."""
    port = int(net.get('port', 7447))
    drones = {int(k): str(v) for k, v in (net.get('drones') or {}).items()}
    missing = [i for i in range(num_drones) if i not in drones or 'SET_ME' in drones[i]]
    if missing:
        raise RuntimeError(f'swarm.yaml network.drones has no IP for drone(s) {missing}')
    peers = [drones[i] for i in range(num_drones) if ground or i != me]
    return {
        'mode': 'router',
        'listen': {'endpoints': [f'tcp/0.0.0.0:{port}']},
        'connect': {'endpoints': [f'tcp/{ip}:{port}' for ip in peers]},
        'scouting': {'multicast': {'enabled': False}},          # phone hotspots often drop multicast: use the IP list
        'plugins': {'ros2dds': {'allow': {'publishers': ['/swarm/.*'], 'subscribers': ['/swarm/.*']}}},
    }


def launch_real_setup(context, *args, **kwargs):
    cfg, cfg_path = load_config()
    ground = LaunchConfiguration('ground').perform(context).strip().lower() == 'true'
    use_bridge = LaunchConfiguration('bridge').perform(context).strip().lower() == 'true'
    n_arg = LaunchConfiguration('num_drones').perform(context).strip()
    num_drones = int(n_arg) if n_arg else int(cfg.get('swarm', {}).get('num_drones', 1))
    actions = []

    if not ground:
        drone_id = int(LaunchConfiguration('drone_id').perform(context))
        fcu_url = LaunchConfiguration('fcu_url').perform(context).strip()
        tgt_system = LaunchConfiguration('tgt_system').perform(context).strip()
        lidar_z = LaunchConfiguration('lidar_z').perform(context).strip()
        drone_name = f'drone{drone_id}'
        sysid = str(drone_id + 1)

        # 1. Anchor 'world' -> 'map' with wall clock (use_sim_time=False)
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{drone_name}_world_to_map_tf',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
            parameters=[{'use_sim_time': False}],
        ))
        # 2. Static TF: droneX/base_link -> droneX/lidar_link
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{drone_name}_base_to_lidar_tf',
            arguments=['0', '0', lidar_z, '0', '0', '0', f'{drone_name}/base_link', f'{drone_name}/lidar_link'],
            parameters=[{'use_sim_time': False}],
        ))
        # 3. Hardware MAVROS Node (Cube Orange+ via USB or TELEM2 UART)
        actions.append(ExecuteProcess(
            cmd=[
                'ros2', 'launch', 'mavros', 'apm.launch',
                f'fcu_url:={fcu_url}',
                f'namespace:={drone_name}/mavros',
                f'uas_prefix:=/uas{sysid}',
                f'tgt_system:={tgt_system}',
            ],
            output='screen',
        ))
    else:
        drone_id = -1
        use_bridge = True

    # 4. zenoh bridge: the ONLY link between machines
    if use_bridge:
        problems = network_problems()
        if problems:
            text = '\n  - '.join(['[swarm] NOT starting the swarm bridge:'] + problems)
            return actions + [LogInfo(msg=text), Shutdown(reason='network setup incomplete')] if ground else \
                actions + [LogInfo(msg=text + '\n  (MAVROS keeps running: this drone flies alone, without peers.)')]
        conf = bridge_config(drone_id, num_drones, cfg.get('network', {}), ground)
        conf_path = f'/tmp/swarm_bridge_{"ground" if ground else f"drone{drone_id}"}.json5'
        with open(conf_path, 'w') as f:
            json.dump(conf, f, indent=2)
        who = 'ground station' if ground else f'drone{drone_id}'
        actions.append(LogInfo(msg=f'[swarm] bridge for {who}: {num_drones} drones, dialling '
                                   f'{conf["connect"]["endpoints"]} (config {conf_path}, from {cfg_path})'))
        actions.append(ExecuteProcess(cmd=[BRIDGE_EXE, '-c', conf_path], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drone_id', default_value='0', description='Drone index (0 -> /drone0)'),
        DeclareLaunchArgument('fcu_url', default_value='/dev/ttyACM0:921600', description='Serial/UDP FCU connection'),
        DeclareLaunchArgument('tgt_system', default_value='1', description='MAVLink SYSID_THISMAV of the FCU'),
        DeclareLaunchArgument('lidar_z', default_value='0.08', description='LiDAR height offset above base_link (m)'),
        DeclareLaunchArgument('bridge', default_value='true', description='Start the zenoh bridge (Wi-Fi link to peers)'),
        DeclareLaunchArgument('ground', default_value='false', description='Laptop: start ONLY the bridge'),
        DeclareLaunchArgument('num_drones', default_value='', description='Swarm size (default: swarm.num_drones in swarm.yaml)'),
        OpaqueFunction(function=launch_real_setup),
    ])