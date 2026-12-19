import json
import math
import os
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

WORLD_ALIASES = {
    'maze': 'world_with_maze.sdf',
    'world_with_maze': 'world_with_maze.sdf',
    'normal': 'artemis_world.sdf',
    'artemis': 'artemis_world.sdf',
    'artemis_world': 'artemis_world.sdf',
}

# isolated:=true -> every drone gets its own ROS domain, like its own Raspberry Pi.
DOMAIN_BASE = 10          # drone i lives in ROS_DOMAIN_ID 10 + i
BRIDGE_PORT_BASE = 7447   # drone i's zenoh bridge listens on 7447 + i
GROUND_PORT = 7446        # the "laptop" bridge (dashboard side)
BRIDGE_EXE = 'zenoh-bridge-ros2dds'
SIM_LAYOUT_FILE = '/tmp/swarm_sim_layout.json'   # read by drone_api_new.run_mission() to place each drone

# Where the simulated D435i sits on the drone. Must match d435i_link in the drone's model.sdf.xacro.
D435I_XYZ = (0.13, 0.0, -0.02)
# Sideways offset (+y = left) of each image sensor from the centre of the camera
D435I_IMAGERS = {'infra1': 0.0175, 'infra2': -0.0325, 'depth': 0.0175, 'color': 0.0325}


def camera_nodes(drone_name: str, pitch_deg: float, env: dict) -> list:
    """ROS side of one drone's simulated D435i: image/IMU bridge and camera frames."""
    cam = f'/{drone_name}/camera'
    image, info = 'sensor_msgs/msg/Image[gz.msgs.Image', 'sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
    topics = [f'{cam}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU']
    for sensor in D435I_IMAGERS:
        raw = 'image_raw' if sensor == 'color' else 'image_rect_raw'
        topics += [f'{cam}/{sensor}/{raw}@{image}', f'{cam}/{sensor}/camera_info@{info}']
    nodes = [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{drone_name}_camera_bridge',
        arguments=topics,
        output='screen',
        additional_env=env,
    )]

    def static_tf(name, xyz, rpy, parent, child):
        args = []
        for flag, value in zip(('--x', '--y', '--z', '--roll', '--pitch', '--yaw'), (*xyz, *rpy)):
            args += [flag, str(value)]
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'{drone_name}_{name}_tf',
            arguments=args + ['--frame-id', f'{drone_name}/{parent}', '--child-frame-id', f'{drone_name}/{child}'],
            parameters=[{'use_sim_time': True}],
            additional_env=env,
        )

    nodes.append(static_tf('base_to_d435i', D435I_XYZ, (0.0, math.radians(pitch_deg), 0.0), 'base_link', 'd435i_link'))
    for sensor, y in D435I_IMAGERS.items():
        # Optical frame: z out of the lens, x right, y down
        nodes.append(static_tf(f'd435i_to_{sensor}', (0.0, y, 0.0), (-math.pi / 2, 0.0, -math.pi / 2),
                               'd435i_link', f'camera_{sensor}_optical_frame'))
    return nodes


def resolve_spacing(context, config_path: str) -> float:
    cli_val = LaunchConfiguration('y_spacing').perform(context).strip()
    if cli_val:
        return float(cli_val)
    if os.path.exists(config_path):
        with open(config_path, 'r') as f:
            cfg = yaml.safe_load(f) or {}
            return float(cfg.get('swarm', {}).get('y_spacing', 2.0))
    return 2.0


def sim_bridge(name: str, domain: int, listen_port: int, dial_ports: list) -> ExecuteProcess:
    """A zenoh bridge for one simulated machine: same shape as on the real Pis, but on 127.0.0.1."""
    conf = {
        'mode': 'router',
        'listen': {'endpoints': [f'tcp/127.0.0.1:{listen_port}']},
        'connect': {'endpoints': [f'tcp/127.0.0.1:{p}' for p in dial_ports]},
        'scouting': {'multicast': {'enabled': False}},
        'plugins': {'ros2dds': {'domain': domain,
                                'allow': {'publishers': ['/swarm/.*'], 'subscribers': ['/swarm/.*']}}},
    }
    path = f'/tmp/swarm_sim_bridge_{name}.json5'
    with open(path, 'w') as f:
        json.dump(conf, f, indent=2)
    return ExecuteProcess(cmd=[BRIDGE_EXE, '-c', path], output='screen',
                          additional_env={'ROS_DOMAIN_ID': str(domain)})


def launch_setup(context, *args, **kwargs):
    home_dir = os.path.expanduser('~')
    swarm_share = get_package_share_directory('swarm')
    config_path = os.path.join(swarm_share, 'config', 'swarm.yaml')

    # Point to ardupilot_gazebo for all simulation-only assets
    gz_pkg_root = os.path.join(home_dir, 'ardupilot_ws', 'src', 'ardupilot_gazebo')
    xacro_path = os.path.join(gz_pkg_root, 'models', 'iris_with_gimbal_custom', 'model.sdf.xacro')
    worlds_dir = os.path.join(gz_pkg_root, 'worlds')

    raw_world = LaunchConfiguration('world').perform(context).strip().lower()
    world_file = WORLD_ALIASES.get(
        raw_world, raw_world if raw_world.endswith('.sdf') else f'{raw_world}.sdf'
    )
    world_path = os.path.join(worlds_dir, world_file)

    isolated = LaunchConfiguration('isolated').perform(context).strip().lower() == 'true'
    num_drones = int(LaunchConfiguration('num_drones').perform(context))

    def is_on(arg):
        return LaunchConfiguration(arg).perform(context).strip().lower() == 'true'

    camera, lidar, gimbal = is_on('camera'), is_on('lidar'), is_on('gimbal')
    camera_pitch = float(LaunchConfiguration('camera_pitch').perform(context))
    if isolated and shutil.which(BRIDGE_EXE) is None:
        raise RuntimeError(f'isolated:=true needs {BRIDGE_EXE} (see docs/setup_and_launch.md, section 2.3)')
    ground_domain = int(os.environ.get('ROS_DOMAIN_ID', '0') or 0)
    if isolated and DOMAIN_BASE <= ground_domain < DOMAIN_BASE + num_drones:
        raise RuntimeError(f'this terminal uses ROS_DOMAIN_ID={ground_domain}, which a drone needs; use 0')

    def env_for(i):
        """Extra environment that puts a process into drone i's own ROS graph (isolated mode only)."""
        return {'ROS_DOMAIN_ID': str(DOMAIN_BASE + i)} if isolated else {}

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-v 4 -r {world_path}'}.items(),
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    world_to_map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
        parameters=[{'use_sim_time': True}],
    )

    entities = [gz_sim, clock_bridge, world_to_map_tf]   # in this terminal's domain (the "laptop" side)

    spacing = resolve_spacing(context, config_path)
    # Record the layout really spawned: the mission scripts read it, so their world frame always
    # matches Gazebo (a wrong spacing shifts one drone's scans and doubles every wall in the map).
    with open(SIM_LAYOUT_FILE, 'w') as f:
        json.dump({'y_spacing': spacing, 'num_drones': num_drones}, f)
    sitl_bin = os.path.join(home_dir, 'ardupilot_ws', 'src', 'ardupilot', 'build', 'sitl', 'bin', 'arducopter')
    has_sitl_bin = os.path.exists(sitl_bin)

    for i in range(num_drones):
        drone_name = f'drone{i}'
        sysid = str(i + 1)
        fdm_port = str(9002 + (i * 10))
        mavlink_port = str(14550 + (i * 10))
        y_pos = str(i * spacing)

        drone_xml = Command(['xacro ', xacro_path, ' name:=', drone_name, ' fdm_port_in:=', fdm_port,
                             f' d435i:={str(camera).lower()}', f' d435i_pitch_deg:={camera_pitch}',
                             f' lidar:={str(lidar).lower()}', f' gimbal:={str(gimbal).lower()}'])
        entities.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=['-string', drone_xml, '-name', drone_name, '-x', '0.0', '-y', y_pos, '-z', '0.2'],
                output='screen',
            )
        )

        sitl_cmd = [
            'sim_vehicle.py', '-v', 'ArduCopter', '-f', 'gazebo-iris',
            '--model', 'JSON', '-I', str(i), '--no-mavproxy',
            '--sysid', sysid,  # unique MAVLink system ID per vehicle (SYSID_THISMAV)
            '-A', f'--serial0=udpclient:127.0.0.1:{mavlink_port}',
        ]
        if has_sitl_bin:
            sitl_cmd.append('-N')
        entities.append(ExecuteProcess(cmd=sitl_cmd, output='screen'))

        entities.append(
            ExecuteProcess(
                cmd=[
                    'ros2', 'launch', 'mavros', 'apm.launch',
                    f'fcu_url:=udp://127.0.0.1:{mavlink_port}@',
                    f'namespace:={drone_name}/mavros',
                    f'uas_prefix:=/uas{sysid}',
                    f'tgt_system:={sysid}',  # must match the SITL --sysid above
                ],
                output='screen',
                additional_env=env_for(i),
            )
        )

        entities.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name=f'{drone_name}_lidar_bridge',   # 2D LiDAR and downward rangefinder
                arguments=[f'/{drone_name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                           f'/{drone_name}/rangefinder@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
                output='screen',
                additional_env=env_for(i),
            )
        )
        entities.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{drone_name}_base_to_lidar_tf',
                arguments=['0', '0', '0.08', '0', '0', '0', f'{drone_name}/base_link', f'{drone_name}/lidar_link'],
                parameters=[{'use_sim_time': True}],
                additional_env=env_for(i),
            )
        )

        if camera:
            entities += camera_nodes(drone_name, camera_pitch, env_for(i))

        if isolated:
            # Everything a real Pi has on its own: sim clock, map frame, and a bridge to the others.
            entities.append(Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name=f'{drone_name}_clock_bridge',
                arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                output='screen',
                additional_env=env_for(i),
            ))
            entities.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{drone_name}_world_to_map_tf',
                arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
                parameters=[{'use_sim_time': True}],
                additional_env=env_for(i),
            ))
            others = [BRIDGE_PORT_BASE + j for j in range(num_drones) if j != i]
            entities.append(sim_bridge(drone_name, DOMAIN_BASE + i, BRIDGE_PORT_BASE + i, others))

    if isolated:
        drone_ports = [BRIDGE_PORT_BASE + j for j in range(num_drones)]
        entities.append(sim_bridge('ground', ground_domain, GROUND_PORT, drone_ports))
        lines = [f'[swarm] ISOLATED sim: each drone has its own ROS domain, linked only through zenoh bridges '
                 f'(/swarm/* only). This terminal (domain {ground_domain}) is the "laptop".',
                 '[swarm] start each mission in its drone\'s domain, e.g.:']
        lines += [f'          ROS_DOMAIN_ID={DOMAIN_BASE + i} python3 takeoff_land.py --id {i} --num-drones {num_drones}'
                  for i in range(num_drones)]
        lines.append(f'[swarm] dashboard (any terminal in domain {ground_domain}): '
                     f'python3 swarm_dashboard.py --num-drones {num_drones}')
        entities.append(LogInfo(msg='\n'.join(lines)))

    return entities


def generate_launch_description():
    home_dir = os.path.expanduser('~')
    gz_pkg_root = os.path.join(home_dir, 'ardupilot_ws', 'src', 'ardupilot_gazebo')
    models_dir = os.path.join(gz_pkg_root, 'models')
    worlds_dir = os.path.join(gz_pkg_root, 'worlds')

    existing_gz = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_path = f'{models_dir}:{worlds_dir}:{existing_gz}' if existing_gz else f'{models_dir}:{worlds_dir}'

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='normal', description='World: "normal" or "maze"'),
        DeclareLaunchArgument('num_drones', default_value='1', description='Number of drones along Y-axis'),
        DeclareLaunchArgument('y_spacing', default_value='', description='Meters between drones along Y-axis'),
        DeclareLaunchArgument('isolated', default_value='false',
                              description='true: one ROS domain per drone + zenoh bridges, like separate Pis'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='true: add the simulated RealSense D435i and its ROS topics'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0',
                              description='D435i tilt in degrees, positive = looking down'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='false: remove the 2D LiDAR (the exploration scripts need it)'),
        DeclareLaunchArgument('gimbal', default_value='true', description='false: remove the gimbal camera'),
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_path),
        OpaqueFunction(function=launch_setup),
    ])