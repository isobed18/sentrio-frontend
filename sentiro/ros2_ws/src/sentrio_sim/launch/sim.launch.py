"""
SENTRIO Gazebo Harmonic simulation launch.

Komponentler:
  • gz sim                         — Gazebo Harmonic dünyası + diff-drive robot
  • robot_state_publisher          — URDF -> /tf
  • ros_gz_bridge                  — gz <-> ROS 2 topic eşleme
  • static TF                      — base_link -> laser_frame, imu_link
  • cartographer + occupancy_grid  — SLAM
  • rosbridge_websocket            — Web UI (ws://localhost:9090)
  • online_navigator.py            — PC bağlı mod: frontier + A* + goal_pose
  • offline_wander.py              — PC kopuk mod: VFH-lite wander

Modlar (mode arg):
  mode:=online    →  Online navigator çalışır (varsayılan)
  mode:=offline   →  Offline wander çalışır (PC bağlı kopukmuş gibi davranış)
  mode:=manual    →  Hiç otonomi yok, sadece sim+SLAM (cmd_vel'i UI gönderir)

Diğer argümanlar:
  headless:=true  →  GUI kapalı (server only)
  x, y, yaw       →  Robot başlangıç pozu (varsayılan 0,0,0)

Örnek:
  ros2 launch sentrio_sim sim.launch.py mode:=online headless:=false
  ros2 launch sentrio_sim sim.launch.py mode:=offline
  ros2 launch sentrio_sim sim.launch.py mode:=manual
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_sim   = get_package_share_directory('sentrio_sim')
    pkg_carto = get_package_share_directory('sentrio_cartographer')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    urdf_xacro = os.path.join(pkg_sim, 'urdf', 'sentrio.urdf.xacro')
    bridge_cfg = os.path.join(pkg_sim, 'config', 'bridge.yaml')
    carto_cfg  = os.path.join(pkg_carto, 'config')

    headless        = LaunchConfiguration('headless')
    mode            = LaunchConfiguration('mode')
    spawn_x         = LaunchConfiguration('x')
    spawn_y         = LaunchConfiguration('y')
    spawn_yaw       = LaunchConfiguration('yaw')
    world_name      = LaunchConfiguration('world')
    realistic_scan  = LaunchConfiguration('realistic_scan')

    declare_args = [
        DeclareLaunchArgument('headless', default_value='false',
                              description='gz sim GUI olmadan calistir (server only)'),
        DeclareLaunchArgument('mode', default_value='online',
                              description='online | offline | manual'),
        DeclareLaunchArgument('world', default_value='challenge_room',
                              description='empty_room | challenge_room | two_room | l_corridor'),
        DeclareLaunchArgument('realistic_scan', default_value='false',
                              description='true: gz lidar ESP32 stop-and-go gibi 12s/tur publish eder'),
        # Spawn 0,0 (gz odom relative origin) — challenge_room ic duvarlar zaten kesif zorlar
        DeclareLaunchArgument('x',   default_value='0.0'),
        DeclareLaunchArgument('y',   default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]
    # World dosya yolu — runtime'da arg'a gore secilir
    from launch.substitutions import PathJoinSubstitution
    world_file = PathJoinSubstitution([pkg_sim, 'worlds', [world_name, '.sdf']])

    # ── 1. gz sim ─────────────────────────────────────────────────────
    gz_sim_normal = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 3 ', world_file, ' --render-engine ogre2'],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=LaunchConfigurationEquals('headless', 'false'),
    )
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -s -v 3 ', world_file, ' --render-engine ogre2'],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=LaunchConfigurationEquals('headless', 'true'),
    )

    # ── 2. robot_state_publisher ──────────────────────────────────────
    robot_description = ParameterValue(Command(['xacro ', urdf_xacro]), value_type=str)
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
    )

    # ── 3. Robot spawn ────────────────────────────────────────────────
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', name='spawn_sentrio',
        output='screen',
        arguments=[
            '-name', 'sentrio',
            '-topic', 'robot_description',
            '-x', spawn_x, '-y', spawn_y, '-z', '0.05',
            '-Y', spawn_yaw,
        ],
    )

    # ── 4. ros_gz_bridge ──────────────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
        output='screen',
        parameters=[{'use_sim_time': True, 'config_file': bridge_cfg}],
    )

    # ── 5. Static TF ──────────────────────────────────────────────────
    tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher', name='base_to_laser',
        arguments=['--x', '0.04', '--y', '0', '--z', '0.041',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
        parameters=[{'use_sim_time': True}],
    )
    tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher', name='base_to_imu',
        arguments=['--x', '0.0', '--y', '0', '--z', '0.035',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': True}],
    )

    # ── 6. Cartographer + occupancy grid ──────────────────────────────
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=['-configuration_directory', carto_cfg,
                   '-configuration_basename', 'sentrio.lua'],
        remappings=[('scan', '/scan'), ('imu', '/imu/data_raw')],
    )
    occupancy_grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node', output='screen',
        parameters=[{'use_sim_time': True}],
        # 25mm cozunurluk: proje gereksinimi mm hassasiyet, makul bellek
        arguments=['-resolution', '0.025', '-publish_period_sec', '0.5'],
    )

    # ── 7. Rosbridge ──────────────────────────────────────────────────
    rosbridge = ExecuteProcess(
        cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
        output='screen',
    )

    # ── 8. Otonomi düğümleri (mode'a göre koşullu) ─────────────────────
    online_nav = Node(
        package='sentrio_cartographer', executable='online_navigator.py',
        name='sentrio_online_navigator', output='screen',
        parameters=[{'use_sim_time': True}],
        condition=LaunchConfigurationEquals('mode', 'online'),
    )

    offline_wander = Node(
        package='sentrio_cartographer', executable='offline_wander.py',
        name='sentrio_offline_wander', output='screen',
        parameters=[{'use_sim_time': True}],
        condition=LaunchConfigurationEquals('mode', 'offline'),
    )

    # Map kroki generator: STATE_COMPLETE'te boyutlu kroki (PGM/PNG/JSON)
    # Sadece online mode'da yararli (offline mode SLAM uretmiyor — wander)
    # map_kroki: Birincil cikti ~/sentrio_kroki, ikincil olarak repo dizini
    # /mnt/c/.../sentiro/kroki/ (gitignore'da, paylasilmaz ama kullanici gorur)
    map_kroki = Node(
        package='sentrio_cartographer', executable='map_kroki.py',
        name='sentrio_map_kroki', output='screen',
        parameters=[{
            'use_sim_time': True,
            'secondary_dir': '/mnt/c/Users/ishak/sentro-frontend/sentiro/kroki',
        }],
        condition=LaunchConfigurationEquals('mode', 'online'),
    )

    # CycloneDDS — Jazzy fastcdr ABI bypass
    rmw_env = SetEnvironmentVariable(name='RMW_IMPLEMENTATION', value='rmw_cyclonedds_cpp')

    return LaunchDescription([rmw_env] + declare_args + [
        gz_sim_normal,
        gz_sim_headless,
        rsp,
        spawn_robot,
        bridge,
        tf_laser,
        tf_imu,
        cartographer,
        occupancy_grid,
        rosbridge,
        online_nav,
        offline_wander,
        map_kroki,
    ])
