"""
SENTRIO Real Robot Bringup — gercek robotla calistir (sim YOK)

ESP32 firmware UDP/8888'e baglanir; bu launch:
  • micro-ros-agent (UDP4 port 8888) -> ESP32'yi bekler ve baglar
  • static TF: base_link -> laser_frame, imu_link
  • Cartographer SLAM (online mode konfigi)
  • Map kroki generator (MAPPING_COMPLETE'te boyutlu kroki)
  • Online navigator (frontier + A* + goal_pose)
  • Rosbridge_websocket (web UI)

Kullanim:
  ros2 launch sentrio_cartographer robot_bringup.launch.py
  ros2 launch sentrio_cartographer robot_bringup.launch.py mode:=manual
  ros2 launch sentrio_cartographer robot_bringup.launch.py with_navigator:=false

Web UI:  sentiro/web/index.html'i tarayicida ac (ws://localhost:9090)
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_carto = get_package_share_directory('sentrio_cartographer')
    carto_cfg = os.path.join(pkg_carto, 'config')

    mode = LaunchConfiguration('mode')
    with_navigator = LaunchConfiguration('with_navigator')
    rosbridge_port = LaunchConfiguration('rosbridge_port')

    declare_args = [
        DeclareLaunchArgument('mode', default_value='online',
                              description='online | manual (offline ESP32 firmware\'inde calisir)'),
        DeclareLaunchArgument('with_navigator', default_value='true',
                              description='online_navigator.py calistir (frontier + A*)'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
    ]

    rmw_env = SetEnvironmentVariable(name='RMW_IMPLEMENTATION', value='rmw_cyclonedds_cpp')

    # ── 1. micro-ROS agent (ESP32 baglanti noktasi) ───────────────────
    micro_agent = Node(
        package='micro_ros_agent', executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
    )

    # ── 2. Static TF ──────────────────────────────────────────────────
    # base_footprint -> base_link (Cartographer published_frame=base_footprint)
    # Duz zeminde base_footprint ile base_link identity transform
    tf_footprint = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='footprint_to_base',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
    )
    tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['--x', '0.0', '--y', '0', '--z', '0.10',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
    )
    tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['--x', '0.0', '--y', '0', '--z', '0.05',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
    )

    # ── 3. Cartographer ───────────────────────────────────────────────
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node',
        name='cartographer_node', output='screen',
        arguments=['-configuration_directory', carto_cfg,
                   '-configuration_basename', 'sentrio.lua'],
        remappings=[('scan', '/scan'), ('imu', '/imu/data_raw')],
    )
    occupancy_grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node', output='screen',
        arguments=['-resolution', '0.025', '-publish_period_sec', '0.5'],
    )

    # ── 4. Online navigator (opsiyonel, default ON) ───────────────────
    online_nav = Node(
        package='sentrio_cartographer', executable='online_navigator.py',
        name='sentrio_online_navigator', output='screen',
        condition=IfCondition(with_navigator),
    )

    # ── 5. Map kroki generator ────────────────────────────────────────
    # Birincil cikti ~/sentrio_kroki, ikincil repo dizinine kopya (gitignore'da)
    map_kroki = Node(
        package='sentrio_cartographer', executable='map_kroki.py',
        name='sentrio_map_kroki', output='screen',
        parameters=[{
            'secondary_dir': '/mnt/c/Users/ishak/sentro-frontend/sentiro/kroki',
        }],
    )

    # ── 6. Rosbridge web UI ───────────────────────────────────────────
    rosbridge = ExecuteProcess(
        cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml',
             ['port:=', rosbridge_port]],
        output='screen',
    )

    return LaunchDescription([rmw_env] + declare_args + [
        micro_agent,
        tf_footprint, tf_laser, tf_imu,
        cartographer, occupancy_grid,
        online_nav, map_kroki,
        rosbridge,
    ])
