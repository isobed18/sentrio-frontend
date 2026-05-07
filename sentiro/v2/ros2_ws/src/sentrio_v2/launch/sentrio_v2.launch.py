"""
SENTRIO V2 — Robot bringup
============================================================================
Tek launch ile tum sistem ayaga kalkar:

  1. micro_ros_agent (UDP4 :8888)            ESP32 baglanti noktasi
  2. static TF (base_footprint -> base_link, base_link -> laser_frame, imu_link)
  3. cartographer_node + occupancy_grid_node
  4. pose_publisher.py    (TF -> /robot_pose @ 10Hz)
  5. cmd_vel_mux.py       (/mode + /cmd_vel_manual + /cmd_vel_auto -> /cmd_vel)
  6. navigator.py         (/goal_pose -> A* -> /cmd_vel_auto)
  7. kroki_saver.py       (/save_kroki -> kroki dosyalari)
  8. rosbridge_websocket  ws://0.0.0.0:9090

Kullanim:
  ros2 launch sentrio_v2 sentrio_v2.launch.py
  ros2 launch sentrio_v2 sentrio_v2.launch.py rosbridge_port:=9091

Web UI: sentiro/v2/web/index.html'i tarayicida ac, otomatik ws://localhost:9090.
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable,
    LogInfo,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('sentrio_v2')
    cfg = os.path.join(pkg, 'config')
    cyclone_xml = os.path.join(cfg, 'cyclonedds.xml')

    rosbridge_port = LaunchConfiguration('rosbridge_port')
    secondary_dir  = LaunchConfiguration('kroki_secondary_dir')

    declare_args = [
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument(
            'kroki_secondary_dir',
            default_value='/mnt/c/Users/ishak/sentrio-frontend/sentiro/kroki',
            description='Kroki dosyalari Windows tarafina kopya icin (bos = sadece WSL)',
        ),
    ]

    # ── DDS ayarlari ─────────────────────────────────────────────────
    # WSL'de multicast calismiyor. CycloneDDS'i localhost-only modda
    # calistirmak tum node'larin birbirini bulmasi icin SART.
    rmw_env = SetEnvironmentVariable(
        name='RMW_IMPLEMENTATION', value='rmw_cyclonedds_cpp')
    cyclone_env = SetEnvironmentVariable(
        name='CYCLONEDDS_URI', value='file://' + cyclone_xml)

    log_start = LogInfo(msg=[
        '\n',
        '╔══════════════════════════════════════════════════════════╗\n',
        '║            SENTRIO V2 — Sistem baslatiliyor             ║\n',
        '╚══════════════════════════════════════════════════════════╝\n',
        '  CycloneDDS config: ', cyclone_xml, '\n',
        '  Cartographer config dir: ', cfg,
    ])

    # 1) micro-ROS agent
    micro_agent = Node(
        package='micro_ros_agent', executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
    )

    # 2) Static TF
    tf_footprint = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='footprint_to_base',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'],
    )
    tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.10',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
    )
    tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.05',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
    )

    # 3) Cartographer
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node',
        name='cartographer_node', output='screen',
        arguments=['-configuration_directory', cfg,
                   '-configuration_basename', 'sentrio_v2.lua'],
        remappings=[('scan', '/scan'), ('imu', '/imu/data_raw')],
    )
    occupancy = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node', output='screen',
        arguments=['-resolution', '0.025', '-publish_period_sec', '0.5'],
    )

    # 4) Pose publisher
    pose_pub = Node(
        package='sentrio_v2', executable='pose_publisher.py',
        name='sentrio_pose_publisher', output='screen',
    )

    # 5) cmd_vel mux
    mux = Node(
        package='sentrio_v2', executable='cmd_vel_mux.py',
        name='sentrio_cmd_vel_mux', output='screen',
    )

    # 6) Navigator
    navigator = Node(
        package='sentrio_v2', executable='navigator.py',
        name='sentrio_v2_navigator', output='screen',
    )

    # 7) Kroki saver
    kroki = Node(
        package='sentrio_v2', executable='kroki_saver.py',
        name='sentrio_v2_kroki', output='screen',
        parameters=[{'secondary_dir': secondary_dir}],
    )

    # 8) Rosbridge — port parametresi duz string olarak verilmeli
    rosbridge = ExecuteProcess(
        cmd=[
            'ros2', 'launch', 'rosbridge_server',
            'rosbridge_websocket_launch.xml',
            'port:=9090',
        ],
        output='screen',
    )

    return LaunchDescription(
        [rmw_env, cyclone_env, log_start]
        + declare_args
        + [
            micro_agent,
            tf_footprint, tf_laser, tf_imu,
            cartographer, occupancy,
            pose_pub, mux, navigator, kroki,
            rosbridge,
        ]
    )
