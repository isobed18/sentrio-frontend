import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('sentrio_cartographer')
    config_dir = os.path.join(pkg_dir, 'config')

    return LaunchDescription([
        # ─── micro-ROS Agent (ESP32 WiFi/UDP bağlantısı) ────────────────
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['udp4', '--port', '8888'],
            output='screen'
        ),

        # ─── Static TF: base_link → laser_frame ────────────────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.10',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                       '--frame-id', 'base_link', '--child-frame-id', 'laser_frame']
        ),

        # ─── Static TF: base_link → imu_link ───────────────────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.05',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link']
        ),

        # ─── Google Cartographer ────────────────────────────────────────
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-configuration_directory', config_dir,
                '-configuration_basename', 'sentrio.lua'
            ],
            remappings=[
                ('scan', '/scan'),
                ('imu', '/imu/data_raw')
            ]
        ),

        # ─── Occupancy Grid (harita → grid dönüşümü) ───────────────────
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
            arguments=[
                '-resolution', '0.05',
                '-publish_period_sec', '1.0'
            ]
        ),

        # ─── Rosbridge (Web UI bağlantısı) ─────────────────────────────
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen'
        ),
    ])
