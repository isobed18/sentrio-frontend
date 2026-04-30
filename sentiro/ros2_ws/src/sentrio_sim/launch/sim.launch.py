"""
SENTRIO Gazebo Harmonic simulation launch.

Komponentler:
  1. gz sim   — Gazebo Harmonic + dünya + diff drive robot
  2. ros_gz_bridge — gz <-> ROS 2 topic eşleme
  3. robot_state_publisher — URDF -> /tf
  4. cartographer_ros + occupancy_grid_node — SLAM
  5. rosbridge_websocket — Web UI bağlantısı (ws://localhost:9090)
  6. (opsiyonel) navigator.py — frontier exploration

Kullanım:
  ros2 launch sentrio_sim sim.launch.py            # gui açık, navigator pasif
  ros2 launch sentrio_sim sim.launch.py headless:=true   # gui kapalı (server only)
  ros2 launch sentrio_sim sim.launch.py navigator:=true  # frontier exploration aç
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_sim   = get_package_share_directory('sentrio_sim')
    pkg_carto = get_package_share_directory('sentrio_cartographer')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_sim, 'worlds', 'empty_room.sdf')
    urdf_xacro = os.path.join(pkg_sim, 'urdf', 'sentrio.urdf.xacro')
    bridge_cfg = os.path.join(pkg_sim, 'config', 'bridge.yaml')
    carto_cfg  = os.path.join(pkg_carto, 'config')

    headless   = LaunchConfiguration('headless')
    use_navigator = LaunchConfiguration('navigator')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_yaw = LaunchConfiguration('yaw')

    declare_args = [
        DeclareLaunchArgument('headless', default_value='false',
                              description='Set true to run gz sim without GUI'),
        DeclareLaunchArgument('navigator', default_value='false',
                              description='Run sentrio_cartographer navigator.py'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    # ── 1. gz sim
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', '-v 3 ', world_file, ' ',
                        '--render-engine ogre2'],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ── 2. robot_state_publisher (xacro -> robot_description)
    robot_description = ParameterValue(
        Command(['xacro ', urdf_xacro]),
        value_type=str
    )
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }],
    )

    # ── 3. Robot'u dünyaya spawn et
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_sentrio',
        output='screen',
        arguments=[
            '-name', 'sentrio',
            '-topic', 'robot_description',
            '-x', spawn_x, '-y', spawn_y, '-z', '0.05',
            '-Y', spawn_yaw,
        ],
    )

    # ── 4. ros_gz_bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'config_file': bridge_cfg,
        }],
    )

    # ── 5. Static TF: base_link -> laser_frame, base_link -> imu_link
    #    Gazebo sensor frame'leri "<robot>/base_link/laser_frame" gibi geliyor;
    #    Cartographer'in beklediği "laser_frame" / "imu_link" frame'lerine
    #    statik bir bridge layer kuruyoruz.
    tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['--x', '0.04', '--y', '0', '--z', '0.041',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
        parameters=[{'use_sim_time': True}],
    )
    tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['--x', '0.0', '--y', '0', '--z', '0.035',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': True}],
    )

    # ── 6. Cartographer (gerçek sistemle aynı config)
    cartographer = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '-configuration_directory', carto_cfg,
            '-configuration_basename', 'sentrio.lua',
        ],
        remappings=[
            ('scan', '/scan'),
            ('imu', '/imu/data_raw'),
        ],
    )
    occupancy_grid = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
    )

    # ── 7. Rosbridge (web UI ws://localhost:9090)
    rosbridge = ExecuteProcess(
        cmd=['ros2', 'launch', 'rosbridge_server', 'rosbridge_websocket_launch.xml'],
        output='screen',
    )

    # ── 8. Navigator (opsiyonel)
    navigator = Node(
        package='sentrio_cartographer',
        executable='navigator.py',
        name='sentrio_navigator',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_navigator),
    )

    # ÖNEMLİ: Jazzy'de cartographer_ros ve rosbridge_msgs binary'lerinin fastcdr 2.2.5 ile
    # ABI uyumsuzluğu sorunu var (undefined symbol _ZN8eprosima7fastcdr3Cdr9serializeEj).
    # CycloneDDS RMW kullanarak bu sorunu by-pass ediyoruz.
    rmw_env = SetEnvironmentVariable(name='RMW_IMPLEMENTATION', value='rmw_cyclonedds_cpp')

    return LaunchDescription([rmw_env] + declare_args + [
        gz_sim,
        rsp,
        spawn_robot,
        bridge,
        tf_laser,
        tf_imu,
        cartographer,
        occupancy_grid,
        rosbridge,
        navigator,
    ])
