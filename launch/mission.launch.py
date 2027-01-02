import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('waypoint_navigator')
    nav2 = get_package_share_directory('nav2_bringup')

    headless = LaunchConfiguration('headless')
    waypoints = LaunchConfiguration('waypoints')
    rviz_config = LaunchConfiguration('rviz_config')
    robot_sdf = LaunchConfiguration('robot_sdf')
    world = LaunchConfiguration('world')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'headless': headless,
            'rviz_config_file': rviz_config,
            'robot_sdf': robot_sdf,
            'world': world,
        }.items(),
    )

    initial_pose = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--times', '3', '/initialpose',
             'geometry_msgs/msg/PoseWithCovarianceStamped',
             '{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, '
             'orientation: {w: 1.0}}}}'],
        output='screen',
    )

    navigator = Node(
        package='waypoint_navigator',
        executable='waypoint_navigator',
        parameters=[waypoints],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('waypoints',
                              default_value=os.path.join(pkg, 'config', 'waypoints.yaml')),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(get_package_share_directory('nav2_minimal_tb3_sim'),
                                       'worlds', 'tb3_sandbox.sdf.xacro')),
        DeclareLaunchArgument(
            'robot_sdf',
            default_value=os.path.join(get_package_share_directory('nav2_minimal_tb3_sim'),
                                       'urdf', 'gz_waffle.sdf.xacro')),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(pkg, 'config', 'mission.rviz')),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        sim,
        TimerAction(period=15.0, actions=[initial_pose]),
        TimerAction(period=25.0, actions=[navigator]),
    ])
