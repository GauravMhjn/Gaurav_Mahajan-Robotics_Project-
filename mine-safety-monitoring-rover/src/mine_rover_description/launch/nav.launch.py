"""Navigation on a saved map: Gazebo + EKF + safety filter + map_server/AMCL + Nav2 + RViz.

  ros2 launch mine_rover_description nav.launch.py
  ros2 launch mine_rover_description nav.launch.py map:=/full/path/to/other_map.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mine_rover_description')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    # Maps are saved in the source folder so a rebuild is not needed after saving
    default_map = os.path.join(pkg, 'maps', 'mine_map.yaml')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_ekf': LaunchConfiguration('use_ekf'),
            'use_safety': LaunchConfiguration('use_safety'),
            'use_ultrasonic': LaunchConfiguration('use_ultrasonic'),
            'use_imu': 'true',
        }.items())

    # map_server + AMCL (particle filter localization) -> publishes map->odom
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': nav2_params,
        }.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': nav2_params,
        }.items())

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'config', 'nav.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_safety', default_value='true'),
        DeclareLaunchArgument('use_ultrasonic', default_value='true'),
        sim,
        rviz,
        TimerAction(period=8.0, actions=[localization, navigation]),
    ])

