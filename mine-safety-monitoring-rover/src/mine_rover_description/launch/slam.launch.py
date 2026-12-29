"""Mapping: Gazebo + EKF + safety filter + slam_toolbox + RViz.

  ros2 launch mine_rover_description slam.launch.py            # drive with teleop, build map
  ros2 launch mine_rover_description slam.launch.py nav:=true  # also run Nav2 while mapping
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

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'use_ekf': LaunchConfiguration('use_ekf'),
            'use_safety': LaunchConfiguration('use_safety'),
            'use_ultrasonic': LaunchConfiguration('use_ultrasonic'),
            'use_imu': 'true',
        }.items())

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        parameters=[os.path.join(pkg, 'config', 'slam.yaml'), {'use_sim_time': True}],
        output='screen')

    # Nav2 without map_server/AMCL: the map and map->odom come from slam_toolbox
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': os.path.join(pkg, 'config', 'nav2_params.yaml'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('nav')))

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'config', 'nav.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_safety', default_value='true'),
        DeclareLaunchArgument('use_ultrasonic', default_value='true'),
        sim,
        rviz,
        # Give Gazebo time to start and spawn the rover before SLAM / Nav2
        TimerAction(period=8.0, actions=[slam, nav2]),
    ])

