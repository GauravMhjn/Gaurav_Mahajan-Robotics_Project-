import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mine_rover_description')

    # Use the Phase 1 view if installed, otherwise the navigation view with the
    # fixed frame switched to odom (there is no map frame without SLAM)
    rviz_args = ['-d', os.path.join(pkg, 'config', 'mine.rviz')]
    if not os.path.exists(rviz_args[1]):
        rviz_args = ['-d', os.path.join(pkg, 'config', 'nav.rviz'), '-f', 'odom']

    use_ultrasonic = LaunchConfiguration('use_ultrasonic')
    use_imu = LaunchConfiguration('use_imu')
    use_rviz = LaunchConfiguration('rviz')

    # Gazebo + robot + bridge + gas simulator (unchanged sim.launch.py)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'use_ultrasonic': use_ultrasonic, 'use_imu': use_imu}.items())

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=rviz_args,
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_ultrasonic', default_value='true'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        sim,
        rviz,
    ])
