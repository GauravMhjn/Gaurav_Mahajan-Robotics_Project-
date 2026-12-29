"""ONE COMMAND: rover detects obstacles, drives itself, builds the map with SLAM and saves it.

  ros2 launch mine_rover_description auto_map.launch.py
  ros2 launch mine_rover_description auto_map.launch.py speed:=0.15   # slower (slow VM)

Gazebo + EKF + safety filter + slam_toolbox + RViz (slam.launch.py) + auto_explore.py.
Map: ~/mine_ws/src/mine_rover_description/maps/mine_map.yaml (every 60 s, at the end, on Ctrl+C).
Gas / heat zones are not obstacles here (hazard_stop:=false), so the whole tunnel is mapped.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('mine_rover_description')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'slam.launch.py')),
        launch_arguments={'hazard_stop': 'false'}.items())

    explore = Node(
        package='mine_rover_description', executable='auto_explore.py',
        parameters=[{'use_sim_time': True,
                     'cruise_speed': ParameterValue(LaunchConfiguration('speed'), value_type=float)}],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.25'),
        slam,
        # Start driving once Gazebo, the rover and slam_toolbox (starts at 8 s) are up
        TimerAction(period=12.0, actions=[explore]),
    ])
