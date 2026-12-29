"""Target detection (camera + LiDAR) and optional auto-approach.

Run while slam.launch.py or nav.launch.py is running:
  ros2 launch mine_rover_description vision.launch.py                          # detect only
  ros2 launch mine_rover_description vision.launch.py follow:=true             # drive to target (servo)
  ros2 launch mine_rover_description vision.launch.py follow:=true mode:=nav2  # drive via Nav2
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    detector = Node(
        package='mine_rover_description', executable='target_detector.py',
        parameters=[{'use_sim_time': True,
                     'target_frame': LaunchConfiguration('target_frame')}],
        output='screen')

    follower = Node(
        package='mine_rover_description', executable='target_follower.py',
        parameters=[{'use_sim_time': True,
                     'mode': LaunchConfiguration('mode'),
                     'standoff': 1.0}],
        condition=IfCondition(LaunchConfiguration('follow')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('follow', default_value='false'),
        DeclareLaunchArgument('mode', default_value='servo'),
        DeclareLaunchArgument('target_frame', default_value='map'),
        detector,
        follower,
    ])

