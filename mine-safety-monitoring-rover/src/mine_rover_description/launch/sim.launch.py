import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def bridge_and_helpers(context):
    """Bridge + optional EKF and safety filter.

    use_safety:=true -> bridge sends /cmd_vel_safe (not /cmd_vel) to Gazebo, and
                        safety_filter.py turns /cmd_vel into /cmd_vel_safe.
    use_ekf:=true    -> Gazebo's odom->base_footprint TF is moved off /tf, and the
                        robot_localization EKF (wheel speed + IMU gyro) publishes it.
    """
    pkg = get_package_share_directory('mine_rover_description')
    use_ekf = LaunchConfiguration('use_ekf').perform(context).lower() == 'true'
    use_safety = LaunchConfiguration('use_safety').perform(context).lower() == 'true'

    remaps = []
    if use_safety:
        remaps.append(('cmd_vel', 'cmd_vel_safe'))
    if use_ekf:
        remaps.append(('tf', 'gz_odom_tf'))

    actions = [Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        remappings=remaps,
        output='screen')]

    if use_ekf:
        actions.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            parameters=[os.path.join(pkg, 'config', 'ekf.yaml'), {'use_sim_time': True}],
            output='screen'))
    if use_safety:
        actions.append(Node(
            package='mine_rover_description', executable='safety_filter.py',
            parameters=[{'use_sim_time': True}],
            output='screen'))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('mine_rover_description')
    xacro_file = os.path.join(pkg, 'urdf', 'mine_rover.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'mine_tunnel.sdf')

    use_ultrasonic = LaunchConfiguration('use_ultrasonic')
    use_imu = LaunchConfiguration('use_imu')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file,
                 ' use_ultrasonic:=', use_ultrasonic,
                 ' use_imu:=', use_imu]),
        value_type=str)

    # Starts Ignition Gazebo Fortress with our world, running immediately (-r)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_file}'}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    # Model name MUST be mine_rover (bridge topics depend on it)
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-name', 'mine_rover', '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.1'],
        output='screen')

    env_sim = Node(
        package='mine_rover_description', executable='mine_env_sim.py',
        parameters=[{'use_sim_time': True}], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_ultrasonic', default_value='true'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('use_safety', default_value='false'),
        gz_sim, rsp, spawn, env_sim,
        OpaqueFunction(function=bridge_and_helpers),
    ])

