import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('autonomous_library_robot')
    world_path = os.path.join(pkg_share, 'worlds', 'library_world.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'library_robot.urdf.xacro')

    doc = xacro.process_file(xacro_file)
    robot_description = {'robot_description': doc.toxml()}

    # Force gzserver to load our custom world directly
    gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_path, '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )

    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen'
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'library_robot',
            '-x', '-0.7',
            '-y', '0.0',
            '-z', '0.08'
        ],
        output='screen'
    )

    # Start the ros2_control controllers once the robot exists in Gazebo.
    # Without these the lift/slide/finger joints never receive a command.
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen'
    )

    carriage_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['carriage_position_controller', '--controller-manager-timeout', '60'],
        output='screen'
    )

    return LaunchDescription([
        gzserver,
        gzclient,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description, {'use_sim_time': True}]
        ),
        spawn_entity,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[joint_state_broadcaster_spawner, carriage_controller_spawner]
            )
        )
    ])
