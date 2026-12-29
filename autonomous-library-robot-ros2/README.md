# Autonomous Library Robot — ROS 2

A ROS 2 Humble concept robot that retrieves books from shelves in a simulated library. The project includes a mobile base, vertical lift, horizontal slide and two gripper fingers.

## Features

- Xacro/URDF robot model and RViz joint visualization
- Gazebo Classic library world and robot spawning
- ros2_control position controller for the lift, slide and fingers
- Automated book retrieval using a simulated grasp attachment

## Requirements

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic and a graphical desktop. Install ROS 2 Humble and its development tools first.

## Install and build

From this project directory, which contains `src/`, run

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers liburdfdom-tools
# Initialize rosdep once if needed
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install
source install/setup.bash
```

Skip `sudo rosdep init` if it is already initialized. Source the ROS and workspace setup files in every new terminal.

## Validate the model

```bash
ros2 run xacro xacro "$(ros2 pkg prefix --share autonomous_library_robot)/urdf/library_robot.urdf.xacro" > /tmp/library_robot.urdf
check_urdf /tmp/library_robot.urdf
```

## View in RViz

```bash
ros2 launch autonomous_library_robot display.launch.py
```

Use the joint sliders to explore the lift, slide and gripper. Stop this launch with Ctrl+C before starting Gazebo.

## Run Gazebo

```bash
ros2 launch autonomous_library_robot gazebo.launch.py
```

Wait for the robot and controllers to start. In a second terminal, from this project directory, run

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run autonomous_library_robot auto_grip_demo.py
```

The demo raises the lift, approaches the shelf, extends the slide, closes the gripper, lifts the book and returns. The default book is red. To select the blue book, use

```bash
ros2 run autonomous_library_robot auto_grip_demo.py --ros-args -p book:=dynamic_book_blue
```

Press Ctrl+C in the demo terminal to release the book. Stop Gazebo in its launch terminal.

## Explore ROS 2

```bash
ros2 node list
ros2 topic list
ros2 topic echo /joint_states
ros2 control list_controllers
```

## Project structure

```text
src/autonomous_library_robot/
  urdf/       # Xacro robot model
  worlds/     # Gazebo library world
  launch/     # RViz and Gazebo launch files
  config/     # Controller configuration
  rviz/       # RViz configuration
  scripts/    # Book retrieval demo
  package.xml
  setup.py
```

## Limitations

The base uses Gazebo's holonomic planar movement plugin. The grasp is simulated by updating the book pose through Gazebo services, so it does not validate physical contact or gripper forces. QR decoding is not implemented. This is a concept simulation. Runtime verification on Ubuntu remains pending.

## Interview topics

- How do Xacro and URDF describe links and joints?
- How do ros2_control and the position controller command the carriage?
- How does the demo coordinate base velocity and joint commands?
- What changes would be needed for a physical gripper and reliable grasp detection?
