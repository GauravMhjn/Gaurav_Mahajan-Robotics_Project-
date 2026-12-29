# Mine Safety Monitoring Rover using ROS 2

A ROS 2 Humble simulation workspace for a mine inspection rover. It combines a Gazebo tunnel world, a robot description, simulated environmental readings, obstacle filtering, mapping, navigation and camera-based target detection.

## Features

- Xacro robot model and Gazebo simulation with ROS–Gazebo bridging
- Simulated gas, temperature and humidity readings with an alarm topic
- Velocity filtering using LiDAR and ultrasonic readings
- Optional EKF localization, SLAM Toolbox mapping and Nav2 navigation
- Automatic exploration and map saving
- Camera and LiDAR target detection with optional following

This is an educational simulation. The alarm and filter are not certified safety systems and must not be relied on for real mine operations.

## Project layout

```text
mine-safety-monitoring-rover/
  src/mine_rover_description/
    package.xml
    CMakeLists.txt
    urdf/       # Xacro robot model
    worlds/     # Mine tunnel SDF
    config/     # Bridge, EKF, SLAM, Nav2 and RViz settings
    maps/       # Saved occupancy map
    launch/     # Simulation, mapping, navigation and vision
    scripts/    # Environment, filtering, exploration and vision nodes
```

## Setup

Use Ubuntu 22.04 with ROS 2 Humble and a graphical desktop. Install the ROS 2 Humble desktop and development tools first. The simulation uses the ros_gz packages and their compatible Gazebo installation.

From this project directory:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
# Run sudo rosdep init once if rosdep has not been initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install
source install/setup.bash
```

Source both setup files in each new terminal. Install missing Gazebo/ROS integration packages for your Humble installation if rosdep reports unavailable dependencies.

## Run

Start the simulation and RViz:

```bash
ros2 launch mine_rover_description sim_rviz.launch.py
```

For mapping, stop the previous launch and run:

```bash
ros2 launch mine_rover_description slam.launch.py
```

In another sourced terminal, drive with `ros2 run teleop_twist_keyboard teleop_twist_keyboard`. Follow its key instructions. For automatic exploration and mapping instead:

```bash
ros2 launch mine_rover_description auto_map.launch.py
```

The exploration script defaults to saving maps under `~/mine_ws/src/mine_rover_description/maps/`. Ensure that directory exists and is writable, or change the `map_path` parameter in the script before launching. Saved maps contain a YAML file and a PGM image.

For navigation on the bundled map:

```bash
ros2 launch mine_rover_description nav.launch.py
```

To select another map, pass `map:=/absolute/path/to/mine_map.yaml`. Set the initial pose in RViz if AMCL requires it, then send a navigation goal.

With SLAM or navigation running, start target detection in another terminal:

```bash
ros2 launch mine_rover_description vision.launch.py
```

Optional target following is available with `follow:=true` and `mode:=servo` or `mode:=nav2`. Avoid running multiple velocity-command sources simultaneously.

## Explore ROS topics

```bash
ros2 node list
ros2 topic list
ros2 topic echo /gas/ppm
ros2 topic echo /env/temperature
ros2 topic echo /safety/alarm
ros2 topic echo /safety/status
ros2 topic echo /target/detected
```

Use Ctrl+C to stop each command. Some topics are only active when the corresponding nodes are launched.

## Interview discussion

- How do ROS 2 topics connect the simulator, filter and controller?
- How does an occupancy grid differ from a robot pose estimate?
- What roles do SLAM Toolbox, EKF and Nav2 play?
- Why should simulated gas alarms be validated independently before any real deployment?

## Notes

The package includes a saved map. Historical map backups, generated build outputs and editor backups were omitted. The saved-map navigation default uses the installed package share directory. Runtime behavior has not been verified on Ubuntu in this upload.
