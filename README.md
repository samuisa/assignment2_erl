# ROS 2 Mapping Simulation

This repository contains a ROS 2 workspace for running a mobile robot in Gazebo and building a map with RTAB-Map. These instructions cover the `spawn_mapping.launch.py` workflow only.

## Requirements

- Ubuntu with ROS 2 Jazzy
- `colcon`
- The workspace's ROS 2 dependencies, including Gazebo Sim (`ros_gz`), RViz, `robot_localization`, and `rtabmap_slam`

## Build the workspace

From the repository root, source ROS 2 and build:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

In each new terminal, source both ROS 2 and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## Launch the mapping simulation

From the repository root, run:

```bash
ros2 launch assignment2_erl spawn_mapping.launch.py
```

This launch starts the `assignment.sdf` Gazebo world, spawns the robot, starts the sensor and clock bridges and the EKF state estimator, and launches RTAB-Map and RViz..

RTAB-Map is configured to create a 2D occupancy map using the robot's RGB, depth, point-cloud, and odometry data. The launch uses simulated time.

**Database note:** the mapping launch uses `--delete_db_on_start` and recreates `rtabmap.db` in the workspace root. The `spawn_assignment2.launch.py` mission launch instead uses the prebuilt database at `src/assignment2_erl/maps/rtabmap.db` for localization; it does not start mapping or delete that database.

Stop the simulation with `Ctrl+C` in the launch terminal.

From the ros2 workspace, run:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

This launch is needed in order to move the robot around the environment to map it.

## Configure RViz

The launch opens RViz with `src/assignment2_erl/rviz/urdf.rviz`. Its initial displays are **Grid**, **RobotModel**, and **TF**; the fixed frame is `link_chassis`. To visualize mapping and sensor data, add displays from the **Displays** panel:

- **Map**: select `/map` to see the occupancy map as RTAB-Map publishes it. If needed, set **Global Options > Fixed Frame** to `map`; `link_chassis` is the configured robot frame.
- **MapCloud**: select `rtabmap_rviz_plugins/MapCloud` to view the point cloud supplied to RTAB-Map.
- **Image**: select `/camera/image` to view the camera stream.

Use the **Views** panel to choose **Orbit** for a 3D view or **TopDownOrtho** for a top-down map view. Adjust the focal point and distance to frame the scene, then save the layout with **File > Save Config**.

## Launch the treasure-hunt mission

After building and sourcing the workspace, start the robot, load the existing RTAB-Map database, and run the PlanSys2 mission with:

```bash
ros2 launch assignment2_erl spawn_assignment2.launch.py
```

The first clue waypoint defaults to `a`. Choose another initial waypoint with the `first_waypoint` launch argument:

```bash
ros2 launch assignment2_erl spawn_assignment2.launch.py first_waypoint:=c
```

The controller visits the selected waypoint first, then explores the remaining waypoint markers as needed. Valid values are `a`, `b`, `c`, and `d`.

Each launched process writes its output to its own log files in the ROS 2 log directory (`~/.ros/log/<run>/`), while continuing to print to the terminal. The combined log filename includes the process name and a launch-generated index.

## Relevant packages

- `src/assignment2_erl`: robot description, Gazebo world and simulation launch files
- `src/ros2_navigation`: RTAB-Map launch configuration and map/navigation assets
- `src/assignment_msg`: custom ROS messages
- `src/ros_aruco_opencv`: ArUco tracker and message packages
