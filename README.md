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

**Database note:** RTAB-Map is launched with `--delete_db_on_start`, so it deletes and recreates its database at `~/Desktop/uni/erl/assignment2/rtabmap.db` each time. Copy the database elsewhere before launching if you need to keep it.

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

## Relevant packages

- `src/assignment2_erl`: robot description, Gazebo world and simulation launch files
- `src/ros2_navigation`: RTAB-Map launch configuration and map/navigation assets
- `src/assignment_msg`: custom ROS messages
- `src/ros_aruco_opencv`: ArUco tracker and message packages
