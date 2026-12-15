# ROS 2 Treasure-Hunt & SLAM Simulation

This repository contains a ROS 2 Jazzy workspace for running an autonomous differential-drive robot in Gazebo Sim, performing live 2D SLAM with `slam_toolbox`, navigating with Nav2, detecting ArUco markers, and executing a PlanSys2 treasure-hunt mission.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- `colcon`
- ROS 2 dependencies:
  - Gazebo Sim integration (`ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`)
  - `robot_state_publisher`, `xacro`, `rviz2`
  - `robot_localization` (EKF)
  - `slam_toolbox`
  - `navigation2` (`nav2_bringup`)
  - `plansys2_bringup`
  - `aruco_opencv`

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

## Launch the treasure-hunt simulation

From the repository root, run:

```bash
ros2 launch assignment2_erl spawn_assignment2.launch.py
```

This single launch file brings up the entire simulation and autonomy stack with `use_sim_time:=True`:

1. **Gazebo Sim & Robot:** loads `treasure_world.sdf` and spawns `my_robot` at `(x=0.0, y=-2.0, yaw=0.0)` to clear the central wall at `(0, 0)`.
2. **Bridges & State Estimation:** starts `ros_gz_bridge` (`/clock`, `/cmd_vel`, `/odom`, `/joint_states`, `/imu`, `/scan`, `/camera/camera_info`, `/camera/depth_image`, `/camera_joint/cmd_pos`), `ros_gz_image` (`/camera/image`), `robot_state_publisher`, and `ekf_filter_node` (`robot_localization`), which fuses wheel odometry and IMU data to publish `odom -> link_chassis`.
3. **Online Mapping (`slam_toolbox`):** runs `online_async_launch.py` in `mapping` mode (`slam_toolbox_mapping.yaml`) to build the 2D `/map` live from `/scan` and publish `map -> odom` (no prebuilt map database is required).
4. **Navigation (Nav2):** launches the Nav2 stack (`navigation.yaml`) for global/local path planning and obstacle avoidance.
5. **Vision & Mission Execution:** starts `aruco_tracker` (`ARUCO_ORIGINAL`), `image_detection_node`, PlanSys2 (`treasure_domain.pddl` and `treasure_problem.pddl`), the `oracle` node, the PlanSys2 action performers (`move_to_action`, `search_marker_action`, `read_clue_action`, `pick_key_action`, `claim_treasure_action`), and `mission_controller` (launched after a 5 s delay).

### Launch arguments

The first clue waypoint defaults to `a`. You can select a different starting waypoint (`a`, `b`, `c`, or `d`) or customize the launch with:

```bash
ros2 launch assignment2_erl spawn_assignment2.launch.py first_waypoint:=c
```

Other available arguments:

- `rviz` (`true` / `false`, default: `true`): launch RViz2.
- `x`, `y`, `yaw` (default: `0.0`, `-2.0`, `0.0`): initial robot spawn pose in Gazebo.
- `world` (default: `treasure_world.sdf`): Gazebo world file inside `assignment2_erl/worlds/`.

Stop the simulation with `Ctrl+C` in the launch terminal.

### Manual teleoperation (optional)

If you want to drive the robot manually to inspect the environment or test SLAM/sensors:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Logs

- **Simulation & infrastructure nodes** (Gazebo, Nav2, `slam_toolbox`, PlanSys2, `ekf_filter_node`, `aruco_tracker`, RViz) print directly to the terminal and to the standard ROS 2 log directory (`~/.ros/log/`).
- **Custom mission & action nodes** in `assignment2_erl` redirect their output to dedicated files inside `src/assignment2_erl/log/`:
  - `mission_controller.log`
  - `image_detection.log` (and `image_annotator.log` if launched as a standalone node)
  - `move_to_action.log`
  - `search_marker_action.log`
  - `read_clue_action.log`
  - `pick_key_action.log`
  - `claim_treasure_action.log`

## Configure RViz

The launch opens RViz with `src/assignment2_erl/rviz/urdf.rviz`, configured with **Fixed Frame** set to `map` and initial displays for **Grid**, **RobotModel**, **TF**, and **Map** (`/map`).

To inspect navigation and sensor data, you can add displays from the **Displays** panel:

- **LaserScan**: select `/scan` to visualize the 2D LiDAR scan.
- **Map (Costmaps)**: select `/global_costmap/costmap` or `/local_costmap/costmap` to inspect obstacle inflation.
- **Path**: select `/plan` to view the global path computed by Nav2.
- **Image**: select `/camera/image` to view the onboard RGB camera feed.

Use the **Views** panel to switch between **Orbit** (3D) and **TopDownOrtho** (2D top-down), then save any layout changes with **File > Save Config**.

## Relevant packages

- `src/assignment2_erl`: robot URDF/Gazebo description (`my_robot.urdf`, `my_robot.gazebo`), `treasure_world.sdf`, launch files, EKF and RViz configs, vision nodes, PlanSys2 action performers, and mission controller
- `src/ros2_navigation`: `slam_toolbox` mapping configuration, Nav2 parameters (`navigation.yaml`), and `mapping.launch.py` / `navigation.launch.py`
- `src/treasure_hunt`: PDDL domain and problem files, waypoint coordinates (`locations.yaml`), and `oracle.launch.py`
- `src/assignment_msg`: custom ROS 2 message definitions
- `src/ros_aruco_opencv`: ArUco marker detector (`aruco_tracker_autostart`) and message packages