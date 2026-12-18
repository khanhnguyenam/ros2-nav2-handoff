# ROS 2 robot simulation and navigation

ROS 2 Humble workspace for a four-wheel Ackermann robot, Gazebo Sim, SLAM, localization and Nav2. The ROS package retains its historical name, `legged_robot_urdf`.

## Layout

```text
src/legged_robot_urdf/   Ackermann robot, Gazebo, Nav2 and sensor processing
benchmark/               Experiments, analysis and reports
external/                Pinned upstream dependencies (local workspace)
```

The main package groups files by ROS purpose: `launch/` starts the system, `config/` holds bridge, EKF and waypoint settings, `scripts/` contains nodes, and `urdf/`, `meshes/`, `worlds/` and `maps/` provide the robot and environment assets. The URDF uses the lightweight `BODY_decimated.STL`.

## Install and build

On Ubuntu 22.04 with ROS 2 Humble and Gazebo Sim repositories configured:

```bash
cd /path/to/ros2-nav2-handoff
source /opt/ros/humble/setup.bash
sudo apt update
# Run sudo rosdep init once per machine, if rosdep is not initialized.
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If `nav2_bringup` is missing, install the dependencies above first and verify with `ros2 pkg prefix nav2_bringup`. `build/`, `install/` and `log/` are generated locally.

## Main robot

```bash
# GH02, SLAM, Nav2 and RViz
ros2 launch legged_robot_urdf navigation.launch.py slam:=True

# Saved GH02 map, AMCL and Nav2
ros2 launch legged_robot_urdf navigation.launch.py slam:=False

# Saved map and terminal input for waypoint destinations
ros2 launch legged_robot_urdf row_waypoint_navigation.launch.py

# Manual GUI control, in a separate sourced terminal
ros2 run legged_robot_urdf teleop_gui.py
```

The LiDAR is mounted on a front bracket at base coordinates (0.72, 0, 0.05) m. This nominal placement needs confirmation against measured hardware. FAST-LIO2 uses the matching IMU-to-LiDAR lever arm. The point-cloud projection node excludes the robot volume and publishes `/livox/points_filtered` for LIO preprocessing and costmaps. Full external 3D returns remain available to LIO. The navigation TF tree uses grounded base_footprint, tilted base_link and a grounded rear_axle control origin. The IMU supplies body roll and pitch. A gravity-aligned livox_stabilized scan preserves the physical sensor origin and uses the 0.07–1.10 m height window above the local ground plane. Costmaps consume this scan. The nominal body height is 0.93 m.

The default launch uses GH02 with its saved occupancy map and AMCL. The waypoint graph has 42 rear-axle goals in seven lanes.

The Gazebo bridge supplies odometry, IMU and LiDAR points. The point cloud is projected into `/scan`. EKF combines wheel odometry with the IMU's yaw rate. The simulated IMU publishes zero covariance, so `imu_covariance.py` supplies a configurable default yaw-rate variance of `0.0004` only when it is missing; calibrate this value for a real sensor. Orientation and acceleration are not fused. Nav2 commands pass through the Ackermann filter before reaching Gazebo. The command filter prevents in-place turning, limits curvature to a 1 m radius, and sends a stop after 0.5 s without commands. This software timeout does not replace an independent actuator watchdog or emergency stop.

To reduce LiDAR processing load, the simulated sensor uses 16 vertical layers and the point-cloud projection is vectorized. Costmap observations are considered overdue after 0.5 seconds of simulation time. This is a monitoring threshold, not a guarantee of sensor freshness; check actual rates and collision behavior on the target machine.

The four package launch files cover simulation and navigation, waypoint missions, estimator selection and benchmarking. For the model viewer alone, use the upstream launch directly.

```bash
ros2 launch urdf_launch display.launch.py urdf_package:=legged_robot_urdf urdf_package_path:=urdf/legged_robot.urdf jsp_gui:=true
```

The build expands the losslessly compressed ground mesh into the build tree. Use the installed world through ROS. The static Nav2, AMCL and SLAM parameters are in `config/nav2.yaml`, `config/amcl.yaml` and `config/slam.yaml`. The GH02 overrides live in `config/gh02_amcl.yaml`.

## GH02 greenhouse

The GH02 1900 mm Light world occupies 26 × 18 m, with six beds and five aisles. Bed-edge gaps are 1.95 m. The supplied mesh audit reports a minimum canopy gap of 1.896 m, outer lanes 1.55 m wide, a 2.20 m entrance and 4 m headlands. It uses the supplied uneven rigid soil mesh. It retains the internal Gazebo world name `cylinder_test` for the joint-state bridge. Assets resolve relative to the SDF. The original Downloads directory is unnecessary. Use the standard build above after adding the world.

Run the following from the workspace root for a headless Jetson trial with EKF, SLAM Toolbox and Nav2.

```bash
source install/setup.bash
ros2 launch legged_robot_urdf navigation.launch.py \
  world:="$(ros2 pkg prefix --share legged_robot_urdf)/worlds/gh02.sdf" \
  x:=2.0 y:=0.0 z:=0.98 yaw:=0.0 slam:=True \
  gui:=False rviz:=False nav_composition:=False
```

In a second terminal, wait for navigation activation and a map before sending a forward goal into the central aisle. Coordinates below are relative to the SLAM start.

```bash
source install/setup.bash
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info --qos-durability transient_local
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 4.0, y: 0.0}, orientation: {w: 1.0}}}}'
```

The entry is at Gazebo X = 0. Aisle centers are Y = −5.5, −2.75, 0, 2.75 and 5.5 m. The 4 m goal reaches Gazebo X = 6 m from the nominal spawn. Geometry and source audit details are stored in `worlds/gh02/metadata.json`. Foliage can extend into the aisle and appear in sensor data even where it has no rigid collision.

For experiments against the frozen 2D reference, load `maps/gh02_ground_truth.yaml` with AMCL. The map uses Gazebo world coordinates. Start at the survey pose and use the matching initial-pose configuration.

```bash
source benchmark/env.sh
ros2 launch legged_robot_urdf navigation.launch.py \
  estimator:=fast_lio2 slam:=False \
  world:="$(ros2 pkg prefix --share legged_robot_urdf)/worlds/gh02.sdf" \
  map:="$(ros2 pkg prefix --share legged_robot_urdf)/maps/gh02_ground_truth.yaml" \
  amcl_config:="$(ros2 pkg prefix --share legged_robot_urdf)/config/gh02_amcl.yaml" \
  x:=2.3395 y:=-8.085 z:=0.98 yaw:=0.0 \
  gui:=True rviz:=True nav_composition:=False
```

[Reference survey and validation](benchmark/docs/gh02_reference.md) explains how the map was built and its limits. Ground truth is used for survey control and map construction. Evaluation estimators receive their normal sensor inputs.

Run one instance of this unnamespaced robot stack per ROS domain. Stop the launch in its terminal with Ctrl+C before starting it again. Closing a Gazebo or RViz window alone can leave ROS nodes running.

Nav2 examples use standalone nodes with `nav_composition:=False`. The Hybrid-A* kinematic lookup window is 5 m to limit startup cost on the 2.5 cm reference grid. Wait for the navigation lifecycle manager to report active before sending a goal.

## Research

[GH02 benchmark instructions](benchmark/README.md) · [Post-AMCL report](benchmark/results/report.pdf) · [Scores](benchmark/results/data/scores.csv) · [References](benchmark/docs/REFERENCES.md)
