# ROS 2 robot simulation and navigation

ROS 2 Humble workspace for a four-wheel robot with parallel front steering, Gazebo Sim, SLAM, localization and Nav2. The ROS package retains its historical name, `legged_robot_urdf`.

## Layout

```text
src/legged_robot_urdf/   Parallel-steering robot, Gazebo, Nav2 and sensor processing
benchmark/               Experiments, analysis and reports
external/                Pinned upstream dependencies (local workspace)
```

The main package groups files by ROS purpose: `launch/` starts the system, `config/` holds bridge, EKF and waypoint settings, `src/` contains C++ nodes and controllers, `scripts/` contains Python nodes, and `urdf/`, `meshes/`, `worlds/` and `maps/` provide the robot and environment assets. The URDF uses the lightweight `BODY_decimated.STL`.

The launch files use the C++ executables `livox_cloud_to_scan`, `benchmark_cloud` and `ackermann_cmd_filter`. Rebuild the package after editing C++ sources. Simulation keeps the seeded NumPy IMU noise generator for reproducibility.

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

The default launch starts in the central GH02 aisle at Y = 0 m with its saved occupancy map and AMCL. The benchmark retains the survey start at Y = −8.085 m. The waypoint graph has 42 rear-axle goals in seven lanes.

The estimator uses LiDAR and IMU, with no wheel input. The point cloud is projected into `/scan`. Standalone EKF predicts forward motion from `/cmd_vel_safe` and updates yaw rate from the gyro. Command speed is not measured speed. The EKF does not consume wheel or ICP odometry. AMCL uses LiDAR separately. Simulation adds Gaussian gyro noise at 100 Hz (`gyro_std:=0.005` rad/s per axis, seed 7). For hardware, supply timestamped clouds on `/benchmark/points` and measured IMU on `/benchmark/imu` without injecting simulated noise. The simulation IMU node assigns covariance during noise injection. On hardware the IMU driver must publish calibrated covariance. Orientation and acceleration are not fused. Nav2 commands pass through the Ackermann filter before reaching Gazebo. The command filter prevents in-place turning, limits curvature to a 1.51 m minimum radius, and sends a stop after 0.5 s without commands. This software timeout does not replace an independent actuator watchdog or emergency stop.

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

[GH02 benchmark instructions](benchmark/README.md) · [Post-AMCL report](benchmark/results/lidar_imu_gyro/report.pdf) · [Scores](benchmark/results/lidar_imu_gyro/data/scores.csv) · [References](benchmark/docs/REFERENCES.md)

## Parallel front steering

Build with `colcon build --symlink-install --packages-select legged_robot_urdf`
and source `benchmark/env.sh` before launching. The controller plugin requires
a build even on workspaces that previously used a symlink install.

Gazebo Sim 6 uses the AckermannSteering plugin with zero virtual kingpin
width for equal front angle targets. The physical wheel track remains
0.70478 m and the wheelbase is 0.70 m. Both steering joints have limits
of 25 degrees and 30 degrees/s. The plugin input is asin(0.70 / 1.51)
because the model computes its radius limit using sine. Wheel targets use
atan(0.70 / R). Parallel steering can cause lateral slip. The plugin still
pairs front and rear drive speeds on each side.

## Adaptive turns for RViz goals

After a symlink build, source `benchmark/env.sh` and run
`ros2 launch legged_robot_urdf navigation.launch.py estimator:=fast_lio2`.
Use Nav2 Goal in the next aisle and point the arrow along the return direction.

RViz displays the remaining maneuver on `/maneuver_plan` (MarkerArray) at up to
10 Hz while the controller runs. Green indicates forward travel. Orange indicates
reverse travel with an arrow in the direction of motion. Violet dots mark stops
before direction changes. A feasible forward-only path has no orange section.
The optional Original plan display shows the planner snapshot on `/plan`.
Both costmaps use a 0.20 m inflation radius measured from obstacle cells.
This is below the padded footprint's inscribed radius, so all inflated cells
receive the inscribed cost. It does not guarantee 20 cm of body clearance.
The controller keeps collision prediction and the
6 cm footprint padding, with cost-based speed scaling disabled.
Validate clearance in simulation before hardware use.

Single goals and waypoint missions keep the current path until the goal
changes, the path validity check fails or the controller fails. Nav2 checks
the path at 2 Hz while tracking. The check does not invoke the planner or
smoother. The controller still updates at 20 Hz. Passed waypoints are
removed from a separate list for recovery.
The three-point
turn tries a 1 m reverse arc at minimum radius first, with alternatives of
0.85, 1.2 and 0.75 m. It reserves at least 1.5 m of aligned travel to the goal.
These dimensions apply to the custom turn, not the Smac fallback.
If the path check or FollowPath fails, navigation
waits one second and replans from the current pose to the same goal or remaining
waypoints. A transient collision warning alone does not trigger this recovery.
Navigation allows up to six recovery attempts. Reverse travel remains available
in planned maneuvers. Recovery no longer commands a fixed straight backup.

For a different site, pass the matching `world`, `map`, `x`, `y`, and `yaw` launch arguments.
The site must use consistent Gazebo and map coordinates. Check the AMCL initial pose
when replacing the default localization config.

### Predictive tracking

Select `tracking:=mpc` (default), `tracking:=pid` or `tracking:=rpp`. All three use the
same planners and collision checks on the commanded arc. Hybrid A* paths
go through Nav2 Constrained Smoother (Ceres, 60 ms requested budget, 20
iterations, collision check enabled). For single goals the tree can retry
GridBased without smoothing. The headland solver keeps its exact cusp geometry.
The original planner topic can differ from the trajectory on `/maneuver_plan`.

For wide crossings the planner joins two equal bends with a straight section,
checks the complete padded footprint and scores travel time, steering reserve
and clearance. Narrow turns retain the existing forward and three-point options.
Both costmaps use a 2D obstacle layer for the ground-filtered scan. The local
controller first tests its nominal rollout. If blocked it repeats the search
with collision checks on candidate trajectories before requesting recovery.

The C++ PID steers around the curvature feedforward angle using lateral
error plus a signed heading term with a 1.35 m lever arm. It filters the
derivative, clamps the integral, and resets at a new plan or direction change.
The gains in `config/nav2.yaml` are under `controller_server.ros__parameters.FollowPath.pid`.
Longitudinal speed uses the same curvature and braking envelope as MPC.
The straight and feedforward-only baselines are offline tests.

The C++ MPC uses a speed profile with curvature and braking limits on each
direction segment. It simulates a rear-axle bicycle with 0.70 m wheelbase,
1.51 m minimum radius and an assumed steering rate of 0.8 rad/s. At 20 Hz it
searches four control blocks over 2.05 s and executes the first 50 ms.
The objective penalizes position, heading and speed errors and steering changes.
The controller rejects a predicted collision before sending the command.
Steering is estimated from commands. Calibrate rate and actuator delay before
hardware tests. The solver does not model slip or predict moving objects.

Run the standalone forward and reverse model checks from the workspace root.

```bash
g++ -O2 -std=c++17 benchmark/test_mpc.cpp -o /tmp/test_mpc
/tmp/test_mpc
```

The single-goal behavior tree first tries `headland_path` for nearly opposite
headings (within about 20 degrees). The planner uses the current rear-axle pose,
goal pose, padded footprint and global occupancy grid. It tries different distances
along the approach, solves for a turn with linearly increasing, constant and
linearly decreasing curvature, and scores the candidates by clearance and length.
If a direct forward turn fails it tries three-point turns with two steering
reversals before testing a 20 cm quintic shift in each direction. The sampled
disk cover rejects occupied, unknown and out-of-map cells. The segmented
controller tracks one section at a time and waits
for low odometry speed for 0.9 s at each direction change. The command
filter independently requires 1.5 s since the last nonzero command before reversing. Navigation limits are
0.60 m/s forward and 0.20 m/s in reverse. Manual commands are capped at ±0.80 m/s. The physical steering rate limits
are enforced by the simulated joints. The planner does not simulate tire slip.
Each trial curve is limited to 16 m of turning arc. The planner assumes a
rectangular vehicle, an axis-aligned grid and a full global costmap at 1 Hz.
It publishes the selected path on `/plan`. The existing forward and reversible
Hybrid A* planners are fallback options with their original unknown-space policy.
The separate waypoint mission and multi-goal tree retain their own routing logic.

Run `python3 benchmark/test_headland.py` after sourcing the workspace to test
synthetic row spacing, turn direction, blocked exits and varying bed lengths.
See [the earlier forward-only GH02 comparison](benchmark/docs/headland.png) for the previous 1 m model. The plot compares
sampled paths, not measured wheel motion. The steering actuator rate and real
clearance still require hardware validation.

### GH02 parallel steering check

[Joint traces](benchmark/docs/parallel_turn.png) and [CSV](benchmark/docs/parallel_turn.csv)
from a single headless FAST-LIO2 + AMCL run. Spawn with
`x:=19.3395 y:=0 yaw:=0`, then send a Nav2 goal at (19, 2.75) with yaw π.
The gray bands are zero-command intervals. The command column holds the latest
filtered velocity request at each sampled joint timestamp. It does not measure
ground speed. The run reached the position goal with two direction changes.
No contact sensor or independent ground-truth clearance was evaluated.

### FAST-LIO2 localization outputs

The default FAST-LIO2 configuration keeps odometry and TF active. For visualization or cloud capture add `fast_lio_diagnostics:=True` to the launch command to publish `/path`, `/cloud_registered` and `/Laser_map`. The accumulated 3D map increases memory use. LaserScan, filtered LiDAR points and the Nav2 plan use independent topics. Keep `nav_composition:=False` for the tested shutdown behavior. See the [GH02 resource measurements](benchmark/docs/gh02_fast_lio2_cpu.csv).
