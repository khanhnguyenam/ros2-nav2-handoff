# Predictive steering validation

## Tracking only

One run per controller with `benchmark/test_tracking.py` on the same synthetic
2.4 m row transition. The values describe sampled distance to the closest
point on the reference polyline, including stops. Both actions succeeded.

| Controller | RMS (cm) | Peak (cm) | Command duration (s) |
|---|---:|---:|---:|
| Segmented RPP | 2.10 | 5.79 | 50.15 |
| Segmented MPC | 1.70 | 5.77 | 43.30 |

The peak difference is negligible. Earlier tuning used the same geometry.
This comparison does not establish a general advantage on unseen sites.
The standalone bicycle test covers left, straight and right in both gears.
A separate synthetic laser return 1.31 m ahead caused MPC to reject motion.

## GH02 integration

Run with FAST-LIO2, AMCL, default map, headless Gazebo, MPC and no RViz.
Coordinates below are in metres in the map frame. Each trial starts from
a fresh launch. A single NavigateToPose goal was sent in each trial.

| Spawn body x | Goal (x, y, yaw in radians) | Last sampled rear axle TF (x, y) | Result | Collision warning messages |
|---:|---|---|---|---:|
| 2.3395 | 4, 0, 0 | 3.704, −0.041 | Succeeded | 2 |
| 20.3395 | 19, 2.75, π | 19.208, 2.734 | Succeeded | 21 |

The second trial took about 37 simulated seconds from dispatch to result.
The controller logged two stops before changing direction. Filtered command
speeds ranged from −0.20 to +0.60 m/s. The first plans went through the
constrained smoother, then the specialized headland solver supplied the turn.
After the second direction change, the constant-command collision check
warned in two bursts. The robot resumed automatically. Message counts do
not measure contacts. Neither trial recorded Gazebo contact or ground truth.
TF samples are asynchronous estimates and can differ from the pose used
by the goal checker. The 0.20 m inflation setting remains below the 0.50 m
inscribed radius and triggers a Nav2 diagnostic. Real-world validation is pending.

## GH02 outer aisle experiment

The RViz session log recorded a failed request from (2.02, 0.01) to
(16.78, 8.01) and a subsequent request from (22.72, 7.57). The test
assumes a goal yaw of π radians. For the shorter test, launch from body
x = 19.8395 m and y = 0 m at yaw zero. Start one fresh headless Gazebo
instance per trial. Dispatch one goal at about 6 s simulation time.

```bash
source benchmark/env.sh
ros2 launch legged_robot_urdf navigation.launch.py estimator:=fast_lio2 tracking:=mpc gui:=False rviz:=False x:=19.8395
```

In a second terminal after localization and navigation are active, send the goal.

```bash
source benchmark/env.sh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 16.78, y: 8.01}, orientation: {z: 1.0, w: 0.0}}}}"
```

[Timing measurements](outer_aisle.csv) include all runs that received a
goal. Startup failures are excluded. Simulation time is taken from the
latest clock message. First plan is the first observed /plan message and
can precede Ceres. Wall time to FollowPath uses the two Nav2 log timestamps.
The near-zero time integrates samples with |cmd_vel_safe.linear.x| below
0.01 m/s between the first and last available commands. It excludes gaps
after publication stops and is not measured vehicle standstill time.
Warnings count controller messages, not independent events or contacts.

- edge0 used the original planner and controller.
- edge1 added wide turns, bounded speed feedback and collision-constrained retries.
- edge3 applied the speed envelope and fixed the behavior tree timeout configuration.
- edge5 increased steering reserve by preferring larger turn radii.
- edge6 changed the local costmap to 2D scan marking and clearing.
- edge7 changed the simulated horizontal sampling grid to 624 centred rays.
- edge8 repeated the final configuration from the default spawn (body x = 2.3395 m).

![Two successful short trials](outer_aisle.png)

On the short route, edge6 took 47.676 simulated seconds and edge7 took
35.998 s. The 24.5% difference describes these two runs only. The plans
differ slightly because changing the simulated cloud also affects localization.
A 625-column cloud showed an isolated return at column 78, with ranges of
2.44, 0.67 and 2.27 m across adjacent rays on the second ring. This motivates
the sampling change but does not prove a GPU defect. No range-based rejection
or blind sector was added. The 624-column LIO-SAM configuration is for the new
simulator. Match Horizon_SCAN to the original sensor when replaying older bags.
The map traces are TF estimates sampled during motion. No independent contact
or ground-truth tracking metrics were collected for these runs.

The default-spawn run reached the outer aisle in 63.022 simulated seconds.
Nav2 issued one FollowPath request and recorded no collision warnings. The
first plan measured 34.435 m. The first command above 0.01 m/s arrived
0.179 simulated seconds after dispatch. The last sampled rear axle pose
was (17.017, 8.024, 3.127 rad). The position-only goal tolerance is 0.25 m.
This is a single successful run, not an estimate of the mission success rate.

![Default-spawn run](outer_aisle_full.png)
