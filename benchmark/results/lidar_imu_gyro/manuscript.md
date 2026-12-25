# GH02 parallel steering — route study

Four estimators shared 7,688 matched timestamps over 189.59 m. The new recording visits lanes 1, 3, 6, 4, 2, 5 and 7 on the same map. Parallel steering was used with shared Gaussian gyro noise (0.005 rad/s per axis at 100 Hz, seed 7).  These are paired measurements from one simulated route.

1. Horizontal bars compare six error metrics after AMCL against Gazebo rear-axle truth.
2. The comparison uses each peer as the percentage denominator. The main comparison reports algorithm-only CPU and peak RSS. The compute table adds localization support processes, including AMCL, scan projection, map server, TF adapter where applicable, robot state publisher and lifecycle manager. Both scopes use simultaneous samples at about 1 Hz. RSS can double-count shared pages. Playback, recording, simulator, offline sensor preparation and vehicle control are excluded.
3. Each trajectory plot overlays four estimates and ground truth in the world frame. The dashed box marks the first turn shown at right. Overlapping lines reflect the scale of the greenhouse.
4. Signed errors are estimates minus truth in world coordinates. Yaw differences wrap to ±180°. Gaps indicate missing paired samples.

These replays use a known start and ideal simulated IMU orientation. They do not establish closed-loop navigation performance.

No wheel inputs. Standalone EKF uses logged forward commands for prediction and gyro yaw rate for correction. Command samples reflect the survey controller and are not measured velocities. Native KISS-ICP uses LiDAR only. FAST-LIO2 and LIO-SAM consume LiDAR and IMU. The route was previously used for parameter selection. Noise is simulated and uncalibrated.

Ground truth drove the reference survey. Headlands are defined by rear-axle x below 3 m or above 22.5 m. This drive shares the original greenhouse map.
