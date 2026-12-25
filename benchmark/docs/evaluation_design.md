# Evaluating agricultural navigation from sensor replay to row following

**Research question.** When a vehicle localizes accurately in repetitive rows, does it also travel where the agricultural task requires it to travel?

[GH02 results](../results/lidar_imu_gyro/report.pdf) · [Protocol](../results/lidar_imu_gyro/manuscript.md)

## How Jiang et al. evaluated 3D SLAM

[Jiang, Zhang and Li (2025)](https://doi.org/10.1016/j.compag.2024.109885) studied stacked cage farming houses. Repeated structures, limited lateral clearance and vibration make this a useful comparison for crop rows. Their tracked platform can turn in place. Our Ackermann platform needs a headland maneuver.

1. **Prepare the platform.** The authors describe a VLP-16 at 10 Hz, IMU at 200 Hz, RGB-D camera at 30 Hz and wheel odometry at 50 Hz. Sensor availability varies by sequence. They address wheel calibration with clockwise and counterclockwise runs, IMU noise characterization and intersensor calibration. They record prescribed routes in ROS bags, extract trajectories in TUM format and save point clouds for map comparisons. Initialization matters when some methods require a stationary interval.
2. **Screen methods in the laboratory.** They examine 15 3D SLAM methods and additional baselines. Three routes return to a marked origin at approximately 0.348 m/s. Tables 3–7 document the routes, pose and resource comparisons and map checks. A small final gap can coexist with large intermediate errors. The authors also inspect coordinate histories and compare 12 pillar locations in 5 cm grids with measured positions.
3. **Test repetitive real aisles.** Four selected sequences (02, 09, 11 and 15) from 16 recordings cover different aisle counts and reverse motion. The subset of successful methods varies. The endpoint percentage is 100 times final position discrepancy divided by travel length. The field data lack continuous independent trajectory truth. A comparison after Umeyama alignment to Faster-LIO measures agreement with that estimator. It cannot establish absolute accuracy along the route.
4. **Check geometry independently.** They measure building length, width and distinctive landmarks such as a feeder constriction. They also inspect point counts, density, local detail and ICP residuals against a Faster-LIO cloud. The latter depends on the chosen reference and alignment. A dense cloud can contain duplicated surfaces.
5. **Use simulation for continuous truth.** Gazebo supplies ground truth for a Scout platform. Only Faster-LIO and FAST-LIO2 enter the one- and two-aisle speed sweep at 0.2, 0.4 and 0.8 m/s. The authors use evo to examine absolute pose error (APE), its distribution and its location along the route. CPU and memory histories complement accuracy.

**Reading the numbers.** On p. 35, Tables 13–14 give FAST-LIO2 APE RMSE of 0.129, 0.128 and 0.156 m for one aisle and 0.271, 0.355 and 0.309 m for two, in ascending speed order. The abstract pairs 12.8 and 27.1 cm with speeds that do not both match the RMSE rows. Cite the table, statistic and speed together. Their field endpoint percentage, simulated APE and our planar AMCL RMSE answer different questions. Faster-LIO and FAST-LIO2 are distinct methods.

## What the paper shows

Numbers refer to the original PDF. The last column describes proposed original material.

| Figures | Evidence shown | Adaptation for the Ackermann study |
|---|---|---|
| 1–3 | System architecture, robot and sensor montage, local and global grids | Show frame tree and truth logging branch separately from estimation and control |
| 4–6 | Marked site, aisle maps, laboratory path with inset views | Dimensioned overhead route and matching forward views |
| 7–10 | XY overlays, horizontal endpoint bars, XYZ histories | Show all failures and add continuous XY error and heading |
| 11–12 | Pillar checks and gallery of 3D maps | Use measured row ends, width and boundary offsets |
| 13–18 | Field photographs, zoomed trajectory, error-colored path, time histories, attitude and lateral excursions | Pair the largest error with its physical location and local scan |
| 19–23 | Corresponding two-aisle comparisons | Separate repeated straight rows from headland turns |
| 24–26 | Clouds, registration residual colors and method gallery | Compare against independent geometry with a common scale |
| 27–33 | Density histograms, local crops at entrance, center and end, two-aisle maps | Fix camera, range, voxel size and crop coordinates before comparing |
| 34–37 | Lateral motion, distributions, original and processed occupancy grids | Show raw grid beside any processed version and quantify changes |
| 38–40 | Four-aisle paths, distance and pose histories | Mark travel direction and switching points on the full circuit |
| 41–43 | Gazebo layout, dimensions, coordinate frames and beams at three locations | Show simulated LiDAR coverage at entry, mid-row and turn apex |
| 44–49 | Speed-specific error histories, spatial plots, distributions and simulated maps | Pair location and time. Put repeat distributions in a separate panel |
| 50–53 | CPU and RAM over time | Add deadline misses, peak RSS and thermal state on Jetson |

## Recommended publication design

| Main figure | Panels and acquisition | Current status |
|---|---|---|
| 1. Platform and protocol | Side view with sensor heights and axle offsets, top view with dimensions, ROS 2 data flow, frozen survey versus replay versus live trial | Capture calibrated views |
| 2. Observability | Same three marked sites in Gazebo, RViz scans in fixed scale, occupancy grid over simulator geometry | Grid available. Capture matched scans |
| 3. Four-estimator comparison | Horizontal paired bars for odometry and AMCL, common profile and separate controls, failure counts, CPU and memory | Existing scores. Show large failures explicitly |
| 4. Error anatomy | Equal-scale truth paths colored by error, synchronized histories, heading and along/across-track projections | First two panels in diagnostic PDF |
| 5. Map fidelity | Whole grid, fixed crops at both row ends and center, signed boundary errors and coverage | Requires independent scoring |
| 6. Agricultural task | Intended center, actual plan and truth, per-aisle offsets, headland swept footprint, endpoint bars with tolerance | Partial live evidence for FAST-LIO2 only |
| 7. Robustness and compute | Per-run paired differences versus speed, completion, processing latency P95 and peak memory | Requires repeated trials |

**Inference.** Pair by capture. Resample independent captures within strata for uncertainty intervals, keeping each perturbed copy with its parent. Show individual runs and paired differences. Do not count timestamps as independent runs. Predefine loss, recovery, missing output, task tolerance and minimum clearance from vehicle and implement geometry. Report completion and coverage alongside conditional errors. Run all four pipelines live before claiming a navigation ranking.

The GH02 map uses an independent truth-pose LiDAR survey. Validate map boundaries and clearance against surveyed geometry before making field claims.
