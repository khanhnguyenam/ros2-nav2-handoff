# GH02 greenhouse localization

Post-AMCL pose at the rear axle. Each condition contributes 4,158 common samples over 163.43 m. The primary result pools both cases with equal weight.

| Estimator | RMSE (cm) | P95 (cm) | Max (cm) | Lateral (cm) | Yaw (deg) | CPU (%) | RSS (MiB) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Wheel + IMU EKF | 4.75 | 10.78 | 16.29 | 4.35 | 0.51 | 10.60 | 27.86 |
| KISS-ICP | 5.56 | 12.37 | 21.25 | 4.71 | 0.49 | 50.43 | 42.76 |
| FAST-LIO2 | 5.25 | 11.46 | 24.60 | 4.55 | 0.58 | 51.59 | 285.95 |
| LIO-SAM | 7.95 | 15.20 | 47.01 | 5.48 | 0.49 | 77.06 | 272.22 |

## Protocol

- One seven-lane GH02 drive on uneven soil. A truth-guided controller collected the route.
- An independent LiDAR survey with Gazebo poses supplied the fixed 2.5 cm occupancy grid.
- The recorded world pose was projected to the rear axle. No trajectory fitting was applied.
- The known starting position was (2.000, −8.085) m with zero yaw. No global relocalization test.
- A 10 Hz grid uses only shared ticks with truth brackets ≤50 ms and pose brackets ≤500 ms.
- Relative position error compares 1 s displacements expressed in each starting heading.
- Headlands use X outside 3 to 22.5 m, excluding the entry. Lateral error uses true heading.
- The noisy copy retains the original ground truth, timing and ideal simulated IMU orientation.
- Seed 7. LiDAR radial noise σ 2 cm, 5% dropout. Wheel speed noise σ 0.02 m/s.
- Gyro σ 0.005 rad/s and acceleration σ 0.1 m/s² with bias walks. See study.json for parameters.
- KISS-ICP was tuned on the clean drive. Debug clouds were disabled for that estimator.
- There are no independent repeats. Differences do not establish statistical superiority.
- No sensor fault, simulated wheel slip injection or real vehicle test is included.

## Run-level evidence

[Eight runs](data/scores.csv) · [Error history](figures/history.png) · [Section metrics](data/sections.csv) · [Resources](figures/cost.png) · [Traces](data/traces.csv)

## Separate live trial

FAST-LIO2 completed 0 of 13 planned goals. Last status interrupted. Distance 1.08 m. Only attempted goals are evaluated.

[Goal details](data/navigation.json) · [Live trace](data/navigation.csv) · [Map clearance](data/clearance.csv)

## Short Nav2 check

2/2 actions succeeded. True endpoint errors in cm were 26.02, 24.70.
Localization RMSE was 4.15 cm. Plan distance RMSE was 4.10 cm. Both initialization time and goal distance changed. This short run cannot establish a causal explanation or full-route success.

[Short goals](data/short_navigation.json) · [Short trace](data/short_navigation.csv)

## Reading the results

Clean replay. Wheel + IMU EKF had the lowest RMSE (4.80 cm). FAST-LIO2 had the lowest P95 (10.72 cm).

Noisy replay. Wheel + IMU EKF had the lowest RMSE (4.70 cm). Wheel + IMU EKF had the lowest P95 (9.84 cm).

The primary score is the square root of the mean squared Euclidean position residual over both conditions. Differences in individual metrics should be interpreted alongside the full table. Calibration on measured outdoor data and independent traversals are still required.

On the live segment, 6 planner warnings indicated a start in lethal space. This warning does not establish physical contact. The clearance estimate uses occupied cell centers in the saved grid and excludes unknown areas.

Recovered diagnostic window from first recorded plan to last truth. No action result received. Feedback unavailable.
