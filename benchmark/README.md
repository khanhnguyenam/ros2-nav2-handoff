# GH02 benchmark

[Report](results/lidar_imu_gyro/report.pdf) · [Findings](results/lidar_imu_gyro/manuscript.md) · [Scores](results/lidar_imu_gyro/data/scores.csv) · [Figures](results/lidar_imu_gyro/figures/) · [Survey](docs/gh02_reference.md) · [Design](docs/evaluation_design.md) · [References](docs/REFERENCES.md)

## Offline report

Run from the repository root with NumPy, Matplotlib and Pillow. Keep the exported CSV and JSON files in `results/lidar_imu_gyro/data`. Plotting does not require a ROS installation, SciPy, rosbags or a running simulator.

```bash
python3 benchmark/test.py --csv-only
python3 benchmark/report.py
python3 benchmark/report.py --bundle
```

Vector PDF and 450 dpi PNG figures go to `results/lidar_imu_gyro/figures`. The PDF, Markdown, LaTeX table and optional ignored ZIP go to `results/lidar_imu_gyro`. The ZIP includes manifests and analysis tables. It excludes raw recordings.

## C++ regression checks

After building and sourcing the workspace, run `ROS_LOCALHOST_ONLY=1 python3 benchmark/test.py --unit-only`. The tests start the installed sensor and command nodes with private test topics. They check sweep timestamps, packet resets, scan ranges, speed and steering limits, reverse interlock and watchdog behavior. The CSV-only check remains independent of ROS.

## Data collection and evaluation

Build the ROS workspace and upstream dependencies first. The default dataset directory is `~/robot-datasets/gh02`. Set ROBOT_DATA_ROOT to its parent to change locations. Each study reuses completed trials in that dataset tree. Use a separate empty data root for independent captures or after sensor, vehicle or algorithm changes.

```bash
source benchmark/env.sh
export ROBOT_DATA_ROOT="$HOME/robot-datasets"
python3 benchmark/run.py
python3 benchmark/run.py --evaluate
python3 benchmark/report.py --bundle
python3 benchmark/test.py
```

The four estimators replay a single seven-lane parallel-steering capture (1 → 3 → 6 → 4 → 2 → 5 → 7) sequentially with the same gyro noise realization (Gaussian, 0.005 rad/s per axis, 100 Hz, seed 7). Use `--method fast_lio2` to replay one method. Evaluation checks common input, map and AMCL settings and uses matched timestamps only.

For the original clean parallel drive only, run `python3 benchmark/prepare_gyro.py` once before `run.py` in a dataset root with the original parallel_validation state and no gyro_control folder. It preserves original timestamps and excludes joint and wheel messages. A fresh simulation injects noise during capture instead. Do not inject noise into real hardware measurements.

The standalone EKF uses logged forward commands for prediction and measured gyro yaw rate for correction. No ICP or wheel estimate enters EKF. The historical capture retains only sampled commands from survey.npz, at roughly 8 Hz. New drives record /cmd_vel_safe directly. Playback isolates commands on /benchmark/control. Native KISS-ICP ignores the IMU. Both LIO estimators fuse it. The IMU orientation remains ideal and the noise level is provisional.

## Compute metrics

The accuracy table reports native estimator costs. For LIO-SAM this includes image projection, feature extraction, IMU preintegration and map optimization. The system table adds the C++ adapter where applicable, scan projection, robot state publisher, map server, AMCL and lifecycle manager. Recorder, playback, offline sensor preparation, vehicle control and simulator processes are excluded. This scope represents localization during replay. CPU is the mean sum of process utilization relative to one core. Peak RSS is the maximum simultaneous sum, so shared pages can be counted more than once. Sampling is approximately 1 Hz over complete process groups. See scores.csv for process names and sample counts.

## Separate Nav2 check

```bash
python3 benchmark/benchlib/navigation.py trial fast_lio2 --field
```

The full mission attempts thirteen goals and stops at the first unsuccessful action. Omitting `--field` runs the short two-goal check. The published long trial is an interrupted diagnostic. It is excluded from the localization report. Do not interpret replay results as proof of live mission completion.

## C++ migration check on GH02

FAST-LIO2 with AMCL was replayed at 1× on the same gyro_control bag. The Python reference was fast_lio2-20261223-170522 and the C++ check was fast_lio2-20261223-182841. The separate check did not replace the four-method study. Both had zero playback starvation warnings.

| Measurement | Python | C++ |
|---|---:|---:|
| Projection mean CPU (% core) | 69.59 | 8.48 |
| Projection peak RSS (MiB) | 80.26 | 25.80 |
| Localization mean CPU (% core) | 138.94 | 84.16 |
| Localization peak RSS (MiB) | 576.04 | 535.57 |
| Post-AMCL XY RMSE (cm), 7,688 paired timestamps | 4.452 | 4.489 |

In a separate 150-scan localhost test starting near 48 s, the median delay from publishing the input cloud to receiving the scan fell from 38.36 to 11.20 ms. The 95th percentile fell from 41.56 to 12.49 ms. The test included ROS transport and subscriber scheduling. All 150 filtered clouds matched byte for byte. LaserScan ranges and 3,150 transforms matched within numerical tolerances. The synthetic sweep was checked separately against the recorded point fields, excluding padding. The replay uses prerecorded sweeps and excludes command execution. These are single-run observations on this Jetson.

## FAST-LIO2 resource study on GH02

[All 19 replays](docs/gh02_fast_lio2_cpu.csv) include the earlier C++ reference and rejected trials. This study is separate from the previous four-estimator report. All runs use the same recorded gyro_control input at 1× with a 100 Hz simulation clock. The post-AMCL metrics use 7,688 fixed timestamps and rear-axle ground truth from the original matched traces. Some recorders received fewer truth messages, so the matched reference is shared. The separate odometry column uses the per-run aligned estimate from metrics.json. The route was used for tuning. These observations do not establish generalization to another route or hardware.

| Mean of two runs | Reference | Selected |
|---|---:|---:|
| Localization CPU (% core) | 87.63 | 87.30 |
| Native FAST-LIO2 CPU (% core) | 55.40 | 56.16 |
| Localization peak RSS (MiB) | 525.09 | 350.31 |
| XY RMSE (cm) | 4.46 | 3.69 |
| XY P95 (cm) | 8.30 | 7.12 |
| Yaw RMSE (deg) | 0.391 | 0.332 |
| Headland XY RMSE (cm) | 3.57 | 3.74 |
| Odometry delivery P95 (ms) | 151.54 | 153.95 |

Reference run suffixes are 182841 and 225843. Selected runs are 000811 and 002141. CPU variation between runs exceeds the mean CPU difference. The selected configuration mainly improves memory use and aggregate error. It retains every point and uses 0.18 m surface voxels, 0.20 m map voxels and two filter iterations. A stride of two caused severe drift. Composed localization trials were rejected because the container required forced termination after replay. The final configuration uses separate processes. The CSV flags forced stops and playback starvation.

The GH02 profile uses 80 beams, 500 minimum particles and a 0.035 rad angular update threshold. This profile is shared by all estimators. Only FAST-LIO2 was evaluated in this tuning study. Rerun all four before comparing new scores across methods.

### Predictive tracking checks

Source `benchmark/env.sh` from the workspace root. Run each mode separately
on a machine with local ROS domain 193 free.

```bash
python3 benchmark/test_tracking.py mpc
python3 benchmark/test_tracking.py pid
python3 benchmark/test_tracking.py rpp
```

The test starts the installed Nav2 controller in a temporary configuration.
It feeds the same synthetic 2.4 m row transition to both modes. A 50 Hz
kinematic integrator follows the latest Twist, with a clear scan and ideal
odometry. Each command sample contributes one point-to-polyline distance
to RMS and peak error. Time spans the first and last command. This isolates
tracking from the planners, actuator filter, Gazebo physics and localization.
Results vary with host scheduling. Test both controllers in Gazebo before
drawing conclusions about the vehicle.
