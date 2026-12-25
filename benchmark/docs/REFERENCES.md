# Tài liệu nghiên cứu định vị xe Ackermann trên nền nông nghiệp

Danh mục theo mục đích sử dụng. Các số đo của dự án đến từ Gazebo.
Không lấy ngưỡng lọc hay kích thước gợn đất từ kết quả thực nghiệm của tác giả khác.

## Nền tảng và đối chứng

- [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829) — đăng ký điểm trực tiếp, IEKF và bản đồ gia tăng.
- [FAST-LIO](https://arxiv.org/abs/2010.08196) — tích hợp LiDAR và IMU bằng bộ lọc Kalman lặp.
- [KISS-ICP](https://arxiv.org/abs/2209.15397) — đối chứng LiDAR, mô hình vận tốc không đổi.
- [LIO-SAM](https://arxiv.org/abs/2007.00258) — đồ thị nhân tố và tiền tích phân IMU. Xem thêm [README ROS 2](https://github.com/TixiaoShan/LIO-SAM/blob/ros2/README.md) và [GTSAM PreintegratedImuMeasurements](https://borglab.github.io/gtsam/preintegratedimumeasurements/).
- [Borenstein & Feng, Measurement and Correction of Systematic Odometry Errors in Mobile Robots](https://doi.org/10.1109/70.544770) — sai số tích lũy từ bánh xe, mô hình vi sai khác Ackermann.
- [A Study on an Autonomous Navigation System for Mobile Robots Based on Laser SLAM](https://doi.org/10.3233/ATDE260931) — tham khảo kiến trúc xe Ackermann dùng nhiều cảm biến.

## Rung, lọc và giới hạn tính mới

- [Hampel identifier](https://www.mathworks.com/help/signal/ref/hampel.html) — tài liệu kỹ thuật về median và MAD trong nghiên cứu lọc ngoại lai.
- [Robust Extended Kalman Filtering for Systems with Measurement Outliers](https://arxiv.org/abs/1904.00335) — tiền lệ giới hạn innovation.
- [Attitude Estimation Adaptively Compensating External Acceleration](https://doi.org/10.1299/jsmec.49.172) — bối cảnh phân biệt chuyển động quay và gia tốc ngoài.
- [Vibration-aware Lidar-Inertial Odometry based on Point-wise Post-Undistortion Uncertainty](https://arxiv.org/abs/2507.04311) — [IEEE](https://ieeexplore.ieee.org/document/11078440/). Mô hình hóa bất định từng điểm sau deskew.
- [Robust Lidar-Inertial Odometry with Ground Condition Perception and Optimization Algorithm for UGV](https://www.mdpi.com/1424-8220/22/19/7424) — điều kiện nền và định vị xe mặt đất.
- [Learning Wheel Motion Uncertainty for Degeneracy-Aware LiDAR-Inertial Odometry](https://arxiv.org/abs/2610.26550) — hướng tham khảo về trượt bánh.

## Địa hình và thiết kế thực nghiệm

- [Spectral analysis of a standard test track profile during passage of an agricultural tractor](https://www.agroengineering.org/index.php/jae/article/view/jae.2013.s2.e145) — quan hệ giữa biên dạng đường thử, tốc độ và rung.
- [Comparison between ISO 5008 and field whole body vibration tractor values](https://www.agroengineering.org/jae/article/view/jae.2012.e8) — giới hạn ngoại suy từ đường thử sang đồng ruộng. Nền mô phỏng tự thiết kế, không đạt chứng nhận ISO 5008.
- [MSR-SLAM, bảng 11](https://www.mdpi.com/2076-3417/16/21/10472) — so sánh KITTI khi tắt loop closure của các baseline.
- [Malladi et al., bảng II](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/malladi2026ral.pdf#page=6) — ATE và RPE trên nhiều môi trường xe thật.
- [Benchmarking LiDAR and LiDAR-Inertial Odometry Algorithms for Embedded UAV Deployment in Warehouse Environments](https://www.mdpi.com/1424-8220/26/20/6568) — thời gian xử lý, tỷ lệ scan sử dụng và tài nguyên phần cứng nhúng.

Các phiên bản mã nguồn upstream được ghim tại [sources.lock.json](sources.lock.json).

## Agricultural navigation evaluation

Jiang, J., Zhang, T., & Li, K. (2025). LiDAR-based 3D SLAM for autonomous navigation in stacked cage farming houses: An evaluation. *Computers and Electronics in Agriculture*, 230, 109885. [DOI](https://doi.org/10.1016/j.compag.2024.109885). [Evaluation design and figure inventory](evaluation_design.md).

Nav2 obstacle and inflation configuration. [Obstacle Layer](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/) and [Mapping and Localization](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/sensors/mapping_localization/). Consulted for height limits and inflation behavior during the GH02 front-mounted LiDAR trial. Runtime validation uses the installed Humble packages.

Nav2 Smac Hybrid-A* lookup cache. [Planner configuration](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/planners_plugins/smac/smac_hybrid/configuring_smac_hybrid/). Consulted when reducing the kinematic lookup window for GH02 saved-map startup on Jetson.

Nav2 Humble AMCL initialization. [amcl_node.cpp source](https://api.nav2.org/nav2-humble/html/amcl__node_8cpp_source.html), on_activate and handleInitialPose. Used to verify that automatic initial_pose creates a zero-covariance pose message. ROS 1 initial_cov parameters were not used as Humble tuning controls.

Nav2 Regulated Pure Pursuit configuration and controller assumptions. [RPP](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/) and [navigation tuning guide](https://docs.nav2.org/rolling/configuration_and_development/tuning_guide/). Used when aligning the planar control origin with the rear axle and removing in-place spin recovery.

Gazebo Fortress Ackermann model parameters. [AckermannSteering API](https://gazebosim.org/api/sim/6/classignition_1_1gazebo_1_1systems_1_1AckermannSteering.html). Used for wheelbase, kingpin spacing, steering limit and feasible curvature checks.

## Adaptive headland planning

- [Nav2 constrained smoother configuration](https://docs.nav2.org/configuration/packages/configuring-constrained-smoother.html) and [Humble implementation notes](https://github.com/ros-navigation/navigation2/blob/humble/nav2_constrained_smoother/README.md). Evaluated as an alternative for curvature and obstacle costs. The deployed headland action constructs its own curvature profile.
- [Nav2 Humble footprint collision checker](https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/footprint_collision_checker.cpp) and [Regulated Pure Pursuit controller](https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp). Controller collision checks remain active.

## Parallel steering and three-point turns

- [Gazebo Sim 6 AckermannSteering source, lines 680–735](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/ackermann_steering/AckermannSteering.cc#L680-L735). Turning radius clamp, left and right joint targets, wheel speeds and proportional steering response.

## Hybrid A*, trajectory optimization and model predictive control

- [Dolgov et al., Practical Search Techniques in Path Planning for Autonomous Driving](https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf) — hybrid search and nonlinear refinement.
- [Kong et al., Kinematic and dynamic vehicle models for autonomous driving control design](https://www.research-collection.ethz.ch/items/fc80b713-96b1-43f3-b546-3fc0a5eb500b) — bicycle model and predictive tracking.
- [Nav2 Constrained Smoother](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/smoother_plugins/constrained_smoother/configuring_constrained_smoother/) — Ceres objective and computational trade-offs. The integration uses the installed Humble plugin and its action ports.
