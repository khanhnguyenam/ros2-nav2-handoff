# Frozen GH02 reference map

The complete survey traversed five crop aisles and both outer lanes of the GH02 1900 mm greenhouse. The 2D occupancy reference uses instantaneous LiDAR returns transformed with independently logged Gazebo model poses. The survey controller also uses truth. EKF runs as part of simulation bringup but its outputs do not enter the controller or map construction. SLAM, AMCL and Nav2 were disabled during collection.

[Map and complete trajectory](../results/figures/gh02_reference.png) · [Nav2 map configuration](../../src/legged_robot_urdf/maps/gh02_ground_truth.yaml) · [Map image](../../src/legged_robot_urdf/maps/gh02_ground_truth.pgm) · [Provenance and validation](../../src/legged_robot_urdf/maps/gh02_ground_truth.json)

| Quantity | Measured value |
|---|---|
| Actual base trajectory length | 164.20 m |
| Survey duration | 416.777 simulation seconds |
| Nominal speed | 0.40 m/s |
| Lanes traversed | Seven |
| Lane Y coordinates | −8.085, −5.50, −2.75, 0, 2.75, 5.50, 8.085 m |
| Headland transitions | Six |
| Collected sweeps | 1,389 |
| Sweeps accepted for mapping | 1,385 |
| Ground-truth poses saved | 33,355 |
| Maximum accepted pose interpolation bracket | 21 ms |
| Distance to sampled rear-axle reference, RMS | 2.12 cm |
| Distance to sampled rear-axle reference, maximum | 5.74 cm |
| Grid resolution | 0.025 m |
| Grid dimensions | 1,200 × 760 |
| Map origin | (−3.5, −9.5, 0) |
| Occupied cells | 22,103 |
| Free cells | 700,877 |
| Unknown cells | 189,020 |
| Additional free cells from driven body footprint | 1,151 |
| Occupied cells on seven tested straight centerlines | Zero out of 4,760 samples |
| Unknown cells on the same centerlines | Zero |
| Nav2 map-server load | Passed, with exact occupancy count agreement |

The mapping frame uses Gazebo world XY directly, with no fitted rotation, translation or scale. Initial base position is (2.3395, −8.085) m and yaw is zero. The rear-axle path begins at (2, −8.085) m. Heading and position interpolation use the true model trajectory. Quaternion interpolation uses Slerp. The fixed LiDAR transform is (0.72, 0, 0.05) m with identity rotation. Actual roll, pitch and height are retained when transforming scan endpoints.

The scanner is the current coarse simulated multi-layer sensor. Mapping uses self-filtered external returns between −0.80 and +0.10 m in the sensor frame, within 12 m range. The nearest return in each 0.005 rad horizontal bin is retained along with its full 3D coordinates. Only endpoints at world heights of 0.07 to 1.10 m enter the rasterizer. Collection selects sweeps at approximately 3.33 Hz.

The rasterizer raytraces valid returns and counts occupied and traversed cells once per sweep. A cell requires at least two endpoint hits and a hit-to-miss evidence test before becoming occupied. At least two free observations mark free space. Unknown cells under the known driven body footprint are additionally marked free. This handles the blind region under the front-mounted sensor. This operation never clears a cell already classified as occupied. Unknown regions elsewhere remain unknown.

The free threshold is 0.196 so that PGM value 205 remains unknown when loaded by Nav2. The map-server lifecycle was configured and activated against the saved YAML. Published free, occupied and unknown counts matched the file and metadata. The seven centerlines were checked from X = 4.5 to 21.5 m at 2.5 cm spacing.

This is a ground-truth-pose LiDAR reference with finite resolution, height filtering and occlusion. It does not provide exact geometric occupancy of every greenhouse surface or a complete 3D ground-truth cloud. Traversing the route is not a certification of the full padded Nav2 footprint at every turn. The collection route uses truth control rather than a navigation estimator. The route-distance statistic includes the 5 cm spacing of its reference samples. No contact-sensor result was recorded.

All methods should use this same frozen map when comparing localization and navigation. Keep the world, sensor calibration, initial pose and map checksum fixed. Ground truth must remain an evaluation and collection input. The map was not built from any of the compared odometry methods. Mapping quality of a method's own SLAM output remains a separate experiment.

Use the shared map with slam:=False, the map YAML and config/gh02_amcl.yaml. The main README contains the full GUI launch command. The initial-pose file specifies only the known starting pose and does not retune the AMCL motion model for a particular estimator.

The local capture directory ~/robot-datasets/gh02/gh02_reference contains survey.npz, ground_truth.tum, track.csv, route.csv, capture metadata, progress logs, evidence grids and load checks. The NPZ is sufficient to rebuild this occupancy map. It contains selected navigation-height returns, rather than a complete sensor rosbag for replaying the four odometry methods.

Rebuild from the capture using the following command.

```bash
python3 benchmark/benchlib/greenhouse.py build ~/robot-datasets/gh02/gh02_reference
```

If the mapper or source capture changes, regenerate the validation and checksum metadata before using the new map as a reference. Current checksums are stored with the map.
