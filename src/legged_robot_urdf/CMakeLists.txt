cmake_minimum_required(VERSION 3.8)
project(legged_robot_urdf)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
add_executable(gazebo_ground_truth src/gazebo_ground_truth.cpp)
ament_target_dependencies(gazebo_ground_truth rclcpp geometry_msgs)
target_link_libraries(gazebo_ground_truth ignition-transport11::core ignition-msgs8::core)
install(TARGETS gazebo_ground_truth DESTINATION lib/${PROJECT_NAME})

# Expand the lossless terrain asset only when its compressed source changes.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(mesh Ground_RenderOnly.dae)
set(archive ${CMAKE_CURRENT_SOURCE_DIR}/worlds/${mesh}.gz)
set(render ${CMAKE_CURRENT_BINARY_DIR}/${mesh})
add_custom_command(OUTPUT "${render}"
  COMMAND "${Python3_EXECUTABLE}" -c
    "import gzip,shutil,sys; shutil.copyfileobj(gzip.open(sys.argv[1]),open(sys.argv[2],'wb'))"
    "${archive}" "${render}"
  DEPENDS "${archive}" VERBATIM)
add_custom_target(terrain ALL DEPENDS "${render}")
install(FILES "${render}" DESTINATION share/${PROJECT_NAME}/worlds/gh02)

install(
  DIRECTORY config launch maps meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.gz" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  PROGRAMS
    scripts/teleop_gui.py
    scripts/row_waypoint_mission.py
    scripts/ackermann_cmd_filter.py
    scripts/livox_cloud_to_scan.py
    scripts/imu_covariance.py
    scripts/benchmark_cloud.py
    scripts/benchmark_imu.py
    scripts/estimator_adapter.py
    scripts/benchmark_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
