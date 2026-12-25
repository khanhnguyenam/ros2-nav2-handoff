cmake_minimum_required(VERSION 3.8)
project(legged_robot_urdf)

find_package(ament_cmake REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(visualization_msgs REQUIRED)
add_library(segmented_controller SHARED src/segmented_controller.cpp)
target_compile_features(segmented_controller PRIVATE cxx_std_17)
target_compile_options(segmented_controller PRIVATE -O2)
ament_target_dependencies(segmented_controller nav2_regulated_pure_pursuit_controller nav2_core pluginlib visualization_msgs)
pluginlib_export_plugin_description_file(nav2_core config/controller_plugin.xml)
install(TARGETS segmented_controller LIBRARY DESTINATION lib)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
foreach(node estimator_adapter livox_cloud_to_scan benchmark_cloud ackermann_cmd_filter)
  add_executable(${node} src/${node}.cpp)
  target_compile_features(${node} PRIVATE cxx_std_17)
  target_compile_options(${node} PRIVATE "$<$<NOT:$<CONFIG:Debug>>:-O2>")
  ament_target_dependencies(${node} rclcpp nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()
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
    scripts/headland_planner.py
    scripts/benchmark_imu.py
    scripts/benchmark_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
