cmake_minimum_required(VERSION 3.8)
project(cloud_fusion_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(boundary_witness_mesh REQUIRED)

add_executable(cloud_fusion_node
  src/boundary_witness_runtime.cpp
  src/cloud_fusion_node.cpp
  src/cloud_transformer.cpp
  src/fusion_core.cpp
  src/point_cloud_utils.cpp
  src/sync_policy.cpp
)

set_target_properties(cloud_fusion_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(cloud_fusion_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(cloud_fusion_node Eigen3::Eigen)

ament_target_dependencies(cloud_fusion_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  message_filters
  pcl_ros
  pcl_conversions
  robot_interfaces
  boundary_witness_mesh
)

install(
  TARGETS
    cloud_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  robot_interfaces
  boundary_witness_mesh
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # Package-level LICENSE files are kept; source files intentionally omit per-file MIT headers.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_add_gtest(test_sync_policy
    test/test_sync_policy.cpp
    src/sync_policy.cpp
  )
  target_include_directories(test_sync_policy PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_target_dependencies(test_sync_policy
    rclcpp
  )

  ament_add_gtest(test_boundary_witness_runtime
    test/test_boundary_witness_runtime.cpp
    src/boundary_witness_runtime.cpp
    src/fusion_core.cpp
    src/point_cloud_utils.cpp
  )
  target_include_directories(test_boundary_witness_runtime PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_boundary_witness_runtime Eigen3::Eigen)
  ament_target_dependencies(test_boundary_witness_runtime
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    tf2
    tf2_ros
    tf2_sensor_msgs
    message_filters
    pcl_ros
    pcl_conversions
    robot_interfaces
    boundary_witness_mesh
  )

  ament_lint_auto_find_test_dependencies()
endif()


install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
