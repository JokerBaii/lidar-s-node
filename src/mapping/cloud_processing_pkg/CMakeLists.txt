cmake_minimum_required(VERSION 3.8)
project(cloud_processing_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(ament_cmake_gtest QUIET)

add_executable(fast_livo_bridge_node
  src/fast_livo_bridge_node.cpp
)
set_target_properties(fast_livo_bridge_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(fast_livo_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(fast_livo_bridge_node
  rclcpp
  sensor_msgs
  robot_interfaces
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_ros
  pcl_conversions
)

install(
  TARGETS fast_livo_bridge_node
  EXPORT export_${PROJECT_NAME}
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
  robot_interfaces
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_ros
  pcl_conversions
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Package-level LICENSE files are kept; source files intentionally omit per-file MIT headers.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_fast_livo_bridge
      test/test_fast_livo_bridge.cpp
    )
    target_include_directories(test_fast_livo_bridge PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    ament_target_dependencies(test_fast_livo_bridge
      rclcpp
      sensor_msgs
      robot_interfaces
      tf2
      tf2_ros
      tf2_sensor_msgs
      pcl_ros
      pcl_conversions
    )
  endif()

  ament_lint_auto_find_test_dependencies()
endif()


install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
