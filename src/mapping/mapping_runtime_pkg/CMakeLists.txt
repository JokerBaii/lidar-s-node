cmake_minimum_required(VERSION 3.8)
project(mapping_runtime_pkg)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common features io kdtree search surface)
find_package(Eigen3 REQUIRED)
find_package(ament_cmake_gtest QUIET)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(MAPPING_RUNTIME_BOUNDARY_WITNESS_SOURCES
  src/boundary_witness/cloud_coordinator.cpp
  src/boundary_witness/edge_node.cpp
  src/boundary_witness/plan_utils.cpp
)

set(MAPPING_RUNTIME_FUSION_SOURCES
  src/fusion/boundary_witness_runtime.cpp
  src/fusion/cloud_fusion_node.cpp
  src/fusion/cloud_transformer.cpp
  src/fusion/fusion_core.cpp
  src/fusion/point_cloud_utils.cpp
  src/fusion/sync_policy.cpp
)

add_library(mapping_runtime_boundary_witness
  ${MAPPING_RUNTIME_BOUNDARY_WITNESS_SOURCES}
)

set_target_properties(mapping_runtime_boundary_witness PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(mapping_runtime_boundary_witness PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(mapping_runtime_model_export
  src/reconstruction/model_export_utils.cpp
)

set_target_properties(mapping_runtime_model_export PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(mapping_runtime_model_export PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(mapping_runtime_model_export
  sensor_msgs
  pcl_conversions
)
target_link_libraries(mapping_runtime_model_export
  ${PCL_LIBRARIES}
)

add_library(mapping_runtime_reconstruction
  src/reconstruction/reconstruction_utils.cpp
)

set_target_properties(mapping_runtime_reconstruction PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(mapping_runtime_reconstruction PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(mapping_runtime_reconstruction
  builtin_interfaces
  geometry_msgs
  robot_interfaces
  sensor_msgs
  std_msgs
  visualization_msgs
  pcl_conversions
)
target_link_libraries(mapping_runtime_reconstruction
  ${PCL_LIBRARIES}
)

add_executable(fast_livo_bridge_node
  src/lidar/fast_livo_bridge_node.cpp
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

add_executable(cloud_fusion_node
  ${MAPPING_RUNTIME_FUSION_SOURCES}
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
target_link_libraries(cloud_fusion_node
  Eigen3::Eigen
  mapping_runtime_boundary_witness
)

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
)

add_executable(system_manager_node
  src/reconstruction/system_manager_node.cpp
)

set_target_properties(system_manager_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(system_manager_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(system_manager_node
  mapping_runtime_model_export
  mapping_runtime_reconstruction
)

ament_target_dependencies(system_manager_node
  rclcpp
  rclcpp_action
  pcl_conversions
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  robot_interfaces
)

install(
  TARGETS
    mapping_runtime_boundary_witness
    mapping_runtime_model_export
    mapping_runtime_reconstruction
    fast_livo_bridge_node
    cloud_fusion_node
    system_manager_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  rclcpp_action
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  builtin_interfaces
  robot_interfaces
  tf2
  tf2_ros
  tf2_sensor_msgs
  message_filters
  pcl_ros
  pcl_conversions
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_fast_livo_bridge
      test/lidar/test_fast_livo_bridge.cpp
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

    ament_add_gtest(test_sync_policy
      test/fusion/test_sync_policy.cpp
      src/fusion/sync_policy.cpp
    )
    target_include_directories(test_sync_policy PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    ament_target_dependencies(test_sync_policy
      rclcpp
    )

    ament_add_gtest(test_boundary_witness_runtime
      test/fusion/test_boundary_witness_runtime.cpp
      src/fusion/boundary_witness_runtime.cpp
      src/fusion/fusion_core.cpp
      src/fusion/point_cloud_utils.cpp
    )
    target_include_directories(test_boundary_witness_runtime PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_link_libraries(test_boundary_witness_runtime
      Eigen3::Eigen
      mapping_runtime_boundary_witness
    )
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
    )

    ament_add_gtest(test_model_export_utils
      test/reconstruction/test_model_export_utils.cpp
    )
    target_include_directories(test_model_export_utils PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${PCL_INCLUDE_DIRS}
    )
    target_link_libraries(test_model_export_utils
      mapping_runtime_model_export
      mapping_runtime_reconstruction
      ${PCL_LIBRARIES}
    )
    ament_target_dependencies(test_model_export_utils
      builtin_interfaces
      geometry_msgs
      robot_interfaces
      sensor_msgs
      pcl_conversions
      std_msgs
      visualization_msgs
    )

    ament_add_gtest(test_reconstruction_utils
      test/reconstruction/test_reconstruction_utils.cpp
    )
    target_include_directories(test_reconstruction_utils PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${PCL_INCLUDE_DIRS}
    )
    target_link_libraries(test_reconstruction_utils
      mapping_runtime_reconstruction
      ${PCL_LIBRARIES}
    )
    ament_target_dependencies(test_reconstruction_utils
      builtin_interfaces
      geometry_msgs
      robot_interfaces
      sensor_msgs
      pcl_conversions
      std_msgs
      visualization_msgs
    )

    ament_add_gtest(test_boundary_witness_mesh
      test/boundary_witness/test_boundary_witness_mesh.cpp
    )
    target_include_directories(test_boundary_witness_mesh PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_link_libraries(test_boundary_witness_mesh
      mapping_runtime_boundary_witness
    )
  endif()

  add_test(
    NAME test_runtime_nodes_smoke
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/integration/runtime_nodes_smoke.py
      $<TARGET_FILE:fast_livo_bridge_node>
      ${CMAKE_CURRENT_SOURCE_DIR}/config/fastlivo_bridge_params.yaml
      $<TARGET_FILE:cloud_fusion_node>
      ${CMAKE_CURRENT_SOURCE_DIR}/config/fusion_params.yaml
      $<TARGET_FILE:system_manager_node>
      ${CMAKE_CURRENT_SOURCE_DIR}/config/system_params.yaml
  )

  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
