cmake_minimum_required(VERSION 3.8)
project(model_bridge_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(robot_interfaces REQUIRED)

add_executable(model_bridge_node
  src/model_bridge_node.cpp
  src/cloud_serializer.cpp
  src/msmp_packet.cpp
  src/tcp_sender.cpp
  src/websocket_sender.cpp
)

set_target_properties(model_bridge_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(model_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(model_bridge_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  robot_interfaces
)

if(WIN32)
  target_link_libraries(model_bridge_node ws2_32)
endif()

install(
  TARGETS model_bridge_node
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
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # Package-level LICENSE files are kept; source files intentionally omit per-file MIT headers.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_add_gtest(test_cloud_serializer
    test/test_cloud_serializer.cpp
    src/cloud_serializer.cpp
    src/msmp_packet.cpp
  )
  target_include_directories(test_cloud_serializer PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_target_dependencies(test_cloud_serializer
    sensor_msgs
    robot_interfaces
  )

  ament_add_gtest(test_msmp_packet
    test/test_msmp_packet.cpp
    src/cloud_serializer.cpp
    src/msmp_packet.cpp
    src/tcp_sender.cpp
  )
  target_include_directories(test_msmp_packet PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_target_dependencies(test_msmp_packet
    sensor_msgs
    robot_interfaces
  )
  if(WIN32)
    target_link_libraries(test_msmp_packet ws2_32)
  endif()

  ament_lint_auto_find_test_dependencies()
endif()


install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
