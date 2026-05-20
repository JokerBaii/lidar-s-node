cmake_minimum_required(VERSION 3.8)
project(system_manager_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS io)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_cmake_gtest QUIET)

add_library(model_export_utils
  src/model_export_utils.cpp
)

set_target_properties(model_export_utils PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
)

target_include_directories(model_export_utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(model_export_utils
  sensor_msgs
  pcl_conversions
)
target_link_libraries(model_export_utils
  ${PCL_LIBRARIES}
)

add_executable(system_manager_node
  src/system_manager_node.cpp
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
  model_export_utils
)

ament_target_dependencies(system_manager_node
  rclcpp
  rclcpp_action
  pcl_conversions
  std_msgs
  sensor_msgs
  geometry_msgs
  robot_interfaces
)

install(
  TARGETS model_export_utils system_manager_node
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
  pcl_conversions
  robot_interfaces
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Package-level LICENSE files are kept; source files intentionally omit per-file MIT headers.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_model_export_utils
      test/test_model_export_utils.cpp
    )
    target_include_directories(test_model_export_utils PRIVATE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      ${PCL_INCLUDE_DIRS}
    )
    target_link_libraries(test_model_export_utils
      model_export_utils
      ${PCL_LIBRARIES}
    )
    ament_target_dependencies(test_model_export_utils
      sensor_msgs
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
