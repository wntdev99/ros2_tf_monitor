cmake_minimum_required(VERSION 3.8)
project(w_tf_monitor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(w_tf_monitor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rmw REQUIRED)

add_executable(tf_monitor_node
  src/main.cpp
  src/tf_monitor_node.cpp)
target_include_directories(tf_monitor_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tf_monitor_node
  rclcpp
  w_tf_monitor_msgs
  tf2
  tf2_msgs
  geometry_msgs
  diagnostic_msgs
  rmw)

add_executable(tf_probe src/tf_probe.cpp)
target_include_directories(tf_probe PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tf_probe
  rclcpp
  w_tf_monitor_msgs
  tf2_msgs
  geometry_msgs
  rmw)

add_executable(tf_problem_monitor src/tf_problem_monitor.cpp)
target_include_directories(tf_problem_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tf_problem_monitor
  rclcpp
  w_tf_monitor_msgs
  tf2
  tf2_msgs
  geometry_msgs
  diagnostic_msgs
  rmw)

install(TARGETS tf_monitor_node tf_probe tf_problem_monitor
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/tf_config_gen.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
