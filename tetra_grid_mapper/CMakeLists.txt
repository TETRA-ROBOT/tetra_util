cmake_minimum_required(VERSION 3.8)
project(tetra_grid_mapper)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(log_odds_grid STATIC src/log_odds_grid.cpp src/pose_jump.cpp)
target_include_directories(log_odds_grid PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(log_odds_grid PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(grid_mapper_node src/grid_mapper_node.cpp)
target_link_libraries(grid_mapper_node log_odds_grid)
ament_target_dependencies(grid_mapper_node rclcpp geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros)

install(TARGETS grid_mapper_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_log_odds_grid test/test_log_odds_grid.cpp)
  target_link_libraries(test_log_odds_grid log_odds_grid)
  ament_add_gtest(test_pose_jump test/test_pose_jump.cpp)
  target_link_libraries(test_pose_jump log_odds_grid)
endif()

ament_package()
