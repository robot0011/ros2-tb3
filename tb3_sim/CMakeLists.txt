cmake_minimum_required(VERSION 3.8)
project(tb3_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(cmd_vel_guard src/cmd_vel_guard.cpp)
target_link_libraries(cmd_vel_guard
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

add_executable(odom_fusion src/odom_fusion.cpp)
target_link_libraries(odom_fusion
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2_ros::tf2_ros
)

install(DIRECTORY
  launch
  worlds
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  cmd_vel_guard
  odom_fusion
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/reset_on_key.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
