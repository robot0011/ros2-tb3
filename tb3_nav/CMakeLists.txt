cmake_minimum_required(VERSION 3.8)
project(tb3_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/reset_localization.py
  scripts/send_goal.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
