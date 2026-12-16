cmake_minimum_required(VERSION 3.10)
project(tb3_web)

find_package(ament_cmake REQUIRED)

set(WEB_DIST "${CMAKE_CURRENT_SOURCE_DIR}/../web/dist")
if(NOT EXISTS "${WEB_DIST}/index.html")
  message(FATAL_ERROR
    "web/dist/index.html is missing. Build the dashboard first:\n"
    "  cd ../web && npm install && npm run build\n"
    "or run: make web-build")
endif()

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY
  ${WEB_DIST}/
  DESTINATION share/${PROJECT_NAME}/web
)

install(PROGRAMS
  scripts/web_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
