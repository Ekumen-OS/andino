cmake_minimum_required(VERSION 3.8)
project(andino_firmware)

find_package(ament_cmake REQUIRED)

install(
  FILES
    platformio.ini
  DESTINATION
    share/${PROJECT_NAME}/
)

install(
  DIRECTORY
    boards
    include
    src
  DESTINATION
    share/${PROJECT_NAME}/
)

install(
  FILES
    scripts/version.py
  DESTINATION
    share/${PROJECT_NAME}/scripts
)

ament_package()
