cmake_minimum_required(VERSION 3.8)
project(my_amr_bot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY description launch worlds config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
