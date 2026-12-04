cmake_minimum_required(VERSION 3.5)
project(turtlebot3_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch param script
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS script/ddsm400_driver.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
