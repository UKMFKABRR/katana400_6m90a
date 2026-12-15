cmake_minimum_required(VERSION 3.10)
project(katana_teleop)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(katana_msgs REQUIRED)

add_executable(katana_teleop_key src/katana_teleop_key.cpp)
ament_target_dependencies(katana_teleop_key rclcpp rclcpp_action sensor_msgs control_msgs katana_msgs)

install(TARGETS katana_teleop_key DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
