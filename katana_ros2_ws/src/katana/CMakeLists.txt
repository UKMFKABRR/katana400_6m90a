cmake_minimum_required(VERSION 3.10)
project(katana)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(katana_msgs REQUIRED)
find_package(kni REQUIRED)
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()
find_package(Boost REQUIRED)

add_executable(katana
  src/katana_node.cpp
  src/AbstractKatana.cpp
  src/Katana.cpp
  src/SimulatedKatana.cpp
  src/JointStatePublisher.cpp
  src/joint_trajectory_action_controller.cpp
  src/joint_movement_action_controller.cpp
  src/KNIConverter.cpp
  src/spline_functions.cpp
  src/katana_gripper_grasp_controller.cpp)
target_include_directories(katana PRIVATE include ${Boost_INCLUDE_DIRS})
ament_target_dependencies(katana
  rclcpp rclcpp_action std_srvs sensor_msgs control_msgs trajectory_msgs urdf katana_msgs kni)

install(TARGETS katana DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
