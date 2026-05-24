cmake_minimum_required(VERSION 3.5)
project(controllo_con_cubetto_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)

add_executable(moveit_cartesian_step src/moveit_cartesian_step.cpp)

ament_target_dependencies(moveit_cartesian_step
  rclcpp
  geometry_msgs
  tf2_ros
  moveit_ros_planning_interface
  moveit_msgs
)

install(TARGETS moveit_cartesian_step
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
