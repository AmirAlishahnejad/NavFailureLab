cmake_minimum_required(VERSION 3.8)
project(navfailurelab_obstacles_motor)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

link_directories(${gazebo_dev_LIBRARY_DIRS})

add_library(navfailurelab_obstacles_motor SHARED
  src/crossing_plugin.cpp
)

ament_target_dependencies(navfailurelab_obstacles_motor
  gazebo_dev
  gazebo_ros
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
)

install(TARGETS navfailurelab_obstacles_motor
  LIBRARY DESTINATION lib
)

ament_package()
