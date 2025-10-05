cmake_minimum_required(VERSION 3.0.2)
project(nav01)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++17)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

## Catkin specific configuration
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES nav01
  CATKIN_DEPENDS roscpp std_msgs nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs
)

## Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ executable
add_executable(nav01
  src/a_star_planner.cpp
  src/pid_controller.cpp
  src/navigation_node.cpp
  src/main.cpp
)

## Add dependencies
add_dependencies(nav01 ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
target_link_libraries(nav01
  ${catkin_LIBRARIES}
)
