ccmake_minimum_required(VERSION 3.0.2)
project(HAstar_MPC)

## 编译选项
add_compile_options(-std=c++14)

## 依赖包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf
  nav_msgs
  sensor_msgs
  geometry_msgs
  std_msgs
  tf2_ros
)

## 寻找Eigen库
find_package(Eigen3 REQUIRED)

## qp位置
include_directories(/usr/local/include/qpOASES)

link_directories(/usr/local/lib)

## 声明catkin包
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp tf nav_msgs sensor_msgs geometry_msgs std_msgs
  DEPENDS EIGEN3
)

## 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  # 已在上面手动添加qpOASES头文件路径
)

## 编译可执行文件
add_executable(navigation_node
  src/navigation_node.cpp
  src/hybrid_astar.cpp
  src/mpc_controller.cpp
)

## 链接库（手动链接qpOASES库）
target_link_libraries(navigation_node
  ${catkin_LIBRARIES}
  qpOASES  # 链接qpOASES库（源码安装的库名称）
)

## 安装可执行文件
install(TARGETS navigation_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## 安装头文件
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
