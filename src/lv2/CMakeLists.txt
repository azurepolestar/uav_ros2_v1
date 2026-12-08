cmake_minimum_required(VERSION 3.5)
project(lv2)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")

#-DEIGEN_USE_MKL_ALL")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")


add_compile_options(
  -O3 -g -ggdb
  -fno-omit-frame-pointer
  -fno-optimize-sibling-calls
)
add_link_options(-rdynamic)


# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(visualization_msgs REQUIRED)

# 包含目录
include_directories(
  ${OpenCV_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

# 添加可执行文件
add_executable(lv2_node
  src/lv2.cpp
  src/parameters.cpp
  src/mapping.cpp
  src/cluster.cpp
  src/path_planning.cpp
  src/trajectory_planning.cpp
)

target_link_libraries(lv2_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(vis_node
  src/parameters.cpp
  src/visualization.cpp
)

# 链接库
ament_target_dependencies(lv2_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
)

ament_target_dependencies(vis_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

# 安装目标
install(TARGETS
  lv2_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  vis_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出包
ament_package()
