cmake_minimum_required(VERSION 3.8)
project(ground_robot_planner)

# 设置C++标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 添加编译优化选项
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native -ffast-math")
# set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=native -ffast-math")

# 启用OpenMP支持（如果可用）
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(realsense2 REQUIRED)

# 包含目录
include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/ground_robot_planner
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# 添加库文件
add_library(${PROJECT_NAME}_lib
  src/grid_map.cpp
  src/astar_planner.cpp
  src/path_follower.cpp
  # 重构后的新文件
  src/parameter_manager.cpp
  src/statistics_manager.cpp
  src/state_manager.cpp
  src/navigation_manager.cpp
  src/ray_caster.cpp
  # DWA算法
  src/dwa.cpp
  # 保留原有文件以向后兼容
  src/controller.cpp
)

# 设置库的依赖
ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)

target_link_libraries(${PROJECT_NAME}_lib
  ${EIGEN3_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
)

# 添加可执行文件
add_executable(rs_d435_node src/rs_d435_node.cpp)
target_link_libraries(rs_d435_node ${PROJECT_NAME}_lib)
ament_target_dependencies(rs_d435_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
)
target_link_libraries(rs_d435_node
  realsense2::realsense2
  ${OpenCV_LIBS}
)

add_executable(controller_node src/controller_node.cpp)
target_link_libraries(controller_node ${PROJECT_NAME}_lib)
ament_target_dependencies(controller_node
  rclcpp
)

# 直接使用NavigationManager的节点
add_executable(navigation_manager_node src/navigation_manager_node.cpp)
target_link_libraries(navigation_manager_node ${PROJECT_NAME}_lib)
ament_target_dependencies(navigation_manager_node
  rclcpp
)

# 直接使用GridMap的节点
add_executable(grid_map_node src/grid_map_node.cpp)
target_link_libraries(grid_map_node ${PROJECT_NAME}_lib)
ament_target_dependencies(grid_map_node
  rclcpp
)


# 安装可执行文件
install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS grid_map_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS rs_d435_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装启动文件
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# 安装头文件
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# 安装库文件
install(TARGETS ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package() 