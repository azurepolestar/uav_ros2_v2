cmake_minimum_required(VERSION 3.5)
project(simulation)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")

#-DEIGEN_USE_MKL_ALL")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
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
add_executable(simulation_rrt_node 
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    src/path_optimization.cpp
    src/simulation_rrt.cpp 
	src/rrt.cpp
    )

target_link_libraries(simulation_rrt_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(simulation_prm_node 
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    src/path_optimization.cpp 
    src/simulation_prm.cpp 
	src/prm.cpp
    )

target_link_libraries(simulation_prm_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(simulation_astar_node 
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    src/path_optimization.cpp 
    src/simulation_astar.cpp 
	src/astar.cpp
    )

target_link_libraries(simulation_astar_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(simulation_thetastar_node 
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    src/path_optimization.cpp 
    src/simulation_thetastar.cpp 
	src/thetastar.cpp
    )

target_link_libraries(simulation_thetastar_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(simulation_jps_node 
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    src/path_optimization.cpp 
    src/simulation_jps.cpp 
	src/jps.cpp
    )

target_link_libraries(simulation_jps_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

add_executable(simulation_vis_node 
    src/show.cpp
	../lv2/src/parameters.cpp 
	../lv2/src/mapping.cpp
	../lv2/src/file_IO.cpp
    ../lv2/src/visualization.cpp
    )

target_link_libraries(simulation_vis_node ${catkin_LIBRARIES}  ${OpenCV_LIBS} ${CERES_LIBRARIES}) 

# 链接库
ament_target_dependencies(simulation_rrt_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
)

ament_target_dependencies(simulation_prm_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

ament_target_dependencies(simulation_astar_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

ament_target_dependencies(simulation_thetastar_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

ament_target_dependencies(simulation_jps_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

ament_target_dependencies(simulation_vis_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  cv_bridge
  image_transport
  OpenCV
  Ceres
  Eigen3
  visualization_msgs
)

# 安装目标
install(TARGETS
  simulation_rrt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulation_prm_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulation_astar_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulation_thetastar_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulation_jps_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulation_vis_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出包
ament_package()
