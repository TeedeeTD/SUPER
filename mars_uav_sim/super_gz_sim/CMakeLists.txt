cmake_minimum_required(VERSION 3.8)
project(super_gz_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(actuator_msgs REQUIRED)
find_package(mars_quadrotor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

get_filename_component(SUPER_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(SUPER_GZ_ROOT "${SUPER_REPO_ROOT}/simulation/gz")

add_executable(se3_controller_node src/se3_controller_node.cpp)
target_include_directories(se3_controller_node PRIVATE ${Eigen3_INCLUDE_DIRS})
ament_target_dependencies(se3_controller_node
  rclcpp
  nav_msgs
  geometry_msgs
  actuator_msgs
  mars_quadrotor_msgs
)

add_executable(lidar_to_world_node src/lidar_to_world_node.cpp)
target_include_directories(lidar_to_world_node PRIVATE ${Eigen3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
target_link_libraries(lidar_to_world_node ${PCL_LIBRARIES})
ament_target_dependencies(lidar_to_world_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  pcl_conversions
  tf2_ros
)

install(TARGETS
  se3_controller_node
  lidar_to_world_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/super_gz_sim.dsv.in")

ament_package()
