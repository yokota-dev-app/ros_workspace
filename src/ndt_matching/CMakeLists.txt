cmake_minimum_required(VERSION 3.8)
project(ndt_matching)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io registration)
find_package(pclomp CONFIG REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(ndt_matching_node src/ndt_matching_node.cpp)
target_include_directories(ndt_matching_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(ndt_matching_node ${PCL_LIBRARIES} pclomp::registration)
target_compile_options(ndt_matching_node PRIVATE ${PCL_DEFINITIONS})
ament_target_dependencies(ndt_matching_node
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
  std_msgs
  tf2_ros
)

install(TARGETS ndt_matching_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
