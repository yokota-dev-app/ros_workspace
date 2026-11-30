cmake_minimum_required(VERSION 3.8)
project(points_map_publisher)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(points_map_publisher_node src/points_map_publisher_node.cpp)
target_include_directories(points_map_publisher_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(points_map_publisher_node ${PCL_LIBRARIES})
target_compile_options(points_map_publisher_node PRIVATE ${PCL_DEFINITIONS})
ament_target_dependencies(points_map_publisher_node
  pcl_conversions
  rclcpp
  sensor_msgs
)

install(TARGETS points_map_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
