cmake_minimum_required(VERSION 3.8)
project(traversability_detection)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common sample_consensus segmentation)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(traversability_detection_node src/traversability_detection_node.cpp)
target_include_directories(traversability_detection_node SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(traversability_detection_node ${PCL_LIBRARIES})
target_compile_options(traversability_detection_node PRIVATE ${PCL_DEFINITIONS})
ament_target_dependencies(traversability_detection_node
  pcl_conversions
  rclcpp
  sensor_msgs
)

install(TARGETS traversability_detection_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
