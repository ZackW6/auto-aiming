cmake_minimum_required(VERSION 3.8)
project(armor_processor CXX)
set(CMAKE_CXX_STANDARD 17) # for filesystem support
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED) # Filesystem search in tests
find_package(Eigen3 REQUIRED) # Eigen3
find_package(ament_cmake_gtest REQUIRED)  # GTest
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)


# Include directories
include_directories(/usr/include)
include_directories(include)

# Add executable
add_executable(processor_node
  src/processor_node.cpp
  src/tracker.cpp
  src/kalman_filter.cpp  # include if present in src/
)

ament_target_dependencies(processor_node 
  rclcpp
  sensor_msgs
  image_transport
  cv_bridge
  vision_msgs
  Eigen3
  ament_index_cpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

# Install the node + new sim node
install(TARGETS 
  processor_node
  DESTINATION lib/${PROJECT_NAME})

# Install new launch file
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/)

ament_export_include_directories(include)
ament_export_dependencies(cv_bridge image_transport rclcpp sensor_msgs)
ament_package()
