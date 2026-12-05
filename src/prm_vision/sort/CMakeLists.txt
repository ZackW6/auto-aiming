cmake_minimum_required(VERSION 3.8)
project(sort CXX)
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

# Include directories
include_directories(/usr/include)
include_directories(include)

# Add executable
add_executable(sort_node
  src/sort_node.cpp
  src/Hungarian.cpp
)

add_executable(video_box_overlay_node src/video_box_overlay.cpp)
ament_target_dependencies(video_box_overlay_node rclcpp sensor_msgs cv_bridge vision_msgs)
target_link_libraries(video_box_overlay_node ${OpenCV_LIBS})

install(TARGETS sort_node video_box_overlay_node DESTINATION lib/${PROJECT_NAME})

ament_target_dependencies(sort_node 
  rclcpp
  sensor_msgs
  image_transport
  cv_bridge
  vision_msgs
  Eigen3
  ament_index_cpp
)

target_link_libraries(sort_node ${OpenCV_LIBS})

# Install the node + new sim node
install(TARGETS 
  sort_node
  DESTINATION lib/${PROJECT_NAME})

# Install new launch file
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/)

ament_export_include_directories(include)
ament_export_dependencies(cv_bridge image_transport rclcpp sensor_msgs)
ament_package()
