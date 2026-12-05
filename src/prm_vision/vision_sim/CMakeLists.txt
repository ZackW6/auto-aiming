cmake_minimum_required(VERSION 3.8)
project(vision_sim CXX)
set(CMAKE_CXX_STANDARD 17) # for filesystem support
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# Include directories
include_directories(/usr/include)
include_directories(include)

# Add executable
add_executable(sim_publisher_node
  src/sim_publisher_node.cpp
)

# Link libraries / dependencies
ament_target_dependencies(sim_publisher_node
  rclcpp
  sensor_msgs
  cv_bridge
)

target_link_libraries(sim_publisher_node
  ${OpenCV_LIBS}
)

# Install executable
install(TARGETS
  sim_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Export package
ament_package()
