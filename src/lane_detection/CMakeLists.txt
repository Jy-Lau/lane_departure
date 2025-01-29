cmake_minimum_required(VERSION 3.8)
project(lane_detection)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# Generate custom messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LaneInfo.msg"
  DEPENDENCIES std_msgs
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install entry points for scripts
install(
  PROGRAMS
    camera_publisher.py
    lane_detection_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Package configuration
ament_package()
