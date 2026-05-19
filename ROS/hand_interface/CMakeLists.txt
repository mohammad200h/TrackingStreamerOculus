cmake_minimum_required(VERSION 3.8)
project(hand_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Required for message generation
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# This is needed because your msg depends on geometry_msgs/Pose
find_package(geometry_msgs REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Hand.msg"
  "msg/Hands.msg"
  DEPENDENCIES geometry_msgs  # This is CRITICAL so it can resolve Pose
)

ament_package()