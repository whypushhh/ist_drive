cmake_minimum_required(VERSION 3.8)
project(radiolink_joy)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(radiolink_joy_node
  src/radiolink_joy_node.cpp
  src/sbus_port.cpp
)
target_compile_features(radiolink_joy_node PRIVATE cxx_std_17)
target_include_directories(radiolink_joy_node PRIVATE include)
ament_target_dependencies(radiolink_joy_node rclcpp geometry_msgs std_msgs)
install(TARGETS radiolink_joy_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
