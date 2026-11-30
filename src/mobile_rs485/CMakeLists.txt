cmake_minimum_required(VERSION 3.8)
project(mobile_rs485)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ist_drive_interfaces REQUIRED)

add_executable(mobile_rs485_node
  src/main.cpp
  src/mobile_rs485_node.cpp
  src/modbus_rtu.cpp
  src/rs485_serial.cpp
)
target_compile_features(mobile_rs485_node PRIVATE cxx_std_17)
target_include_directories(mobile_rs485_node PRIVATE include)
ament_target_dependencies(mobile_rs485_node rclcpp geometry_msgs std_msgs ist_drive_interfaces)
install(TARGETS mobile_rs485_node DESTINATION lib/${PROJECT_NAME})
add_executable(set_motor_baud src/set_motor_baud.cpp src/modbus_rtu.cpp src/rs485_serial.cpp)
target_compile_features(set_motor_baud PRIVATE cxx_std_17)
target_include_directories(set_motor_baud PRIVATE include)
install(TARGETS set_motor_baud DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
