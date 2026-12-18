cmake_minimum_required(VERSION 3.8)
project(mobile_rs485)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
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
ament_target_dependencies(mobile_rs485_node rclcpp rcl_interfaces geometry_msgs std_msgs ist_drive_interfaces)
install(TARGETS mobile_rs485_node DESTINATION lib/${PROJECT_NAME})
foreach(utility set_motor_baud test_motor)
  add_executable(${utility} src/${utility}.cpp src/modbus_rtu.cpp src/rs485_serial.cpp)
  target_compile_features(${utility} PRIVATE cxx_std_17)
  target_include_directories(${utility} PRIVATE include)
  install(TARGETS ${utility} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_differential_drive test/test_differential_drive.cpp)
  target_compile_features(test_differential_drive PRIVATE cxx_std_17)
  target_include_directories(test_differential_drive PRIVATE include)
endif()

ament_package()
