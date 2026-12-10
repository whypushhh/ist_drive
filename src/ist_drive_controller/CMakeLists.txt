cmake_minimum_required(VERSION 3.8)
project(ist_drive_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(drive_controller
  src/drive_controller.cpp
)
target_compile_features(drive_controller PRIVATE cxx_std_17)
ament_target_dependencies(drive_controller rclcpp geometry_msgs std_msgs)
install(TARGETS drive_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_drive_safety test/test_drive_safety.cpp)
  target_compile_features(test_drive_safety PRIVATE cxx_std_17)
  target_include_directories(test_drive_safety PRIVATE src)
  add_test(NAME drive_signal_loss COMMAND test_drive_safety)
endif()

ament_package()
