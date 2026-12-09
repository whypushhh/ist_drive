cmake_minimum_required(VERSION 3.16)
project(ist_gpio)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "ist_gpio hardware requires Linux (Raspberry Pi 5)")
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(ist_gpio_node src/gpio_node.cpp src/hardware.cpp)
target_include_directories(ist_gpio_node PRIVATE include)
ament_target_dependencies(ist_gpio_node rclcpp rcl_interfaces std_msgs)
install(TARGETS ist_gpio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/setup_gpio.sh scripts/install_gpio_service.sh
  DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_gpio_hardware test/test_hardware.cpp src/hardware.cpp)
  target_include_directories(test_gpio_hardware PRIVATE include)
  target_link_options(test_gpio_hardware PRIVATE
    -Wl,--wrap=open -Wl,--wrap=close -Wl,--wrap=ioctl -Wl,--wrap=flock)
  add_test(NAME gpio_hardware COMMAND test_gpio_hardware)
endif()

ament_package()
