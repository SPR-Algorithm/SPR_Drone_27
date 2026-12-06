cmake_minimum_required(VERSION 3.16)
project(px4_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

add_library(px4_bridge_conversion STATIC src/conversion.cpp)
target_include_directories(px4_bridge_conversion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(px4_bridge_conversion px4_msgs)

add_executable(px4_bridge src/bridge.cpp)
target_link_libraries(px4_bridge px4_bridge_conversion)
ament_target_dependencies(px4_bridge
  rclcpp rcl_interfaces px4_msgs sensor_msgs diagnostic_msgs)

install(TARGETS px4_bridge DESTINATION lib/${PROJECT_NAME})
install(TARGETS px4_bridge_conversion EXPORT export_px4_bridge_conversion
  ARCHIVE DESTINATION lib)
install(FILES src/conversion.hpp DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_px4_bridge_conversion HAS_LIBRARY_TARGET)
ament_export_dependencies(px4_msgs)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_conversion test/test_conversion.cpp)
  target_link_libraries(test_conversion px4_bridge_conversion)
  add_test(NAME conversion COMMAND test_conversion)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ros_transport test/test_ros_transport.py
    TIMEOUT 90
    ENV SPR_PX4_BRIDGE_EXECUTABLE=$<TARGET_FILE:px4_bridge>)
endif()

ament_package()
