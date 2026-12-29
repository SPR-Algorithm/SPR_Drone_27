cmake_minimum_required(VERSION 3.16)
project(drone_perception)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} STATIC
  src/depth_filter.cpp
  src/depth_projection.cpp
  src/local_map.cpp
  src/perception_node.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp nav_msgs sensor_msgs std_msgs drone_interfaces)

add_executable(depth_cloud_node src/depth_cloud_node.cpp)
target_compile_features(depth_cloud_node PRIVATE cxx_std_17)
set_target_properties(depth_cloud_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(depth_cloud_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(depth_cloud_node PRIVATE ${PROJECT_NAME})
ament_target_dependencies(depth_cloud_node PUBLIC rclcpp rcl_interfaces sensor_msgs message_filters)
install(TARGETS depth_cloud_node DESTINATION lib/${PROJECT_NAME})
add_executable(occupancy_node src/occupancy_node.cpp)
target_compile_features(occupancy_node PRIVATE cxx_std_17)
set_target_properties(occupancy_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(occupancy_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(occupancy_node PRIVATE octomap)
ament_target_dependencies(occupancy_node PUBLIC rclcpp rcl_interfaces sensor_msgs nav_msgs std_msgs
  octomap_msgs visualization_msgs tf2_ros tf2_geometry_msgs)
install(TARGETS occupancy_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp nav_msgs sensor_msgs std_msgs drone_interfaces)
ament_package()
