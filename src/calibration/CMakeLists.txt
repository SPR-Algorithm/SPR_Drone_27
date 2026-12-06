cmake_minimum_required(VERSION 3.16)
project(calibration CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)

add_executable(capture src/capture.cpp)
target_include_directories(capture PRIVATE src include ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(capture rclcpp sensor_msgs message_filters)
target_link_libraries(capture ${OpenCV_LIBS} yaml-cpp)

add_executable(calibrate src/calibrate.cpp)
target_include_directories(calibrate PRIVATE src include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(calibrate ${OpenCV_LIBS} yaml-cpp)

add_library(calibration_joint STATIC
  src/joint_data.cpp src/rotaion._init.cpp src/joint.cpp)
target_include_directories(calibration_joint PUBLIC include src ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(calibration_joint
  rclcpp sensor_msgs diagnostic_msgs rosbag2_cpp rosbag2_storage px4_msgs)
target_link_libraries(calibration_joint
  px4_bridge::px4_bridge_conversion Eigen3::Eigen Ceres::ceres ${OpenCV_LIBS} yaml-cpp)

add_executable(joinit_calibrate src/joinit_calibrate.cpp)
target_link_libraries(joinit_calibrate calibration_joint)
add_executable(validate_joint src/validate_joint.cpp)
target_link_libraries(validate_joint calibration_joint)

install(TARGETS capture calibrate joinit_calibrate validate_joint
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
