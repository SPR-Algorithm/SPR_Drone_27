cmake_minimum_required(VERSION 3.16)
project(drone_planning)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(drone_perception REQUIRED)

# Preserve the existing interface library independently of ego_preview.
add_library(${PROJECT_NAME} STATIC
  src/astar.cpp
  src/corridor.cpp
  src/trajectory.cpp
  src/gcopter_optimizer.cpp
  src/trajectory_checker.cpp
  src/local_planner.cpp
  src/planning_node.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC rclcpp nav_msgs geometry_msgs drone_interfaces drone_perception)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp nav_msgs geometry_msgs drone_interfaces drone_perception)

# Build only the single-agent optimizer and search. The hidden checkout keeps
# unrelated upstream packages out of colcon discovery.
set(EGO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../external/.ego-planner-swarm/src/planner")
if(EXISTS "${EGO_ROOT}/bspline_opt/src/bspline_optimizer.cpp")
  find_package(Eigen3 REQUIRED)
  find_package(octomap REQUIRED)
  find_package(octomap_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  add_library(ego_core STATIC
    ${EGO_ROOT}/bspline_opt/src/bspline_optimizer.cpp
    ${EGO_ROOT}/bspline_opt/src/uniform_bspline.cpp
    ${EGO_ROOT}/bspline_opt/src/gradient_descent_optimizer.cpp
    ${EGO_ROOT}/path_searching/src/dyn_a_star.cpp
    ${EGO_ROOT}/plan_env/src/obj_predictor.cpp)
  target_compile_features(ego_core PRIVATE cxx_std_17)
  set_target_properties(ego_core PROPERTIES CXX_EXTENSIONS OFF)
  target_include_directories(ego_core PUBLIC src/ego)
  foreach(module bspline_opt path_searching traj_utils plan_env)
    target_include_directories(ego_core SYSTEM PUBLIC "${EGO_ROOT}/${module}/include")
  endforeach()
  target_link_libraries(ego_core PUBLIC Eigen3::Eigen octomap)
  ament_target_dependencies(ego_core PUBLIC rclcpp geometry_msgs visualization_msgs)
  add_executable(ego_preview src/ego/grid_map.cpp src/ego/preview.cpp src/ego/draw.cpp)
  target_compile_features(ego_preview PRIVATE cxx_std_17)
  set_target_properties(ego_preview PROPERTIES CXX_EXTENSIONS OFF)
  target_compile_options(ego_preview PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(ego_preview PRIVATE ego_core)
  ament_target_dependencies(ego_preview PUBLIC drone_interfaces octomap_msgs sensor_msgs)
  install(TARGETS ego_preview DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY config rviz DESTINATION share/${PROJECT_NAME})
  install(FILES "${EGO_ROOT}/../../LICENSE" DESTINATION share/${PROJECT_NAME} RENAME LICENSE.ego)
else()
  message(STATUS "Skipping ego_preview. Import dependencies.repos to enable it.")
endif()
ament_package()
