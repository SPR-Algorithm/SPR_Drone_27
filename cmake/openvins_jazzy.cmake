# Use the same distribution Eigen headers as ROS and Ceres in all three VIO libraries.
if(PROJECT_NAME MATCHES "^ov_(core|init|msckf)$" AND EXISTS "/usr/share/eigen3/cmake/Eigen3Config.cmake")
  set(Eigen3_DIR "/usr/share/eigen3/cmake")
endif()

if(NOT PROJECT_NAME STREQUAL "ov_msckf")
  return()
endif()

# The pinned ov_msckf includes three ROS 2 headers by their pre-Jazzy names.
# Limit the forwarding headers to this package's build tree.
set(ov_compat_dir "${CMAKE_CURRENT_BINARY_DIR}/jazzy_include")
foreach(ov_header IN ITEMS cv_bridge/cv_bridge image_transport/image_transport tf2_geometry_msgs/tf2_geometry_msgs)
  file(WRITE "${ov_compat_dir}/${ov_header}.h" "#include <${ov_header}.hpp>\n")
endforeach()
include_directories("${ov_compat_dir}")
