cmake_minimum_required(VERSION 3.16)
project(openvins_x5 LANGUAGES CXX)
# Standalone build of the deployed ROS2 subscriber, not a full colcon overlay.
if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  message(FATAL_ERROR "Use build.sh with the X5 sysroot")
endif()
get_filename_component(repo "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ros "${CMAKE_SYSROOT}/opt/ros/humble")
foreach(dir ov_core/src/cpi ov_core/src/feat ov_core/src/sim ov_core/src/track ov_core/src/types ov_core/src/utils
            ov_init/src/ceres ov_init/src/dynamic ov_init/src/init ov_init/src/sim ov_init/src/static
            ov_msckf/src/core ov_msckf/src/sim ov_msckf/src/state ov_msckf/src/update)
  file(GLOB group CONFIGURE_DEPENDS "${repo}/${dir}/*.cpp")
  list(APPEND sources ${group})
endforeach()
add_executable(run_subscribe_msckf ${sources} "${repo}/ov_msckf/src/run_subscribe_msckf.cpp"
  "${repo}/ov_msckf/src/ros/ROS2Visualizer.cpp" "${repo}/ov_msckf/src/ros/ROSVisualizerHelper.cpp")
set_target_properties(run_subscribe_msckf PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF BUILD_WITH_INSTALL_RPATH ON INSTALL_RPATH "$ORIGIN/../lib")
target_compile_definitions(run_subscribe_msckf PRIVATE ROS_AVAILABLE=2 ENABLE_ARUCO_TAGS=1)
target_include_directories(run_subscribe_msckf PRIVATE "${repo}/ov_core/src" "${repo}/ov_init/src" "${repo}/ov_msckf/src")
file(GLOB ros_pkgs LIST_DIRECTORIES true "${ros}/include/*")
target_include_directories(run_subscribe_msckf SYSTEM PRIVATE "${CMAKE_SYSROOT}/usr/include/eigen3"
  "${CMAKE_SYSROOT}/usr/include/opencv4" "${ros}/include")
foreach(pkg IN LISTS ros_pkgs)
  if(IS_DIRECTORY "${pkg}")
    target_include_directories(run_subscribe_msckf SYSTEM PRIVATE "${pkg}")
  endif()
endforeach()
target_link_directories(run_subscribe_msckf PRIVATE "${ros}/lib")
target_link_libraries(run_subscribe_msckf PRIVATE ceres glog gflags boost_system boost_filesystem boost_thread boost_date_time
  opencv_aruco opencv_calib3d opencv_features2d opencv_video opencv_imgproc opencv_imgcodecs opencv_core
  cv_bridge image_transport message_filters tf2_ros tf2 rclcpp rcl rcutils rmw rcpputils tracetools
  rosidl_typesupport_cpp rosidl_runtime_c sensor_msgs__rosidl_typesupport_cpp geometry_msgs__rosidl_typesupport_cpp
  nav_msgs__rosidl_typesupport_cpp std_msgs__rosidl_typesupport_cpp tf2_msgs__rosidl_typesupport_cpp libstatistics_collector statistics_msgs__rosidl_typesupport_cpp pthread)

# Use the generated typesupport from the same px4_msgs installation as the DDS agent's ROS environment.
set(px4 "${CMAKE_SYSROOT}/opt/x5-px4-msgs")
if(NOT EXISTS "${px4}/include/px4_msgs/msg/sensor_combined.hpp" OR NOT EXISTS "${px4}/lib/libpx4_msgs__rosidl_typesupport_cpp.so")
  message(FATAL_ERROR "Sync the board's px4_msgs with tools/x5/prepare-px4.sh first")
endif()
set_source_files_properties("${repo}/ov_msckf/src/ros/ROS2Visualizer.cpp" PROPERTIES
  COMPILE_DEFINITIONS OV_HAVE_PX4_MSGS INCLUDE_DIRECTORIES "${px4}/include")
target_link_libraries(run_subscribe_msckf PRIVATE "${px4}/lib/libpx4_msgs__rosidl_typesupport_cpp.so")

# Optional diagnostic producer, never installed in the estimator release.
add_executable(x5_replay_camera EXCLUDE_FROM_ALL profile/replay-camera.cpp)
set_target_properties(x5_replay_camera PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(x5_replay_camera SYSTEM PRIVATE $<TARGET_PROPERTY:run_subscribe_msckf,INCLUDE_DIRECTORIES>)
target_link_directories(x5_replay_camera PRIVATE "${ros}/lib")
target_link_libraries(x5_replay_camera PRIVATE rclcpp rcl rcutils rmw tracetools rcpputils rosidl_typesupport_cpp rosidl_runtime_c sensor_msgs__rosidl_typesupport_cpp opencv_imgcodecs opencv_imgproc opencv_core)
