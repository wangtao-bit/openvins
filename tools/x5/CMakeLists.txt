cmake_minimum_required(VERSION 3.16)
project(xingji_x5 LANGUAGES CXX)
# Standalone build of the deployed ROS2 subscriber, not a full colcon overlay.
if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  message(FATAL_ERROR "Use build.sh with the X5 sysroot")
endif()
get_filename_component(repo "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ros "${CMAKE_SYSROOT}/opt/ros/humble")
include("${repo}/cmake/Engine.cmake")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_library(xingji_platform INTERFACE)
target_compile_definitions(xingji_platform INTERFACE ROS_AVAILABLE=2 ENABLE_ARUCO_TAGS=1)
file(GLOB ros_pkgs LIST_DIRECTORIES true "${ros}/include/*")
target_include_directories(xingji_platform SYSTEM INTERFACE "${CMAKE_SYSROOT}/usr/include/eigen3"
  "${CMAKE_SYSROOT}/usr/include/opencv4" "${ros}/include")
foreach(pkg IN LISTS ros_pkgs)
  if(IS_DIRECTORY "${pkg}")
    target_include_directories(xingji_platform SYSTEM INTERFACE "${pkg}")
  endif()
endforeach()
target_link_directories(xingji_platform INTERFACE "${ros}/lib")
target_link_libraries(xingji_platform INTERFACE ceres glog gflags boost_system boost_filesystem boost_thread boost_date_time
  opencv_aruco opencv_calib3d opencv_features2d opencv_video opencv_imgproc opencv_imgcodecs opencv_core
  cv_bridge message_filters tf2_ros tf2 rclcpp rcl rcutils rmw rcpputils tracetools
  rosidl_typesupport_cpp rosidl_runtime_c sensor_msgs__rosidl_typesupport_cpp geometry_msgs__rosidl_typesupport_cpp
  nav_msgs__rosidl_typesupport_cpp std_msgs__rosidl_typesupport_cpp tf2_msgs__rosidl_typesupport_cpp libstatistics_collector statistics_msgs__rosidl_typesupport_cpp pthread)

# Use the generated typesupport from the same px4_msgs installation as the DDS agent's ROS environment.
set(px4 "${CMAKE_SYSROOT}/opt/x5-px4-msgs")
if(NOT EXISTS "${px4}/include/px4_msgs/msg/sensor_combined.hpp" OR NOT EXISTS "${px4}/lib/libpx4_msgs__rosidl_typesupport_cpp.so")
  message(FATAL_ERROR "Sync the board's px4_msgs with tools/x5/prepare-px4.sh first")
endif()
xingji_engine()
add_executable(xingji_node
  "${repo}/apps/ros2/main.cpp"
  "${repo}/apps/ros2/ros_bridge.cpp"
  "${repo}/apps/ros2/sensor_callbacks.cpp"
  "${repo}/apps/ros2/worker_lifecycle.cpp"
  "${repo}/apps/ros2/frame_pipeline.cpp"
  "${repo}/apps/ros2/pose_output.cpp"
  "${repo}/apps/ros2/start_offset.cpp"
  "${repo}/apps/ros2/scene_output.cpp")
target_compile_definitions(xingji_node PRIVATE XINGJI_PX4)
target_include_directories(xingji_node SYSTEM PRIVATE "${px4}/include")
target_link_libraries(xingji_node PRIVATE Xingji::Engine visualization_msgs__rosidl_typesupport_cpp "${px4}/lib/libpx4_msgs__rosidl_typesupport_cpp.so")
set_target_properties(xingji_node PROPERTIES
  BUILD_WITH_INSTALL_RPATH ON INSTALL_RPATH "$ORIGIN/../lib")

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/realtime/record_long.cpp")
  # Independent recorder, no changes to the estimator's dependencies or scheduling.
  add_executable(record_long realtime/record_long.cpp)
  target_compile_features(record_long PRIVATE cxx_std_17)
  target_include_directories(record_long SYSTEM PRIVATE "${CMAKE_SYSROOT}/usr/include/opencv4" "${px4}/include" "${ros}/include" ${ros_pkgs})
  target_link_directories(record_long PRIVATE "${ros}/lib" "${px4}/lib")
  target_link_libraries(record_long PRIVATE opencv_core opencv_imgcodecs rosbag2_cpp rosbag2_storage rclcpp rcl rcutils rmw
    rcpputils tracetools rosidl_typesupport_cpp rosidl_runtime_c sensor_msgs__rosidl_typesupport_cpp
    nav_msgs__rosidl_typesupport_cpp px4_msgs__rosidl_typesupport_cpp libstatistics_collector statistics_msgs__rosidl_typesupport_cpp pthread)
endif()
