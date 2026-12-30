find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  foreach(test check_live stereo_refine)
    add_test(NAME ${test} COMMAND "${Python3_EXECUTABLE}" -Bs "${XINGJI_ROOT}/tools/x5/stereo_ab/test_${test}.py")
  endforeach()
endif()

function(xingji_test name source)
  add_executable(test_${source} "${XINGJI_ROOT}/tests/native/test_${source}.cpp")
  target_link_libraries(test_${source} PRIVATE Xingji::Engine)
  add_test(NAME ${name} COMMAND test_${source})
endfunction()

foreach(suite grid_fast rotation_patch single_track_weight gravity_projection init_backlog
              startup_bias early_update stereo_local_pose stereo_motion stereo_rotation_check stationary_recovery)
  xingji_test(${suite} ${suite})
endforeach()
xingji_test(flow_preparation flow_preparation)
xingji_test(odometry odometry)
xingji_test(start_offset start_offset)
xingji_test(stereo_backlog stereo_backlog)
xingji_test(probe_lifetime probe)
xingji_test(replay_profiles profiles)
add_test(NAME x5_default_profile COMMAND test_profiles
  "${XINGJI_ROOT}/config/x5_fc_rt/estimator_config.yaml")
xingji_test(static_start_and_zupt static_start)
xingji_test(slam_init_budget init_budget)
xingji_test(stereo_map_relocalization map_relocalizer)
target_sources(test_map_relocalizer PRIVATE "${XINGJI_ROOT}/apps/replay/local_map_matcher.cpp")

# Test the asynchronous production replenishment lane without any replay hooks.
add_executable(test_recovery
  "${XINGJI_ROOT}/tests/native/test_recovery.cpp"
  "${XINGJI_ROOT}/src/tracking/optical_flow_tracker.cpp"
  "${XINGJI_ROOT}/src/tracking/image_tracker.cpp"
  "${XINGJI_ROOT}/src/tracking/track_history.cpp"
  "${XINGJI_ROOT}/src/tracking/track_store.cpp"
  "${XINGJI_ROOT}/src/diagnostics/logger.cpp")
target_compile_definitions(test_recovery PRIVATE ROS_AVAILABLE=0)
target_include_directories(test_recovery PRIVATE "${XINGJI_ROOT}/include")
target_link_libraries(test_recovery PRIVATE Ceres::ceres ${OpenCV_LIBS} Boost::thread Boost::date_time)
add_test(NAME stereo_recovery COMMAND test_recovery)
