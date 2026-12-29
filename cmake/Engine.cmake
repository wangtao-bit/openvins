# Both entry points pass their dependencies in an interface target. Only
# the desktop build compiles the replay instrumentation.
get_filename_component(XINGJI_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

function(xingji_module name)
  set(units ${ARGN})
  list(TRANSFORM units PREPEND "${XINGJI_ROOT}/src/")
  add_library(xingji_${name} OBJECT ${units})
  target_link_libraries(xingji_${name} PRIVATE xingji_platform)
  target_sources(xingji_engine PRIVATE $<TARGET_OBJECTS:xingji_${name}>)
endfunction()

function(xingji_engine)
  target_include_directories(xingji_platform INTERFACE "${XINGJI_ROOT}/include")
  target_compile_features(xingji_platform INTERFACE cxx_std_17)
  add_library(xingji_engine STATIC)
  target_link_libraries(xingji_engine PUBLIC xingji_platform)
  add_library(Xingji::Engine ALIAS xingji_engine)
  xingji_module(foundation
    diagnostics/logger.cpp model/map_point.cpp
    imu/continuous_preintegration.cpp imu/discrete_preintegration.cpp)
  xingji_module(tracking
    tracking/image_tracker.cpp tracking/optical_flow_tracker.cpp tracking/fiducial_tracker.cpp
    tracking/descriptor_tracker.cpp tracking/synthetic_tracker.cpp
    tracking/track_history.cpp tracking/track_store.cpp tracking/triangulator.cpp)
  xingji_module(bootstrap
    bootstrap/bootstrapper.cpp bootstrap/moving_start.cpp bootstrap/static_start.cpp
    bootstrap/gravity_projection.cpp bootstrap/initial_bias_guard.cpp
    bootstrap/factors/prior_residual.cpp bootstrap/factors/reprojection_residual.cpp
    bootstrap/factors/inertial_residual.cpp bootstrap/factors/rotation_manifold.cpp)
  xingji_module(filter
    filter/filter_state.cpp filter/filter_math.cpp filter/imu_integrator.cpp
    observation/constraint_update.cpp observation/landmark_update.cpp
    observation/observation_math.cpp observation/rest_update.cpp)
  xingji_module(motion
    motion/local_pose_tracker.cpp motion/odometry.cpp motion/observation_monitor.cpp
    motion/stereo_displacement.cpp motion/rotation_consistency.cpp)
  xingji_module(pipeline
    pipeline/fusion_engine.cpp pipeline/input_dispatch.cpp pipeline/bootstrap_and_tracks.cpp
    pipeline/visual_frontend.cpp pipeline/filter_cycle.cpp pipeline/pose_recovery.cpp)
  xingji_module(simulation
    simulation/pose_spline.cpp simulation/simulator.cpp simulation/bootstrap_simulator.cpp)
endfunction()
