cmake_minimum_required(VERSION 3.16)
project(lockstep_runner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake_auto REQUIRED)

# The runner drives the in-process headless ego, which exists only in SSV2_HEADLESS_EGO builds
# (a PUBLIC definition of traffic_simulator: full and headless builds exclude each other across
# the workspace). When OFF this package builds nothing, so the ROS build is unaffected.
option(SSV2_HEADLESS_EGO "Build the lockstep runner over the headless simulator" OFF)

# --- Recorded objects (the replayer) ------------------------------------------------------------
# Needs only messages and rosbag2, not the headless simulator, so it can also be built alone over
# the underlay: -DSSV2_HEADLESS_EGO=OFF -DLOCKSTEP_RUNNER_REPLAY_ONLY=ON. Defined before the runner so
# that the runner can link it when if(TARGET lockstep_runner_replay) holds.
option(LOCKSTEP_RUNNER_REPLAY_ONLY "Build the recorded-objects replayer without the headless simulator" OFF)
if(SSV2_HEADLESS_EGO OR LOCKSTEP_RUNNER_REPLAY_ONLY)
  find_package(autoware_perception_msgs REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rosbag2_cpp REQUIRED)
  find_package(rosbag2_storage REQUIRED)
  find_package(autoware_vehicle_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  add_library(lockstep_runner_replay STATIC src/recorded_objects.cpp src/recorded_ego.cpp)
  target_include_directories(lockstep_runner_replay PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  ament_target_dependencies(lockstep_runner_replay PUBLIC
    autoware_perception_msgs autoware_vehicle_msgs geometry_msgs nav_msgs rclcpp rosbag2_cpp
    rosbag2_storage tf2)
  add_executable(lockstep_runner_replay_dump src/recorded_objects_dump.cpp)
  target_link_libraries(lockstep_runner_replay_dump PRIVATE lockstep_runner_replay)
  add_executable(lockstep_runner_recorded_ego_dump src/recorded_ego_dump.cpp)
  target_link_libraries(lockstep_runner_recorded_ego_dump PRIVATE lockstep_runner_replay)
  install(TARGETS lockstep_runner_replay_dump lockstep_runner_recorded_ego_dump
    DESTINATION lib/${PROJECT_NAME})
endif()

if(SSV2_HEADLESS_EGO)
  # Define tinyxml2::tinyxml2 before lanelet2 puts mrt_cmake_modules' FindTinyXML2 on the module
  # path: that finder sets TinyXML2_FOUND without TINYXML2_LIBRARY, which tinyxml2_vendor rejects.
  find_package(tinyxml2_vendor REQUIRED)
  ament_auto_find_build_dependencies()

  # The Autoware side, from the underlay. Not in package.xml (see there).
  set(autoware_deps
    autoware_lanelet2_extension
    autoware_map_msgs
    autoware_ml_planner
    autoware_mpc_lateral_controller
    autoware_perception_msgs
    autoware_pid_longitudinal_controller
    autoware_trajectory_follower_base
    autoware_trajectory_modifier
    autoware_utils_debug
    autoware_vehicle_info_utils
    class_loader
    diagnostic_updater
    pluginlib
    rcl_yaml_param_parser
    rclcpp_components)
  foreach(dep IN LISTS autoware_deps)
    find_package(${dep} REQUIRED)
  endforeach()
  # Linked so that the build proves its symbols resolve; the node itself is created through its
  # component factory, since its header is not installed.
  find_package(autoware_map_based_prediction REQUIRED)

  # TensorRT headers pulled in through autoware_ml_planner warn on narrowing.
  add_compile_options(-Wno-deprecated-declarations -Wno-narrowing)

  ament_auto_add_executable(lockstep_runner_smoke src/smoke.cpp)
  # Set explicitly too, so this TU agrees with the headers it includes (ODR safety), as
  # openscenario_python does.
  target_compile_definitions(lockstep_runner_smoke PRIVATE SSV2_HEADLESS_EGO)
  ament_target_dependencies(lockstep_runner_smoke ${autoware_deps})
  target_link_libraries(lockstep_runner_smoke ${autoware_map_based_prediction_LIBRARIES})

  # MLPlannerCore holds an optimizer member only when autoware_ml_planner was built with acados,
  # and ament does not export that definition: define it to keep the class layout the library
  # was compiled with, and link the acados libraries, which libacados.so does not record.
  target_compile_definitions(lockstep_runner_smoke PRIVATE AUTOWARE_ML_PLANNER_USE_ACADOS)
  find_library(ML_PLANNER_ACADOS_LIBRARY autoware_ml_planner_acados
    HINTS "${autoware_ml_planner_DIR}/../../../lib")
  if(NOT ML_PLANNER_ACADOS_LIBRARY)
    message(FATAL_ERROR "libautoware_ml_planner_acados.so not found: build autoware_ml_planner with acados")
  endif()
  target_link_libraries(lockstep_runner_smoke ${ML_PLANNER_ACADOS_LIBRARY})
  foreach(library acados hpipm blasfeo qpOASES_e)
    find_library(ACADOS_${library}_LIBRARY ${library} HINTS "$ENV{ACADOS_SOURCE_DIR}/lib" /opt/acados/lib)
    if(NOT ACADOS_${library}_LIBRARY)
      message(FATAL_ERROR "acados library ${library} not found")
    endif()
    target_link_libraries(lockstep_runner_smoke ${ACADOS_${library}_LIBRARY})
  endforeach()
endif()

ament_auto_package()
