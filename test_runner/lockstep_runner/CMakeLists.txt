cmake_minimum_required(VERSION 3.16)
project(lockstep_runner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake_auto REQUIRED)

# --- Which Autoware API the underlay carries ---------------------------------------------------------
# The runner copies pieces of Autoware (map_based_prediction, control_validator) and drives its
# controllers, and workspaces differ in those: the underlay of a later branch takes
# autoware::agnocast_wrapper::Node where an earlier one takes rclcpp::Node, and lacks the priority
# predictor and the hazard warnings the earlier one has. Each difference is read from the installed
# headers (never from a workspace's name) and becomes a compile definition, so that one commit builds
# against both; the code written for the earlier underlay is the one under the #if.
#   LR_MBP_WRAPPER_NODE  map_based_prediction's predictors and callbacks take agnocast_wrapper::Node
#   LR_MBP_PRIORITY      map_based_prediction has the priority predictor (traffic-signal stop hypotheses)
#   LR_MBP_PATH_CUT      ... and the path cut with per-class max deceleration (path_cut/)
#   LR_MBP_OBJECT_DECEL  ... or, instead, behavior_model.object_deceleration (utils::ObjectDecelerationParams)
#   LR_MBP_REMAP_LABELS  its objects callback remaps unsupported labels to UNKNOWN (a parameter)
#   LR_MBP_VRU_MARKERS   PredictorVru::predict / retrieveUndetectedObjects take debug markers and a stamp
#   LR_MBP_LC_SUPPRESSION map_based_prediction declares lane_change_path_suppression.*
#   LR_MBP_VRU_MAX_DECEL PredictorVru::Params takes the path cut's max deceleration (an underlay may have the
#                        path cut for vehicles only)
#   LR_CTRL_TRAJECTORY_RECEIVED_AT the controllers' InputData carries when the trajectory was received (an earlier
#                        one has no such field)
#   LR_CTRL_WRAPPER_NODE the MPC and PID controllers take agnocast_wrapper::Node and its diagnostic Updater
#   LR_CTRL_INTERFACE the controllers derive from LateralControllerInterface / LongitudinalControllerInterface
#   LR_CV_WRAPPER_NODE   control_validator's LatencyValidator takes agnocast_wrapper::Node
#   LR_PLANNING_WRAPPER_NODE the trajectory adapter/concatenator/ranker/validator wrappers take agnocast_wrapper::Node
#   LR_CV_HAZARD         control_validator has hazard_warning (the boundary validator takes its sources)
#   LR_CV_NODE_PARAMS    control_validator's validators read their parameters from the node (an earlier one,
#                        before its generate_parameter_library Params)
#   LR_CV_BOUNDARY       control_validator still checks uncrossable bound departure (its status has will_cross_uncrossable_bound;
#                        a later one moved it to autoware_predicted_trajectory_validator)
#   LR_ML_PLANNER_ACCEL  MLPlannerCore::create_planner_output takes the measured acceleration
#   LR_ML_PLANNER_JERK   the planner's optimizer has the jerk model (weight_jerk, min/max_jerk_mps3)
#   LR_ML_PLANNER_LINE_STRING_STEP  MLPlannerParams has line_string_max_step_m (the node declares it)
#   LR_ML_PLANNER_TURN_INDICATOR_HOLD  MLPlannerParams has turn_indicator_hold_duration_sec (ditto)
#   LR_SELECTOR_SEPARATE_RANKER  the trajectory_selector node only concatenates and validates (its validator
#                        wrapper returns the candidates and publishes its own diagnostics); the ranker
#                        (simple_trajectory_ranker) and the adapter are nodes of their own, and the planner,
#                        not the adapter, publishes /planning/turn_indicators_cmd (autoware_trajectory_ranker
#                        installs no trajectory_ranker_wrapper.hpp)
#   LR_ADAPTER_BEST_GENERATOR  the adapter's result names the selected generator and its score
#   LR_SAFETY_PLANNER    the underlay has autoware_safety_planner and src/vendor/autoware_safety_planner matches
#                        it (see the block below): the runner can run it as the backup generator
function(lr_find_header out pkg rel)
  set(dirs ${${pkg}_INCLUDE_DIRS})
  if(${pkg}_DIR)
    get_filename_component(prefix "${${pkg}_DIR}/../../.." ABSOLUTE)
    file(GLOB more LIST_DIRECTORIES true "${prefix}/include/*")
    list(APPEND dirs "${prefix}/include" ${more})
  endif()
  set(found "")
  foreach(dir IN LISTS dirs)
    if(EXISTS "${dir}/${rel}")
      set(found "${dir}/${rel}")
      break()
    endif()
  endforeach()
  set(${out} "${found}" PARENT_SCOPE)
endfunction()

function(lr_header_mentions out pkg rel needle)
  lr_find_header(path ${pkg} ${rel})
  set(result 0)
  if(path)
    file(READ "${path}" content)
    string(FIND "${content}" "${needle}" pos)
    if(NOT pos EQUAL -1)
      set(result 1)
    endif()
  endif()
  set(${out} ${result} PARENT_SCOPE)
endfunction()

function(lr_header_exists out pkg rel)
  lr_find_header(path ${pkg} ${rel})
  if(path)
    set(${out} 1 PARENT_SCOPE)
  else()
    set(${out} 0 PARENT_SCOPE)
  endif()
endfunction()

set(LR_MBP_WRAPPER_NODE 0)
set(LR_MBP_PRIORITY 0)
set(LR_MBP_PATH_CUT 0)
set(LR_MBP_OBJECT_DECEL 0)
set(LR_MBP_REMAP_LABELS 0)
set(LR_MBP_VRU_MARKERS 0)
set(LR_MBP_LC_SUPPRESSION 0)
set(LR_MBP_VRU_MAX_DECEL 0)
set(LR_CV_NODE_PARAMS 0)
set(LR_CTRL_TRAJECTORY_RECEIVED_AT 0)
set(LR_CTRL_WRAPPER_NODE 0)
set(LR_CTRL_INTERFACE 0)
set(LR_CV_WRAPPER_NODE 0)
set(LR_CV_HAZARD 0)
set(LR_CV_BOUNDARY 0)
set(LR_PLANNING_WRAPPER_NODE 0)
set(LR_ML_PLANNER_ACCEL 0)
set(LR_ML_PLANNER_JERK 0)
set(LR_ML_PLANNER_LINE_STRING_STEP 0)
set(LR_ML_PLANNER_TURN_INDICATOR_HOLD 0)
set(LR_SELECTOR_SEPARATE_RANKER 0)
set(LR_ADAPTER_BEST_GENERATOR 0)
set(LR_SAFETY_PLANNER 0)
find_package(autoware_map_based_prediction QUIET)
if(autoware_map_based_prediction_FOUND)
  lr_header_mentions(LR_MBP_WRAPPER_NODE autoware_map_based_prediction
    autoware/map_based_prediction/predictor_vehicle/predictor_vehicle.hpp "agnocast_wrapper::Node")
  lr_header_exists(LR_MBP_PRIORITY autoware_map_based_prediction
    autoware/map_based_prediction/priority_predictor/traffic_signal_stop_predictor.hpp)
  lr_header_exists(LR_MBP_PATH_CUT autoware_map_based_prediction
    autoware/map_based_prediction/path_cut/path_cut_utils.hpp)
  lr_header_mentions(LR_MBP_OBJECT_DECEL autoware_map_based_prediction
    autoware/map_based_prediction/utils.hpp "ObjectDecelerationParams")
  lr_header_mentions(LR_MBP_REMAP_LABELS autoware_map_based_prediction
    autoware/map_based_prediction/params.hpp "remap_unsupported_labels_to_unknown")
  lr_header_mentions(LR_MBP_VRU_MARKERS autoware_map_based_prediction
    autoware/map_based_prediction/predictor_vru/predictor_vru.hpp "debug_markers")
  lr_header_mentions(LR_MBP_VRU_MAX_DECEL autoware_map_based_prediction
    autoware/map_based_prediction/predictor_vru/predictor_vru.hpp "max_deceleration")
  lr_header_exists(LR_MBP_LC_SUPPRESSION autoware_map_based_prediction
    autoware/map_based_prediction/predictor_vehicle/lane_change_path_suppression.hpp)
endif()
find_package(autoware_mpc_lateral_controller QUIET)
if(autoware_mpc_lateral_controller_FOUND)
  lr_header_mentions(LR_CTRL_WRAPPER_NODE autoware_mpc_lateral_controller
    autoware/mpc_lateral_controller/mpc_lateral_controller.hpp "agnocast_wrapper::Node")
  # A later Autoware moved the node side of the MPC controller (the constructor that takes the node) to
  # MpcLateralControllerNode in its own header.
  if(NOT LR_CTRL_WRAPPER_NODE)
    lr_header_mentions(LR_CTRL_WRAPPER_NODE autoware_mpc_lateral_controller
      autoware/mpc_lateral_controller/mpc_lateral_controller_node.hpp "agnocast_wrapper::Node")
  endif()
endif()
find_package(autoware_trajectory_follower_base QUIET)
if(autoware_trajectory_follower_base_FOUND)
  lr_header_mentions(LR_CTRL_TRAJECTORY_RECEIVED_AT autoware_trajectory_follower_base
    autoware/trajectory_follower_base/input_data.hpp "trajectory_received_at")
  # LateralControllerInterface / LongitudinalControllerInterface replace the *Base classes: run() takes the
  # time and returns tl::expected, and there is no isReady() or sync() (control_compat.hpp).
  lr_header_exists(LR_CTRL_INTERFACE autoware_trajectory_follower_base
    autoware/trajectory_follower_base/lateral_controller_interface.hpp)
endif()
find_package(autoware_control_validator QUIET)
if(autoware_control_validator_FOUND)
  lr_header_mentions(LR_CV_WRAPPER_NODE autoware_control_validator
    autoware/control_validator/control_validator.hpp "autoware::agnocast_wrapper::Node & node")
  lr_header_mentions(LR_CV_NODE_PARAMS autoware_control_validator
    autoware/control_validator/control_validator.hpp "get_or_declare_parameter")
  lr_header_exists(LR_CV_HAZARD autoware_control_validator
    autoware/control_validator/hazard_warning/hazard_warning_sources.hpp)
  lr_header_mentions(LR_CV_BOUNDARY autoware_control_validator
    autoware_control_validator/msg/detail/control_validator_status__struct.hpp "will_cross_uncrossable_bound")
endif()
find_package(autoware_trajectory_adapter QUIET)
if(autoware_trajectory_adapter_FOUND)
  lr_header_mentions(LR_PLANNING_WRAPPER_NODE autoware_trajectory_adapter
    autoware/trajectory_adapter/trajectory_adapter_wrapper.hpp "agnocast_wrapper::Node")
endif()
find_package(autoware_ml_planner QUIET)
if(autoware_ml_planner_FOUND)
  lr_header_mentions(LR_ML_PLANNER_ACCEL autoware_ml_planner
    autoware/ml_planner/ml_planner_core.hpp "current_acceleration_mps2")
  lr_header_mentions(LR_ML_PLANNER_JERK autoware_ml_planner
    autoware/ml_planner/optimization/optimizer_params.hpp "weight_jerk")
  lr_header_mentions(LR_ML_PLANNER_LINE_STRING_STEP autoware_ml_planner
    autoware/ml_planner/ml_planner_core.hpp "line_string_max_step_m")
  lr_header_mentions(LR_ML_PLANNER_TURN_INDICATOR_HOLD autoware_ml_planner
    autoware/ml_planner/ml_planner_core.hpp "turn_indicator_hold_duration_sec")
endif()
find_package(autoware_trajectory_ranker QUIET)
if(autoware_trajectory_ranker_FOUND)
  lr_header_exists(lr_ranker_wrapper autoware_trajectory_ranker
    autoware/trajectory_ranker/trajectory_ranker_wrapper.hpp)
  if(NOT lr_ranker_wrapper)
    set(LR_SELECTOR_SEPARATE_RANKER 1)
  endif()
endif()
if(autoware_trajectory_adapter_FOUND)
  lr_header_mentions(LR_ADAPTER_BEST_GENERATOR autoware_trajectory_adapter
    autoware/trajectory_adapter/trajectory_adapter.hpp "best_generator_name")
endif()
# The safety planner (--safety-planner on): its headers are not installed, so the runner compiles against
# the copies in src/vendor/autoware_safety_planner and links the installed libraries. A copy that is not the
# header the library was built from gives a SafetyPlanner of another layout, so the stage is built only
# when the copies are known to match: against the underlay's own sources where the workspace keeps them
# (a CI image keeps src/), else by the generated parameter header (the Params the library was built
# with) against the one recorded with the copies. Its selector side is that of the J6 CI node
# (on_trajectories), not of the separate-ranker universe.
set(LR_SAFETY_PLANNER_COPIES
  safety_planner.hpp context.hpp type_alias.hpp constraint.hpp
  constraint_generator/constraint_generator_interface.hpp
  trajectory_planner/trajectory_planner_interface.hpp utils/route_tracking.hpp)
set(LR_SAFETY_PLANNER_VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/src/vendor/autoware_safety_planner)
set(lr_safety_planner_why "the underlay has no autoware_safety_planner")
find_package(autoware_safety_planner QUIET)
if(autoware_safety_planner_FOUND AND autoware_safety_planner_DIR AND LR_SELECTOR_SEPARATE_RANKER)
  set(lr_safety_planner_why "the separate-ranker selector")
elseif(autoware_safety_planner_FOUND AND autoware_safety_planner_DIR)
  get_filename_component(sp_ws "${autoware_safety_planner_DIR}/../../../../.." ABSOLUTE)
  file(GLOB sp_sources LIST_DIRECTORIES true
    "${sp_ws}/src/*/autoware_safety_planner/src"
    "${sp_ws}/src/*/*/autoware_safety_planner/src"
    "${sp_ws}/src/*/*/*/autoware_safety_planner/src"
    "${sp_ws}/src/*/*/*/*/autoware_safety_planner/src")
  if(sp_sources)
    list(GET sp_sources 0 sp_source)
    set(LR_SAFETY_PLANNER 1)
    foreach(copy IN LISTS LR_SAFETY_PLANNER_COPIES)
      file(SHA256 "${LR_SAFETY_PLANNER_VENDOR}/${copy}" copy_hash)
      if(EXISTS "${sp_source}/${copy}")
        file(SHA256 "${sp_source}/${copy}" source_hash)
      else()
        set(source_hash "")
      endif()
      if(NOT copy_hash STREQUAL source_hash)
        set(LR_SAFETY_PLANNER 0)
        set(lr_safety_planner_why "the copy ${copy} differs from ${sp_source}/${copy}")
      endif()
    endforeach()
    if(LR_SAFETY_PLANNER)
      set(lr_safety_planner_why "the copies match ${sp_source}")
    endif()
  else()
    lr_find_header(sp_params autoware_safety_planner autoware_safety_planner/safety_planner_parameters.hpp)
    file(READ "${LR_SAFETY_PLANNER_VENDOR}/PARAMETERS_SHA256" sp_params_expected)
    string(STRIP "${sp_params_expected}" sp_params_expected)
    set(sp_params_hash "")
    if(sp_params)
      file(SHA256 "${sp_params}" sp_params_hash)
    endif()
    if(sp_params_hash STREQUAL sp_params_expected)
      set(LR_SAFETY_PLANNER 1)
      set(lr_safety_planner_why "no sources in ${sp_ws}/src; the parameter header matches the copies' record")
    else()
      set(lr_safety_planner_why "no sources in ${sp_ws}/src, and the parameter header ${sp_params} is not the copies'")
    endif()
  endif()
endif()
message(STATUS "lockstep_runner: safety planner=${LR_SAFETY_PLANNER} (${lr_safety_planner_why})")
# The copied headers of src/vendor must be those of the sources the installed library was built from (see
# src/vendor/README.md): a Graph the library constructs that is larger than the header says writes past the
# object the runner allocated. The library says which one it is: a later diagnostic_graph_aggregator has
# Graph::set_override (and the member node_dict_ that goes with it); src/vendor/graph_with_override holds its
# headers, src/vendor/autoware_diagnostic_graph_aggregator the earlier ones.
set(LR_GRAPH_VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/src/vendor/autoware_diagnostic_graph_aggregator)
set(LR_GRAPH_WITH_OVERRIDE 0)
find_package(autoware_diagnostic_graph_aggregator QUIET)
if(autoware_diagnostic_graph_aggregator_FOUND AND autoware_diagnostic_graph_aggregator_DIR)
  get_filename_component(dga_prefix "${autoware_diagnostic_graph_aggregator_DIR}/../../.." ABSOLUTE)
  file(GLOB dga_libs "${dga_prefix}/lib/libautoware_diagnostic_graph_aggregator*.so")
  foreach(dga_lib IN LISTS dga_libs)
    execute_process(COMMAND nm -D --defined-only -C "${dga_lib}" OUTPUT_VARIABLE dga_symbols ERROR_QUIET)
    if(dga_symbols MATCHES "Graph::set_override")
      set(LR_GRAPH_WITH_OVERRIDE 1)
    endif()
  endforeach()
endif()
if(LR_GRAPH_WITH_OVERRIDE)
  set(LR_GRAPH_VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/src/vendor/graph_with_override/autoware_diagnostic_graph_aggregator)
endif()
message(STATUS "lockstep_runner: diagnostic_graph_aggregator headers from ${LR_GRAPH_VENDOR}")
foreach(feature LR_MBP_WRAPPER_NODE LR_MBP_PRIORITY LR_MBP_PATH_CUT LR_MBP_OBJECT_DECEL LR_MBP_REMAP_LABELS
                LR_MBP_VRU_MARKERS LR_MBP_LC_SUPPRESSION LR_MBP_VRU_MAX_DECEL LR_CV_NODE_PARAMS LR_CTRL_TRAJECTORY_RECEIVED_AT LR_CTRL_WRAPPER_NODE LR_CTRL_INTERFACE LR_CV_WRAPPER_NODE LR_CV_HAZARD LR_CV_BOUNDARY LR_ML_PLANNER_ACCEL LR_PLANNING_WRAPPER_NODE
                LR_ML_PLANNER_JERK LR_ML_PLANNER_LINE_STRING_STEP LR_ML_PLANNER_TURN_INDICATOR_HOLD LR_SELECTOR_SEPARATE_RANKER
                LR_ADAPTER_BEST_GENERATOR LR_SAFETY_PLANNER)
  if(${feature})
    add_compile_definitions(${feature}=1)
  endif()
endforeach()
# What the wrapper's headers need in the consumer, as autoware_agnocast_wrapper_setup() does for a target:
# a workspace built with ENABLE_AGNOCAST=1 has its libraries compiled with USE_AGNOCAST_ENABLED (message_ptr
# in place of std::shared_ptr in the callbacks, a different Node), and the consumer must agree.
if(LR_MBP_WRAPPER_NODE OR LR_CTRL_WRAPPER_NODE OR LR_CV_WRAPPER_NODE OR LR_PLANNING_WRAPPER_NODE)
  find_package(autoware_agnocast_wrapper REQUIRED)
  include_directories(SYSTEM ${autoware_agnocast_wrapper_INCLUDE_DIRS})
  set(LR_WRAPPER_LIBS ${autoware_agnocast_wrapper_LIBRARIES})
  if(DEFINED ENV{ENABLE_AGNOCAST} AND "$ENV{ENABLE_AGNOCAST}" STREQUAL "1")
    find_package(agnocastlib REQUIRED)
    include_directories(SYSTEM ${agnocastlib_INCLUDE_DIRS})
    list(APPEND LR_WRAPPER_LIBS ${agnocastlib_LIBRARIES})
    add_compile_definitions(USE_AGNOCAST_ENABLED)
  endif()
  # The packages' _LIBRARIES lists carry their whole dependency closure, each library many times over
  # (agnocastlib's runs to some 1900 entries): linked into every executable they made the link of the
  # replay tools, which need none of it, take longer than the compile. Only what makes nodes through
  # ros_compat.hpp links them (lockstep_runner_prediction, lockstep_runner_control, lockstep_runner_target),
  # and without the repeats.
  list(REMOVE_DUPLICATES LR_WRAPPER_LIBS)
endif()
message(STATUS "lockstep_runner: MBP wrapper node=${LR_MBP_WRAPPER_NODE} priority=${LR_MBP_PRIORITY} "
  "path cut=${LR_MBP_PATH_CUT} object decel=${LR_MBP_OBJECT_DECEL} remap=${LR_MBP_REMAP_LABELS} "
  "vru markers=${LR_MBP_VRU_MARKERS} lc suppression=${LR_MBP_LC_SUPPRESSION} vru max decel=${LR_MBP_VRU_MAX_DECEL}; control wrapper node=${LR_CTRL_WRAPPER_NODE} control interface=${LR_CTRL_INTERFACE} trajectory received at=${LR_CTRL_TRAJECTORY_RECEIVED_AT}; "
  "control_validator wrapper node=${LR_CV_WRAPPER_NODE} node params=${LR_CV_NODE_PARAMS} hazard=${LR_CV_HAZARD} boundary=${LR_CV_BOUNDARY}; planner acceleration=${LR_ML_PLANNER_ACCEL} jerk=${LR_ML_PLANNER_JERK} line string step=${LR_ML_PLANNER_LINE_STRING_STEP} "
  "turn indicator hold=${LR_ML_PLANNER_TURN_INDICATOR_HOLD} planning wrapper node=${LR_PLANNING_WRAPPER_NODE} "
  "separate ranker=${LR_SELECTOR_SEPARATE_RANKER} adapter best generator=${LR_ADAPTER_BEST_GENERATOR} "
  "ENABLE_AGNOCAST=$ENV{ENABLE_AGNOCAST}")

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
  add_library(lockstep_runner_replay STATIC
    src/recorded_objects.cpp src/recorded_ego.cpp src/recorded_traffic_signals.cpp src/reproducer.cpp)
  # The lookups shared with the psim side are header-only (traffic_simulator/replay/playback.hpp and
  # traffic_light_stamp.hpp: the standard library and messages only), so they are taken from the
  # source tree. That keeps this library buildable without traffic_simulator (the replay-only build).
  target_include_directories(lockstep_runner_replay PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../../simulation/traffic_simulator/include>)
  ament_target_dependencies(lockstep_runner_replay PUBLIC
    autoware_perception_msgs autoware_vehicle_msgs geometry_msgs nav_msgs rclcpp rosbag2_cpp
    rosbag2_storage tf2)
  add_executable(lockstep_runner_replay_dump src/recorded_objects_dump.cpp)
  target_link_libraries(lockstep_runner_replay_dump PRIVATE lockstep_runner_replay)
  add_executable(lockstep_runner_recorded_ego_dump src/recorded_ego_dump.cpp)
  target_link_libraries(lockstep_runner_recorded_ego_dump PRIVATE lockstep_runner_replay)
  add_executable(lockstep_runner_recorded_traffic_signals_dump src/recorded_traffic_signals_dump.cpp)
  target_link_libraries(lockstep_runner_recorded_traffic_signals_dump PRIVATE lockstep_runner_replay)
  add_executable(lockstep_runner_reproducer_dump src/reproducer_dump.cpp)
  target_link_libraries(lockstep_runner_reproducer_dump PRIVATE lockstep_runner_replay)
  install(TARGETS lockstep_runner_replay_dump lockstep_runner_recorded_ego_dump
    lockstep_runner_recorded_traffic_signals_dump lockstep_runner_reproducer_dump DESTINATION lib/${PROJECT_NAME})
endif()

# --- map_based_prediction as a function (lockstep_runner::Prediction) -----------------------------
# Built from the classes autoware_map_based_prediction installs; no headless simulator needed, so it
# is built in the replay-only configuration too. The check feeds a window's recorded objects to it or
# to the real node (component factory) and writes the outputs for cmp.
if(TARGET lockstep_runner_replay)
  find_package(autoware_lanelet2_utils REQUIRED)
  find_package(autoware_map_based_prediction REQUIRED)
  find_package(autoware_map_msgs REQUIRED)
  find_package(autoware_object_recognition_utils REQUIRED)
  find_package(autoware_utils REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(class_loader REQUIRED)
  find_package(rclcpp_components REQUIRED)
  # The runner's copy of the priority predictor only where the underlay's map_based_prediction has one.
  set(lockstep_prediction_sources src/prediction.cpp)
  if(LR_MBP_PRIORITY)
    list(APPEND lockstep_prediction_sources src/signal_stop_predictor.cpp)
  endif()
  add_library(lockstep_runner_prediction STATIC ${lockstep_prediction_sources})
  if(LR_WRAPPER_LIBS)
    target_link_libraries(lockstep_runner_prediction PUBLIC ${LR_WRAPPER_LIBS})
  endif()
  target_include_directories(lockstep_runner_prediction PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  ament_target_dependencies(lockstep_runner_prediction PUBLIC
    autoware_lanelet2_utils autoware_map_based_prediction autoware_map_msgs autoware_object_recognition_utils autoware_utils
    autoware_perception_msgs rclcpp visualization_msgs)
  add_executable(lockstep_runner_prediction_check src/prediction_check.cpp)
  target_link_libraries(lockstep_runner_prediction_check PRIVATE lockstep_runner_prediction lockstep_runner_replay)
  ament_target_dependencies(lockstep_runner_prediction_check PUBLIC
    ament_index_cpp class_loader rclcpp_components)
  install(TARGETS lockstep_runner_prediction_check DESTINATION lib/${PROJECT_NAME})
endif()

# --- The vector map as psim's map_loader makes it (lockstep_runner/map.hpp) ----------------------
# No headless simulator needed either. lockstep_runner_map_bin is the fresh process
# make_map_bin_in_child spawns; lockstep_runner_map_check compares with psim's /map/vector_map (and,
# in headless builds, with SSv2's map).
if(TARGET lockstep_runner_replay)
  find_package(ament_index_cpp REQUIRED)
  find_package(autoware_geography_utils REQUIRED)
  find_package(autoware_lanelet2_extension REQUIRED)
  find_package(autoware_lanelet2_utils REQUIRED)
  find_package(autoware_map_msgs REQUIRED)
  find_package(autoware_map_projection_loader REQUIRED)
  find_package(yaml-cpp REQUIRED)
  add_library(lockstep_runner_map STATIC src/map.cpp)
  target_include_directories(lockstep_runner_map PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  ament_target_dependencies(lockstep_runner_map PUBLIC
    ament_index_cpp autoware_geography_utils autoware_lanelet2_extension autoware_lanelet2_utils
    autoware_map_msgs autoware_map_projection_loader rclcpp)
  target_link_libraries(lockstep_runner_map PUBLIC yaml-cpp)
  add_executable(lockstep_runner_map_bin src/map_bin_main.cpp)
  target_link_libraries(lockstep_runner_map_bin PRIVATE lockstep_runner_map)
  add_executable(lockstep_runner_map_check src/map_check.cpp)
  target_link_libraries(lockstep_runner_map_check PRIVATE lockstep_runner_map lockstep_runner_replay)
  if(SSV2_HEADLESS_EGO)
    find_package(traffic_simulator REQUIRED)
    target_compile_definitions(lockstep_runner_map_check PRIVATE LOCKSTEP_RUNNER_MAP_CHECK_SSV2 SSV2_HEADLESS_EGO)
    ament_target_dependencies(lockstep_runner_map_check PUBLIC traffic_simulator)
  endif()
  install(TARGETS lockstep_runner_map_bin lockstep_runner_map_check DESTINATION lib/${PROJECT_NAME})
endif()

if(SSV2_HEADLESS_EGO)
  # Define tinyxml2::tinyxml2 before lanelet2 puts mrt_cmake_modules' FindTinyXML2 on the module
  # path: that finder sets TinyXML2_FOUND without TINYXML2_LIBRARY, which tinyxml2_vendor rejects.
  find_package(tinyxml2_vendor REQUIRED)
  ament_auto_find_build_dependencies()

  # --- lockstep_policy_runner: the same loop with planning and control in a policy server ---------
  # SSv2, the replayer and messages only: no Autoware planning or control component, TensorRT or acados.
  ament_auto_add_executable(lockstep_policy_runner src/lockstep_policy_runner.cpp src/ego_adapter.cpp)
  target_compile_definitions(lockstep_policy_runner PRIVATE SSV2_HEADLESS_EGO)
  target_include_directories(lockstep_policy_runner PRIVATE src)
  target_link_libraries(lockstep_policy_runner lockstep_runner_replay)
  find_package(autoware_control_msgs REQUIRED)
  find_package(autoware_planning_msgs REQUIRED)
  find_package(rcl_yaml_param_parser REQUIRED)
  ament_target_dependencies(lockstep_policy_runner
    autoware_control_msgs autoware_perception_msgs autoware_planning_msgs autoware_vehicle_msgs rcl_yaml_param_parser)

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
    autoware_trajectory_adapter
    autoware_trajectory_concatenator
    autoware_trajectory_ranker
    autoware_trajectory_validator
    autoware_route_handler
    autoware_lanelet2_utils
    autoware_internal_planning_msgs
    autoware_utils_uuid
    diagnostic_msgs
    autoware_utils_debug
    autoware_vehicle_info_utils
    autoware_adapi_v1_msgs
    autoware_control_msgs
    autoware_planning_msgs
    autoware_vehicle_msgs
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

  # Numerical checks of the headless ego's entry points (setEgoState, the steering angle, the wheel
  # base). Only the Interpreter: no GPU, no Autoware component.
  ament_auto_add_executable(lockstep_ego_check src/ego_check.cpp)
  target_compile_definitions(lockstep_ego_check PRIVATE SSV2_HEADLESS_EGO)
  ament_target_dependencies(lockstep_ego_check rcl_yaml_param_parser)

  # MLPlannerCore holds an optimizer member only when autoware_ml_planner was built with acados,
  # and ament does not export that definition: define it to keep the class layout the library
  # was compiled with, and link the acados libraries, which libacados.so does not record.
  find_library(ML_PLANNER_ACADOS_LIBRARY autoware_ml_planner_acados
    HINTS "${autoware_ml_planner_DIR}/../../../lib")
  if(NOT ML_PLANNER_ACADOS_LIBRARY)
    message(FATAL_ERROR "libautoware_ml_planner_acados.so not found: build autoware_ml_planner with acados")
  endif()
  set(acados_libraries ${ML_PLANNER_ACADOS_LIBRARY})
  foreach(library acados hpipm blasfeo qpOASES_e)
    find_library(ACADOS_${library}_LIBRARY ${library} HINTS "$ENV{ACADOS_SOURCE_DIR}/lib" /opt/acados/lib)
    if(NOT ACADOS_${library}_LIBRARY)
      message(FATAL_ERROR "acados library ${library} not found")
    endif()
    list(APPEND acados_libraries ${ACADOS_${library}_LIBRARY})
  endforeach()

  # The settings every executable of this package that holds Autoware components needs.
  function(lockstep_runner_target target)
    # Set explicitly too, so this TU agrees with the headers it includes (ODR safety), as
    # openscenario_python does.
    target_compile_definitions(${target} PRIVATE SSV2_HEADLESS_EGO AUTOWARE_ML_PLANNER_USE_ACADOS)
    target_include_directories(${target} PRIVATE src ${CMAKE_CURRENT_SOURCE_DIR}/include)
    ament_target_dependencies(${target} ${autoware_deps})
    # autoware_trajectory_validator installs autoware/trajectory_validator/ under include/ but exports only
    # include/autoware_trajectory_validator in some workspaces: planning.cpp includes the former.
    # And when it carries messages (a later version), ament_target_dependencies' target mode drops its
    # libraries (autoware_trajectory_validator_lib holds TrajectoryValidatorWrapper): link them explicitly.
    target_link_libraries(${target} ${autoware_trajectory_validator_LIBRARIES})
    if(LR_WRAPPER_LIBS)
      target_link_libraries(${target} ${LR_WRAPPER_LIBS})
    endif()
    if(autoware_trajectory_validator_DIR)
      get_filename_component(tv_include "${autoware_trajectory_validator_DIR}/../../../include" ABSOLUTE)
      if(EXISTS "${tv_include}/autoware/trajectory_validator/detail/diagnostic.hpp")
        target_include_directories(${target} SYSTEM PRIVATE "${tv_include}")
      endif()
    endif()
    target_link_libraries(${target} ${acados_libraries})
  endfunction()

  ament_auto_add_executable(lockstep_runner_smoke src/smoke.cpp src/param_io.cpp)
  lockstep_runner_target(lockstep_runner_smoke)
  target_link_libraries(lockstep_runner_smoke ${autoware_map_based_prediction_LIBRARIES})

  # The replayer's block (target lockstep_runner_replay) is at the top of this file, so that the
  # runner below sees its target.

  # --- lockstep_runner (the runner itself) ---
  set(lockstep_runner_sources src/lockstep_runner.cpp src/ego_adapter.cpp src/param_io.cpp src/planning.cpp)
  if(NOT TARGET lockstep_runner_replay)
    list(APPEND lockstep_runner_sources src/null_objects.cpp)
  endif()
  if(LR_SAFETY_PLANNER)
    list(APPEND lockstep_runner_sources src/safety_planner_stage.cpp)
    # Only this translation unit sees the copied headers (they bring their own aliases into
    # autoware::safety_planner).
    set_source_files_properties(src/safety_planner_stage.cpp PROPERTIES
      INCLUDE_DIRECTORIES "${LR_SAFETY_PLANNER_VENDOR}")
  endif()
  ament_auto_add_executable(lockstep_runner ${lockstep_runner_sources})
  lockstep_runner_target(lockstep_runner)
  if(LR_SAFETY_PLANNER)
    # What the copied headers include, and the libraries: SafetyPlanner (_lib) and track_current_lanelet
    # (_common, static). The plugins are loaded at run time through pluginlib, as the node loads them.
    set(lockstep_safety_planner_deps
      autoware_safety_planner autoware_internal_debug_msgs autoware_trajectory autoware_utils_geometry
      sensor_msgs tl_expected unique_identifier_msgs visualization_msgs)
    foreach(dep IN LISTS lockstep_safety_planner_deps)
      find_package(${dep} REQUIRED)
      target_include_directories(lockstep_runner SYSTEM PRIVATE ${${dep}_INCLUDE_DIRS})
    endforeach()
    get_filename_component(sp_prefix "${autoware_safety_planner_DIR}/../../.." ABSOLUTE)
    # The package exports no include directory; its one installed header (the generated parameters) is
    # under the prefix's include/.
    target_include_directories(lockstep_runner SYSTEM PRIVATE "${sp_prefix}/include")
    find_library(SAFETY_PLANNER_LIBRARY autoware_safety_planner_lib HINTS "${sp_prefix}/lib" NO_DEFAULT_PATH)
    find_library(SAFETY_PLANNER_COMMON_LIBRARY NAMES libautoware_safety_planner_common.a
      HINTS "${sp_prefix}/lib" NO_DEFAULT_PATH)
    if(NOT SAFETY_PLANNER_LIBRARY OR NOT SAFETY_PLANNER_COMMON_LIBRARY)
      message(FATAL_ERROR "autoware_safety_planner's libraries not found in ${sp_prefix}/lib")
    endif()
    target_link_libraries(lockstep_runner ${SAFETY_PLANNER_LIBRARY} ${SAFETY_PLANNER_COMMON_LIBRARY})
    ament_target_dependencies(lockstep_runner ${lockstep_safety_planner_deps})
  endif()
  if(TARGET lockstep_runner_replay)
    target_compile_definitions(lockstep_runner PRIVATE LOCKSTEP_RUNNER_WITH_REPLAYER)
    target_link_libraries(lockstep_runner lockstep_runner_replay)
  endif()
  install(PROGRAMS scripts/compare_traces.py DESTINATION lib/${PROJECT_NAME})
endif()

# --- Control side: vehicle_cmd_gate filter, control_validator, MRM (include/lockstep_runner/control.hpp)
# A static library the runner can link (target lockstep_runner_control), and its checks. The copied
# headers in src/vendor are compiled against the installed libraries (scripts/check_vendor.sh).
if(SSV2_HEADLESS_EGO)
  set(lockstep_control_deps
    autoware_adapi_v1_msgs
    autoware_control_msgs
    autoware_control_validator
    autoware_diagnostic_graph_aggregator
    autoware_planning_msgs
    autoware_vehicle_cmd_gate
    autoware_vehicle_info_utils
    diagnostic_msgs
    geometry_msgs
    nav_msgs
    rclcpp
    tier4_system_msgs)
  foreach(dep IN LISTS lockstep_control_deps)
    find_package(${dep} REQUIRED)
  endforeach()
  add_library(lockstep_runner_control STATIC src/control.cpp src/control_mrm.cpp)
  set_target_properties(lockstep_runner_control PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(LR_WRAPPER_LIBS)
    target_link_libraries(lockstep_runner_control PUBLIC ${LR_WRAPPER_LIBS})
  endif()
  target_include_directories(lockstep_runner_control
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/vendor/autoware_vehicle_cmd_gate>
    PRIVATE
      ${LR_GRAPH_VENDOR})
  # Packages that carry messages put ament_target_dependencies in its target mode, which drops their
  # _INCLUDE_DIRS / _LIBRARIES (the component libraries): pass them explicitly (as the selector does).
  foreach(dep IN LISTS lockstep_control_deps)
    target_include_directories(lockstep_runner_control SYSTEM PUBLIC ${${dep}_INCLUDE_DIRS})
    target_link_libraries(lockstep_runner_control PUBLIC ${${dep}_LIBRARIES})
  endforeach()

  find_package(autoware_mpc_lateral_controller REQUIRED)
  find_package(autoware_pid_longitudinal_controller REQUIRED)
  find_package(autoware_trajectory_follower_base REQUIRED)
  find_package(diagnostic_updater REQUIRED)
  find_package(tf2 REQUIRED)
  add_executable(lockstep_control_check src/control_check.cpp)
  target_link_libraries(lockstep_control_check lockstep_runner_control)
  ament_target_dependencies(lockstep_control_check
    autoware_mpc_lateral_controller autoware_pid_longitudinal_controller autoware_trajectory_follower_base
    diagnostic_updater tf2)
  install(TARGETS lockstep_control_check DESTINATION lib/${PROJECT_NAME})

  # ControlValidation fed with a psim run's recorded inputs, compared with psim's validator output.
  find_package(autoware_lanelet2_utils REQUIRED)
  find_package(autoware_map_msgs REQUIRED)
  find_package(autoware_vehicle_msgs REQUIRED)
  find_package(rosbag2_cpp REQUIRED)
  find_package(tier4_control_msgs REQUIRED)
  find_package(rosbag2_storage REQUIRED)
  add_executable(lockstep_control_replay src/control_replay.cpp)
  target_link_libraries(lockstep_control_replay lockstep_runner_control)
  ament_target_dependencies(lockstep_control_replay
    autoware_lanelet2_utils autoware_map_msgs autoware_mpc_lateral_controller autoware_pid_longitudinal_controller
    autoware_trajectory_follower_base autoware_vehicle_msgs diagnostic_updater rosbag2_cpp rosbag2_storage
    tier4_control_msgs)
  install(TARGETS lockstep_control_replay DESTINATION lib/${PROJECT_NAME})

  # The runner (defined above) uses the control side, and map_based_prediction when there is a replayer.
  target_link_libraries(lockstep_runner lockstep_runner_control)
  if(TARGET lockstep_runner_prediction)
    target_link_libraries(lockstep_runner lockstep_runner_prediction lockstep_runner_map)
  endif()
endif()

# --- lockstep_planning_replay: the runner's ml_planner on a psim recording, compared with psim's ---
if(SSV2_HEADLESS_EGO)
  find_package(autoware_internal_planning_msgs REQUIRED)
  find_package(autoware_internal_debug_msgs REQUIRED)
  find_package(autoware_lanelet2_utils REQUIRED)
  find_package(rosbag2_cpp REQUIRED)
  find_package(rosbag2_storage REQUIRED)
  add_executable(lockstep_planning_replay src/planning_replay.cpp src/param_io.cpp)
  lockstep_runner_target(lockstep_planning_replay)
  ament_target_dependencies(lockstep_planning_replay
    autoware_internal_planning_msgs autoware_internal_debug_msgs autoware_lanelet2_utils rosbag2_cpp rosbag2_storage)
  install(TARGETS lockstep_planning_replay DESTINATION lib/${PROJECT_NAME})
endif()

# --- lockstep_planning_post_replay: the runner's modifier and selector (planning.hpp) on a psim
# recording, compared with psim's. ament_auto for the interpreter (planning.cpp's headless map).
if(SSV2_HEADLESS_EGO)
  find_package(diagnostic_msgs REQUIRED)
  ament_auto_add_executable(lockstep_planning_post_replay src/planning_post_replay.cpp src/param_io.cpp src/planning.cpp)
  lockstep_runner_target(lockstep_planning_post_replay)
  ament_target_dependencies(lockstep_planning_post_replay diagnostic_msgs rosbag2_cpp rosbag2_storage)
endif()

ament_auto_package()
