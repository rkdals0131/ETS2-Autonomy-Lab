cmake_minimum_required(VERSION 3.16)
project(ets2_autonomy)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ets2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# ONNX Runtime (conda-forge onnxruntime-cpp, CPU build, in the pixi environment): the planner's
# learned policy (planning/policy_model.hpp). Its DLL is in the environment's Library/bin, on PATH
# under pixi, so `ros2 run` finds it.
find_package(onnxruntime CONFIG REQUIRED)
# Model-predictive ACC, C++ from Embedded Coder (apps/control/matlab/acc), edited directly: no MATLAB here.
set(ACC_GENERATED ${CMAKE_CURRENT_SOURCE_DIR}/../../../apps/control/matlab/acc/generated)
add_library(acc_controller STATIC
  ${ACC_GENERATED}/ACC_Controller.cpp ${ACC_GENERATED}/ACC_Controller_data.cpp ${ACC_GENERATED}/rtGetInf.cpp
  ${ACC_GENERATED}/rtGetNaN.cpp ${ACC_GENERATED}/rt_nonfinite.cpp ${ACC_GENERATED}/coder_posix_time.c)
# SYSTEM: the headers are external for this package's targets (no warnings from them, below).
target_include_directories(acc_controller SYSTEM PUBLIC ${ACC_GENERATED})
if(MSVC)
  target_compile_options(acc_controller PRIVATE /bigobj /W0)
endif()
# Model-predictive lane centering, apps/control/matlab/lcc/generate_lcc_code.m. The
# rt_nonfinite/rtGet*/coder_posix_time support files are the ACC library's.
set(LCC_GENERATED ${CMAKE_CURRENT_SOURCE_DIR}/../../../apps/control/matlab/lcc/generated)
add_library(lcc_controller STATIC ${LCC_GENERATED}/LCC_Controller.cpp ${LCC_GENERATED}/LCC_Controller_data.cpp)
target_include_directories(lcc_controller SYSTEM PUBLIC ${LCC_GENERATED})
target_link_libraries(lcc_controller PUBLIC acc_controller)
# Both generated models define these Embedded Coder utilities with external linkage.
target_compile_definitions(lcc_controller PRIVATE div_nde_s32_floor=lcc_div_nde_s32_floor
  rt_hypotd_snf=lcc_rt_hypotd_snf rt_powd_snf=lcc_rt_powd_snf)
if(MSVC)
  target_compile_options(lcc_controller PRIVATE /bigobj /W0)
endif()
# The planning, prediction and debug functions the nodes and tests share, compiled once: an edit to
# one of these .cpp files rebuilds that file and relinks.
add_library(ets2_autonomy_core STATIC
  src/control/drive_debug.cpp src/control/junction_path.cpp
  src/planning/world.cpp src/planning/junction_yield.cpp src/planning/signal_stop.cpp src/planning/stop_sign.cpp
  src/planning/barrier_stop.cpp src/planning/destination_stop.cpp src/planning/obstacle_stop.cpp
  src/planning/junction_intent.cpp
  src/prediction/st_plan.cpp src/prediction/predict.cpp src/prediction/ego_sweep.cpp src/prediction/interaction.cpp)
target_compile_features(ets2_autonomy_core PUBLIC cxx_std_20)
target_include_directories(ets2_autonomy_core PUBLIC src)
target_link_libraries(ets2_autonomy_core PUBLIC nlohmann_json::nlohmann_json acc_controller)
# The behavior tree's nodes and the planner's debug record (BehaviorTree.CPP).
add_library(ets2_behavior STATIC src/planning/behavior.cpp src/planning/planner_debug.cpp)
target_link_libraries(ets2_behavior PUBLIC ets2_autonomy_core behaviortree_cpp::behaviortree_cpp)
add_executable(drive_speed src/gt_drive_node.cpp)
target_compile_features(drive_speed PRIVATE cxx_std_20)
# The yard mode (S43) includes planning/ and control/ headers by their path under src.
target_include_directories(drive_speed PRIVATE src)
if(MSVC)
  target_compile_options(drive_speed PRIVATE /bigobj)  # the session lambda's many ROS template instances
endif()
target_link_libraries(drive_speed nlohmann_json::nlohmann_json acc_controller lcc_controller)
ament_target_dependencies(drive_speed rclcpp ets2_msgs geometry_msgs nav_msgs std_msgs)
add_executable(drive_hold src/drive_hold_node.cpp)
target_compile_features(drive_hold PRIVATE cxx_std_20)
ament_target_dependencies(drive_hold rclcpp ets2_msgs)
# HUD marks from the assistance state, apart from the control loop (hud_marks.hpp).
add_executable(hud src/hud_node.cpp)
target_compile_features(hud PRIVATE cxx_std_20)
ament_target_dependencies(hud rclcpp ets2_msgs geometry_msgs nav_msgs std_msgs visualization_msgs)
# Behavior tree and lane change state machine over the world model (planning/), shadow mode.
add_executable(planner src/planner_node.cpp)
target_compile_features(planner PRIVATE cxx_std_20)
target_include_directories(planner PRIVATE src)
target_link_libraries(planner nlohmann_json::nlohmann_json behaviortree_cpp::behaviortree_cpp onnxruntime::onnxruntime)
ament_target_dependencies(planner rclcpp ets2_msgs geometry_msgs std_msgs ament_index_cpp)
# LiDAR occupancy fused with GT traffic (perception/occupancy.hpp). The range image codec is the
# relay's (bridge/common/lidar_range.hpp).
set(BRIDGE_COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../../../bridge/common)
add_executable(occupancy src/occupancy_node.cpp)
target_compile_features(occupancy PRIVATE cxx_std_20)
target_include_directories(occupancy PRIVATE src ${BRIDGE_COMMON})
target_link_libraries(occupancy nlohmann_json::nlohmann_json)
ament_target_dependencies(occupancy rclcpp ets2_msgs geometry_msgs nav_msgs sensor_msgs std_msgs visualization_msgs tf2 tf2_ros)
# The map provider's files whole on latched topics for recordings (record/map_files.hpp, P1-10).
add_executable(map_files src/map_files_node.cpp)
target_compile_features(map_files PRIVATE cxx_std_20)
target_include_directories(map_files PRIVATE src)
target_link_libraries(map_files nlohmann_json::nlohmann_json)
ament_target_dependencies(map_files rclcpp std_msgs)
install(TARGETS drive_speed drive_hold hud planner occupancy map_files DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Each test gets its own DDS domain on localhost (docs/03): pixi sets ROS_DOMAIN_ID=42 for the
  # relay and the stack, where a test publishing /ets2/drive/command or /ets2/overlay/path would
  # reach a running relay. run_test.py sets ENV for the test process and lists it in the log.
  # The closed-loop scenarios take about 170 s (CorneringWithGameDelay alone ~110 s); the
  # default 60 s would kill them. The five slow ones (Float32MapLane, SoftEngagement,
  # ModelPredictive, CorneringWithGameDelay, CorneringRackMismatch) run only with the
  # environment variable ETS2_SLOW_TESTS=1 and are skipped otherwise (S43).
  ament_add_gtest(lateral_sim_test test/lateral_sim_test.cpp TIMEOUT 600 ENV ROS_DOMAIN_ID=65)
  target_compile_features(lateral_sim_test PRIVATE cxx_std_20)
  target_include_directories(lateral_sim_test PRIVATE src)
  target_link_libraries(lateral_sim_test nlohmann_json::nlohmann_json lcc_controller)
  # Real map lane from map_lane_provider; the test skips that scenario when absent.
  target_compile_definitions(lateral_sim_test PRIVATE ETS2_LANE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../../../bridge/recordings/gt-path/current-lane.json")
  ament_add_gtest(longitudinal_test test/longitudinal_test.cpp test/stop_point_test.cpp ENV ROS_DOMAIN_ID=66)
  target_compile_features(longitudinal_test PRIVATE cxx_std_20)
  target_include_directories(longitudinal_test PRIVATE src)
  target_link_libraries(longitudinal_test acc_controller)
  ament_add_gtest(planning_test test/planning_test.cpp test/signal_stop_test.cpp test/barrier_destination_test.cpp test/junction_yield_test.cpp
    test/stop_sign_test.cpp test/planner_debug_test.cpp test/junction_intent_test.cpp test/junction_c9_test.cpp test/gate_barrier_test.cpp
    test/obstacle_stop_test.cpp ENV ROS_DOMAIN_ID=67)
  target_compile_features(planning_test PRIVATE cxx_std_20)
  target_include_directories(planning_test PRIVATE src)
  target_link_libraries(planning_test behaviortree_cpp::behaviortree_cpp)
  target_compile_definitions(planning_test PRIVATE ETS2_BEHAVIOR_TREE="${CMAKE_CURRENT_SOURCE_DIR}/config/behavior.xml"
    ETS2_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  # The learned policy: contract C2's observation and mask, the ONNX model runner on the small
  # model files in test/data (make_test_policy.py), the tree in command and shadow.
  ament_add_gtest(policy_test test/policy_test.cpp ENV ROS_DOMAIN_ID=72)
  target_compile_features(policy_test PRIVATE cxx_std_20)
  target_include_directories(policy_test PRIVATE src)
  target_link_libraries(policy_test nlohmann_json::nlohmann_json behaviortree_cpp::behaviortree_cpp onnxruntime::onnxruntime)
  target_compile_definitions(policy_test PRIVATE ETS2_BEHAVIOR_TREE="${CMAKE_CURRENT_SOURCE_DIR}/config/behavior.xml"
    ETS2_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  ament_add_gtest(occupancy_test test/occupancy_test.cpp ENV ROS_DOMAIN_ID=68)
  target_compile_features(occupancy_test PRIVATE cxx_std_20)
  target_include_directories(occupancy_test PRIVATE src)
  # The LiDAR inputs on messages recorded from the relay (test/data/lidar-*, make_lidar_fixtures.py).
  ament_add_gtest(lidar_input_test test/lidar_input_test.cpp ENV ROS_DOMAIN_ID=73)
  target_compile_features(lidar_input_test PRIVATE cxx_std_20)
  target_include_directories(lidar_input_test PRIVATE src ${BRIDGE_COMMON})
  target_compile_definitions(lidar_input_test PRIVATE ETS2_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_link_libraries(lidar_input_test nlohmann_json::nlohmann_json)
  ament_target_dependencies(lidar_input_test rclcpp sensor_msgs)
  ament_add_gtest(disengage_log_test test/disengage_log_test.cpp ENV ROS_DOMAIN_ID=69)
  target_compile_features(disengage_log_test PRIVATE cxx_std_20)
  target_include_directories(disengage_log_test PRIVATE src)
  target_link_libraries(disengage_log_test nlohmann_json::nlohmann_json)
  # drive_speed's rules outside the controllers: the stale-state hold and the parameter checks.
  ament_add_gtest(drive_rules_test test/drive_rules_test.cpp ENV ROS_DOMAIN_ID=70)
  target_compile_features(drive_rules_test PRIVATE cxx_std_20)
  target_include_directories(drive_rules_test PRIVATE src)
  target_link_libraries(drive_rules_test nlohmann_json::nlohmann_json)
  ament_target_dependencies(drive_rules_test rclcpp ets2_msgs)
  # drive_speed's frame logic without ROS (the pieces moved out of gt_drive_node.cpp's session).
  ament_add_gtest(drive_logic_test test/lane_gap_test.cpp test/lead_selection_test.cpp test/lane_change_request_test.cpp
    test/engagement_test.cpp test/lane_source_test.cpp test/speed_pid_test.cpp test/activate_press_test.cpp test/speed_limit_preview_test.cpp
    test/junction_turn_test.cpp test/drive_debug_test.cpp test/map_files_test.cpp test/autopilot_test.cpp test/yard_drive_test.cpp test/hud_input_test.cpp
    test/prediction_test.cpp test/intent_predictor_test.cpp test/make_room_test.cpp test/lane_keep_test.cpp test/curve_lead_test.cpp
    test/lane_change_files_test.cpp
    ENV ROS_DOMAIN_ID=71)
  target_compile_features(drive_logic_test PRIVATE cxx_std_20)
  target_include_directories(drive_logic_test PRIVATE src)
  # drive_debug.hpp names the ACC's modes (acc_mpc.hpp, the generated controller's header).
  target_link_libraries(drive_logic_test nlohmann_json::nlohmann_json acc_controller)
  # The yard mode's real library check reads the provider's export (C8); skipped when it is absent.
  target_compile_definitions(drive_logic_test PRIVATE ETS2_YARD_LIBRARY="${CMAKE_CURRENT_SOURCE_DIR}/../../../bridge/recordings/yards"
    ETS2_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  ament_add_gtest(zone_planner_test test/zone_planner_test.cpp TIMEOUT 300 ENV ROS_DOMAIN_ID=74)
  target_compile_features(zone_planner_test PRIVATE cxx_std_20)
  target_include_directories(zone_planner_test PRIVATE src)
  target_link_libraries(zone_planner_test nlohmann_json::nlohmann_json)
  target_compile_definitions(zone_planner_test PRIVATE ETS2_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()
foreach(target drive_speed hud occupancy map_files lateral_sim_test longitudinal_test occupancy_test lidar_input_test
               disengage_log_test drive_rules_test drive_logic_test zone_planner_test)
  if(TARGET ${target})
    target_link_libraries(${target} ets2_autonomy_core)
  endif()
endforeach()
foreach(target planner planning_test policy_test)
  if(TARGET ${target})
    target_link_libraries(${target} ets2_behavior)
  endif()
endforeach()
# Warnings: this package's own code at /W4 (without a flag MSVC builds at /W1). Headers included
# with <...> (ROS, nlohmann_json, BehaviorTree.CPP, gtest, the standard library) and the
# generated controllers' (SYSTEM above) are external, at /W0; the generated sources keep /W0.
if(MSVC)
  foreach(target ets2_autonomy_core ets2_behavior drive_speed drive_hold hud planner occupancy map_files lateral_sim_test
                 longitudinal_test planning_test occupancy_test lidar_input_test disengage_log_test drive_rules_test drive_logic_test
                 policy_test zone_planner_test)
    if(TARGET ${target})
      target_compile_options(${target} PRIVATE /W4 /external:anglebrackets /external:W0)
    endif()
  endforeach()
  # C4702 (unreachable code) is a code generation warning: /external does not stop it, and
  # BehaviorTree.CPP's safe_any.hpp:278 raises it in every target that includes the tree.
  target_compile_options(planner PRIVATE /wd4702)
  target_compile_options(ets2_behavior PRIVATE /wd4702)
  if(TARGET planning_test)
    target_compile_options(planning_test PRIVATE /wd4702)
  endif()
  if(TARGET policy_test)
    target_compile_options(policy_test PRIVATE /wd4702)
  endif()
  # The planner's and the occupancy node's ROS template instances reach the default object
  # section limit (65279), as drive_speed's do.
  target_compile_options(planner PRIVATE /bigobj)
  target_compile_options(occupancy PRIVATE /bigobj)
  # std::getenv for the sim's opt-in variables; C4996 stays on for [[deprecated]].
  if(TARGET lateral_sim_test)
    target_compile_definitions(lateral_sim_test PRIVATE _CRT_SECURE_NO_WARNINGS)
  endif()
endif()
ament_package()
