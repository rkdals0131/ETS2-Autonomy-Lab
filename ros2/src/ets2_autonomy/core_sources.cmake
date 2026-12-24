# The stack's functions compiled in .cpp files under src (the headers keep their declarations). Every build
# tree that compiles these headers includes this file and makes its libraries with ets2_autonomy_add_libraries:
# this package, apps/sim, tests, research/junction_turn and research/yard_parking. A tree from before these
# .cpp files has no such file and is header-only.
set(ETS2_AUTONOMY_SRC ${CMAKE_CURRENT_LIST_DIR}/src)
set(ETS2_AUTONOMY_ACC_GENERATED ${CMAKE_CURRENT_LIST_DIR}/../../../apps/control/matlab/acc/generated)
set(ETS2_AUTONOMY_CORE_SOURCES
  ${ETS2_AUTONOMY_SRC}/control/drive_debug.cpp ${ETS2_AUTONOMY_SRC}/control/junction_geometry.cpp ${ETS2_AUTONOMY_SRC}/control/turn_space.cpp
  ${ETS2_AUTONOMY_SRC}/planning/world.cpp ${ETS2_AUTONOMY_SRC}/planning/junction_yield.cpp
  ${ETS2_AUTONOMY_SRC}/planning/signal_stop.cpp ${ETS2_AUTONOMY_SRC}/planning/stop_sign.cpp
  ${ETS2_AUTONOMY_SRC}/planning/barrier_stop.cpp ${ETS2_AUTONOMY_SRC}/planning/destination_stop.cpp
  ${ETS2_AUTONOMY_SRC}/planning/obstacle_stop.cpp ${ETS2_AUTONOMY_SRC}/planning/junction_intent.cpp
  ${ETS2_AUTONOMY_SRC}/prediction/st_plan.cpp ${ETS2_AUTONOMY_SRC}/prediction/predict.cpp
  ${ETS2_AUTONOMY_SRC}/prediction/ego_sweep.cpp ${ETS2_AUTONOMY_SRC}/prediction/interaction.cpp
  ${ETS2_AUTONOMY_SRC}/control/junction_turn.cpp ${ETS2_AUTONOMY_SRC}/control/rig_path.cpp ${ETS2_AUTONOMY_SRC}/control/maneuver.cpp
  ${ETS2_AUTONOMY_SRC}/control/autopilot.cpp ${ETS2_AUTONOMY_SRC}/control/yard_follow.cpp
  ${ETS2_AUTONOMY_SRC}/planning/yard_map.cpp ${ETS2_AUTONOMY_SRC}/planning/yard_library.cpp
  ${ETS2_AUTONOMY_SRC}/planning/yard_planner.cpp ${ETS2_AUTONOMY_SRC}/planning/yard_session.cpp
  ${ETS2_AUTONOMY_SRC}/planning/yard_guard.cpp
  ${ETS2_AUTONOMY_SRC}/planning/zone_planner.cpp ${ETS2_AUTONOMY_SRC}/planning/line_process.cpp)
# The behavior tree's nodes and the planner's debug record (BehaviorTree.CPP).
set(ETS2_AUTONOMY_BEHAVIOR_SOURCES
  ${ETS2_AUTONOMY_SRC}/planning/planner_core.cpp
  ${ETS2_AUTONOMY_SRC}/planning/behavior.cpp ${ETS2_AUTONOMY_SRC}/planning/planner_debug.cpp)

# ets2_autonomy_add_libraries(<core> [BEHAVIOR <behavior>] [ACC <generated ACC library>])
# <core>: the core sources over nlohmann_json, from the src folder of the last included core_sources.cmake.
# drive_debug.hpp includes the generated ACC header: without ACC the core gets that header folder only.
# BEHAVIOR: the behavior sources over <core> and BehaviorTree.CPP.
function(ets2_autonomy_add_libraries core)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "BEHAVIOR;ACC;LCC" "")
  add_library(${core} STATIC ${ETS2_AUTONOMY_CORE_SOURCES})
  target_compile_features(${core} PUBLIC cxx_std_20)
  target_include_directories(${core} PUBLIC ${ETS2_AUTONOMY_SRC})
  find_package(Eigen3 REQUIRED)
  target_link_libraries(${core} PUBLIC nlohmann_json::nlohmann_json Eigen3::Eigen)
  if(arg_ACC)
    target_link_libraries(${core} PUBLIC ${arg_ACC})
  else()
    target_include_directories(${core} SYSTEM PRIVATE ${ETS2_AUTONOMY_ACC_GENERATED})
  endif()
  if(arg_LCC)
    target_sources(${core} PRIVATE ${ETS2_AUTONOMY_SRC}/control/drive_core.cpp)
    target_link_libraries(${core} PUBLIC ${arg_LCC})
  endif()
  if(arg_BEHAVIOR)
    add_library(${arg_BEHAVIOR} STATIC ${ETS2_AUTONOMY_BEHAVIOR_SOURCES})
    target_link_libraries(${arg_BEHAVIOR} PUBLIC ${core} behaviortree_cpp::behaviortree_cpp)
  endif()
endfunction()
