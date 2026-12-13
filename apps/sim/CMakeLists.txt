# The game-free simulator for the decision layer (README.md). No ROS: the repo's planning and
# control headers (ros2/src/ets2_autonomy/src) and the generated ACC MPC, BehaviorTree.CPP and
# nlohmann_json from the pixi environment. Build:
#   pixi run cmake -S apps/sim -B apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
#   pixi run cmake --build apps/sim/build
#   pixi run ctest --test-dir apps/sim/build --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(ets2_sim C CXX)
# C++20: the repo headers use <numbers> (path_following.hpp) and designated defaults.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(nlohmann_json REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(Python3 COMPONENTS Interpreter)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
# The stack the simulator compiles (ros2/src/ets2_autonomy and the generated MPCs under apps/control) may come
# from another tree, e.g. `git archive <commit> ros2/src/ets2_autonomy apps/control/matlab/acc/generated
# apps/control/matlab/lcc/generated` while the work tree's L3 is being edited: -DETS2_STACK_ROOT=<that folder>.
# Default: this repository. The commit written into samples.meta.json stays this repository's.
set(ETS2_STACK_ROOT ${REPO} CACHE PATH "the tree whose ros2/src/ets2_autonomy and apps/control generated code the simulator compiles")
set(AUTONOMY_SRC ${ETS2_STACK_ROOT}/ros2/src/ets2_autonomy/src)
set(BEHAVIOR_TREE ${ETS2_STACK_ROOT}/ros2/src/ets2_autonomy/config/behavior.xml)

# The generated ACC MPC, compiled as ros2/src/ets2_autonomy/CMakeLists.txt does.
set(ACC_GENERATED ${ETS2_STACK_ROOT}/apps/control/matlab/acc/generated)
set(ETS2_SIM_ACC_LIBRARY "" CACHE FILEPATH "Optional sim_acc_controller archive built from the same ACC sources and ABI")
if(ETS2_SIM_ACC_LIBRARY)
  # Use clang-cl for just this generated library while the simulator stays on MSVC.
  add_library(sim_acc_controller STATIC IMPORTED)
  set_target_properties(sim_acc_controller PROPERTIES IMPORTED_LOCATION "${ETS2_SIM_ACC_LIBRARY}")
  target_include_directories(sim_acc_controller SYSTEM INTERFACE ${ACC_GENERATED})
else()
  add_library(sim_acc_controller STATIC
    ${ACC_GENERATED}/ACC_Controller.cpp ${ACC_GENERATED}/ACC_Controller_data.cpp ${ACC_GENERATED}/rtGetInf.cpp
    ${ACC_GENERATED}/rtGetNaN.cpp ${ACC_GENERATED}/rt_nonfinite.cpp ${ACC_GENERATED}/coder_posix_time.c)
  target_include_directories(sim_acc_controller SYSTEM PUBLIC ${ACC_GENERATED})
  set_target_properties(sim_acc_controller PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(MSVC)
    target_compile_options(sim_acc_controller PRIVATE /bigobj /W0)
    option(ETS2_SIM_ACC_AVX2 "Build the simulator's ACC controller for x64 CPUs with AVX2" OFF)
    if(ETS2_SIM_ACC_AVX2)
      target_compile_options(sim_acc_controller PRIVATE /arch:AVX2 /fp:precise)
      if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        target_compile_options(sim_acc_controller PRIVATE /clang:-ffp-contract=off)
      endif()
    endif()
  endif()
endif()

# The stack's compiled functions (ros2/src/ets2_autonomy/core_sources.cmake of ETS2_STACK_ROOT); a stack tree
# from before them is header-only.
set(SIM_STACK_TARGETS)
if(EXISTS ${ETS2_STACK_ROOT}/ros2/src/ets2_autonomy/core_sources.cmake)
  include(${ETS2_STACK_ROOT}/ros2/src/ets2_autonomy/core_sources.cmake)
  ets2_autonomy_add_libraries(sim_autonomy_core BEHAVIOR sim_behavior ACC sim_acc_controller)
  set_target_properties(sim_autonomy_core sim_behavior PROPERTIES POSITION_INDEPENDENT_CODE ON)
  set(SIM_STACK_TARGETS sim_autonomy_core sim_behavior)
endif()

add_library(ets2sim_core STATIC src/road.cpp src/traffic.cpp src/sim.cpp)
target_include_directories(ets2sim_core PUBLIC src ${AUTONOMY_SRC})
target_link_libraries(ets2sim_core PUBLIC nlohmann_json::nlohmann_json behaviortree_cpp::behaviortree_cpp sim_acc_controller
  ${SIM_STACK_TARGETS})
target_compile_definitions(ets2sim_core PRIVATE ETS2_BEHAVIOR_TREE="${BEHAVIOR_TREE}")
set_target_properties(ets2sim_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The C ABI for Python (python/ets2sim.py loads build/ets2sim.dll).
add_library(ets2sim SHARED src/sim_capi.cpp)
target_link_libraries(ets2sim PRIVATE ets2sim_core)

# The road MPPI's scene preparation for Python (apps/learn/mppi/native.py loads build/mppi_world.dll).
add_library(mppi_world SHARED src/mppi_world_capi.cpp)
target_include_directories(mppi_world PRIVATE ${AUTONOMY_SRC})
if(MSVC)
  target_compile_options(mppi_world PRIVATE /W4 /utf-8)
endif()

add_executable(sim_baseline src/baseline_main.cpp)
target_link_libraries(sim_baseline PRIVATE ets2sim_core)

add_executable(sim_test tests/sim_test.cpp)
target_link_libraries(sim_test PRIVATE ets2sim_core)

if(MSVC)
  foreach(target ${SIM_STACK_TARGETS} ets2sim_core ets2sim sim_baseline sim_test)
    target_compile_options(${target} PRIVATE /W4 /utf-8 /external:anglebrackets /external:W0 /wd4702)
  endforeach()
endif()

enable_testing()
foreach(case Determinism IdmFollowsAtItsTimeGap FollowingEffects MobilPassesASlowTruck AccFollowsAtTheTimeGap AccFollowsASemiToItsTrailer
             ChangeLeftExecutes ChangeLeftRefusedBesideAVehicle ChangeLeftRefusedForATrailerAlone CollisionTerminates
             BaselineTenMinutes TeacherActionFromTree KeepRightReward IdmMobilKeepsRightAndPasses DomainRandomization
             ObservationLayout SustainedLaneChange MaskRule)
  add_test(NAME ${case} COMMAND sim_test ${case})
endforeach()
# BaselineTenMinutes (about a minute) runs only with ETS2_SLOW_TESTS=1 set; otherwise sim_test exits 77
# and ctest reports it skipped. PythonWrapper runs its short form unless ETS2_SLOW_TESTS=1.
set_tests_properties(BaselineTenMinutes PROPERTIES TIMEOUT 900 SKIP_RETURN_CODE 77)
if(Python3_FOUND)
  add_test(NAME PythonWrapper COMMAND ${Python3_EXECUTABLE} -m unittest -v test_ets2sim
           WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python)
  set_tests_properties(PythonWrapper PROPERTIES ENVIRONMENT "ETS2SIM_DLL=$<TARGET_FILE:ets2sim>" TIMEOUT 600)
  # S42: the strip and batch tools (city_strips.py, city_batch.py) on a synthetic strip.
  add_test(NAME StripTools COMMAND ${Python3_EXECUTABLE} -m unittest -v test_city_strips
           WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python)
  add_test(NAME ProfileChain COMMAND ${Python3_EXECUTABLE} -m unittest -v test_profile_chain
           WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/python)
endif()

# The generated LCC MPC (drive_speed's lateral=mpc), compiled as ros2/src/ets2_autonomy/CMakeLists.txt
# does: the rt_nonfinite/rtGet*/coder_posix_time support files are the ACC library's.
set(LCC_GENERATED ${ETS2_STACK_ROOT}/apps/control/matlab/lcc/generated)
add_library(sim_lcc_controller STATIC ${LCC_GENERATED}/LCC_Controller.cpp ${LCC_GENERATED}/LCC_Controller_data.cpp)
target_include_directories(sim_lcc_controller SYSTEM PUBLIC ${LCC_GENERATED})
target_link_libraries(sim_lcc_controller PUBLIC sim_acc_controller)
target_compile_definitions(sim_lcc_controller PRIVATE div_nde_s32_floor=lcc_div_nde_s32_floor
  rt_hypotd_snf=lcc_rt_hypotd_snf rt_powd_snf=lcc_rt_powd_snf)
if(MSVC)
  target_compile_options(sim_lcc_controller PRIVATE /bigobj /W0)
endif()

# The city simulator on a real map strip (P3-3a, README section on the city simulator): its own library,
# command and tests; the targets above are unchanged. S36: the ego steered by drive_speed's lateral chain
# (the LCC MPC above).
add_library(ets2sim_city STATIC src/city/graph.cpp src/city/signals.cpp src/city/city_traffic.cpp src/city/lane_source.cpp src/city/traj_follow.cpp src/city/city_sim.cpp)
target_include_directories(ets2sim_city PUBLIC src)
target_link_libraries(ets2sim_city PUBLIC ets2sim_core sim_lcc_controller)
target_compile_definitions(ets2sim_city PRIVATE ETS2_BEHAVIOR_TREE="${BEHAVIOR_TREE}" ETS2_REPO="${REPO}")
option(ETS2_SIM_TRAFFIC_INDEX "Use the broad phase for high vehicle counts in city simulations" OFF)
if(ETS2_SIM_TRAFFIC_INDEX)
  target_compile_definitions(ets2sim_city PRIVATE ETS2_SIM_TRAFFIC_INDEX)
endif()
add_executable(sim_city src/city/city_main.cpp)
target_link_libraries(sim_city PRIVATE ets2sim_city)
add_executable(city_test tests/city_test.cpp)
target_link_libraries(city_test PRIVATE ets2sim_city)
# CityTrajKeepsTheTargetLane runs python/traj_policy.py (numpy) as the trajectory policy.
target_compile_definitions(city_test PRIVATE ETS2_REPO="${REPO}")
if(Python3_FOUND)
  target_compile_definitions(city_test PRIVATE ETS2_PYTHON="${Python3_EXECUTABLE}")
endif()
if(MSVC)
  foreach(target ets2sim_city sim_city city_test)
    target_compile_options(${target} PRIVATE /W4 /utf-8 /external:anglebrackets /external:W0 /wd4702)
  endforeach()
endif()
foreach(case CityGraphLinks CityGraphNearestEdge CityGeometricConflicts CitySignalPlan CityAiStopsAtRed CityAiYieldsToPriority CityEgoStopsAtRedLight
             CityLongDriveUpdates CityEgoArrives CityEgoYieldsToCrossTraffic CityAiIntent CityEgoGoesWhenTheCarTurnsOff CityCompletePrefabs
             CityPlantTurns CityEgoTracksTheLane CityEgoTurnsAtTheJunction CityEgoChangesLane CitySamplesV2
             CityAiKeepsOutOfTheEgoSweep CityAiQueueHeadGoes CityAiMergesBehindTheEgo
             CityAiKeepsOffNoVehicleRoads CityTrafficWindow CityInjectedVehicle CityAiTimesTheTruckAsTheGame CityAiStopsShortOfTheTruckPath
             CityStyleCurve CityStyleJunctionTurn CityStyleLaunch CityTrajFollow CityTrajFollowStandAndStart
             CityTrajKeepsTheTargetLane CityDirectControl)
  add_test(NAME ${case} COMMAND city_test ${case})
endforeach()
set_tests_properties(CityLongDriveUpdates PROPERTIES TIMEOUT 900 SKIP_RETURN_CODE 77)
# S51 (43-1s): drive_speed's turn conflicts (C9, docs/43); disabled while the L3 tree has no prediction headers.
foreach(case CityTurnWaitsForOncoming CityTurnGoesPastFarStandingCar CityTurnBlockedByStandingVan)
  add_test(NAME ${case} COMMAND city_test ${case})
  if(NOT EXISTS ${AUTONOMY_SRC}/prediction/st_plan.hpp)
    set_tests_properties(${case} PROPERTIES DISABLED TRUE)
  endif()
endforeach()
