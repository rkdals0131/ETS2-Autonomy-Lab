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

include("${REPO}/apps/control/controllers.cmake")
set(ETS2_SIM_ACC_LIBRARY "" CACHE FILEPATH "Optional sim_acc_controller archive built from the same ACC sources and ABI")
ets2_add_controllers("${ETS2_STACK_ROOT}/apps/control" sim_acc_controller sim_lcc_controller "${ETS2_SIM_ACC_LIBRARY}")
if(NOT ETS2_SIM_ACC_LIBRARY)
  set_target_properties(sim_acc_controller PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(MSVC)
    option(ETS2_SIM_ACC_AVX2 "Build the simulator's ACC controller for x64 CPUs with AVX2" OFF)
    if(ETS2_SIM_ACC_AVX2)
      target_compile_options(sim_acc_controller PRIVATE /arch:AVX2 /fp:precise)
      if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        target_compile_options(sim_acc_controller PRIVATE /clang:-ffp-contract=off)
      endif()
    endif()
  endif()
endif()

include("${ETS2_STACK_ROOT}/ros2/src/ets2_autonomy/core_sources.cmake")
ets2_autonomy_add_libraries(sim_autonomy_core BEHAVIOR sim_behavior ACC sim_acc_controller LCC sim_lcc_controller)
set_target_properties(sim_autonomy_core sim_behavior PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(ets2sim_core STATIC src/road.cpp src/traffic.cpp src/sim.cpp)
target_include_directories(ets2sim_core PUBLIC src ${AUTONOMY_SRC})
target_link_libraries(ets2sim_core PUBLIC nlohmann_json::nlohmann_json behaviortree_cpp::behaviortree_cpp sim_acc_controller
  sim_autonomy_core sim_behavior)
target_compile_definitions(ets2sim_core PRIVATE ETS2_BEHAVIOR_TREE="${BEHAVIOR_TREE}")
set_target_properties(ets2sim_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The C ABI for Python (python/ets2sim.py loads build/ets2sim.dll).
add_library(ets2sim SHARED src/sim_capi.cpp)
target_link_libraries(ets2sim PRIVATE ets2sim_core)

# The road MPPI's scene preparation for Python (apps/learn/mppi/native.py loads build/mppi_world.dll).
# 실게임·오프라인 장면과 도시 풀에 같은 관측 패커를 링크한다.
add_library(v3_observation OBJECT src/v3_observation.cpp)
target_include_directories(v3_observation PRIVATE ${AUTONOMY_SRC})
target_link_libraries(v3_observation PRIVATE nlohmann_json::nlohmann_json)
set_target_properties(v3_observation PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(v3_observation PRIVATE /W4 /utf-8 /arch:AVX2)
endif()
add_library(mppi_world SHARED src/mppi_world_capi.cpp)
target_link_libraries(mppi_world PRIVATE v3_observation nlohmann_json::nlohmann_json)
target_include_directories(mppi_world PRIVATE ${AUTONOMY_SRC})
if(MSVC)
  target_compile_options(mppi_world PRIVATE /W4 /utf-8)
endif()

add_executable(sim_baseline src/baseline_main.cpp)
target_link_libraries(sim_baseline PRIVATE ets2sim_core)

add_executable(sim_test tests/sim_test.cpp)
target_link_libraries(sim_test PRIVATE ets2sim_core)

if(MSVC)
  foreach(target sim_autonomy_core sim_behavior ets2sim_core ets2sim sim_baseline sim_test)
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
set_property(TEST Determinism APPEND PROPERTY LABELS "시드별 주행 재현성과 시드 변경 효과")
set_property(TEST IdmFollowsAtItsTimeGap APPEND PROPERTY LABELS "IDM 차량의 목표 추종 시간 간격 유지")
set_property(TEST FollowingEffects APPEND PROPERTY LABELS "대기 행렬의 초기 위치와 출발 및 감속 영향 분리")
set_property(TEST MobilPassesASlowTruck APPEND PROPERTY LABELS "느린 트럭 추월 후 우측 복귀 및 최소 간격 확보")
set_property(TEST AccFollowsAtTheTimeGap APPEND PROPERTY LABELS "ACC 목표 시간 간격과 실제 간격 대조")
set_property(TEST AccFollowsASemiToItsTrailer APPEND PROPERTY LABELS "세미트레일러 후미를 ACC 기준으로 선택")
set_property(TEST ChangeLeftExecutes APPEND PROPERTY LABELS "왼쪽 변경 시작과 완료 및 연속 변경 신호 시간")
set_property(TEST ChangeLeftRefusedBesideAVehicle APPEND PROPERTY LABELS "옆 차량이 있으면 변경 요청 보류")
set_property(TEST ChangeLeftRefusedForATrailerAlone APPEND PROPERTY LABELS "트랙터가 앞서도 옆 트레일러 때문에 변경 보류")
set_property(TEST CollisionTerminates APPEND PROPERTY LABELS "충돌 시 종료 사유와 보상 및 충돌 시간 확인")
set_property(TEST BaselineTenMinutes APPEND PROPERTY LABELS "시스템 시험" "장시간 기본 제어에서 충돌과 도로 이탈 여부 확인")
set_property(TEST TeacherActionFromTree APPEND PROPERTY LABELS "행동 트리의 방향지시와 교사 행동 대응")
set_property(TEST KeepRightReward APPEND PROPERTY LABELS "우측 주행과 저속 추종에 따른 보상 비교")
set_property(TEST IdmMobilKeepsRightAndPasses APPEND PROPERTY LABELS "IDM과 MOBIL 조합으로 추월 후 복귀")
set_property(TEST DomainRandomization APPEND PROPERTY LABELS "시드에 따른 교통량과 차량 질량 변화 및 물리적 가속 한계")
set_property(TEST ObservationLayout APPEND PROPERTY LABELS "정책 입력 118개와 앞차 및 트레일러 위치 대조")
set_property(TEST SustainedLaneChange APPEND PROPERTY LABELS "지속한 변경 명령과 철회한 명령의 상태 전이")
set_property(TEST MaskRule APPEND PROPERTY LABELS "변경 대기 및 실행 중 허용할 행동 구분")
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
  set_property(TEST PythonWrapper APPEND PROPERTY LABELS "Python 바인딩의 관측과 종료 및 재현성")
  set_property(TEST StripTools APPEND PROPERTY LABELS "합성 도로 경로 절단과 차량 배치 도구")
  set_property(TEST ProfileChain APPEND PROPERTY LABELS "실행 구간별 소요 시간 집계")
endif()

add_library(ets2sim_city STATIC src/city/city_options.cpp src/city/graph.cpp src/city/signals.cpp src/city/city_traffic.cpp src/city/lane_source.cpp src/city/traj_follow.cpp src/city/city_sim.cpp)
target_include_directories(ets2sim_city PUBLIC src)
target_link_libraries(ets2sim_city PUBLIC ets2sim_core sim_lcc_controller)
target_compile_definitions(ets2sim_city PRIVATE ETS2_BEHAVIOR_TREE="${BEHAVIOR_TREE}" ETS2_REPO="${REPO}")
option(ETS2_SIM_TRAFFIC_INDEX "Use the broad phase for high vehicle counts in city simulations" OFF)
if(ETS2_SIM_TRAFFIC_INDEX)
  target_compile_definitions(ets2sim_city PRIVATE ETS2_SIM_TRAFFIC_INDEX)
endif()
if(WIN32)
  # 기존 .NET 지도 공급기는 별도 프로세스 없이 같은 주소 공간에서 동작한다.
  set(ETS2_DOTNET_ROOT "${REPO}/research/tools/dotnet10" CACHE PATH ".NET 10 SDK 경로")
  file(GLOB fx_versions LIST_DIRECTORIES true "${ETS2_DOTNET_ROOT}/host/fxr/10.*")
  if(fx_versions)
    list(SORT fx_versions COMPARE NATURAL ORDER DESCENDING)
    list(GET fx_versions 0 fx_dir)
    get_filename_component(fx_version "${fx_dir}" NAME)
    set(provider "${REPO}/bridge/map_lane_provider")
    set(native_map "${CMAKE_CURRENT_BINARY_DIR}/city_provider")
    file(GLOB map_sources CONFIGURE_DEPENDS "${provider}/*.cs")
    add_custom_command(OUTPUT "${native_map}/map_lane_provider.dll"
      COMMAND "${ETS2_DOTNET_ROOT}/dotnet.exe" build "${provider}/map_lane_provider.csproj"
        -c Release --disable-build-servers -p:UseSharedCompilation=false -o "${native_map}"
      DEPENDS ${map_sources} "${provider}/map_lane_provider.csproj" "${provider}/Directory.Build.props"
      VERBATIM)
    add_custom_target(city_provider DEPENDS "${native_map}/map_lane_provider.dll")
    add_library(city_vec SHARED src/city_vec_capi.cpp src/city/vector_pool.cpp src/city/native_lanes.cpp)
    add_dependencies(city_vec city_provider)
    if(Python3_FOUND)
      add_test(NAME CityVecParity COMMAND "${Python3_EXECUTABLE}" apps/sim/python/test_city_vec.py
        WORKING_DIRECTORY "${REPO}")
      set_tests_properties(CityVecParity PROPERTIES TIMEOUT 600 SKIP_RETURN_CODE 77)
      set_property(TEST CityVecParity APPEND PROPERTY LABELS "도시 DLL의 병렬 환경과 분기 상태 독립성" "통합 시험" REQ-ETS-TRAJECTORY)
    endif()
    target_link_libraries(city_vec PRIVATE ets2sim_city sim_autonomy_core v3_observation)
    target_include_directories(city_vec SYSTEM PRIVATE
      "${ETS2_DOTNET_ROOT}/packs/Microsoft.NETCore.App.Host.win-x64/${fx_version}/runtimes/win-x64/native")
    target_compile_definitions(city_vec PRIVATE NOMINMAX
      CITY_DOTNET_ROOT="${ETS2_DOTNET_ROOT}" CITY_HOSTFXR="${fx_dir}/hostfxr.dll" CITY_PROVIDER_DIR="${native_map}")
    if(MSVC)
      target_compile_options(city_vec PRIVATE /W4 /utf-8 /external:anglebrackets /external:W0 /wd4702)
    endif()
  else()
    message(STATUS ".NET 10 SDK를 찾지 못해 city_vec 대상은 제외합니다.")
  endif()
endif()
add_executable(drive_replay src/drive_replay.cpp)
target_link_libraries(drive_replay PRIVATE sim_autonomy_core)
add_executable(plant_replay src/plant_replay.cpp)
target_link_libraries(plant_replay PRIVATE sim_autonomy_core)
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
  foreach(target ets2sim_city sim_city city_test plant_replay drive_replay)
    target_compile_options(${target} PRIVATE /W4 /utf-8 /external:anglebrackets /external:W0 /wd4702)
  endforeach()
endif()
foreach(case CityGraphLinks CityGraphOffset CityStripMatch CityRouteProgress CityRouteExit CityGraphNearestEdge CityGeometricConflicts CitySignalPlan CityAiStopsAtRed CityAiYieldsToPriority CityRedLineCountsOnce CityEgoStopsAtRedLight
             CityAiStyleAssertiveIgnoresSweep CityAiStyleMixedDistribution CitySnapshotBitExact CityBranchesDivergeOnAction
             CityLongDriveUpdates CityEgoArrives CityEgoYieldsToCrossTraffic CityAiIntent CityEgoGoesWhenTheCarTurnsOff CityCompletePrefabs
             CityPlantTurns CityEgoTracksTheLane CityEgoTurnsAtTheJunction CityEgoChangesLane CitySamplesV2
             CityAiKeepsOutOfTheEgoSweep CityAiQueueHeadGoes CityAiMergesBehindTheEgo
             CityAiKeepsOffNoVehicleRoads CityTrafficWindow CityInjectedVehicle CityAiTimesTheTruckAsTheGame CityAiStopsShortOfTheTruckPath
             CityStyleCurve CityStyleJunctionTurn CityStyleLaunch CityTrajFollow CityTrajFollowStandAndStart
             CityTrajKeepsTheTargetLane CityTrajAdoptsParallelLane CityTrajDeclinesRuleLaneChange CityDirectControl CityDirectStoppedCar CityDirectSignalHold CityDirectSearchStop
             CityPlannerParity CityDriveParity CityPowertrain CityIdleCreep CityZoneHold CityPolicyClock CityRigResponse)
  add_test(NAME ${case} COMMAND city_test ${case})
endforeach()
set_property(TEST CityRouteProgress APPEND PROPERTY LABELS "교차하는 GPS 경로에서 남은 거리 연속성과 새 경로 반영" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityRouteExit APPEND PROPERTY LABELS "출구와 연결되지 않는 차로의 경로 표시와 목적지 정지선 판정" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityGraphOffset APPEND PROPERTY LABELS "같은 요금소에 진입하는 두 차로의 이음과 실제 도로 이탈 구분" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityStripMatch APPEND PROPERTY LABELS "제어 차로와 독립적으로 앞범퍼가 위치한 실제 도로 판정" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityGraphLinks APPEND PROPERTY LABELS "지도에서 차로 연결과 신호 및 통행 제한 해석")
set_property(TEST CityGraphNearestEdge APPEND PROPERTY LABELS "공간 검색 결과와 전체 탐색의 최근접 도로 일치")
set_property(TEST CityGeometricConflicts APPEND PROPERTY LABELS "실제로 교차하는 차로 사이의 충돌 지점 식별")
set_property(TEST CitySignalPlan APPEND PROPERTY LABELS "서로 교차하는 차량 흐름의 동시 녹색 방지")
set_property(TEST CityAiStopsAtRed APPEND PROPERTY LABELS "교통 차량의 적색 정지와 재출발")
set_property(TEST CityAiYieldsToPriority APPEND PROPERTY LABELS "우선 차량 통과 후 후순위 차량 진입")
set_property(TEST CityLongDriveUpdates APPEND PROPERTY LABELS "장시간 주행과 지도 제공기 갱신 빈도")
set_property(TEST CityEgoArrives APPEND PROPERTY LABELS "시스템 시험" "목적지 근처 감속 종점과 도착 사유")
set_property(TEST CityEgoYieldsToCrossTraffic APPEND PROPERTY LABELS "교차 차량에 양보하고 충돌 없이 교차로 통과")
set_property(TEST CityAiIntent APPEND PROPERTY LABELS "교통 차량의 회전 의도와 실제 연결 구간 대조")
set_property(TEST CityEgoGoesWhenTheCarTurnsOff APPEND PROPERTY LABELS "먼저 빠지는 차량에 불필요하게 양보하지 않음")
set_property(TEST CityCompletePrefabs APPEND PROPERTY LABELS "누락된 교차로 곡선의 복원과 연결 관계")
set_property(TEST CityPlantTurns APPEND PROPERTY LABELS "조향 응답과 굴절각의 정상 원 선회")
set_property(TEST CityEgoTracksTheLane APPEND PROPERTY LABELS "횡제어 활성 시 차로 복귀 및 비활성 이탈 감지")
set_property(TEST CityEgoTurnsAtTheJunction APPEND PROPERTY LABELS "교차로 회전 중 차로 추종")
set_property(TEST CityEgoChangesLane APPEND PROPERTY LABELS "차로 변경 중 횡방향 이동과 완료 판정")
set_property(TEST CitySamplesV2 APPEND PROPERTY LABELS "장면 표본과 과거 관측 및 학습용 목표의 기록 계약")
set_property(TEST CityAiKeepsOutOfTheEgoSweep APPEND PROPERTY LABELS "교통 차량이 트럭 회전 궤적을 침범하지 않음")
set_property(TEST CityAiQueueHeadGoes APPEND PROPERTY LABELS "행렬 첫 차량의 진입 순서 유지")
set_property(TEST CityAiMergesBehindTheEgo APPEND PROPERTY LABELS "트럭 후미가 지난 다음 뒤쪽으로 합류")
set_property(TEST CityAiKeepsOffNoVehicleRoads APPEND PROPERTY LABELS "차량 통행 제한 도로에 교통 차량을 배치하지 않음")
set_property(TEST CityTrafficWindow APPEND PROPERTY LABELS "자차 주변 교통 생성과 제거 및 주입 차량 유지")
set_property(TEST CityInjectedVehicle APPEND PROPERTY LABELS "지정 차량의 배치와 이동 및 잘못된 주입 거부")
set_property(TEST CityAiTimesTheTruckAsTheGame APPEND PROPERTY LABELS "트럭과 교통 차량의 양보 해제 시간 대조")
set_property(TEST CityAiStopsShortOfTheTruckPath APPEND PROPERTY LABELS "트럭 경로 앞 정지 위치와 조기 정지 판정")
set_property(TEST CityStyleCurve APPEND PROPERTY LABELS "운전 성향에 따른 곡선 속도와 횡가속도")
set_property(TEST CityStyleJunctionTurn APPEND PROPERTY LABELS "운전 성향에 따른 교차로 회전 속도와 경로 오차")
set_property(TEST CityStyleLaunch APPEND PROPERTY LABELS "운전 성향별 출발 가속도 상한")
set_property(TEST CityTrajFollow APPEND PROPERTY LABELS "계획 궤적에서 횡편차와 곡률 및 가속 명령 산출")
set_property(TEST CityTrajFollowStandAndStart APPEND PROPERTY LABELS "정지 상태에서 출발 후 재정차 및 유지 제어")
set_property(TEST CityDirectControl APPEND PROPERTY LABELS "직접 제어 입력의 보간과 유효 시간 확인")
set_property(TEST CityRedLineCountsOnce APPEND PROPERTY LABELS "정지선에 닿은 뒤에도 위반 한 건만 집계" "통합 시험" REQ-ETS-RED)
set_property(TEST CityAiStyleAssertiveIgnoresSweep APPEND PROPERTY LABELS "운전 성향별 예측 경로 양보와 감속" "단위 시험" REQ-ETS-TRAFFIC)
set_property(TEST CityAiStyleMixedDistribution APPEND PROPERTY LABELS "차량의 운전 성향은 설정한 비율로 배정하고 관측 데이터에서는 제외" "통합 시험" REQ-ETS-TRAFFIC)
set_property(TEST CitySnapshotBitExact APPEND PROPERTY LABELS "분기 후 본 주행 보존과 정차 감속 및 접촉 판정" "통합 시험" REQ-ETS-TRAFFIC)
set_property(TEST CityBranchesDivergeOnAction APPEND PROPERTY LABELS "합류와 양보에 따른 후속 차량 반응" "통합 시험" REQ-ETS-TRAFFIC)
set_property(TEST CityPlannerParity APPEND PROPERTY LABELS "계획 어댑터의 장면·신호·정지점 일치와 차량별 이력 독립성" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityDriveParity APPEND PROPERTY LABELS "두 주행 어댑터의 명령 일치와 차량별 제어 상태 독립성" "통합 시험" REQ-ETS-TRAJECTORY)
if(Python3_FOUND)
  set(REPLAY_PYTHON "${REPO}/apps/learn/.venv-cuda/Scripts/python.exe")
  if(NOT EXISTS "${REPLAY_PYTHON}")
    set(REPLAY_PYTHON "${Python3_EXECUTABLE}")
  endif()
  add_test(NAME CityRecordedDrive COMMAND "${REPLAY_PYTHON}" -E -X utf8 "${CMAKE_CURRENT_SOURCE_DIR}/python/sil_replay.py"
           regression $<TARGET_FILE:plant_replay> $<TARGET_FILE:drive_replay>)
  set_tests_properties(CityRecordedDrive PROPERTIES TIMEOUT 1800 SKIP_RETURN_CODE 77)
  set_property(TEST CityRecordedDrive APPEND PROPERTY LABELS "두 주행 기록의 차량 응답과 제어권·조향·가속 요청 대조" "통합 시험" REQ-ETS-TRAJECTORY)
endif()
set_property(TEST CityPowertrain APPEND PROPERTY LABELS "실측 타력·리타더·서비스 제동과 변속 응답" "단위 시험")
set_property(TEST CityZoneHold APPEND PROPERTY LABELS "우회 대기 중 정상 감속과 정책 재가속 차단" "통합 시험" REQ-ETS-PORT-OBSTACLE REQ-ETS-TRAJECTORY)
set_property(TEST CityIdleCreep APPEND PROPERTY LABELS "5단 공회전 전진과 정지 차량 보호 제동" "구성요소 시험" REQ-ETS-FOLLOW)
set_property(TEST CityPolicyClock APPEND PROPERTY LABELS "가상 응답 나이와 장면 교체 및 만료" "단위 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityRigResponse APPEND PROPERTY LABELS "명령 지연과 태그축 상태에 따른 회전" "단위 시험")
set_property(TEST CityDirectSignalHold APPEND PROPERTY LABELS "신호 대기 중 직접 제어가 HOLD 제동을 풀지 않고 신호 해제 뒤 출발" "통합 시험" REQ-ETS-STOP)
set_property(TEST CityDirectSearchStop APPEND PROPERTY LABELS "차로 탐색 중 전 후보 탈락 응답으로 정지" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityDirectStoppedCar APPEND PROPERTY LABELS "사용 차로 이탈 후 실제 진행 방향의 정차 차량 제동" "통합 시험" REQ-ETS-FOLLOW)
set_property(TEST CityTrajKeepsTheTargetLane APPEND PROPERTY LABELS "차로 변경 중 목표 차로 유지" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityTrajAdoptsParallelLane APPEND PROPERTY LABELS "방향지시등 없이 옆 차로로 이동하는 궤적 추종" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityTrajDeclinesRuleLaneChange APPEND PROPERTY LABELS "차로 변경 요청과 직진 궤적이 겹칠 때 직진 유지" "통합 시험" REQ-ETS-TRAJECTORY)
set_property(TEST CityEgoStopsAtRedLight APPEND PROPERTY LABELS "교차로에서 신호에 따라 정차하고 재출발" "통합 시험" REQ-ETS-STOP)
set_tests_properties(CityLongDriveUpdates PROPERTIES TIMEOUT 900 SKIP_RETURN_CODE 77)
# S51 (43-1s): drive_speed's turn conflicts (C9, docs/43); disabled while the L3 tree has no prediction headers.
foreach(case CityTurnWaitsForOncoming CityTurnGoesPastFarStandingCar CityTurnBlockedByStandingVan)
  add_test(NAME ${case} COMMAND city_test ${case})
  if(NOT EXISTS ${AUTONOMY_SRC}/prediction/st_plan.hpp)
    set_tests_properties(${case} PROPERTIES DISABLED TRUE)
  endif()
endforeach()
set_property(TEST CityTurnWaitsForOncoming APPEND PROPERTY LABELS "마주 오는 차량이 지난 뒤 회전")
set_property(TEST CityTurnGoesPastFarStandingCar APPEND PROPERTY LABELS "멀리 서 있는 차가 회전을 방해하지 않음")
set_property(TEST CityTurnBlockedByStandingVan APPEND PROPERTY LABELS "경로를 점유한 밴이 회전 진입을 차단")
