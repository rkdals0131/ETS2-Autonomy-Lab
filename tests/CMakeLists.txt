cmake_minimum_required(VERSION 3.25)
project(ets2_portable_tests LANGUAGES CXX)
# Relay and core pieces that need neither the game nor ROS: `pixi run test-portable`
# (also part of `pixi run test`). Slow tests (ot_sampler) run only with ETS2_SLOW_TESTS=1 at test
# time and are listed as skipped otherwise (slow_test.cmake).
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(nlohmann_json 3 REQUIRED)
set(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
if(MSVC)
  add_compile_options(/W4 /EHsc /utf-8 /permissive-)
  add_compile_definitions(WIN32_LEAN_AND_MEAN NOMINMAX)
else()
  option(ETS2_TEST_SANITIZE "Build tests with AddressSanitizer and UndefinedBehaviorSanitizer" ON)
  add_compile_options(-Wall -Wextra)
  if(ETS2_TEST_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
  endif()
endif()
enable_testing()

add_executable(drive_control_test "${ROOT}/ot/native/drive_control_test.cpp" "${ROOT}/ot/native/manual_input.cpp")
target_include_directories(drive_control_test PRIVATE "${ROOT}/ot/native")
add_test(NAME drive_control COMMAND drive_control_test "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/controls_xbox.sii" "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/controls_xbox_cstm.sii")
set_property(TEST drive_control APPEND PROPERTY LABELS "운전 권한 전환과 제어 명령 만료")

add_executable(topics_test topics_test.cpp)
target_include_directories(topics_test PRIVATE "${ROOT}/bridge/common")
add_test(NAME topics COMMAND topics_test "${ROOT}/ros2/src/ets2_msgs/package.xml")
set_property(TEST topics APPEND PROPERTY LABELS "ROS 메시지 버전과 토픽 이름 중복 검사")

add_executable(motion_sensors_test motion_sensors_test.cpp "${ROOT}/bridge/windows/motion_sensors.cpp")
target_include_directories(motion_sensors_test PRIVATE "${ROOT}/bridge/windows")
target_link_libraries(motion_sensors_test PRIVATE nlohmann_json::nlohmann_json)
add_test(NAME motion_sensors COMMAND motion_sensors_test)
set_property(TEST motion_sensors APPEND PROPERTY LABELS "바퀴 회전량과 관성 센서 및 위성 위치 좌표 변환")

# The stack's compiled functions (ros2/src/ets2_autonomy/core_sources.cmake) for the tests on its headers.
include("${ROOT}/ros2/src/ets2_autonomy/core_sources.cmake")
ets2_autonomy_add_libraries(portable_autonomy_core)

# The path through a junction turn: synthetic turns, and the study's real turns when its git-ignored
# research/junction_turn/lanes/ is present (skipped otherwise).
add_executable(turn_path_test turn_path_test.cpp)
target_link_libraries(turn_path_test PRIVATE portable_autonomy_core)
add_test(NAME turn_path COMMAND turn_path_test "${ROOT}/research/junction_turn")
set_property(TEST turn_path APPEND PROPERTY LABELS "직각 및 실제 지도 교차로에서 차체가 교차로 차로 안에 드는 회전 경로")

# Yard trajectory, planner and follower (S34, docs/42 C5/C6): trajectory rules and the rig model; a
# synthetic C6 yard closed loop (fixtures/yard_synthetic.json). The study's seven yards
# (research/yard_parking/out/scen, git-ignored) run only by hand: yard_parking_test --study research/yard_parking.
add_executable(trajectory_test trajectory_test.cpp)
target_link_libraries(trajectory_test PRIVATE portable_autonomy_core)
add_test(NAME trajectory COMMAND trajectory_test)
set_property(TEST trajectory APPEND PROPERTY LABELS "경로 구간 투영과 차량 굴절기하 및 저속 추종 제어")
add_executable(yard_parking_test yard_parking_test.cpp)
target_link_libraries(yard_parking_test PRIVATE portable_autonomy_core)
add_test(NAME yard_parking COMMAND yard_parking_test --fixture "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/yard_synthetic.json")
set_property(TEST yard_parking APPEND PROPERTY LABELS "합성 주차장에서 경로 생성과 후진 주차" "통합 시험" REQ-ETS-PARK REQ-ETS-PRECISION REQ-ETS-HITCH REQ-ETS-OBSTACLE REQ-ETS-REPLAN)
# research/yard_parking의 실제 야드 비교(손으로 실행).
add_executable(park_cases EXCLUDE_FROM_ALL "${CMAKE_CURRENT_SOURCE_DIR}/../research/yard_parking/park_cases.cpp")
target_link_libraries(park_cases PRIVATE portable_autonomy_core)
target_include_directories(park_cases PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
# Yard library, maneuver executor and yard session (S38, docs/42 C8): unit tests and closed loops on
# fixtures/yard_library (couple -> exit, park easy/medium/hard -> drop -> delivered, skips, the driver, a
# failing plan, not delivered) over the shared plant tests/rig_plant.hpp. A folder of real C6 files runs
# only by hand: yard_session_test --study <dir>.
add_executable(yard_session_test yard_session_test.cpp)
target_link_libraries(yard_session_test PRIVATE portable_autonomy_core)
add_test(NAME yard_session COMMAND yard_session_test --fixtures "${CMAKE_CURRENT_SOURCE_DIR}/fixtures" --work "${CMAKE_CURRENT_BINARY_DIR}")
set_property(TEST yard_session APPEND PROPERTY LABELS "주차면 탐색과 주차 및 체결 동작" "통합 시험" REQ-ETS-BAY REQ-ETS-DIRECTION REQ-ETS-ATTACH REQ-ETS-YARD-SEEN REQ-ETS-YARD-AROUND)
# The rig model chosen from the tag axle against two recorded parks (fixtures/yard_tag_lowered.json).
add_executable(yard_rig_lift_test yard_rig_lift_test.cpp)
target_link_libraries(yard_rig_lift_test PRIVATE portable_autonomy_core)
add_test(NAME yard_rig_lift COMMAND yard_rig_lift_test "${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
set_property(TEST yard_rig_lift APPEND PROPERTY LABELS "보조 차축 위치에 따른 모델 선택" "구성요소 시험" REQ-ETS-AXLE)
# Coupling plans on two synthetic yards against hand geometry and the game's coupling window, and a
# grid of starts (72; --grid part 16).
add_executable(yard_couple_test yard_couple_test.cpp)
target_link_libraries(yard_couple_test PRIVATE portable_autonomy_core)
add_test(NAME yard_couple COMMAND yard_couple_test)
set_property(TEST yard_couple APPEND PROPERTY LABELS "트레일러 연결 경로 생성" "구성요소 시험" REQ-ETS-COUPLE)

# ot/ tests that need no game: ot/CMakeLists.txt only configures against the pinned
# executable, so they run here. Target names, definitions and libraries as there
# (ot_sampler_test checks that samples land in "ot_sampler_test.exe").
if(MSVC)
  set(OT "${ROOT}/ot/native")
  add_executable(ot_parallel_test "${OT}/parallel_passes_test.cpp")
  target_compile_definitions(ot_parallel_test PRIVATE _WIN32_WINNT=0x0A00)
  target_include_directories(ot_parallel_test PRIVATE "${OT}")
  add_test(NAME ot_parallel_passes COMMAND ot_parallel_test)
  set_property(TEST ot_parallel_passes APPEND PROPERTY LABELS "병렬 처리 후 데이터 순서 유지")

  # The first uniform ring slice hook relocates test/je (1.62.4.2 0x2EDB1E), with the vendored SafetyHook.
  enable_language(C)
  add_library(ot_test_safetyhook STATIC "${ROOT}/ot/vendor/safetyhook/safetyhook.cpp" "${ROOT}/ot/vendor/safetyhook/Zydis.c")
  target_include_directories(ot_test_safetyhook PUBLIC "${ROOT}/ot/vendor/safetyhook")
  target_compile_options(ot_test_safetyhook PRIVATE /W0)
  add_executable(ot_slice_hook_test "${OT}/slice_hook_test.cpp")
  target_include_directories(ot_slice_hook_test PRIVATE "${OT}")
  target_link_libraries(ot_slice_hook_test PRIVATE ot_test_safetyhook)
  add_test(NAME ot_slice_hook COMMAND ot_slice_hook_test)
  set_property(TEST ot_slice_hook APPEND PROPERTY LABELS "렌더링 버퍼의 조건 분기 보존")

  add_executable(ot_proxy_gate_test "${OT}/proxy_gate_test.cpp" "${OT}/proxy_gate.cpp")
  target_include_directories(ot_proxy_gate_test PRIVATE "${OT}")
  add_test(NAME ot_proxy_gate COMMAND ot_proxy_gate_test)
  set_property(TEST ot_proxy_gate APPEND PROPERTY LABELS "로컬 이미지에서 프록시 호출 경로 확인")

  # When the camera rig rests its sensor views (docs/28 §11.23-11.24).
  add_executable(ot_sensor_rest_test "${OT}/sensor_rest_test.cpp")
  target_include_directories(ot_sensor_rest_test PRIVATE "${OT}")
  add_test(NAME ot_sensor_rest COMMAND ot_sensor_rest_test)
  set_property(TEST ot_sensor_rest APPEND PROPERTY LABELS "센서 카메라의 휴지 조건 검사")

  # AI trailers, semaphores, publish caps and the state slot (docs/34) on a synthetic memory image.
  add_executable(ot_world_read_test world_read_test.cpp)
  target_include_directories(ot_world_read_test PRIVATE "${OT}")
  target_link_libraries(ot_world_read_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_world_read COMMAND ot_world_read_test "${ROOT}/ot/schema/1.62.4.2/fields.json")
  set_property(TEST ot_world_read APPEND PROPERTY LABELS "교통 차량과 트레일러 및 신호 상태를 합성 자료에서 복원")

  # Job target reader (core 0.70.0) on the fixture's memory images, against job_probe.py's readings.
  add_executable(ot_job_target_test "${OT}/job_target_test.cpp")
  target_include_directories(ot_job_target_test PRIVATE "${OT}")
  target_link_libraries(ot_job_target_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_job_target COMMAND ot_job_target_test "${ROOT}/ot/schema/1.62.4.2/fields.json" "${ROOT}/ot/test/job_target_fixture.json")
  set_property(TEST ot_job_target APPEND PROPERTY LABELS "배송 목표 위치 추출")

  # SDK gameplay events (P2-7): the core's copy of each event of the SDK header, the state's
  # window, and the module API tails between loaders 0.48.0/0.49.0 and cores 0.66.0/0.67.0.
  add_executable(ot_game_events_test "${OT}/game_events_test.cpp")
  target_include_directories(ot_game_events_test PRIVATE "${OT}" "${ROOT}/research/sdk/include")
  target_link_libraries(ot_game_events_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_game_events COMMAND ot_game_events_test)
  set_property(TEST ot_game_events APPEND PROPERTY LABELS "게임 이벤트의 JSON 변환" "구성요소 시험" REQ-ETS-GAME-FINE)

  add_executable(ot_overlay_test "${OT}/overlay_test.cpp")
  target_include_directories(ot_overlay_test PRIVATE "${OT}")
  add_test(NAME ot_overlay COMMAND ot_overlay_test)
  set_property(TEST ot_overlay APPEND PROPERTY LABELS "화면 표시용 좌표 변환과 동시 읽기")

  add_executable(ot_sampler_test "${OT}/thread_sampler_test.cpp" "${OT}/thread_sampler.cpp" "${OT}/stack_unwind.cpp" "${OT}/platform.cpp")
  target_compile_definitions(ot_sampler_test PRIVATE _WIN32_WINNT=0x0A00)
  target_include_directories(ot_sampler_test PRIVATE "${OT}" "${ROOT}/ot/vendor")
  target_link_libraries(ot_sampler_test PRIVATE bcrypt advapi32 dbghelp psapi)
  # Slow: only with ETS2_SLOW_TESTS=1 at test time (slow_test.cmake), else listed as skipped (S43).
  add_test(NAME ot_sampler COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:ot_sampler_test> -P "${CMAKE_CURRENT_SOURCE_DIR}/slow_test.cmake")
  set_property(TEST ot_sampler APPEND PROPERTY LABELS "스레드별 실행 시간 표본과 호출 스택 수집")
  set_tests_properties(ot_sampler PROPERTIES SKIP_REGULAR_EXPRESSION "ETS2 slow test skipped")

  # System images only: without arguments the test also maps the installed game.
  add_executable(ot_unwind_test "${OT}/stack_unwind_test.cpp" "${OT}/stack_unwind.cpp" "${OT}/platform.cpp")
  target_compile_definitions(ot_unwind_test PRIVATE _WIN32_WINNT=0x0A00)
  target_include_directories(ot_unwind_test PRIVATE "${OT}" "${ROOT}/ot/vendor")
  target_link_libraries(ot_unwind_test PRIVATE bcrypt advapi32 dbghelp psapi)
  file(TO_NATIVE_PATH "$ENV{SystemRoot}/System32" ot_system32)
  add_test(NAME ot_unwind COMMAND ot_unwind_test "${ot_system32}\\ntdll.dll" "${ot_system32}\\kernel32.dll"
    "${ot_system32}\\KernelBase.dll" "${ot_system32}\\d3d11.dll")
  set_property(TEST ot_unwind APPEND PROPERTY LABELS "Windows 호출 스택 복원 결과 비교")
endif()
