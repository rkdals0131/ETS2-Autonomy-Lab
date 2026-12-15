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

add_executable(topics_test topics_test.cpp)
target_include_directories(topics_test PRIVATE "${ROOT}/bridge/common")
add_test(NAME topics COMMAND topics_test "${ROOT}/ros2/src/ets2_msgs/package.xml")

add_executable(motion_sensors_test motion_sensors_test.cpp "${ROOT}/bridge/windows/motion_sensors.cpp")
target_include_directories(motion_sensors_test PRIVATE "${ROOT}/bridge/windows")
target_link_libraries(motion_sensors_test PRIVATE nlohmann_json::nlohmann_json)
add_test(NAME motion_sensors COMMAND motion_sensors_test)

# The stack's compiled functions (ros2/src/ets2_autonomy/core_sources.cmake) for the tests on its headers.
include("${ROOT}/ros2/src/ets2_autonomy/core_sources.cmake")
ets2_autonomy_add_libraries(portable_autonomy_core)

# Junction turn path (P2-4b, docs/36): synthetic turns, and the P2-4a study's real turns when its
# git-ignored research/junction_turn/lanes/ is present (skipped otherwise).
add_executable(junction_path_test junction_path_test.cpp)
target_link_libraries(junction_path_test PRIVATE portable_autonomy_core)
add_test(NAME junction_path COMMAND junction_path_test "${ROOT}/research/junction_turn")

# Yard trajectory, planner and follower (S34, docs/42 C5/C6): trajectory rules and the rig model; a
# synthetic C6 yard closed loop (fixtures/yard_synthetic.json). The study's seven yards
# (research/yard_parking/out/scen, git-ignored) run only by hand: yard_parking_test --study research/yard_parking.
add_executable(trajectory_test trajectory_test.cpp)
target_link_libraries(trajectory_test PRIVATE portable_autonomy_core)
add_test(NAME trajectory COMMAND trajectory_test)
add_executable(yard_parking_test yard_parking_test.cpp)
target_link_libraries(yard_parking_test PRIVATE portable_autonomy_core)
add_test(NAME yard_parking COMMAND yard_parking_test --fixture "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/yard_synthetic.json")
set_property(TEST yard_parking APPEND PROPERTY LABELS "합성 주차장에서 경로 생성과 후진 주차" "통합 시험" REQ-ETS-PARK REQ-ETS-PRECISION REQ-ETS-HITCH REQ-ETS-OBSTACLE REQ-ETS-REPLAN)
# Yard library, maneuver executor and yard session (S38, docs/42 C8): unit tests and closed loops on
# fixtures/yard_library (couple -> exit, park easy/medium/hard -> drop -> delivered, skips, the driver, a
# failing plan, not delivered) over the shared plant tests/rig_plant.hpp. A folder of real C6 files runs
# only by hand: yard_session_test --study <dir>.
add_executable(yard_session_test yard_session_test.cpp)
target_link_libraries(yard_session_test PRIVATE portable_autonomy_core)
add_test(NAME yard_session COMMAND yard_session_test --fixtures "${CMAKE_CURRENT_SOURCE_DIR}/fixtures" --work "${CMAKE_CURRENT_BINARY_DIR}")
set_property(TEST yard_session APPEND PROPERTY LABELS "주차면 탐색과 주차 및 체결 동작" "통합 시험" REQ-ETS-BAY REQ-ETS-DIRECTION REQ-ETS-ATTACH)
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

  # The first uniform ring slice hook relocates test/je (1.62.3.3 0x2ED90E), with the vendored SafetyHook.
  enable_language(C)
  add_library(ot_test_safetyhook STATIC "${ROOT}/ot/vendor/safetyhook/safetyhook.cpp" "${ROOT}/ot/vendor/safetyhook/Zydis.c")
  target_include_directories(ot_test_safetyhook PUBLIC "${ROOT}/ot/vendor/safetyhook")
  target_compile_options(ot_test_safetyhook PRIVATE /W0)
  add_executable(ot_slice_hook_test "${OT}/slice_hook_test.cpp")
  target_include_directories(ot_slice_hook_test PRIVATE "${OT}")
  target_link_libraries(ot_slice_hook_test PRIVATE ot_test_safetyhook)
  add_test(NAME ot_slice_hook COMMAND ot_slice_hook_test)

  add_executable(ot_proxy_gate_test "${OT}/proxy_gate_test.cpp" "${OT}/proxy_gate.cpp")
  target_include_directories(ot_proxy_gate_test PRIVATE "${OT}")
  add_test(NAME ot_proxy_gate COMMAND ot_proxy_gate_test)

  # When the camera rig rests its sensor views (docs/28 §11.23-11.24).
  add_executable(ot_sensor_rest_test "${OT}/sensor_rest_test.cpp")
  target_include_directories(ot_sensor_rest_test PRIVATE "${OT}")
  add_test(NAME ot_sensor_rest COMMAND ot_sensor_rest_test)

  # AI trailers, semaphores, publish caps and the state slot (docs/34) on a synthetic memory image.
  add_executable(ot_world_read_test world_read_test.cpp)
  target_include_directories(ot_world_read_test PRIVATE "${OT}")
  target_link_libraries(ot_world_read_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_world_read COMMAND ot_world_read_test "${ROOT}/ot/schema/1.62.3.3/fields.json")

  # Job target reader (core 0.70.0) on the fixture's memory images, against job_probe.py's readings.
  add_executable(ot_job_target_test "${OT}/job_target_test.cpp")
  target_include_directories(ot_job_target_test PRIVATE "${OT}")
  target_link_libraries(ot_job_target_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_job_target COMMAND ot_job_target_test "${ROOT}/ot/schema/1.62.3.3/fields.json" "${ROOT}/ot/test/job_target_fixture.json")

  # SDK gameplay events (P2-7): the core's copy of each event of the SDK header, the state's
  # window, and the module API tails between loaders 0.48.0/0.49.0 and cores 0.66.0/0.67.0.
  add_executable(ot_game_events_test "${OT}/game_events_test.cpp")
  target_include_directories(ot_game_events_test PRIVATE "${OT}" "${ROOT}/research/sdk/include")
  target_link_libraries(ot_game_events_test PRIVATE nlohmann_json::nlohmann_json)
  add_test(NAME ot_game_events COMMAND ot_game_events_test)

  add_executable(ot_overlay_test "${OT}/overlay_test.cpp")
  target_include_directories(ot_overlay_test PRIVATE "${OT}")
  add_test(NAME ot_overlay COMMAND ot_overlay_test)

  add_executable(ot_sampler_test "${OT}/thread_sampler_test.cpp" "${OT}/thread_sampler.cpp" "${OT}/stack_unwind.cpp" "${OT}/platform.cpp")
  target_compile_definitions(ot_sampler_test PRIVATE _WIN32_WINNT=0x0A00)
  target_include_directories(ot_sampler_test PRIVATE "${OT}" "${ROOT}/ot/vendor")
  target_link_libraries(ot_sampler_test PRIVATE bcrypt advapi32 dbghelp psapi)
  # Slow: only with ETS2_SLOW_TESTS=1 at test time (slow_test.cmake), else listed as skipped (S43).
  add_test(NAME ot_sampler COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:ot_sampler_test> -P "${CMAKE_CURRENT_SOURCE_DIR}/slow_test.cmake")
  set_tests_properties(ot_sampler PROPERTIES SKIP_REGULAR_EXPRESSION "ETS2 slow test skipped")

  # System images only: without arguments the test also maps the installed game.
  add_executable(ot_unwind_test "${OT}/stack_unwind_test.cpp" "${OT}/stack_unwind.cpp" "${OT}/platform.cpp")
  target_compile_definitions(ot_unwind_test PRIVATE _WIN32_WINNT=0x0A00)
  target_include_directories(ot_unwind_test PRIVATE "${OT}" "${ROOT}/ot/vendor")
  target_link_libraries(ot_unwind_test PRIVATE bcrypt advapi32 dbghelp psapi)
  file(TO_NATIVE_PATH "$ENV{SystemRoot}/System32" ot_system32)
  add_test(NAME ot_unwind COMMAND ot_unwind_test "${ot_system32}\\ntdll.dll" "${ot_system32}\\kernel32.dll"
    "${ot_system32}\\KernelBase.dll" "${ot_system32}\\d3d11.dll")
endif()
