# A slow test (S43): runs EXE only when the environment variable ETS2_SLOW_TESTS is 1 at test time.
# Otherwise it prints the line the test's SKIP_REGULAR_EXPRESSION matches, so ctest lists it as
# skipped and the default run stays short. Usage (tests/CMakeLists.txt):
#   add_test(NAME x COMMAND ${CMAKE_COMMAND} -DEXE=$<TARGET_FILE:x_test> -P ${CMAKE_CURRENT_SOURCE_DIR}/slow_test.cmake)
#   set_tests_properties(x PROPERTIES SKIP_REGULAR_EXPRESSION "ETS2 slow test skipped")
if(NOT "$ENV{ETS2_SLOW_TESTS}" STREQUAL "1")
  message("ETS2 slow test skipped: set ETS2_SLOW_TESTS=1 to run it")
  return()
endif()
execute_process(COMMAND "${EXE}" RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "${EXE} failed (${result})")
endif()
