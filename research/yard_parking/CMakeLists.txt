# P2-11a yard parking and coupling prototype (README.md). No ROS: reads the repo's steering loop header
# (ros2/src/ets2_autonomy/src/control/virtual_eps.hpp, read only). Build:
#   pixi run cmake -S research/yard_parking -B research/yard_parking/build/sim -G Ninja -DCMAKE_BUILD_TYPE=Release
#   pixi run cmake --build research/yard_parking/build/sim
cmake_minimum_required(VERSION 3.16)
project(yard_parking CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(nlohmann_json REQUIRED)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
# The stack's compiled functions (ros2/src/ets2_autonomy/core_sources.cmake).
include(${REPO}/ros2/src/ets2_autonomy/core_sources.cmake)
ets2_autonomy_add_libraries(yp_autonomy_core)
add_executable(yard_sim yard_sim.cpp)
target_include_directories(yard_sim PRIVATE ${REPO}/ros2/src/ets2_autonomy/src)
target_link_libraries(yard_sim PRIVATE nlohmann_json::nlohmann_json yp_autonomy_core)
if(MSVC)
  foreach(target yp_autonomy_core yard_sim)
    target_compile_options(${target} PRIVATE /W4 /utf-8 /O2 /external:anglebrackets /external:W0)
  endforeach()
endif()

# S40 mass test (mass_test.py, report/mass_test.md): the stack's yard headers in closed loop on every
# company yard. STACK_SRC is the headers' folder; the mass test builds against a snapshot of commit ebc3d3d
# (git archive ebc3d3d ros2/src/ets2_autonomy/src | tar -x -C <folder>) while the headers change:
#   pixi run cmake -S research/yard_parking -B research/yard_parking/build-s40 -G Ninja -DCMAKE_BUILD_TYPE=Release -DSTACK_SRC=<folder>/ros2/src/ets2_autonomy/src
#   pixi run cmake --build research/yard_parking/build-s40 -j 2 --target mass_yard
# A snapshot of a commit with ros2/src/ets2_autonomy/core_sources.cmake archives ros2/src/ets2_autonomy and
# apps/control/matlab/acc/generated instead, for its compiled functions; one without that file is header-only.
set(STACK_SRC ${REPO}/ros2/src/ets2_autonomy/src CACHE PATH "Folder with control/ and planning/ headers for mass_yard")
get_filename_component(stack_src_real ${STACK_SRC} REALPATH)
get_filename_component(repo_src_real ${REPO}/ros2/src/ets2_autonomy/src REALPATH)
set(mass_yard_core)
if(stack_src_real STREQUAL repo_src_real)
  set(mass_yard_core yp_autonomy_core)
elseif(EXISTS ${STACK_SRC}/../core_sources.cmake)
  include(${STACK_SRC}/../core_sources.cmake)
  ets2_autonomy_add_libraries(yp_stack_core)
  set(mass_yard_core yp_stack_core)
  if(MSVC)
    target_compile_options(yp_stack_core PRIVATE /W4 /utf-8 /O2 /external:anglebrackets /external:W0)
  endif()
endif()
add_executable(mass_yard mass_yard.cpp)
target_include_directories(mass_yard PRIVATE ${STACK_SRC})
target_link_libraries(mass_yard PRIVATE nlohmann_json::nlohmann_json ${mass_yard_core})
if(MSVC)
  target_compile_options(mass_yard PRIVATE /W4 /utf-8 /O2 /external:anglebrackets /external:W0)
endif()
