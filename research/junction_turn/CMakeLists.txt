# P2-4a low-speed junction turn study (README.md). No ROS: the repo's control headers
# (ros2/src/ets2_autonomy/src/control, read only) and the generated LCC MPC, compiled here from
# apps/control/matlab/lcc/generated as ros2/src/ets2_autonomy/CMakeLists.txt does. Build:
#   pixi run cmake -S research/junction_turn -B research/junction_turn/build -G Ninja -DCMAKE_BUILD_TYPE=Release
#   pixi run cmake --build research/junction_turn/build
cmake_minimum_required(VERSION 3.16)
project(junction_turn C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(nlohmann_json REQUIRED)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(AUTONOMY_SRC ${REPO}/ros2/src/ets2_autonomy/src)

# The generated lateral MPC with its own Embedded Coder support files (no ACC library here, so
# no symbol renaming is needed).
set(LCC_GENERATED ${REPO}/apps/control/matlab/lcc/generated)
add_library(jt_lcc_controller STATIC
  ${LCC_GENERATED}/LCC_Controller.cpp ${LCC_GENERATED}/LCC_Controller_data.cpp ${LCC_GENERATED}/rtGetInf.cpp
  ${LCC_GENERATED}/rtGetNaN.cpp ${LCC_GENERATED}/rt_nonfinite.cpp ${LCC_GENERATED}/coder_posix_time.c)
target_include_directories(jt_lcc_controller SYSTEM PUBLIC ${LCC_GENERATED})
if(MSVC)
  target_compile_options(jt_lcc_controller PRIVATE /bigobj /W0)
endif()

# The stack's compiled functions (ros2/src/ets2_autonomy/core_sources.cmake).
include(${REPO}/ros2/src/ets2_autonomy/core_sources.cmake)
ets2_autonomy_add_libraries(jt_autonomy_core)

add_executable(junction_sim junction_sim.cpp)
target_include_directories(junction_sim PRIVATE ${AUTONOMY_SRC})
target_link_libraries(junction_sim PRIVATE nlohmann_json::nlohmann_json jt_lcc_controller jt_autonomy_core)
if(MSVC)
  foreach(target jt_autonomy_core junction_sim)
    target_compile_options(${target} PRIVATE /W4 /utf-8 /external:anglebrackets /external:W0)
  endforeach()
endif()
