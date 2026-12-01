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
add_executable(yard_sim yard_sim.cpp)
target_include_directories(yard_sim PRIVATE ${REPO}/ros2/src/ets2_autonomy/src)
target_link_libraries(yard_sim PRIVATE nlohmann_json::nlohmann_json)
if(MSVC)
  target_compile_options(yard_sim PRIVATE /W4 /utf-8 /O2 /external:anglebrackets /external:W0)
endif()
