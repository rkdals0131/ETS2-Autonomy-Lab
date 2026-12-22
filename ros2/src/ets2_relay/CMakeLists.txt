cmake_minimum_required(VERSION 3.25)
project(ets2_relay LANGUAGES CXX)
# The relay is the ROS node itself (docs/23). Sources stay in bridge/windows.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ets2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(fastcdr REQUIRED)
find_package(nlohmann_json REQUIRED)
set(BRIDGE ${CMAKE_CURRENT_SOURCE_DIR}/../../../bridge)
# The sources the relay and its tests share, compiled once into static libraries.
add_library(relay_ros_endpoint STATIC ${BRIDGE}/windows/ros_endpoint.cpp)
target_link_libraries(relay_ros_endpoint PUBLIC rclcpp::rclcpp ${std_srvs_TARGETS} ${ets2_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS} fastcdr nlohmann_json::nlohmann_json)
add_library(relay_overlay_writer STATIC ${BRIDGE}/windows/overlay_writer.cpp)
target_link_libraries(relay_overlay_writer PUBLIC nlohmann_json::nlohmann_json ole32)
add_library(relay_messages STATIC ${BRIDGE}/windows/state_messages.cpp ${BRIDGE}/windows/image_messages.cpp)
target_link_libraries(relay_messages PUBLIC fastcdr nlohmann_json::nlohmann_json windowscodecs ole32)
foreach(target relay_ros_endpoint relay_overlay_writer relay_messages)
  target_include_directories(${target} PUBLIC ${BRIDGE}/common ${BRIDGE}/windows)
endforeach()
add_executable(ets2_relay
  ${BRIDGE}/windows/main.cpp ${BRIDGE}/windows/game_ipc.cpp
  ${BRIDGE}/windows/vehicle_profile.cpp ${BRIDGE}/windows/motion_sensors.cpp ${BRIDGE}/windows/state_source.cpp
  ${BRIDGE}/windows/render_capture.cpp ${BRIDGE}/windows/gpu_readback.cpp)
foreach(target ets2_relay relay_ros_endpoint relay_overlay_writer relay_messages)
  target_compile_features(${target} PRIVATE cxx_std_20)
  target_include_directories(${target} PRIVATE ${BRIDGE}/common)
  target_compile_definitions(${target} PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00)
  # Warnings apply to this project, not to the ROS and conda headers.
  target_compile_options(${target} PRIVATE /W4 /EHsc /utf-8 /permissive- /external:anglebrackets /external:W0)
endforeach()
target_link_libraries(ets2_relay PRIVATE relay_ros_endpoint relay_overlay_writer relay_messages
  rclcpp::rclcpp ${std_srvs_TARGETS} ${ets2_msgs_TARGETS} ${nav_msgs_TARGETS} ${visualization_msgs_TARGETS}
  fastcdr nlohmann_json::nlohmann_json windowscodecs ole32 d3d11 dxgi)
install(TARGETS ets2_relay DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)
  # Each test gets its own DDS domain on localhost (docs/03): pixi sets ROS_DOMAIN_ID=42 for the
  # relay and the stack, where a test publishing /ets2/drive/command or /ets2/overlay/path would
  # reach a running relay. run_test.py sets ENV for the test process and lists it in the log.
  ament_add_gtest(ros_endpoint_test test/ros_endpoint_test.cpp TIMEOUT 60 ENV ROS_DOMAIN_ID=61)
  target_compile_features(ros_endpoint_test PRIVATE cxx_std_20)
  target_include_directories(ros_endpoint_test PRIVATE ${BRIDGE}/common ${BRIDGE}/windows)
  # The test refuses to run in any other domain than this one.
  target_compile_definitions(ros_endpoint_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00 ETS2_TEST_ROS_DOMAIN="61")
  target_compile_options(ros_endpoint_test PRIVATE /EHsc /utf-8 /permissive- /external:anglebrackets /external:W0)
  target_link_libraries(ros_endpoint_test relay_ros_endpoint rclcpp::rclcpp ${std_srvs_TARGETS} ${ets2_msgs_TARGETS} ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${visualization_msgs_TARGETS}
    fastcdr nlohmann_json::nlohmann_json)
  # HUD path transform and OT_Overlay writes, without the game or ROS.
  ament_add_gtest(overlay_writer_test test/overlay_writer_test.cpp TIMEOUT 60 ENV ROS_DOMAIN_ID=62)
  target_compile_features(overlay_writer_test PRIVATE cxx_std_20)
  target_include_directories(overlay_writer_test PRIVATE ${BRIDGE}/common ${BRIDGE}/windows)
  target_compile_definitions(overlay_writer_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00)
  target_compile_options(overlay_writer_test PRIVATE /W4 /EHsc /utf-8 /permissive- /external:anglebrackets /external:W0)
  target_link_libraries(overlay_writer_test relay_overlay_writer nlohmann_json::nlohmann_json ole32)
  # The sensor pipeline's hand-off queue, without the game or ROS.
  ament_add_gtest(relay_workers_test test/relay_workers_test.cpp TIMEOUT 60 ENV ROS_DOMAIN_ID=64)
  target_compile_features(relay_workers_test PRIVATE cxx_std_20)
  target_compile_definitions(relay_workers_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00)
  target_compile_options(relay_workers_test PRIVATE /W4 /EHsc /utf-8 /permissive- /external:anglebrackets /external:W0)
  target_link_libraries(relay_workers_test relay_messages)
  # The hand-written serializers against the generated types of every topic they fill.
  foreach(package sensor_msgs geometry_msgs tf2_msgs rosgraph_msgs diagnostic_msgs vision_msgs)
    find_package(${package} REQUIRED)
  endforeach()
  # The preview JPEG is decoded with libjpeg-turbo, a decoder independent of the WIC encoder.
  find_package(libjpeg-turbo CONFIG REQUIRED)
  ament_add_gtest(messages_test test/messages_test.cpp ${BRIDGE}/windows/vehicle_profile.cpp TIMEOUT 60 ENV ROS_DOMAIN_ID=63)
  target_compile_features(messages_test PRIVATE cxx_std_20)
  # The core's job target reader (header-only) and its fixture: the core's JSON into JobTarget.
  set(OT ${BRIDGE}/../ot)
  target_include_directories(messages_test PRIVATE ${BRIDGE}/common ${BRIDGE}/windows ${OT}/native)
  target_compile_definitions(messages_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00
    ETS2_VOLVO_8X4="${OT}/test/truck_config_volvo_fh_2024_8x4.json"
    ETS2_JOB_FIXTURE="${OT}/test/job_target_fixture.json" ETS2_OT_SCHEMA="${OT}/schema/1.62.4.2/fields.json")
  target_compile_options(messages_test PRIVATE /W4 /EHsc /utf-8 /permissive- /external:anglebrackets /external:W0)
  target_link_libraries(messages_test relay_messages rclcpp::rclcpp ${ets2_msgs_TARGETS} ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${visualization_msgs_TARGETS}
    ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${tf2_msgs_TARGETS} ${rosgraph_msgs_TARGETS} ${diagnostic_msgs_TARGETS} ${vision_msgs_TARGETS}
    fastcdr nlohmann_json::nlohmann_json windowscodecs ole32 libjpeg-turbo::turbojpeg)
endif()
ament_package()
