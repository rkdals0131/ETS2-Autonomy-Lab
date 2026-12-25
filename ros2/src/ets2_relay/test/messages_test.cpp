/// 검증 수준: 구성요소 시험
/// @covers ../../../../bridge/windows/messages.hpp
/// @covers ../../../../bridge/windows/state_messages.cpp
/// @covers ../../../../bridge/windows/vehicle_profile.cpp
// The relay's hand-written XCDRv1 against the generated message types (docs/23): each buffer
// from the real serializers must deserialize with rclcpp::Serialization into the type its
// topic names, carry the fixture's values field by field, and be exactly as long as the
// generated type serializes those values. Changing a .msg without the serializer fails here.
#include "windows_support.hpp"
#include "messages.hpp"
#include "ros_cdr.hpp"
#include "telemetry.hpp"
#include <gtest/gtest.h>
#include <turbojpeg.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/frame_exposure.hpp>
#include <ets2_msgs/msg/frame_info.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <ets2_msgs/msg/job_info.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <ets2_msgs/msg/vehicle_status.hpp>
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <wincodec.h>
#include <wrl/client.h>
#include <array>
#include <cstring>
#include <fstream>
#include <map>
#include <numbers>
#include "game_ipc.hpp"
#include "vehicle_profile.hpp"
#include "job_target.hpp" // ot/native: the core's reader and its state JSON

using bridge::json;
using bridge::V;

namespace {
// exact_length false: messages whose sequences are all empty, for which the generated type's
// serializer reports a longer buffer than it writes (its content matches the relay's bytes; seen
// 2026-11-30 with rmw_fastrtps on Jazzy), so only the fields are compared. The same holds for
// some empty sequences among filled ones (TrafficState 0.11.0 without paths or junction slots:
// 8-20 bytes more, measured 2026-12-05; exact once every sequence has an element).
template<class T> T decode(const bridge::Packet& packet,const std::string& topic,bool exact_length=true) {
    const json* found=nullptr;int count=0;
    for(const auto& message:packet.meta.at("messages")) if(message.at("topic")==topic) {found=&message;++count;}
    EXPECT_EQ(count,1)<<topic;
    if(!found) throw std::runtime_error("The relay did not produce "+topic);
    const auto topics=bridge::topics();
    const auto entry=std::find_if(topics.begin(),topics.end(),[&](const auto& t){return t.name==topic;});
    EXPECT_NE(entry,topics.end())<<topic;
    if(entry!=topics.end()) EXPECT_EQ(entry->type,rosidl_generator_traits::name<T>())<<topic;
    const auto offset=found->at("offset").get<size_t>(),length=found->at("length").get<size_t>();
    rclcpp::SerializedMessage serialized(length);
    auto& raw=serialized.get_rcl_serialized_message();
    std::memcpy(raw.buffer,packet.data.data()+offset,length);raw.buffer_length=length;
    T message;rclcpp::Serialization<T> serialization;
    serialization.deserialize_message(&serialized,&message); // throws on a short buffer
    // A buffer with fields the type lacks (or the reverse) differs in length.
    rclcpp::SerializedMessage again;serialization.serialize_message(&message,&again);
    if(exact_length) EXPECT_EQ(again.size(),length)<<topic<<": the relay's bytes and the generated type disagree";
    return message;
}
json channel(json value) {return {{"available",true},{"value",std::move(value)}};}
void expect_stamp(const builtin_interfaces::msg::Time& stamp,uint64_t us) {EXPECT_EQ(stamp.sec,int32_t(us/1000000));EXPECT_EQ(stamp.nanosec,uint32_t(us%1000000*1000));}
void expect_vector(const geometry_msgs::msg::Vector3& v,V expected) {EXPECT_DOUBLE_EQ(v.x,expected[0]);EXPECT_DOUBLE_EQ(v.y,expected[1]);EXPECT_DOUBLE_EQ(v.z,expected[2]);}
void expect_point(const geometry_msgs::msg::Point& v,V expected) {EXPECT_DOUBLE_EQ(v.x,expected[0]);EXPECT_DOUBLE_EQ(v.y,expected[1]);EXPECT_DOUBLE_EQ(v.z,expected[2]);}
void expect_quaternion(const geometry_msgs::msg::Quaternion& q,bridge::Q expected) {
    EXPECT_DOUBLE_EQ(q.x,expected[0]);EXPECT_DOUBLE_EQ(q.y,expected[1]);EXPECT_DOUBLE_EQ(q.z,expected[2]);EXPECT_DOUBLE_EQ(q.w,expected[3]);
}
constexpr uint64_t us=5250123;
const V base{.1,-.5,2};
// One SDK frame with every field the relay reads, each with its own value.
json telemetry() {
    json sdk={{"truck.speed",channel(12.5)},{"truck.engine.rpm",channel(1350.0)},
        {"truck.input.steering",channel(.125)},{"truck.input.throttle",channel(.375)},{"truck.input.brake",channel(.0625)},
        {"truck.effective.steering",channel(.25)},{"truck.effective.throttle",channel(.5)},{"truck.effective.brake",channel(.75)},
        {"truck.local.velocity.linear",channel({1.0,2.0,3.0})},{"truck.local.velocity.angular",channel({.01,.02,.03})},
        {"truck.local.acceleration.linear",channel({.4,.5,.6})},
        {"truck.engine.gear",channel(7)},{"truck.displayed.gear",{{"available",false}}},
        {"truck.effective.clutch",channel(.1)},{"truck.cruise_control",channel(22.0)},{"truck.oil.temperature",channel(90.5)},
        {"truck.oil.pressure",channel(60.25)},{"truck.water.temperature",channel(85.75)},{"truck.battery.voltage",channel(24.5)},
        {"truck.fuel.amount",channel(400.0)},{"truck.fuel.consumption.average",channel(.31)},{"truck.adblue",channel(55.0)},
        {"truck.brake.air.pressure",channel(120.5)},{"truck.brake.temperature",channel(40.25)},
        {"truck.brake.retarder",channel(2)},{"truck.brake.motor",channel(true)},{"truck.brake.parking",channel(false)},
        {"truck.lift_axle",channel(true)},{"truck.lblinker",channel(true)},{"truck.rblinker",channel(false)},
        {"truck.navigation.speed.limit",channel(25.0)},{"trailer.0.connected",channel(true)},
        {"trailer.0.world.placement",channel({{"position_m",{100.0,2.0,-200.0}},{"euler_rotations",{.25,0.0,0.0}}})}};
    json drive={{"available",true},{"permitted",true},{"profile_supported",false},{"armed",true},{"active",false},
        {"reason","armed"},{"owner","acc"},{"epoch",3},{"sequence",44},{"deadline_ms",123456},{"command_window_ms",200},
        {"steering",.1},{"throttle",.2},{"brake",.3},{"manual_steering",.4},{"manual_throttle",.5},{"manual_brake",.6},
        {"error","none"},{"axes",6},{"independent_axes",true},{"auxiliary_brakes",true},{"retarder",3},{"engine_brake",true}};
    json drivetrain={{"available",true},{"engine_speed_radps",141.0},{"engine_torque_nm",1500.0},{"output_shaft_speed_radps",20.5},
        {"output_torque_nm",9000.0},{"gear_ratio",6.9},{"retarder_level",.3},{"engine_brake",.2},
        {"wheel_brake_torque_nm",{10.0,20.0,30.0,40.0}},{"trailer_wheel_brake_torque_nm",{5.0,6.0}}};
    json traffic={{"available",true},{"vehicles",{
        // Core 0.72.0: the turn signals on (3: both, hazard lights); a value of the wrong shape is unknown.
        {{"id",11},{"x",1.0},{"y",2.0},{"yaw",.3},{"speed_mps",4.0},{"length_m",12.0},{"width_m",2.5},{"z",.5},{"height_m",3.0},{"blinker",3}},
        {{"id",12},{"x",5.0},{"y",6.0},{"yaw",.7},{"speed_mps",8.0},{"length_m",4.5},{"width_m",1.8},{"blinker","left"}}, // a core before 0.47.1: no heights
        // Core 0.65.0: acceleration (null: unknown), towing, names; a trailer as its own entry.
        {{"id",13},{"x",9.0},{"y",1.0},{"yaw",.1},{"speed_mps",20.0},{"length_m",6.1},{"width_m",2.5},{"z",.4},{"height_m",3.9},
         {"accel_mps2",-1.25},{"towed_by",0},{"model","traffic.volvo.fh_2024.gt_4x2"},{"kind","truck_semi"},{"blinker",1},
         // Core 0.69.0: the AI intent. A road lane, two prefab parts (the second with both node uids),
         // a row of the wrong shape (left out); a left span and an open right span; two slots.
         {"path",{{"progress_m",nullptr},
                  {"segments",{{1,89.606,256,-1,-1,-1,-1},{2,1.931,uint64_t{0x0530b9f278c80001},3,-1,4,4},
                               {2,21.159,uint64_t{0x0530b9f278c80001},-1,1,0,3,uint64_t{0x0530b9f221480000},uint64_t{0x0521207fd3280002}},{2,"bad"}}},
                  {"blinkers",{{1,93.537,103.537},{2,125.026,nullptr}}},{"slots",{{2,3},{2,17}}}}}},
        {{"id",14},{"x",-.8},{"y",1.0},{"yaw",.1},{"speed_mps",19.5},{"length_m",13.6},{"width_m",2.6},{"z",.3},{"height_m",3.6},
         {"accel_mps2",nullptr},{"towed_by",13},{"model",""},{"kind","trailer"}}}},
        {"error","trailer owner is not the towing actor"},
        // Core 0.72.0: junction conflict slots. Junction 1 and entry rows 1 (of junction 1) and 2
        // (wrong shape) are left out; row 0 waits for row 3, which becomes row 1.
        {"slots_available",true},
        {"junctions",{{uint64_t{0x0530b9f278c80001},3,3},{1,"bad"},{0x7000,-1,1}}},
        {"slot_entries",{{0,0,11,1,13,1,3,0,2,1,4.0,1.25,3.5,0x30001,0x30001,7.75,1},
                         {1,0,1,1,12,1,-1,0,0,0,1.0,1.0,1.0,0,0,0.0,0},
                         {0,1,"x"},
                         {0,2,13,2,0,2,-1,0,0,0,-3.0,nullptr,nullptr,uint64_t{0x80000000},uint64_t{0x80030002},0.0,8},
                         {2,0,21,1,99,3,1,0,0,0,30.0,6.0,8.0,0,0x20000,0.0,0}}}};
    json semaphores={{"available",true},{"phase","sdk_frame_end"},{"error","traffic light state outside 0/1/2/4/8/32"},{"items",{
        {{"prefab_uid",uint64_t{0x057be2c3c76b0001}},{"number",1},{"type_raw",3},{"kind",1},{"x",11.5},{"y",-2.0},{"z",32.9},{"yaw",1.57},
         {"state",8},{"time_remaining_s",5.899},{"green_s",16.0},{"amber_s",3.0},{"red_s",24.0},{"red_amber_s",0.0},{"cycle_s",43.0},{"offset_s",22.0},
         {"sleep_from_min",1410},{"sleep_to_min",270}},
        {{"prefab_uid",0},{"number",0},{"type_raw",0},{"kind",2},{"x",300.0},{"y",-40.0},{"z",30.0},{"yaw",-.5},
         {"state",1},{"time_remaining_s",nullptr},{"green_s",nullptr},{"amber_s",nullptr},{"red_s",nullptr},{"red_amber_s",nullptr},{"cycle_s",nullptr},
         {"offset_s",nullptr},{"sleep_from_min",-1},{"sleep_to_min",-1}}}}};
    json vehicle={{"available",true},{"pose_physics",{{"position_m",{10.0,1.0,-20.0}},{"quaternion_wxyz",{std::cos(.2),0.0,std::sin(.2),0.0}}}}};
    return {{"frame_id",1234},{"paused",false},{"render_time_us",7000001},{"simulation_time_us",6000002},{"paused_simulation_time_us",us},
        {"timer_flags",0},{"truck_generation",1},{"sdk",sdk},{"drive",drive},
        {"engine",{{"vehicle",vehicle},{"drivetrain",drivetrain},{"traffic",traffic},{"semaphores",semaphores}}}};
}
}

/// @brief 차량 상태 메시지를 ROS 생성 타입으로 역직렬화해 필드 대조
TEST(Messages,StateMessagesMatchTheGeneratedTypes) {
    const auto state=telemetry();
    const auto packet=bridge::state_messages(state,"session",base,true);

    expect_stamp(decode<rosgraph_msgs::msg::Clock>(packet,"/clock").clock,us);

    const auto vehicle=decode<ets2_msgs::msg::VehicleState>(packet,"/ets2/vehicle/state");
    expect_stamp(vehicle.header.stamp,us);EXPECT_EQ(vehicle.header.frame_id,"base_link");
    EXPECT_EQ(vehicle.sdk_frame,1234u);EXPECT_FALSE(vehicle.paused);
    EXPECT_EQ(vehicle.render_time_us,7000001u);EXPECT_EQ(vehicle.simulation_time_us,6000002u);EXPECT_EQ(vehicle.paused_simulation_time_us,us);
    EXPECT_EQ(vehicle.speed_mps,12.5);EXPECT_EQ(vehicle.engine_rpm,1350);
    EXPECT_EQ(vehicle.steering,.125);EXPECT_EQ(vehicle.throttle,.375);EXPECT_EQ(vehicle.brake,.0625);
    const auto linear=bridge::vector_channel(state,"truck.local.velocity.linear");
    const auto angular=bridge::angular_vector_channel(state,"truck.local.velocity.angular");
    const auto acceleration=bridge::vector_channel(state,"truck.local.acceleration.linear");
    for(size_t i=0;i<3;++i) {
        EXPECT_DOUBLE_EQ(vehicle.velocity_base_mps[i],linear[i]);EXPECT_DOUBLE_EQ(vehicle.angular_velocity_base_radps[i],angular[i]);
        EXPECT_DOUBLE_EQ(vehicle.acceleration_base_mps2[i],acceleration[i]);
    }
    EXPECT_DOUBLE_EQ(vehicle.velocity_base_mps[0],-3); // SCS -Z (forward) is base_link x

    const auto actuation=decode<ets2_msgs::msg::ActuationState>(packet,"/ets2/vehicle/actuation");
    expect_stamp(actuation.header.stamp,us);EXPECT_EQ(actuation.sdk_frame,1234u);
    EXPECT_EQ(actuation.steering_input,.125);EXPECT_EQ(actuation.throttle_input,.375);EXPECT_EQ(actuation.brake_input,.0625);
    EXPECT_EQ(actuation.steering_applied,.25);EXPECT_EQ(actuation.throttle_applied,.5);EXPECT_EQ(actuation.brake_applied,.75);
    EXPECT_TRUE(actuation.engine_gear_available);EXPECT_EQ(actuation.engine_gear,7);
    EXPECT_FALSE(actuation.displayed_gear_available);EXPECT_EQ(actuation.displayed_gear,0);

    const auto powertrain=decode<ets2_msgs::msg::PowertrainState>(packet,"/ets2/vehicle/powertrain");
    expect_stamp(powertrain.header.stamp,us);EXPECT_EQ(powertrain.sdk_frame,1234u);
    EXPECT_EQ(powertrain.engine_rpm,1350);EXPECT_EQ(powertrain.clutch_applied,.1);EXPECT_EQ(powertrain.cruise_control_mps,22);
    EXPECT_EQ(powertrain.oil_temperature_c,90.5);EXPECT_EQ(powertrain.oil_pressure_psi,60.25);EXPECT_EQ(powertrain.water_temperature_c,85.75);
    EXPECT_EQ(powertrain.battery_voltage_v,24.5);EXPECT_EQ(powertrain.fuel_l,400);EXPECT_EQ(powertrain.fuel_consumption_average_lpkm,.31);
    EXPECT_EQ(powertrain.adblue_l,55);EXPECT_EQ(powertrain.air_pressure_psi,120.5);EXPECT_EQ(powertrain.brake_temperature_c,40.25);
    EXPECT_EQ(powertrain.retarder_step,2u);EXPECT_TRUE(powertrain.engine_brake_active);EXPECT_FALSE(powertrain.parking_brake);
    EXPECT_TRUE(powertrain.lift_axle_raised);EXPECT_TRUE(powertrain.turn_signal_left);EXPECT_FALSE(powertrain.turn_signal_right);
    EXPECT_TRUE(powertrain.drivetrain_available);
    EXPECT_EQ(powertrain.engine_speed_radps,141);EXPECT_EQ(powertrain.engine_torque_nm,1500);EXPECT_EQ(powertrain.output_shaft_speed_radps,20.5);
    EXPECT_EQ(powertrain.output_torque_nm,9000);EXPECT_EQ(powertrain.gear_ratio,6.9);EXPECT_EQ(powertrain.retarder_level,.3);
    EXPECT_EQ(powertrain.engine_brake_level,.2);
    EXPECT_EQ(powertrain.wheel_brake_torque_nm,(std::vector<double>{10,20,30,40}));
    EXPECT_EQ(powertrain.trailer_wheel_brake_torque_nm,(std::vector<double>{5,6}));
    EXPECT_EQ(powertrain.speed_limit_mps,25);

    const auto drive=decode<ets2_msgs::msg::DriveState>(packet,"/ets2/drive/state");
    expect_stamp(drive.header.stamp,us);EXPECT_EQ(drive.sdk_frame,1234u);
    EXPECT_TRUE(drive.available);EXPECT_TRUE(drive.permitted);EXPECT_FALSE(drive.profile_supported);EXPECT_TRUE(drive.armed);EXPECT_FALSE(drive.active);
    EXPECT_EQ(drive.reason,"armed");EXPECT_EQ(drive.owner,"acc");
    EXPECT_EQ(drive.epoch,3u);EXPECT_EQ(drive.sequence,44u);EXPECT_EQ(drive.deadline_ms,123456u);EXPECT_EQ(drive.command_window_ms,200u);
    EXPECT_FLOAT_EQ(drive.steering_command,.1f);EXPECT_FLOAT_EQ(drive.throttle_command,.2f);EXPECT_FLOAT_EQ(drive.brake_command,.3f);
    EXPECT_FLOAT_EQ(drive.steering_manual,.4f);EXPECT_FLOAT_EQ(drive.throttle_manual,.5f);EXPECT_FLOAT_EQ(drive.brake_manual,.6f);
    EXPECT_EQ(drive.steering_applied,.25);EXPECT_EQ(drive.throttle_applied,.5);EXPECT_EQ(drive.brake_applied,.75);
    EXPECT_EQ(drive.error,"none");EXPECT_EQ(drive.axes,6);EXPECT_TRUE(drive.independent_axes);
    EXPECT_TRUE(drive.auxiliary_brakes);EXPECT_EQ(drive.retarder_command,3);EXPECT_TRUE(drive.engine_brake_command);

    const auto trailer=decode<geometry_msgs::msg::PoseStamped>(packet,"/ets2/ground_truth/trailer/pose");
    EXPECT_EQ(trailer.header.frame_id,"world");expect_point(trailer.pose.position,{100,200,2});
    const auto yaw=.25*2*std::numbers::pi+std::numbers::pi/2;
    expect_quaternion(trailer.pose.orientation,{0,0,std::sin(yaw/2),std::cos(yaw/2)});

    const auto& p=state.at("engine").at("vehicle").at("pose_physics");
    const auto ego_pose=bridge::world_base_pose(p.at("position_m").get<V>(),bridge::from_quat(p.at("quaternion_wxyz").get<bridge::Q>()),base);
    const auto ego=decode<geometry_msgs::msg::PoseStamped>(packet,"/ets2/ground_truth/ego/pose");
    expect_stamp(ego.header.stamp,us);EXPECT_EQ(ego.header.frame_id,"world");
    expect_point(ego.pose.position,ego_pose.position);expect_quaternion(ego.pose.orientation,bridge::quaternion(ego_pose.rotation));
    const auto tf=decode<tf2_msgs::msg::TFMessage>(packet,"/tf");
    ASSERT_EQ(tf.transforms.size(),2u);
    EXPECT_EQ(tf.transforms[0].child_frame_id,"gt/base_link");EXPECT_EQ(tf.transforms[1].child_frame_id,"base_link");
    for(const auto& t:tf.transforms) {
        expect_stamp(t.header.stamp,us);EXPECT_EQ(t.header.frame_id,"world");
        expect_vector(t.transform.translation,ego_pose.position);expect_quaternion(t.transform.rotation,bridge::quaternion(ego_pose.rotation));
    }
    EXPECT_EQ(decode<tf2_msgs::msg::TFMessage>(bridge::state_messages(state,"session",base,false),"/tf").transforms.size(),1u);

    const auto traffic=decode<ets2_msgs::msg::TrafficState>(packet,"/ets2/ground_truth/traffic");
    expect_stamp(traffic.header.stamp,us);EXPECT_EQ(traffic.header.frame_id,"world");EXPECT_EQ(traffic.sdk_frame,1234u);
    EXPECT_TRUE(traffic.available);EXPECT_EQ(traffic.error,"trailer owner is not the towing actor");
    EXPECT_EQ(traffic.id,(std::vector<uint64_t>{11,12,13,14}));EXPECT_EQ(traffic.x,(std::vector<double>{1,5,9,-.8}));EXPECT_EQ(traffic.y,(std::vector<double>{2,6,1,1}));
    EXPECT_EQ(traffic.yaw,(std::vector<double>{.3,.7,.1,.1}));EXPECT_EQ(traffic.speed_mps,(std::vector<double>{4,8,20,19.5}));
    EXPECT_EQ(traffic.length_m,(std::vector<double>{12,4.5,6.1,13.6}));EXPECT_EQ(traffic.width_m,(std::vector<double>{2.5,1.8,2.5,2.6}));
    ASSERT_EQ(traffic.z.size(),4u);ASSERT_EQ(traffic.height_m.size(),4u);
    EXPECT_EQ(traffic.z[0],.5);EXPECT_EQ(traffic.height_m[0],3);EXPECT_TRUE(std::isnan(traffic.z[1]));EXPECT_TRUE(std::isnan(traffic.height_m[1]));
    // Core 0.65.0 fields; entries from an older core get NaN, 0 and "".
    ASSERT_EQ(traffic.accel_mps2.size(),4u);
    EXPECT_TRUE(std::isnan(traffic.accel_mps2[0]));EXPECT_TRUE(std::isnan(traffic.accel_mps2[1]));EXPECT_EQ(traffic.accel_mps2[2],-1.25);EXPECT_TRUE(std::isnan(traffic.accel_mps2[3]));
    EXPECT_EQ(traffic.towed_by,(std::vector<uint64_t>{0,0,0,13}));
    EXPECT_EQ(traffic.model,(std::vector<std::string>{"","","traffic.volvo.fh_2024.gt_4x2",""}));
    EXPECT_EQ(traffic.kind,(std::vector<std::string>{"","","truck_semi","trailer"}));
    // ets2_msgs 0.8.0: the AI intent, flattened; entries without a path get counts 0.
    using TS=ets2_msgs::msg::TrafficState;
    EXPECT_EQ(traffic.path_first,(std::vector<uint32_t>{0,0,0,3}));EXPECT_EQ(traffic.path_count,(std::vector<uint8_t>{0,0,3,0}));
    ASSERT_EQ(traffic.path_progress_m.size(),4u);for(const auto p:traffic.path_progress_m) EXPECT_TRUE(std::isnan(p));
    EXPECT_EQ(traffic.path_kind,(std::vector<uint8_t>{TS::SEGMENT_ROAD_LANE,TS::SEGMENT_PREFAB_PART,TS::SEGMENT_PREFAB_PART}));
    EXPECT_EQ(traffic.path_length_m,(std::vector<float>{89.606f,1.931f,21.159f}));
    EXPECT_EQ(traffic.path_item_uid,(std::vector<uint64_t>{256,0x0530b9f278c80001,0x0530b9f278c80001}));
    EXPECT_EQ(traffic.path_node_in,(std::vector<int8_t>{-1,3,-1}));EXPECT_EQ(traffic.path_node_out,(std::vector<int8_t>{-1,-1,1}));
    EXPECT_EQ(traffic.path_node_in_uid,(std::vector<uint64_t>{0,0,0x0530b9f221480000}));EXPECT_EQ(traffic.path_node_out_uid,(std::vector<uint64_t>{0,0,0x0521207fd3280002}));
    EXPECT_EQ(traffic.path_curve_first,(std::vector<int16_t>{-1,4,0}));EXPECT_EQ(traffic.path_curve_last,(std::vector<int16_t>{-1,4,3}));
    EXPECT_EQ(traffic.blinker_first,(std::vector<uint32_t>{0,0,0,2}));EXPECT_EQ(traffic.blinker_count,(std::vector<uint8_t>{0,0,2,0}));
    EXPECT_EQ(traffic.blinker_side,(std::vector<uint8_t>{TS::BLINKER_LEFT,TS::BLINKER_RIGHT}));
    ASSERT_EQ(traffic.blinker_end_m.size(),2u);
    EXPECT_EQ(traffic.blinker_start_m,(std::vector<float>{93.537f,125.026f}));EXPECT_EQ(traffic.blinker_end_m[0],103.537f);EXPECT_TRUE(std::isnan(traffic.blinker_end_m[1]));
    EXPECT_EQ(traffic.slot_first,(std::vector<uint32_t>{0,0,0,2}));EXPECT_EQ(traffic.slot_count,(std::vector<uint8_t>{0,0,2,0}));
    EXPECT_EQ(traffic.slot_segment,(std::vector<uint8_t>{2,2}));EXPECT_EQ(traffic.slot_curve,(std::vector<uint16_t>{3,17}));
    // ets2_msgs 0.11.0: turn signals per entry, the junction conflict slots flattened.
    EXPECT_EQ(traffic.blinker_state,(std::vector<uint8_t>{TS::BLINKER_LEFT|TS::BLINKER_RIGHT,TS::BLINKER_UNKNOWN,TS::BLINKER_LEFT,TS::BLINKER_UNKNOWN}));
    EXPECT_TRUE(traffic.slots_available);
    EXPECT_EQ(traffic.junction_prefab_uid,(std::vector<uint64_t>{0x0530b9f278c80001,0x7000}));EXPECT_EQ(traffic.junction_kind,(std::vector<int8_t>{3,-1}));
    EXPECT_EQ(traffic.junction_slot_count,(std::vector<uint16_t>{3,1}));
    EXPECT_EQ(traffic.slot_entry_junction,(std::vector<uint16_t>{0,0,1}));EXPECT_EQ(traffic.slot_entry_slot,(std::vector<int16_t>{0,2,0}));
    EXPECT_EQ(traffic.slot_entry_curve,(std::vector<int16_t>{11,13,21}));
    EXPECT_EQ(traffic.slot_entry_list,(std::vector<uint8_t>{TS::SLOT_ENTRY_APPROACHING,TS::SLOT_ENTRY_INSIDE,TS::SLOT_ENTRY_APPROACHING}));
    EXPECT_EQ(traffic.slot_entry_actor,(std::vector<uint64_t>{13,0,99}));
    EXPECT_EQ(traffic.slot_entry_actor_kind,(std::vector<uint8_t>{TS::ACTOR_AI_VEHICLE,TS::ACTOR_PLAYER,TS::ACTOR_OTHER}));
    EXPECT_EQ(traffic.slot_entry_waits_for,(std::vector<int16_t>{1,-1,-1}));EXPECT_EQ(traffic.slot_entry_waits_for_actor,(std::vector<uint64_t>{0,0,0}));
    EXPECT_EQ(traffic.slot_entry_waits_for_kind,(std::vector<uint8_t>{TS::ACTOR_PLAYER,TS::ACTOR_NONE,TS::ACTOR_NONE}));
    EXPECT_EQ(traffic.slot_entry_waits_state,(std::vector<uint8_t>{TS::WAITS_ENTRY,TS::WAITS_NONE,TS::WAITS_NONE}));
    EXPECT_EQ(traffic.slot_entry_distance_m,(std::vector<float>{4,-3,30}));EXPECT_EQ(traffic.slot_entry_wait_s,(std::vector<float>{7.75f,0,0}));
    ASSERT_EQ(traffic.slot_entry_arrival_s.size(),3u);ASSERT_EQ(traffic.slot_entry_pass_s.size(),3u);
    EXPECT_EQ(traffic.slot_entry_arrival_s[0],1.25f);EXPECT_TRUE(std::isnan(traffic.slot_entry_arrival_s[1]));EXPECT_EQ(traffic.slot_entry_arrival_s[2],6.f);
    EXPECT_EQ(traffic.slot_entry_pass_s[0],3.5f);EXPECT_TRUE(std::isnan(traffic.slot_entry_pass_s[1]));EXPECT_EQ(traffic.slot_entry_pass_s[2],8.f);
    EXPECT_EQ(traffic.slot_entry_priority,(std::vector<uint32_t>{0x30001,0x80000000,0}));EXPECT_EQ(traffic.slot_entry_priority_base,(std::vector<uint32_t>{0x30001,0x80030002,0x20000}));
    EXPECT_EQ(traffic.slot_entry_priority_class,(std::vector<uint8_t>{3,0,0}));EXPECT_EQ(traffic.slot_entry_priority_value,(std::vector<uint16_t>{1,0,0}));
    EXPECT_EQ(traffic.slot_entry_flags,(std::vector<uint32_t>{1,TS::SLOT_FLAG_RELEASED,0}));
    EXPECT_EQ((traffic.slot_entry_priority[1]&TS::PRIORITY_AGAINST_SLOT_BIT),TS::PRIORITY_AGAINST_SLOT_BIT);
    EXPECT_EQ((traffic.slot_entry_priority_base[0]>>TS::PRIORITY_CLASS_SHIFT)&TS::PRIORITY_CLASS_MASK,3u);
    // A core before 0.72.0: no slots, every turn signal unknown.
    {
        auto older=state;auto& tr=older["engine"]["traffic"];tr.erase("slots_available");tr.erase("junctions");tr.erase("slot_entries");
        for(auto& v:tr["vehicles"]) v.erase("blinker");
        const auto o=decode<ets2_msgs::msg::TrafficState>(bridge::state_messages(older,"session",base,true),"/ets2/ground_truth/traffic",false);
        EXPECT_FALSE(o.slots_available);EXPECT_TRUE(o.junction_prefab_uid.empty() && o.slot_entry_actor.empty() && o.slot_entry_flags.empty());
        EXPECT_EQ(o.blinker_state,std::vector<uint8_t>(4,TS::BLINKER_UNKNOWN));
    }

    const auto lights=decode<ets2_msgs::msg::SemaphoreState>(packet,"/ets2/ground_truth/semaphores");
    expect_stamp(lights.header.stamp,us);EXPECT_EQ(lights.header.frame_id,"world");EXPECT_EQ(lights.sdk_frame,1234u);
    EXPECT_TRUE(lights.available);EXPECT_EQ(lights.error,"traffic light state outside 0/1/2/4/8/32");
    EXPECT_EQ(lights.prefab_uid,(std::vector<uint64_t>{0x057be2c3c76b0001,0}));EXPECT_EQ(lights.number,(std::vector<uint32_t>{1,0}));
    EXPECT_EQ(lights.type_raw,(std::vector<uint32_t>{3,0}));
    EXPECT_EQ(lights.kind,(std::vector<uint8_t>{ets2_msgs::msg::SemaphoreState::KIND_LIGHT,ets2_msgs::msg::SemaphoreState::KIND_BARRIER}));
    EXPECT_EQ(lights.x,(std::vector<double>{11.5,300}));EXPECT_EQ(lights.y,(std::vector<double>{-2,-40}));
    EXPECT_EQ(lights.z,(std::vector<double>{32.9,30}));EXPECT_EQ(lights.yaw,(std::vector<double>{1.57,-.5}));
    EXPECT_EQ(lights.state,(std::vector<uint32_t>{8,1}));
    ASSERT_EQ(lights.time_remaining_s.size(),2u);EXPECT_EQ(lights.time_remaining_s[0],5.899);EXPECT_TRUE(std::isnan(lights.time_remaining_s[1]));
    EXPECT_EQ(lights.green_s[0],16);EXPECT_EQ(lights.amber_s[0],3);EXPECT_EQ(lights.red_s[0],24);EXPECT_EQ(lights.red_amber_s[0],0);
    EXPECT_EQ(lights.cycle_s[0],43);EXPECT_EQ(lights.offset_s[0],22);
    for(const auto* v:{&lights.green_s,&lights.amber_s,&lights.red_s,&lights.red_amber_s,&lights.cycle_s,&lights.offset_s}) {ASSERT_EQ(v->size(),2u);EXPECT_TRUE(std::isnan((*v)[1]));}
    EXPECT_EQ(lights.sleep_from_min,(std::vector<int32_t>{1410,-1}));EXPECT_EQ(lights.sleep_to_min,(std::vector<int32_t>{270,-1}));

    // Unavailable sections publish empty arrays with the reason.
    auto off=state;off["engine"]["semaphores"]={{"available",false},{"error","traffic_semaphores not in schema"},{"items",json::array()}};
    off["engine"]["traffic"]={{"available",false},{"error","Traffic manager unavailable"},{"vehicles",json::array()}};
    const auto off_packet=bridge::state_messages(off,"session",base,true);
    const auto off_lights=decode<ets2_msgs::msg::SemaphoreState>(off_packet,"/ets2/ground_truth/semaphores",false);
    EXPECT_FALSE(off_lights.available);EXPECT_EQ(off_lights.error,"traffic_semaphores not in schema");EXPECT_TRUE(off_lights.state.empty());
    const auto off_traffic=decode<ets2_msgs::msg::TrafficState>(off_packet,"/ets2/ground_truth/traffic",false);
    EXPECT_FALSE(off_traffic.available);EXPECT_TRUE(off_traffic.id.empty() && off_traffic.kind.empty() && off_traffic.path_first.empty() && off_traffic.slot_curve.empty());
    EXPECT_TRUE(!off_traffic.slots_available && off_traffic.blinker_state.empty() && off_traffic.junction_kind.empty() && off_traffic.slot_entry_wait_s.empty());
}

// The core's caps (256 entries, 48 of them with the widest path: 8 segments with node uids, 4
// spans, 8 slots) fit the relay's buffer estimate and deserialize field for field.
/// @brief 교통 의도와 연결 구간 개수의 최대 범위 확인
TEST(Messages,TrafficIntentAtTheCaps) {
    auto state=telemetry();
    json vehicles=json::array();
    for(int i=0;i<256;++i) {
        json v={{"id",uint64_t(UINT64_MAX-i)},{"x",-123456.789},{"y",123456.789},{"yaw",-3.1416},{"speed_mps",-33.333},{"length_m",13.789},
                {"width_m",2.654},{"z",-4095.999},{"height_m",4.321},{"accel_mps2",-29.123},{"towed_by",uint64_t(UINT64_MAX)},
                {"model",std::string(63,'m')},{"kind",std::string(63,'k')},{"blinker",3}};
        if(i<48) {
            json segments=json::array(),blinkers=json::array(),slots=json::array();
            for(int k=0;k<8;++k) segments.push_back({2,99999.992,uint64_t(UINT64_MAX),14,14,4095,4095,uint64_t(UINT64_MAX),uint64_t(UINT64_MAX)});
            for(int k=0;k<4;++k) blinkers.push_back({2,99999.992,99999.992});
            for(int k=0;k<8;++k) slots.push_back({7,4095});
            v["path"]={{"progress_m",99999.992},{"segments",segments},{"blinkers",blinkers},{"slots",slots}};
        }
        vehicles.push_back(v);
    }
    // 0.72.0 caps: 16 junction rows and 48 entry rows at their widest.
    json junctions=json::array(),entries=json::array();
    for(int k=0;k<16;++k) junctions.push_back({uint64_t(UINT64_MAX),-1,64});
    for(int k=0;k<48;++k) entries.push_back({15,-1,4095,1,uint64_t{0x7FFFFFFEFFF8},3,47-k,uint64_t{0x7FFFFFFEFFF8},3,3,-9999.999,-3599.999,-3599.999,
                                             uint64_t{UINT32_MAX},uint64_t{UINT32_MAX},9998.999,uint64_t{UINT32_MAX}});
    state["engine"]["traffic"]={{"available",true},{"vehicles",vehicles},{"error",std::string(2000,'e')},{"slots_available",true},
                                {"junctions",junctions},{"slot_entries",entries}};
    const auto packet=bridge::state_messages(state,"session",base,true);
    const auto traffic=decode<ets2_msgs::msg::TrafficState>(packet,"/ets2/ground_truth/traffic");
    ASSERT_EQ(traffic.id.size(),256u);
    EXPECT_EQ(traffic.blinker_state,std::vector<uint8_t>(256,3));EXPECT_EQ(traffic.junction_kind.size(),16u);ASSERT_EQ(traffic.slot_entry_flags.size(),48u);
    EXPECT_EQ(traffic.slot_entry_waits_for.front(),47);EXPECT_EQ(traffic.slot_entry_priority_class.back(),15u);EXPECT_EQ(traffic.slot_entry_priority_value.back(),65535u);
    EXPECT_EQ(traffic.path_kind.size(),48u*8);EXPECT_EQ(traffic.blinker_side.size(),48u*4);EXPECT_EQ(traffic.slot_curve.size(),48u*8);
    EXPECT_EQ(traffic.path_first[47],47u*8);EXPECT_EQ(traffic.path_count[47],8u);EXPECT_EQ(traffic.path_count[48],0u);EXPECT_EQ(traffic.path_first[255],48u*8);
    EXPECT_EQ(traffic.path_node_out_uid.back(),UINT64_MAX);EXPECT_EQ(traffic.slot_curve.back(),4095u);
}

// The core's own JSON (world_read.hpp traffic_json, core 0.72.0) for turn signals and junction
// slots, through the relay, field for field.
/// @brief 게임의 교차로 진입 정보가 ROS 메시지에 도달하는지 확인
TEST(Messages,CoreJunctionSlotsReachTheMessage) {
    using namespace ot::world;
    using TS=ets2_msgs::msg::TrafficState;
    TrafficCapture capture;capture.captured=true;capture.junctions_read=true;
    TrafficCapture::Vehicle v;v.id=0x16609d70f60;v.p={10,30,-20,0,0,1,0,0,0};
    const float box[6]{-1.25f,0,-3,1.25f,3.8f,3};std::copy(box,box+6,v.bounds);v.speed=8;v.ai=true;v.blinker=Intent::right;
    auto trailer=v;trailer.id=0x16609d71f60;trailer.trailer=true;trailer.ai=false;trailer.towed_by=v.id;trailer.blinker=blinker_unknown;
    capture.vehicles={v,trailer};
    // A path with every intent array filled, so the length check is exact (see decode).
    Intent path;path.segments[0].kind=Intent::prefab_part;path.segments[0].length=12.5f;path.segments[0].item_uid=0x0530b9f278c80001;
    path.segments[0].node_in=1;path.segment_count=1;path.blinkers[0]={Intent::right,1,5};path.blinker_count=1;path.slots[0]={0,17};path.slot_count=1;
    capture.intents={path};capture.vehicles[0].intent=0;
    capture.junctions.push_back({0x0530b9f278c80001,5,4});
    SlotEntryRow a;a.junction=0;a.slot=1;a.curve=17;a.list=SlotEntryRow::approaching;a.actor=v.id;a.actor_kind=SlotEntryRow::actor_ai;
    a.waits_for=1;a.waits_actor=0;a.waits_kind=SlotEntryRow::actor_player;a.waits_state=SlotEntryRow::waits_entry;
    a.distance=23.456f;a.arrival=2.5f;a.pass=4.25f;a.wait=1.5f;a.priority=0x50002;a.priority_base=0x50002;a.flags=1;
    SlotEntryRow p;p.junction=0;p.slot=3;p.curve=-1;p.list=SlotEntryRow::inside;p.actor=0;p.actor_kind=SlotEntryRow::actor_player;
    p.priority=0x80000000;p.priority_base=0x80030000;p.flags=2;  // distance and times unknown (NaN)
    capture.slot_entries={a,p};
    auto state=telemetry();state["engine"]["traffic"]=traffic_json(capture);
    const auto traffic=decode<TS>(bridge::state_messages(state,"session",base,true),"/ets2/ground_truth/traffic");
    EXPECT_EQ(traffic.id,(std::vector<uint64_t>{0x16609d70f60,0x16609d71f60}));
    EXPECT_EQ(traffic.blinker_state,(std::vector<uint8_t>{TS::BLINKER_RIGHT,TS::BLINKER_UNKNOWN}));
    EXPECT_TRUE(traffic.slots_available);
    EXPECT_EQ(traffic.junction_prefab_uid,(std::vector<uint64_t>{0x0530b9f278c80001}));EXPECT_EQ(traffic.junction_kind,(std::vector<int8_t>{5}));
    EXPECT_EQ(traffic.junction_slot_count,(std::vector<uint16_t>{4}));
    EXPECT_EQ(traffic.slot_entry_slot,(std::vector<int16_t>{1,3}));EXPECT_EQ(traffic.slot_entry_curve,(std::vector<int16_t>{17,-1}));
    EXPECT_EQ(traffic.slot_entry_list,(std::vector<uint8_t>{TS::SLOT_ENTRY_APPROACHING,TS::SLOT_ENTRY_INSIDE}));
    EXPECT_EQ(traffic.slot_entry_actor,(std::vector<uint64_t>{0x16609d70f60,0}));
    EXPECT_EQ(traffic.slot_entry_actor_kind,(std::vector<uint8_t>{TS::ACTOR_AI_VEHICLE,TS::ACTOR_PLAYER}));
    EXPECT_EQ(traffic.slot_entry_waits_for,(std::vector<int16_t>{1,-1}));
    EXPECT_EQ(traffic.slot_entry_waits_for_kind,(std::vector<uint8_t>{TS::ACTOR_PLAYER,TS::ACTOR_NONE}));
    EXPECT_EQ(traffic.slot_entry_waits_state,(std::vector<uint8_t>{TS::WAITS_ENTRY,TS::WAITS_NONE}));
    ASSERT_EQ(traffic.slot_entry_distance_m.size(),2u);
    EXPECT_FLOAT_EQ(traffic.slot_entry_distance_m[0],23.456f);EXPECT_TRUE(std::isnan(traffic.slot_entry_distance_m[1]));
    EXPECT_EQ(traffic.slot_entry_arrival_s[0],2.5f);EXPECT_TRUE(std::isnan(traffic.slot_entry_arrival_s[1]));
    EXPECT_EQ(traffic.slot_entry_pass_s[0],4.25f);EXPECT_TRUE(std::isnan(traffic.slot_entry_wait_s[1]));EXPECT_EQ(traffic.slot_entry_wait_s[0],1.5f);
    EXPECT_EQ(traffic.slot_entry_priority_class,(std::vector<uint8_t>{5,0}));EXPECT_EQ(traffic.slot_entry_priority_value,(std::vector<uint16_t>{2,0}));
    EXPECT_EQ(traffic.slot_entry_priority_base,(std::vector<uint32_t>{0x50002,0x80030000}));EXPECT_EQ(traffic.slot_entry_flags,(std::vector<uint32_t>{1,2}));
}

/// @brief 50 Hz 주행 명령의 수신·전송·승인 이력을 1 Hz 진단에 누락 없이 담는다.
TEST(Messages,DriveTraceFitsDiagnostics) {
    json trace=json::array();
    for(int i=1;i<=50;++i) {
        const auto sent=750000000000000ULL+i*20000000ULL;
        for(const auto stage:{"received","ipc_send","accepted"})
            trace.push_back(json::array({123456789012345ULL,i,sent,sent+1000000,stage}));
    }
    const json commands={{"trace_epoch_seq_sent_ns_at_ns_stage",trace}};
    bridge::Packet packet{{{"session","session"}},{}};
    bridge::add_diagnostics(packet,{{"drive_commands",commands}});
    const auto msg=decode<diagnostic_msgs::msg::DiagnosticArray>(packet,"/diagnostics");
    ASSERT_EQ(msg.status.size(),1u);
    ASSERT_EQ(msg.status.front().values.size(),1u);
    EXPECT_EQ(msg.status.front().values.front().key,"drive_commands");
    EXPECT_EQ(json::parse(msg.status.front().values.front().value),commands);
}

/// @brief 운동 상태와 고정 좌표 및 진단 메시지 형식 일치
TEST(Messages,MotionStaticAndDiagnosticMessagesMatchTheGeneratedTypes) {
    bridge::MotionSample sample;sample.stamp_us=us;
    sample.wheels={{0,3},{3.5,3.6},{.05,0},{.5,.52},{true,false},{.012,-.004},{0,1},{7,0xFFFFFFFF}};
    sample.odometry=bridge::WheelOdometry{1.5,-2,.3,10,.02};
    sample.imu=bridge::ImuMeasurement{{.1,.2,9.8},{.01,.02,.03}};
    sample.gnss=bridge::GnssMeasurement{5200000,{48.1,11.5,520}};
    bridge::Packet packet{{{"session","session"}},{}};uint64_t last_gnss_us=0;
    bridge::append_motion_messages(packet,sample,{"/ets2/wheels/state","/ets2/wheels/odometry","/ets2/imu/data_raw","/ets2/gnss/fix"},last_gnss_us);
    EXPECT_EQ(last_gnss_us,5200000u);

    const auto wheels=decode<ets2_msgs::msg::WheelState>(packet,"/ets2/wheels/state");
    expect_stamp(wheels.header.stamp,us);EXPECT_EQ(wheels.header.frame_id,"base_link");
    EXPECT_EQ(wheels.index,(std::vector<uint32_t>{0,3}));EXPECT_EQ(wheels.angular_velocity_radps,(std::vector<double>{3.5,3.6}));
    EXPECT_EQ(wheels.steering_angle_rad,(std::vector<double>{.05,0}));EXPECT_EQ(wheels.radius_m,(std::vector<double>{.5,.52}));
    ASSERT_EQ(wheels.on_ground.size(),2u);EXPECT_TRUE(wheels.on_ground[0]);EXPECT_FALSE(wheels.on_ground[1]);
    // ets2_msgs 0.7.0: suspension, surface and lift in the same order.
    EXPECT_EQ(wheels.suspension_deflection_m,(std::vector<double>{.012,-.004}));EXPECT_EQ(wheels.lift,(std::vector<double>{0,1}));
    EXPECT_EQ(wheels.substance,(std::vector<uint32_t>{7,0xFFFFFFFF}));

    const auto odometry=decode<nav_msgs::msg::Odometry>(packet,"/ets2/wheels/odometry");
    expect_stamp(odometry.header.stamp,us);EXPECT_EQ(odometry.header.frame_id,"wheel_odom");EXPECT_EQ(odometry.child_frame_id,"base_link");
    expect_point(odometry.pose.pose.position,{1.5,-2,0});expect_quaternion(odometry.pose.pose.orientation,{0,0,std::sin(.15),std::cos(.15)});
    expect_vector(odometry.twist.twist.linear,{10,0,0});expect_vector(odometry.twist.twist.angular,{0,0,.02});

    const auto imu=decode<sensor_msgs::msg::Imu>(packet,"/ets2/imu/data_raw");
    expect_stamp(imu.header.stamp,us);EXPECT_EQ(imu.header.frame_id,"imu_link");
    expect_quaternion(imu.orientation,{0,0,0,1});EXPECT_EQ(imu.orientation_covariance[0],-1); // no orientation estimate
    expect_vector(imu.angular_velocity,{.01,.02,.03});expect_vector(imu.linear_acceleration,{.1,.2,9.8});

    const auto fix=decode<sensor_msgs::msg::NavSatFix>(packet,"/ets2/gnss/fix");
    expect_stamp(fix.header.stamp,5200000);EXPECT_EQ(fix.header.frame_id,"gnss_link");
    EXPECT_EQ(fix.status.status,0);EXPECT_EQ(fix.status.service,1);
    EXPECT_EQ(fix.latitude,48.1);EXPECT_EQ(fix.longitude,11.5);EXPECT_EQ(fix.altitude,520);EXPECT_EQ(fix.position_covariance_type,2);

    const json rig={{"views",{{{"slot",0},{"basis","cabin"},{"camera_id","C_FN"},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}};
    const json patterns={{"mirror0",{{"axis_camera","mirror0"},{"name","L_F"}}}};
    const json sensors={{"imu_mount_base_m",{0.0,0.0,1.0}},{"gnss_mount_base_m",{0.0,.5,2.0}}};
    const auto fixed=decode<tf2_msgs::msg::TFMessage>(bridge::static_messages(rig,patterns,"session",sensors),"/tf_static");
    ASSERT_EQ(fixed.transforms.size(),4u);
    EXPECT_EQ(fixed.transforms[0].child_frame_id,"C_FN_optical");EXPECT_EQ(fixed.transforms[1].child_frame_id,"L_F");
    EXPECT_EQ(fixed.transforms[0].header.frame_id,"cabin");EXPECT_EQ(fixed.transforms[2].header.frame_id,"base_link");
    EXPECT_EQ(fixed.transforms[2].child_frame_id,"imu_link");EXPECT_EQ(fixed.transforms[3].child_frame_id,"gnss_link");
    expect_vector(fixed.transforms[3].transform.translation,{0,.5,2});expect_quaternion(fixed.transforms[3].transform.rotation,{0,0,0,1});
    expect_vector(fixed.transforms[0].transform.translation,bridge::mul(bridge::transpose(bridge::base_to_model),V{.5,2.5,-1}));

    bridge::Packet status{{{"session","session"}},{}};
    bridge::add_diagnostics(status,{{"stamp_us",us},{"state_dropped",3}});
    bridge::add_sensor_configuration(status,{{"model","ideal"}});
    const auto diagnostics=decode<diagnostic_msgs::msg::DiagnosticArray>(status,"/diagnostics");
    expect_stamp(diagnostics.header.stamp,us);ASSERT_EQ(diagnostics.status.size(),1u);
    const auto& relay=diagnostics.status[0];
    EXPECT_EQ(relay.level,0);EXPECT_EQ(relay.name,"ets2_relay");EXPECT_EQ(relay.message,"Streaming");EXPECT_EQ(relay.hardware_id,"Windows relay");
    ASSERT_EQ(relay.values.size(),2u);
    EXPECT_EQ(relay.values[0].key,"stamp_us");EXPECT_EQ(relay.values[0].value,"5250123");
    EXPECT_EQ(relay.values[1].key,"state_dropped");EXPECT_EQ(relay.values[1].value,"3");
    EXPECT_EQ(decode<std_msgs::msg::String>(status,"/ets2/sensors/config").data,R"({"model":"ideal"})");
}

namespace {
// Every /ets2/game/events message of a packet, deserialized as std_msgs/String, in order.
std::vector<std::string> game_event_lines(const bridge::Packet& packet) {
    std::vector<std::string> lines;
    if(!packet.meta.contains("messages")) return lines;
    for(const auto& message:packet.meta.at("messages")) if(message.at("topic")=="/ets2/game/events") {
        const auto offset=message.at("offset").get<size_t>(),length=message.at("length").get<size_t>();
        rclcpp::SerializedMessage serialized(length);
        auto& raw=serialized.get_rcl_serialized_message();
        std::memcpy(raw.buffer,packet.data.data()+offset,length);raw.buffer_length=length;
        std_msgs::msg::String text;rclcpp::Serialization<std_msgs::msg::String> serialization;
        serialization.deserialize_message(&serialized,&text);
        rclcpp::SerializedMessage again;serialization.serialize_message(&text,&again);
        EXPECT_EQ(again.size(),length);
        lines.push_back(text.data);
    }
    return lines;
}
// One event as core 0.67.0 puts it in the state's game_events window (ot/native/game_events.hpp).
json game_event(uint64_t seq,uint64_t steady_ns,const char* id="player.fined") {
    return {{"seq",seq},{"id",id},{"frame_id",100+seq},{"game_time_min",4925},{"paused_simulation_time_us",us},{"steady_ns",steady_ns},
        {"attributes",{{"fine.offence","red_signal"},{"fine.amount",300}}}};
}
// events: a json::array (a braced list of one json would copy that element, not wrap it).
json with_events(json events,uint64_t received,uint64_t dropped=0) {
    auto state=telemetry();
    state["game_events"]={{"available",true},{"received",received},{"dropped",dropped},{"invalid",0},{"events",std::move(events)}};
    return state;
}
}

/// @brief 게임 이벤트를 순번 순서대로 한 번씩만 발행
TEST(Messages,GameEventsArePublishedOnceInSeqOrder) {
    // Reliable, not latched, a history of 50.
    const auto topics=bridge::topics();
    const auto entry=std::find_if(topics.begin(),topics.end(),[](const auto& t){return t.name=="/ets2/game/events";});
    ASSERT_NE(entry,topics.end());
    EXPECT_EQ(entry->type,rosidl_generator_traits::name<std_msgs::msg::String>());
    EXPECT_TRUE(entry->state);EXPECT_FALSE(entry->latched);EXPECT_EQ(entry->depth,50u);

    constexpr uint64_t start=1'000'000'000;
    bridge::GameEventPublisher publisher(start);
    // A core before 0.67.0 has no section: unavailable with the reason, nothing published.
    bridge::Packet packet;publisher.append(packet,telemetry());
    EXPECT_TRUE(game_event_lines(packet).empty());
    EXPECT_EQ(publisher.status().at("available"),false);EXPECT_EQ(publisher.status().at("reason"),"core before 0.67.0");
    // The first window: seq 3 came before the relay started and is left out; 4 and 5 go, in order,
    // each as the core's object on one line.
    packet={};publisher.append(packet,with_events({game_event(3,start-1),game_event(4,start+1),game_event(5,start+2,"player.tollgate.paid")},5));
    auto lines=game_event_lines(packet);
    ASSERT_EQ(lines.size(),2u);
    EXPECT_EQ(json::parse(lines[0]),game_event(4,start+1));EXPECT_EQ(lines[0].find('\n'),std::string::npos);
    EXPECT_EQ(json::parse(lines[1]).at("id"),"player.tollgate.paid");
    // The next states carry the same window (each event rides 600 frames): nothing repeats.
    packet={};publisher.append(packet,with_events({game_event(4,start+1),game_event(5,start+2)},5));
    EXPECT_TRUE(game_event_lines(packet).empty());
    // 6 and 7 left the window while this relay did not read (a stall): 8 goes, two are lost.
    packet={};publisher.append(packet,with_events(json::array({game_event(8,start+10)}),8,2));
    lines=game_event_lines(packet);
    ASSERT_EQ(lines.size(),1u);EXPECT_EQ(json::parse(lines[0]).at("seq"),8);
    const auto status=publisher.status();
    EXPECT_EQ(status.at("available"),true);EXPECT_EQ(status.at("published"),3);EXPECT_EQ(status.at("lost"),2);
    EXPECT_EQ(status.at("before_start"),1);EXPECT_EQ(status.at("dropped"),2);EXPECT_EQ(status.at("received"),8);
    // A reloaded core counts from 1 again.
    packet={};publisher.append(packet,with_events(json::array({game_event(1,start+20)}),1));
    EXPECT_EQ(game_event_lines(packet).size(),1u);EXPECT_EQ(publisher.status().at("lost"),2);
    // A relay that starts on an empty window counts gaps from the core's received count.
    bridge::GameEventPublisher late(start);
    packet={};late.append(packet,with_events(json::array(),9));
    packet={};late.append(packet,with_events(json::array({game_event(11,start+30)}),11));
    EXPECT_EQ(game_event_lines(packet).size(),1u);EXPECT_EQ(late.status().at("lost"),1);
    // With loader 0.48.0 the core says why there are none.
    auto old=telemetry();
    old["game_events"]={{"available",false},{"reason","loader_before_0.49.0"},{"received",0},{"dropped",0},{"invalid",0},{"events",json::array()}};
    bridge::GameEventPublisher before(start);packet={};before.append(packet,old);
    EXPECT_EQ(before.status().at("available"),false);EXPECT_EQ(before.status().at("reason"),"loader_before_0.49.0");
    // A malformed entry is counted and skipped, never thrown.
    packet={};EXPECT_NO_THROW(late.append(packet,with_events({json{{"id","x"}},game_event(12,start+31)},12)));
    EXPECT_EQ(game_event_lines(packet).size(),1u);EXPECT_EQ(late.status().at("invalid"),1);
}

namespace {
size_t count_messages(const bridge::Packet& packet,const std::string& topic) {
    size_t n=0;
    if(packet.meta.is_object() && packet.meta.contains("messages")) for(const auto& m:packet.meta.at("messages")) if(m.at("topic")==topic) ++n;
    return n;
}
// v rotated by the unit quaternion q (x, y, z, w).
V rotate(const std::array<double,4>& q,V v) {
    const V u{q[0],q[1],q[2]};const auto w=q[3];
    const auto t=bridge::scale(bridge::cross(u,v),2);
    return bridge::add(bridge::add(v,bridge::scale(t,w)),bridge::cross(u,t));
}
// One attribute of an SDK configuration as the core keeps it.
json attribute(const char* name,json value,json index=nullptr) {return {{"name",name},{"index",std::move(index)},{"value",std::move(value)}};}
json configuration(std::vector<json> attributes,uint64_t revision) {
    json list=json::array();for(auto& a:attributes) list.push_back(std::move(a));
    return {{"truck_generation",1},{"revision",revision},{"attributes",std::move(list)}};
}
}

/// @brief 보고된 트레일러별 상태와 연결 정보 전달
TEST(Messages,TrailerStateCarriesEachReportedTrailer) {
    auto state=telemetry();auto& sdk=state["sdk"];
    sdk["trailer.0.velocity.linear"]=channel({1.0,2.0,3.0});sdk["trailer.0.velocity.angular"]=channel({.01,.02,.03});
    sdk["trailer.0.acceleration.linear"]=channel({.4,.5,.6});sdk["trailer.0.acceleration.angular"]=channel({.1,.2,.3});
    sdk["trailer.0.cargo.damage"]=channel(.125);sdk["trailer.0.wear.body"]=channel(.25);sdk["trailer.0.wear.chassis"]=channel(.375);sdk["trailer.0.wear.wheels"]=channel(.5);
    // Core 0.68.0: a second trailer, not connected, nose up 45 degrees; a fourth one seen before and gone.
    sdk["trailer.1.connected"]=channel(false);
    sdk["trailer.1.world.placement"]=channel({{"position_m",{10.0,3.0,-20.0}},{"euler_rotations",{0.0,.125,0.0}}});
    sdk["trailer.1.wear.chassis"]=channel(.75);
    sdk["trailer.3.connected"]={{"available",false},{"value",true}};
    sdk["trailer.3.world.placement"]={{"available",false},{"value",nullptr}};
    const auto packet=bridge::state_messages(state,"session",base,true);
    const auto message=decode<ets2_msgs::msg::TrailerState>(packet,"/ets2/vehicle/trailers");
    expect_stamp(message.header.stamp,us);EXPECT_EQ(message.header.frame_id,"world");EXPECT_EQ(message.sdk_frame,1234u);
    ASSERT_EQ(message.trailers.size(),3u);
    const auto& first=message.trailers[0];
    EXPECT_EQ(first.index,0);EXPECT_TRUE(first.connected_available);EXPECT_TRUE(first.connected);EXPECT_TRUE(first.pose_available);
    EXPECT_EQ(first.position_m,(std::array<double,3>{100,200,2}));
    const auto yaw=.25*2*std::numbers::pi+std::numbers::pi/2;
    EXPECT_DOUBLE_EQ(first.yaw_rad,yaw);
    EXPECT_NEAR(first.orientation_xyzw[0],0,1e-12);EXPECT_NEAR(first.orientation_xyzw[1],0,1e-12);
    EXPECT_NEAR(first.orientation_xyzw[2],std::sin(yaw/2),1e-12);EXPECT_NEAR(first.orientation_xyzw[3],std::cos(yaw/2),1e-12);
    const auto turn=2*std::numbers::pi;
    for(size_t i=0;i<3;++i) {
        EXPECT_DOUBLE_EQ(first.velocity_mps[i],(V{-3,-1,2})[i]);EXPECT_DOUBLE_EQ(first.angular_velocity_radps[i],(V{-.03,-.01,.02})[i]*turn);
        EXPECT_DOUBLE_EQ(first.acceleration_mps2[i],(V{-.6,-.4,.5})[i]);EXPECT_DOUBLE_EQ(first.angular_acceleration_radps2[i],(V{-.3,-.1,.2})[i]*turn);
    }
    EXPECT_EQ(first.cargo_damage,.125);EXPECT_EQ(first.wear_body,.25);EXPECT_EQ(first.wear_chassis,.375);EXPECT_EQ(first.wear_wheels,.5);
    // Not connected, still placed: heading 0 (north) and pitch 0.125 turn put its x axis north and 45 degrees up.
    const auto& second=message.trailers[1];
    EXPECT_EQ(second.index,1);EXPECT_TRUE(second.connected_available);EXPECT_FALSE(second.connected);EXPECT_TRUE(second.pose_available);
    EXPECT_EQ(second.position_m,(std::array<double,3>{10,20,3}));EXPECT_DOUBLE_EQ(second.yaw_rad,std::numbers::pi/2);
    const auto forward=rotate(second.orientation_xyzw,{1,0,0}),left=rotate(second.orientation_xyzw,{0,1,0});
    EXPECT_NEAR(forward[0],0,1e-12);EXPECT_NEAR(forward[1],std::sqrt(.5),1e-12);EXPECT_NEAR(forward[2],std::sqrt(.5),1e-12);
    EXPECT_NEAR(left[0],-1,1e-12);EXPECT_NEAR(left[1],0,1e-12);EXPECT_NEAR(left[2],0,1e-12);
    EXPECT_TRUE(std::isnan(second.velocity_mps[0]));EXPECT_TRUE(std::isnan(second.cargo_damage));EXPECT_EQ(second.wear_chassis,.75);
    // Gone: listed with nothing available.
    const auto& gone=message.trailers[2];
    EXPECT_EQ(gone.index,3);EXPECT_FALSE(gone.connected_available);EXPECT_FALSE(gone.connected);EXPECT_FALSE(gone.pose_available);
    EXPECT_TRUE(std::isnan(gone.position_m[0]) && std::isnan(gone.orientation_xyzw[3]) && std::isnan(gone.yaw_rad));
    // The trailer pose topic stays as it was: the connected first trailer only.
    EXPECT_EQ(count_messages(packet,"/ets2/ground_truth/trailer/pose"),1u);
}

/// @brief 100 ms 주기와 스위치 변경 시점의 차량 상태 발행
TEST(Messages,VehicleStatusEvery100MsAndOnEachSwitch) {
    // A core before 0.68.0: the new channels are unknown.
    {
        bridge::StatusPublisher publisher;bridge::Packet packet;publisher.append(packet,telemetry(),0);
        const auto old=decode<ets2_msgs::msg::VehicleStatus>(packet,"/ets2/vehicle/status");
        EXPECT_EQ(old.game_time_min,-1);EXPECT_TRUE(std::isnan(old.local_scale));EXPECT_EQ(old.rest_stop_min,INT32_MIN);
        EXPECT_TRUE(std::isnan(old.wear_engine));EXPECT_EQ(old.light_aux_front,255);EXPECT_FALSE(old.light_beacon);
    }
    auto state=telemetry();auto& sdk=state["sdk"];
    sdk["game.time"]=channel(4925);sdk["local.scale"]=channel(19.0);sdk["rest.stop"]=channel(610);sdk["mandatory.break"]={{"available",false},{"value",nullptr}};
    sdk["truck.wear.engine"]=channel(.01);sdk["truck.wear.transmission"]=channel(.02);sdk["truck.wear.cabin"]=channel(.03);
    sdk["truck.wear.chassis"]=channel(.04);sdk["truck.wear.wheels"]=channel(.05);sdk["job.cargo.damage"]=channel(.06);
    sdk["truck.engine.enabled"]=channel(true);sdk["truck.electric.enabled"]=channel(true);
    sdk["truck.light.parking"]=channel(true);sdk["truck.light.beam.low"]=channel(true);sdk["truck.light.beam.high"]=channel(false);
    sdk["truck.light.brake"]=channel(true);sdk["truck.light.reverse"]=channel(false);sdk["truck.light.beacon"]=channel(true);
    sdk["truck.light.lblinker"]=channel(true);sdk["truck.light.rblinker"]=channel(false);sdk["truck.light.aux.front"]=channel(2);
    sdk["truck.hazard.warning"]=channel(true);sdk["truck.wipers"]=channel(true);sdk["truck.differential_lock"]=channel(false);
    sdk["truck.lift_axle.indicator"]=channel(true);sdk["truck.trailer.lift_axle"]=channel(true);sdk["truck.trailer.lift_axle.indicator"]=channel(false);
    sdk["truck.brake.air.pressure.warning"]=channel(true);sdk["truck.brake.air.pressure.emergency"]=channel(false);
    sdk["truck.fuel.range"]=channel(1234.5);sdk["truck.fuel.warning"]=channel(false);sdk["truck.adblue.warning"]=channel(true);
    sdk["truck.adblue.consumption.average"]=channel(.02);sdk["truck.navigation.distance"]=channel(15000.0);sdk["truck.navigation.time"]=channel(900.0);
    sdk["truck.odometer"]=channel(123456.5);
    bridge::StatusPublisher publisher;
    bridge::Packet packet;publisher.append(packet,state,1000);
    const auto status=decode<ets2_msgs::msg::VehicleStatus>(packet,"/ets2/vehicle/status");
    expect_stamp(status.header.stamp,us);EXPECT_EQ(status.sdk_frame,1234u);
    EXPECT_EQ(status.game_time_min,4925);EXPECT_EQ(status.local_scale,19);EXPECT_EQ(status.rest_stop_min,610);EXPECT_EQ(status.mandatory_break_min,INT32_MIN);
    EXPECT_EQ(status.wear_engine,.01);EXPECT_EQ(status.wear_transmission,.02);EXPECT_EQ(status.wear_cabin,.03);
    EXPECT_EQ(status.wear_chassis,.04);EXPECT_EQ(status.wear_wheels,.05);EXPECT_EQ(status.job_cargo_damage,.06);
    EXPECT_TRUE(status.engine_enabled);EXPECT_TRUE(status.electric_enabled);
    EXPECT_TRUE(status.light_parking);EXPECT_TRUE(status.light_low_beam);EXPECT_FALSE(status.light_high_beam);EXPECT_TRUE(status.light_brake);
    EXPECT_FALSE(status.light_reverse);EXPECT_TRUE(status.light_beacon);EXPECT_TRUE(status.light_left_turn);EXPECT_FALSE(status.light_right_turn);
    EXPECT_EQ(status.light_aux_front,2);EXPECT_EQ(status.light_aux_roof,255);
    EXPECT_TRUE(status.hazard_warning);EXPECT_TRUE(status.wipers);EXPECT_FALSE(status.differential_lock);EXPECT_TRUE(status.lift_axle_indicator);
    EXPECT_TRUE(status.trailer_lift_axle_raised);EXPECT_FALSE(status.trailer_lift_axle_indicator);
    EXPECT_TRUE(status.air_pressure_warning);EXPECT_FALSE(status.air_pressure_emergency);
    EXPECT_EQ(status.fuel_range_km,1234.5);EXPECT_FALSE(status.fuel_warning);EXPECT_TRUE(status.adblue_warning);EXPECT_EQ(status.adblue_consumption_average_lpkm,.02);
    EXPECT_EQ(status.navigation_distance_m,15000);EXPECT_EQ(status.navigation_time_s,900);EXPECT_EQ(status.odometer_km,123456.5);
    // Within 100 ms with nothing switched: nothing. A lamp switches: at once, and the 100 ms run from there.
    packet={};publisher.append(packet,state,1050);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/status"),0u);
    auto blink=state;blink["sdk"]["truck.light.lblinker"]=channel(false);
    packet={};publisher.append(packet,blink,1060);
    EXPECT_FALSE(decode<ets2_msgs::msg::VehicleStatus>(packet,"/ets2/vehicle/status").light_left_turn);
    packet={};publisher.append(packet,blink,1150);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/status"),0u);
    auto worn=blink;worn["sdk"]["truck.wear.cabin"]=channel(.5); // a value, not a flag: waits for the period
    packet={};publisher.append(packet,worn,1155);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/status"),0u);
    packet={};publisher.append(packet,worn,1160);EXPECT_EQ(decode<ets2_msgs::msg::VehicleStatus>(packet,"/ets2/vehicle/status").wear_cabin,.5);
    EXPECT_EQ(publisher.published(),3u);
}

/// @brief 차량 구성 변경 시 새 설정 발행
TEST(Messages,ConfigurationsArePublishedWhenTheyChange) {
    json configs={
        {"job",configuration({},3)},
        {"controls",configuration({attribute("shifter.type","automatic")},1)},
        {"substances",configuration({attribute("id","static",0u),attribute("id","dirt",2u)},2)},
        {"trailer.0",configuration({attribute("id","scs.box.single_3"),attribute("brand_id","scs"),attribute("brand","SCS"),attribute("name","Box"),
            attribute("cargo.accessory.id",""),attribute("body.type","dryvan"),attribute("chain.type","single"),attribute("license.plate","AB 123"),
            attribute("license.plate.country.id","de"),attribute("hook.position",{0.0,1.2,-5.07}),attribute("wheels.count",2u),
            attribute("wheel.position",{1.0,.5,1.54},0u),attribute("wheel.position",{-1.0,.5,1.54},1u),attribute("wheel.radius",.5,0u),attribute("wheel.radius",.52,1u),
            attribute("wheel.simulated",true,0u),attribute("wheel.simulated",true,1u),attribute("wheel.liftable",true,0u),attribute("wheel.liftable",false,1u)},4)},
        {"trailer.1",configuration({},4)},
        {"trailer",configuration({attribute("id","scs.box.single_3")},4)}}; // the SDK's first-trailer alias: not listed again
    json truck={{"source","SDK truck configuration"},{"truck_generation",1},{"attributes",json::array({attribute("id","vehicle.scania.s_2016"),
        attribute("brand","Scania"),attribute("name","S"),attribute("hook.position",{0.0,1.1,0.8}),attribute("cabin.position",{0.0,1.5,-2.0})})}};
    int fetches=0;bool fail=false;
    const auto fetch=[&](const char* cmd)->json {++fetches;if(fail) throw std::runtime_error("Game pipe timed out");return std::string(cmd)=="configs"?configs:truck;};
    bridge::ConfigPublisher publisher(fetch,base,false);
    auto state=telemetry();state["configs_revision"]=5;
    bridge::Packet packet;publisher.append(packet,state,1000);
    EXPECT_EQ(fetches,2);
    // No job: published once as inactive.
    const auto none=decode<ets2_msgs::msg::JobInfo>(packet,"/ets2/game/job");
    expect_stamp(none.header.stamp,us);EXPECT_FALSE(none.active);EXPECT_TRUE(std::isnan(none.cargo_mass_kg));
    EXPECT_EQ(none.delivery_time_min,-1);EXPECT_EQ(none.planned_distance_km,-1);EXPECT_EQ(none.attributes_json,"{}");EXPECT_EQ(none.revision,3u);
    const auto vehicle=decode<ets2_msgs::msg::VehicleConfiguration>(packet,"/ets2/vehicle/configuration");
    EXPECT_EQ(vehicle.header.frame_id,"base_link");EXPECT_EQ(vehicle.truck_generation,1u);EXPECT_EQ(vehicle.configs_revision,5u);
    EXPECT_EQ(vehicle.truck_id,"vehicle.scania.s_2016");EXPECT_EQ(vehicle.truck_brand,"Scania");EXPECT_EQ(vehicle.truck_name,"S");
    EXPECT_EQ(vehicle.shifter_type,"automatic");
    // Fifth wheel and cabin in base_link: model point minus the base origin (.1,-.5,2), SCS -Z forward.
    EXPECT_TRUE(vehicle.hook_available);
    for(size_t i=0;i<3;++i) {EXPECT_NEAR(vehicle.hook_base_m[i],(V{1.2,.1,1.6})[i],1e-12);EXPECT_NEAR(vehicle.cabin_base_m[i],(V{4.0,.1,2.0})[i],1e-12);}
    EXPECT_EQ(vehicle.substances,(std::vector<std::string>{"static","","dirt"}));
    ASSERT_EQ(vehicle.trailers.size(),1u);
    const auto& trailer=vehicle.trailers[0];
    EXPECT_EQ(trailer.index,0);EXPECT_EQ(trailer.id,"scs.box.single_3");EXPECT_EQ(trailer.brand_id,"scs");EXPECT_EQ(trailer.brand,"SCS");EXPECT_EQ(trailer.name,"Box");
    EXPECT_EQ(trailer.body_type,"dryvan");EXPECT_EQ(trailer.chain_type,"single");EXPECT_EQ(trailer.license_plate,"AB 123");EXPECT_EQ(trailer.license_plate_country_id,"de");
    EXPECT_TRUE(trailer.hook_available);
    for(size_t i=0;i<3;++i) EXPECT_NEAR(trailer.hook_position_m[i],(V{5.07,0,1.2})[i],1e-12);
    EXPECT_EQ(trailer.wheel_x_m,(std::vector<double>{-1.54,-1.54}));EXPECT_EQ(trailer.wheel_y_m,(std::vector<double>{-1,1}));
    EXPECT_EQ(trailer.wheel_z_m,(std::vector<double>{.5,.5}));EXPECT_EQ(trailer.wheel_radius_m,(std::vector<double>{.5,.52}));
    EXPECT_EQ(trailer.wheel_simulated,(std::vector<bool>{true,true}));EXPECT_EQ(trailer.wheel_liftable,(std::vector<bool>{true,false}));
    EXPECT_EQ(trailer.wheel_steerable,(std::vector<bool>{false,false}));
    // The same revision: no fetch.
    packet={};publisher.append(packet,state,1100);EXPECT_EQ(fetches,2);EXPECT_EQ(count_messages(packet,"/ets2/game/job"),0u);
    // A job taken: the revision moves; only the job changed, so only JobInfo goes.
    configs["job"]=configuration({attribute("cargo.id","apples"),attribute("cargo","Apples"),attribute("cargo.mass",12000.5),attribute("cargo.unit.mass",500.0),
        attribute("cargo.unit.count",24u),attribute("cargo.loaded",false),attribute("source.city.id","calais"),attribute("source.city","Calais"),
        attribute("source.company.id","tradeaux"),attribute("source.company","Tradeaux"),attribute("destination.city.id","dover"),
        attribute("destination.city","Dover"),attribute("destination.company.id","posped"),attribute("destination.company","Posped"),
        attribute("income",uint64_t{9'000'000'123}),attribute("delivery.time",5000u),attribute("planned_distance.km",512u),
        attribute("job.market","freight_market"),attribute("is.special.job",false),attribute("future.attribute",7)},6);
    state["configs_revision"]=6;
    packet={};publisher.append(packet,state,1200);EXPECT_EQ(fetches,4);
    EXPECT_EQ(count_messages(packet,"/ets2/vehicle/configuration"),0u);
    const auto job=decode<ets2_msgs::msg::JobInfo>(packet,"/ets2/game/job");
    EXPECT_TRUE(job.active);EXPECT_EQ(job.cargo_id,"apples");EXPECT_EQ(job.cargo,"Apples");EXPECT_EQ(job.cargo_mass_kg,12000.5);
    EXPECT_EQ(job.cargo_unit_mass_kg,500);EXPECT_EQ(job.cargo_unit_count,24u);EXPECT_FALSE(job.cargo_loaded);
    EXPECT_EQ(job.source_city_id,"calais");EXPECT_EQ(job.source_city,"Calais");EXPECT_EQ(job.source_company_id,"tradeaux");EXPECT_EQ(job.source_company,"Tradeaux");
    EXPECT_EQ(job.destination_city_id,"dover");EXPECT_EQ(job.destination_city,"Dover");EXPECT_EQ(job.destination_company_id,"posped");EXPECT_EQ(job.destination_company,"Posped");
    EXPECT_EQ(job.income,9'000'000'123u);EXPECT_EQ(job.delivery_time_min,5000);EXPECT_EQ(job.planned_distance_km,512);
    EXPECT_EQ(job.job_market,"freight_market");EXPECT_FALSE(job.special_job);EXPECT_EQ(job.revision,6u);
    EXPECT_EQ(json::parse(job.attributes_json).at("future.attribute"),7);
    // A failed fetch publishes nothing and is tried again after kRetryMs.
    state["configs_revision"]=7;fail=true;
    packet={};publisher.append(packet,state,1300);EXPECT_EQ(count_messages(packet,"/ets2/game/job"),0u);
    EXPECT_EQ(publisher.status().at("failures"),1);EXPECT_NE(publisher.status().at("last_error").get<std::string>().find("timed out"),std::string::npos);
    const auto tried=fetches;
    packet={};publisher.append(packet,state,1400);EXPECT_EQ(fetches,tried);
    fail=false;packet={};publisher.append(packet,state,1300+bridge::ConfigPublisher::kRetryMs);EXPECT_EQ(fetches,tried+2);
    EXPECT_EQ(count_messages(packet,"/ets2/game/job"),0u);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/configuration"),0u); // unchanged
    // An older core (no configs_revision): fetched every kPollMs; the trailer detached goes out once.
    bridge::ConfigPublisher old(fetch,base,false);
    const auto legacy=telemetry();
    packet={};old.append(packet,legacy,0);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/configuration"),1u);
    const auto before=fetches;
    packet={};old.append(packet,legacy,1000);EXPECT_EQ(fetches,before);
    packet={};old.append(packet,legacy,bridge::ConfigPublisher::kPollMs);EXPECT_EQ(fetches,before+2);EXPECT_EQ(count_messages(packet,"/ets2/vehicle/configuration"),0u);
    configs["trailer.0"]=configuration({},9);
    packet={};old.append(packet,legacy,2*bridge::ConfigPublisher::kPollMs);
    const auto detached=decode<ets2_msgs::msg::VehicleConfiguration>(packet,"/ets2/vehicle/configuration",false);
    EXPECT_TRUE(detached.trailers.empty());EXPECT_EQ(detached.configs_revision,0u);
}

/// @brief 센서 메시지를 ROS 생성 타입으로 읽어 값 대조
TEST(Messages,SensorMessagesMatchTheGeneratedTypes) {
    // One 2x2 view with colour, depth, a preview, one GT vehicle and a two-beam LiDAR.
    const std::array<double,16> projection{1.5,0,0,0, 0,2,0,0, 0,0,-1,-.2, 0,0,-1,0};
    const std::array<double,12> identity{1,0,0,0, 0,1,0,0, 0,0,1,0};
    const json sdk={{"paused",false},{"frame_id",1233},{"render_time_us",6990000},{"simulation_time_us",5990000},{"paused_simulation_time_us",5240000}};
    const json lidar={{"file","mirror0_lidar.bin"},{"name","L_F"},{"beam_count",2},{"encoding","range_f32_status_u32_pixel_u32_depth_f32"},
        {"sources",{"mirror0"}},{"axis_camera","mirror0"},{"source_width",2},{"camera_from_sensor",{1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0}},
        {"columns",2},{"elevations_deg",{0.0}},{"azimuth_deg",{-10.0,0.0,20.0}}};
    const json vehicle={{"actor_observation",{{"aabb_raw",{-1.0,-1.0,-2.0,1.0,1.0,2.0}}}},{"model_rotation_row_major",identity},
        {"model_world_xyz",{12.0,1.0,-30.0}},{"model_reference_offset_raw",{0.0,0.0,0.0}},{"actor_address",4096}};
    const json metadata={
        {"geometry_pass",{{"sdk_at_compile",sdk},
            {"camera_at_compile",{{"projection_modifier_flag",0},{"camera_rotation_row_major",identity},{"camera_world_xyz",{10.0,3.0,-20.0}},{"projection_row_major",projection}}},
            {"ego_at_compile",{{"pose_physics",{{"position_m",{10.0,1.0,-20.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}},
            {"vehicles_at_compile",{{"available",true},{"vehicles",{vehicle}}}}}},
        {"images",{{{"file","mirror0_color_ldr.bin"},{"width",2},{"height",2},{"row_bytes",8},{"linear_gain",1.5}},
                   {{"file","mirror0_depth_f32.bin"},{"width",2},{"height",2},{"row_bytes",8},{"encoding","optical_depth_m_nan_invalid"}},
                   {{"file","mirror0_preview_ldr.bin"},{"width",1},{"height",1},{"row_bytes",4}},lidar}},
        {"color_exposure",{{"automatic",true}}},{"geometry_gpu",{{"viewports",{{{"x",0},{"y",0},{"width",2},{"height",2}}}}}},
        {"sensor_dimensions",{2,2}}};
    // 2x2 RGBA colour and float depth, a 1x1 preview, two 16-byte LiDAR returns.
    const std::vector<std::pair<std::string,int>> files{{"mirror0_color_ldr.bin",16},{"mirror0_depth_f32.bin",16},{"mirror0_preview_ldr.bin",4},{"mirror0_lidar.bin",32}};
    bridge::Bytes blobs;json listed=json::array();
    for(const auto& [file,size]:files) {
        listed.push_back({{"file",file},{"offset",blobs.size()},{"length",size}});
        for(int i=0;i<size;++i) blobs.push_back(static_cast<uint8_t>(i*7+size));
    }
    struct Return {float range;uint32_t status,pixel;float depth;};
    const Return returns[]{{10,0,1,9},{20,1,UINT32_MAX,std::numeric_limits<float>::quiet_NaN()}};
    std::memcpy(blobs.data()+36,returns,sizeof(returns));
    const json manifest={{"stream_id",9},{"render_frame_id",777},{"files",listed},{"views",{{{"camera","mirror0"},{"metadata",metadata}}}}};
    const auto text=manifest.dump();const uint64_t length=text.size();
    bridge::Bytes input(8);std::memcpy(input.data(),&length,8);input.insert(input.end(),text.begin(),text.end());input.insert(input.end(),blobs.begin(),blobs.end());
    const json rig={{"base_origin",base},{"views",{{{"slot",0},{"basis","cabin"},{"camera_id","C_FN"},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}};
    const bridge::Demand demand{"/ets2/camera/C_FN/image_raw","/ets2/camera/C_FN/depth/image_raw","/ets2/camera/C_FN/camera_info",
        "/ets2/camera/C_FN/perception/image_raw","/ets2/camera/C_FN/preview/image/compressed",
        "/ets2/ground_truth/C_FN/objects","/ets2/ground_truth/C_FN/markers","/ets2/lidar/L_F/points","/ets2/lidar/L_F/preview/points",
        "/ets2/lidar/L_F/range","/ets2/frame_info","/ets2/frame_info/exposure","/tf"};
    ASSERT_TRUE(SUCCEEDED(CoInitializeEx(nullptr,COINIT_MULTITHREADED)));
    struct ComEnd {~ComEnd(){CoUninitialize();}} com;
    Microsoft::WRL::ComPtr<IWICImagingFactory> imaging;
    ASSERT_TRUE(SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&imaging))));
    const auto packet=bridge::sensor_messages(bridge::decode_bundle(std::move(input)),"session",demand,5,9,rig,imaging.Get(),1);
    constexpr uint64_t view_us=5240000;

    const auto color=decode<sensor_msgs::msg::Image>(packet,"/ets2/camera/C_FN/image_raw");
    expect_stamp(color.header.stamp,view_us);EXPECT_EQ(color.header.frame_id,"C_FN_optical");
    EXPECT_EQ(color.width,2u);EXPECT_EQ(color.height,2u);EXPECT_EQ(color.encoding,"rgb8");EXPECT_EQ(color.is_bigendian,0);EXPECT_EQ(color.step,6u);
    ASSERT_EQ(color.data.size(),12u);EXPECT_EQ(color.data[3],blobs[4]);EXPECT_EQ(color.data[5],blobs[6]); // RGBA packed to RGB
    const auto depth=decode<sensor_msgs::msg::Image>(packet,"/ets2/camera/C_FN/depth/image_raw");
    EXPECT_EQ(depth.encoding,"32FC1");EXPECT_EQ(depth.step,8u);EXPECT_EQ(depth.data,(std::vector<uint8_t>(blobs.begin()+16,blobs.begin()+32)));
    const auto perception=decode<sensor_msgs::msg::Image>(packet,"/ets2/camera/C_FN/perception/image_raw");
    EXPECT_EQ(perception.encoding,"rgb8");EXPECT_EQ(perception.width,1u);EXPECT_EQ(perception.data,(std::vector<uint8_t>(blobs.begin()+32,blobs.begin()+35)));
    const auto jpeg=decode<sensor_msgs::msg::CompressedImage>(packet,"/ets2/camera/C_FN/preview/image/compressed");
    EXPECT_EQ(jpeg.format,"rgb8; jpeg compressed bgr8");ASSERT_GE(jpeg.data.size(),2u);EXPECT_EQ(jpeg.data[0],0xFF);EXPECT_EQ(jpeg.data[1],0xD8);
    const auto info=decode<sensor_msgs::msg::CameraInfo>(packet,"/ets2/camera/C_FN/camera_info");
    expect_stamp(info.header.stamp,view_us);EXPECT_EQ(info.width,2u);EXPECT_EQ(info.height,2u);EXPECT_EQ(info.distortion_model,"plumb_bob");
    EXPECT_EQ(info.d.size(),5u);EXPECT_DOUBLE_EQ(info.k[0],1.5);EXPECT_DOUBLE_EQ(info.k[4],2);EXPECT_DOUBLE_EQ(info.k[8],1);
    EXPECT_DOUBLE_EQ(info.p[0],1.5);EXPECT_DOUBLE_EQ(info.p[10],1);EXPECT_EQ(info.binning_x,0u);EXPECT_FALSE(info.roi.do_rectify);
    for(const auto* half:{"/ets2/camera/C_FN/preview/camera_info","/ets2/camera/C_FN/perception/camera_info"}) {
        const auto scaled=decode<sensor_msgs::msg::CameraInfo>(packet,half);EXPECT_EQ(scaled.width,1u);EXPECT_DOUBLE_EQ(scaled.k[0],.75);
    }

    const auto objects=decode<vision_msgs::msg::Detection3DArray>(packet,"/ets2/ground_truth/C_FN/objects");
    EXPECT_EQ(objects.header.frame_id,"C_FN_optical");ASSERT_EQ(objects.detections.size(),1u);
    EXPECT_TRUE(objects.detections[0].results.empty());EXPECT_EQ(objects.detections[0].id,"session:4096");
    expect_vector(objects.detections[0].bbox.size,{2,2,4});
    const auto markers=decode<visualization_msgs::msg::MarkerArray>(packet,"/ets2/ground_truth/C_FN/markers");
    ASSERT_EQ(markers.markers.size(),2u);
    EXPECT_EQ(markers.markers[0].action,3);EXPECT_EQ(markers.markers[1].action,0);EXPECT_EQ(markers.markers[1].type,1);
    EXPECT_EQ(markers.markers[1].ns,"C_FN");EXPECT_EQ(markers.markers[1].lifetime.nanosec,300000000u);EXPECT_FLOAT_EQ(markers.markers[1].color.a,.35f);
    expect_vector(markers.markers[1].scale,{2,2,4});EXPECT_TRUE(markers.markers[1].mesh_file.filename.empty());

    const auto cloud=decode<sensor_msgs::msg::PointCloud2>(packet,"/ets2/lidar/L_F/points");
    expect_stamp(cloud.header.stamp,view_us);EXPECT_EQ(cloud.header.frame_id,"L_F");
    EXPECT_EQ(cloud.height,1u);EXPECT_EQ(cloud.width,2u);ASSERT_EQ(cloud.fields.size(),10u);
    EXPECT_EQ(cloud.fields[3].name,"range");EXPECT_EQ(cloud.fields[9].name,"source_ray_error_deg");EXPECT_EQ(cloud.fields[9].offset,32u);
    EXPECT_EQ(cloud.point_step,36u);EXPECT_EQ(cloud.row_step,72u);ASSERT_EQ(cloud.data.size(),72u);EXPECT_FALSE(cloud.is_dense);
    float range=0;std::memcpy(&range,cloud.data.data()+12,4);EXPECT_EQ(range,10.f);
    const auto preview=decode<sensor_msgs::msg::PointCloud2>(packet,"/ets2/lidar/L_F/preview/points");
    EXPECT_EQ(preview.fields.size(),4u);EXPECT_EQ(preview.point_step,16u);EXPECT_EQ(preview.data.size(),32u);
    // Beam 0 returned at 10 m; beam 1 is outside the view (status 1).
    const auto range_image=decode<sensor_msgs::msg::Image>(packet,"/ets2/lidar/L_F/range");
    expect_stamp(range_image.header.stamp,view_us);EXPECT_EQ(range_image.header.frame_id,"L_F");
    EXPECT_EQ(range_image.encoding,"16UC1");EXPECT_EQ(range_image.height,1u);EXPECT_EQ(range_image.width,2u);
    EXPECT_EQ(range_image.step,4u);EXPECT_EQ(range_image.is_bigendian,0);
    EXPECT_EQ(range_image.data,(std::vector<uint8_t>{0xE8,0x03,0xFF,0xFF})); // 1000 cm, 65535

    const auto tf=decode<tf2_msgs::msg::TFMessage>(packet,"/tf");
    ASSERT_EQ(tf.transforms.size(),1u);EXPECT_EQ(tf.transforms[0].header.frame_id,"base_link");EXPECT_EQ(tf.transforms[0].child_frame_id,"cabin");
    expect_stamp(tf.transforms[0].header.stamp,view_us);

    const auto exposure=decode<ets2_msgs::msg::FrameExposure>(packet,"/ets2/frame_info/exposure");
    expect_stamp(exposure.header.stamp,view_us);EXPECT_EQ(exposure.header.frame_id,"world");EXPECT_EQ(exposure.render_frame,777u);
    EXPECT_EQ(exposure.cameras,(std::vector<std::string>{"C_FN"}));EXPECT_EQ(exposure.linear_gain,(std::vector<float>{1.5f}));
    ASSERT_EQ(exposure.automatic.size(),1u);EXPECT_TRUE(exposure.automatic[0]);
    const auto frame=decode<ets2_msgs::msg::FrameInfo>(packet,"/ets2/frame_info");
    expect_stamp(frame.header.stamp,view_us);EXPECT_EQ(frame.session,"session");EXPECT_EQ(frame.render_frame,777u);EXPECT_EQ(frame.sdk_frame,1233u);
    EXPECT_EQ(frame.render_time_us,6990000u);EXPECT_EQ(frame.simulation_time_us,5990000u);EXPECT_EQ(frame.paused_simulation_time_us,view_us);
    EXPECT_EQ(frame.cameras,(std::vector<std::string>{"C_FN"}));EXPECT_EQ(frame.dropped_bundles,5u);
    // channels: every message of the bundle before FrameInfo itself.
    std::vector<std::string> channels;for(const auto& message:packet.meta.at("messages")) channels.push_back(message.at("topic"));
    channels.pop_back();EXPECT_EQ(frame.channels,channels);
}

namespace {
// A bundle with two co-mounted 2x2 views (mirror0 axis, mirror1) that are the two sources of
// L_F, each with one LiDAR return; per view its render frame, SDK frame and camera position.
struct LidarView {uint64_t render_frame,sdk_frame;V position;};
bridge::Packet two_source_lidar(const LidarView& axis,const LidarView& other) {
    const std::array<double,16> projection{1.5,0,0,0, 0,2,0,0, 0,0,-1,-.2, 0,0,-1,0};
    const std::array<double,12> identity{1,0,0,0, 0,1,0,0, 0,0,1,0};
    json views=json::array(),listed=json::array();bridge::Bytes blobs;
    for(const auto& [mirror,view]:{std::pair{std::string("mirror0"),axis},std::pair{std::string("mirror1"),other}}) {
        const json sdk={{"paused",false},{"frame_id",view.sdk_frame},{"render_time_us",6990000},{"simulation_time_us",5990000},{"paused_simulation_time_us",5240000+view.sdk_frame}};
        const json lidar={{"file",mirror+"_lidar.bin"},{"name","L_F"},{"beam_count",2},{"encoding","range_f32_status_u32_pixel_u32_depth_f32"},
            {"sources",{"mirror0","mirror1"}},{"axis_camera","mirror0"},{"source_width",2},{"camera_from_sensor",{1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0}},
            {"columns",2},{"elevations_deg",{0.0}},{"azimuth_deg",{-10.0,0.0,20.0}}};
        const json metadata={{"render_frame_id",view.render_frame},
            {"geometry_pass",{{"sdk_at_compile",sdk},
                {"camera_at_compile",{{"projection_modifier_flag",0},{"camera_rotation_row_major",identity},{"camera_world_xyz",view.position},{"projection_row_major",projection}}},
                {"ego_at_compile",{{"pose_physics",{{"position_m",{10.0,1.0,-20.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}}}},
            {"images",{lidar}},{"geometry_gpu",{{"viewports",{{{"x",0},{"y",0},{"width",2},{"height",2}}}}}},{"sensor_dimensions",{2,2}}};
        views.push_back({{"camera",mirror},{"metadata",metadata}});
        // mirror0 sees beam 0, mirror1 beam 1.
        struct Return {float range;uint32_t status,pixel;float depth;};
        const bool first=mirror=="mirror0";const float nan=std::numeric_limits<float>::quiet_NaN();
        const Return returns[]{first?Return{10,0,1,9}:Return{0,1,UINT32_MAX,nan},first?Return{0,1,UINT32_MAX,nan}:Return{20,0,2,19}};
        listed.push_back({{"file",mirror+"_lidar.bin"},{"offset",blobs.size()},{"length",sizeof(returns)}});
        const auto* bytes=reinterpret_cast<const uint8_t*>(returns);blobs.insert(blobs.end(),bytes,bytes+sizeof(returns));
    }
    const json manifest={{"stream_id",9},{"render_frame_id",std::min(axis.render_frame,other.render_frame)},{"files",listed},{"views",views}};
    const auto text=manifest.dump();const uint64_t length=text.size();
    bridge::Bytes input(8);std::memcpy(input.data(),&length,8);input.insert(input.end(),text.begin(),text.end());input.insert(input.end(),blobs.begin(),blobs.end());
    const json rig={{"base_origin",base},{"views",{
        {{"slot",0},{"basis","cabin"},{"camera_id","C_FN"},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}},
        {{"slot",1},{"basis","cabin"},{"camera_id","C_FW"},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}};
    const bridge::Demand demand{"/ets2/lidar/L_F/points","/ets2/frame_info","/tf"};
    return bridge::sensor_messages(bridge::decode_bundle(std::move(input)),"session",demand,0,9,rig,nullptr,1);
}
bool has_topic(const bridge::Packet& packet,const std::string& topic) {
    for(const auto& message:packet.meta.at("messages")) if(message.at("topic")==topic) return true;
    return false;
}
}

/// @brief 같은 프레임의 라이다 자료를 하나로 병합
TEST(Messages,LidarSourcesFromOneFrameMerge) {
    const V at{10,3,-20};
    const auto packet=two_source_lidar({500,1300,at},{500,1300,at});
    EXPECT_FALSE(packet.meta.contains("mixed_frame_lidars"));
    const auto cloud=decode<sensor_msgs::msg::PointCloud2>(packet,"/ets2/lidar/L_F/points");
    ASSERT_EQ(cloud.data.size(),72u);
    float range[2]{};std::memcpy(&range[0],cloud.data.data()+12,4);std::memcpy(&range[1],cloud.data.data()+36+12,4);
    EXPECT_EQ(range[0],10.f);EXPECT_EQ(range[1],20.f); // beam 0 from mirror0, beam 1 from mirror1
    EXPECT_EQ(cloud.data[21],0);EXPECT_EQ(cloud.data[36+21],1); // source_camera
}

/// @brief 서로 다른 프레임의 라이다 자료를 제외하고 누락 집계
TEST(Messages,LidarSourcesFromDifferentFramesAreDroppedAndCounted) {
    // 2026-11-23 (docs/28 §11.25): a truck without the parking brake settles between
    // frames, so the two sources of one bundle were tens of µm or more apart.
    const V at{10,3,-20};
    for(const auto& other:{LidarView{502,1301,{10.0003,3,-20}},LidarView{502,1301,at},LidarView{500,1301,{10.0003,3,-20}},LidarView{502,1300,at}}) {
        bridge::Packet packet;
        ASSERT_NO_THROW(packet=two_source_lidar({500,1300,at},other));
        EXPECT_FALSE(has_topic(packet,"/ets2/lidar/L_F/points"));
        ASSERT_TRUE(packet.meta.contains("mixed_frame_lidars"));EXPECT_EQ(packet.meta.at("mixed_frame_lidars"),json::array({"L_F"}));
        // The rest of the bundle still goes out.
        EXPECT_TRUE(has_topic(packet,"/ets2/frame_info"));EXPECT_TRUE(has_topic(packet,"/tf"));
    }
}

/// @brief 라이다 입력의 프레임 불일치에 따른 세션 종료 확인
TEST(Messages,LidarSourcesOfOneFrameApartEndTheSession) {
    // Same render and SDK frame but different origins: the core rendered the co-mounted
    // views from different places, which no frame skew explains.
    EXPECT_THROW(two_source_lidar({500,1300,{10,3,-20}},{500,1300,{10.01,3,-20}}),std::runtime_error);
    try {two_source_lidar({500,1300,{10,3,-20}},{500,1300,{10.01,3,-20}});}
    catch(const std::runtime_error& e) {EXPECT_NE(std::string(e.what()).find("not co-located"),std::string::npos)<<e.what();}
}

/// @brief 라이다 거리를 센티미터 정수로 변환
TEST(Messages,LidarRangeInWholeCentimetres) {
    EXPECT_EQ(bridge::lidar_range_cm(10.f),1000);
    EXPECT_EQ(bridge::lidar_range_cm(12.344f),1234);
    EXPECT_EQ(bridge::lidar_range_cm(12.346f),1235);
    EXPECT_EQ(bridge::lidar_range_cm(.006f),1);
    EXPECT_EQ(bridge::lidar_range_cm(0.f),0);
    EXPECT_EQ(bridge::lidar_range_cm(655.34f),65534); // the largest range that fits
    for(const float none:{655.35f,1000.f,-.5f,std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity()})
        EXPECT_EQ(bridge::lidar_range_cm(none),65535)<<none;
}

namespace {
struct Return {float range;uint32_t status,pixel;float depth;};
// L_F with 2 rows (elevations -10 and 20 deg) of 3 columns (azimuths -30, 0 and 30 deg), seen by
// co-mounted 2x2 views mirror0 (the axis), mirror1, ... of one frame, one list of returns per view.
// azimuth: first, last and step in degrees.
bridge::SensorBundle grid_lidar(const std::vector<std::vector<Return>>& returns,std::array<double,3> azimuth={-30,30,30}) {
    const std::array<double,16> projection{1.5,0,0,0, 0,2,0,0, 0,0,-1,-.2, 0,0,-1,0};
    const std::array<double,12> identity{1,0,0,0, 0,1,0,0, 0,0,1,0};
    json views=json::array(),listed=json::array(),sources=json::array();bridge::Bytes blobs;
    for(size_t i=0;i<returns.size();++i) sources.push_back("mirror"+std::to_string(i));
    for(size_t i=0;i<returns.size();++i) {
        const std::string mirror="mirror"+std::to_string(i);
        const json sdk={{"paused",false},{"frame_id",1300},{"render_time_us",6990000},{"simulation_time_us",5990000},{"paused_simulation_time_us",5240000}};
        const json lidar={{"file",mirror+"_lidar.bin"},{"name","L_F"},{"beam_count",6},{"encoding","range_f32_status_u32_pixel_u32_depth_f32"},
            {"sources",sources},{"axis_camera","mirror0"},{"source_width",2},{"camera_from_sensor",{1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0}},
            {"columns",3},{"elevations_deg",{-10.0,20.0}},{"azimuth_deg",azimuth}};
        const json metadata={{"render_frame_id",500},
            {"geometry_pass",{{"sdk_at_compile",sdk},
                {"camera_at_compile",{{"projection_modifier_flag",0},{"camera_rotation_row_major",identity},{"camera_world_xyz",{10.0,3.0,-20.0}},{"projection_row_major",projection}}},
                {"ego_at_compile",{{"pose_physics",{{"position_m",{10.0,1.0,-20.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}}}},
            {"images",{lidar}},{"geometry_gpu",{{"viewports",{{{"x",0},{"y",0},{"width",2},{"height",2}}}}}},{"sensor_dimensions",{2,2}}};
        views.push_back({{"camera",mirror},{"metadata",metadata}});
        listed.push_back({{"file",mirror+"_lidar.bin"},{"offset",blobs.size()},{"length",returns[i].size()*sizeof(Return)}});
        const auto* bytes=reinterpret_cast<const uint8_t*>(returns[i].data());blobs.insert(blobs.end(),bytes,bytes+returns[i].size()*sizeof(Return));
    }
    const json manifest={{"stream_id",9},{"render_frame_id",500},{"files",listed},{"views",views}};
    const auto text=manifest.dump();const uint64_t length=text.size();
    bridge::Bytes input(8);std::memcpy(input.data(),&length,8);input.insert(input.end(),text.begin(),text.end());input.insert(input.end(),blobs.begin(),blobs.end());
    return bridge::decode_bundle(std::move(input));
}
json grid_rig(size_t views) {
    json rig={{"base_origin",base},{"views",json::array()}};
    const char* cameras[]{"C_FN","C_FW","C_RL","C_RR"};
    for(size_t i=0;i<views;++i) rig["views"].push_back({{"slot",i},{"basis","cabin"},{"camera_id",cameras[i]},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}});
    return rig;
}
// The hand-computed unit direction at elevation and azimuth (deg).
V direction_deg(double elevation,double azimuth) {
    const double e=elevation*std::numbers::pi/180,a=azimuth*std::numbers::pi/180;
    return {std::cos(e)*std::cos(a),std::cos(e)*std::sin(a),std::sin(e)};
}
}

/// @brief 거리 영상의 행과 열을 점군 배치와 일치시킴
TEST(Messages,LidarRangeImageInTheLayoutOfThePoints) {
    const float nan=std::numeric_limits<float>::quiet_NaN();
    // A return at 12.344 m, invalid depth (2), beyond the maximum range (3), a return at 250 m,
    // outside the view (1), a return at 6 mm.
    const auto bundle=grid_lidar({{{12.344f,0,0,12},{nan,2,1,nan},{nan,3,2,300},{250.f,0,3,240},{nan,1,UINT32_MAX,nan},{.006f,0,0,.006f}}});
    const bridge::Demand demand{"/ets2/lidar/L_F/range","/ets2/lidar/L_F/points"};
    const auto packet=bridge::sensor_messages(bundle,"session",demand,0,9,grid_rig(1),nullptr,1);
    const auto image=decode<sensor_msgs::msg::Image>(packet,"/ets2/lidar/L_F/range");
    expect_stamp(image.header.stamp,5240000);EXPECT_EQ(image.header.frame_id,"L_F");
    EXPECT_EQ(image.height,2u);EXPECT_EQ(image.width,3u);EXPECT_EQ(image.step,6u);EXPECT_EQ(image.encoding,"16UC1");
    ASSERT_EQ(image.data.size(),12u);
    std::array<uint16_t,6> cm{};std::memcpy(cm.data(),image.data.data(),12);
    EXPECT_EQ(cm,(std::array<uint16_t,6>{1234,65535,65535,25000,65535,1}));
    const auto cloud=decode<sensor_msgs::msg::PointCloud2>(packet,"/ets2/lidar/L_F/points");
    EXPECT_EQ(cloud.height,image.height);EXPECT_EQ(cloud.width,image.width);
}

/// @brief 라이다 광선 정보를 요청마다 한 번만 발행
TEST(Messages,LidarBeamsArePublishedOncePerDemand) {
    // Two source views of L_F in one bundle: one beam table.
    const std::vector<Return> returns(6,Return{10,0,0,10});
    const auto bundle=grid_lidar({returns,returns});
    const bridge::Demand wanted{"/ets2/lidar/L_F/beams"},other{"/ets2/lidar/L_F/range"};
    bridge::LidarBeamPublisher beams;
    bridge::Packet packet{{},{}};beams.append(packet,bundle,wanted);
    const auto table=decode<sensor_msgs::msg::PointCloud2>(packet,"/ets2/lidar/L_F/beams");
    expect_stamp(table.header.stamp,5240000);EXPECT_EQ(table.header.frame_id,"L_F");
    EXPECT_EQ(table.height,2u);EXPECT_EQ(table.width,3u);EXPECT_EQ(table.point_step,12u);EXPECT_EQ(table.row_step,36u);
    ASSERT_EQ(table.fields.size(),3u);EXPECT_EQ(table.fields[2].name,"z");EXPECT_EQ(table.fields[2].offset,8u);EXPECT_EQ(table.fields[2].datatype,7);
    EXPECT_TRUE(table.is_dense);ASSERT_EQ(table.data.size(),72u);
    std::array<float,18> xyz{};std::memcpy(xyz.data(),table.data.data(),72);
    const double elevations[]{-10,20},azimuths[]{-30,0,30};
    for(size_t row=0;row<2;++row) for(size_t column=0;column<3;++column) {
        const auto expected=direction_deg(elevations[row],azimuths[column]);
        for(size_t k=0;k<3;++k) EXPECT_NEAR(xyz[(row*3+column)*3+k],expected[k],1e-6)<<row<<","<<column<<","<<k;
    }
    // Row 1, column 2 by hand: (cos 20 cos 30, cos 20 sin 30, sin 20).
    EXPECT_NEAR(xyz[15],.8137977,1e-6);EXPECT_NEAR(xyz[16],.4698463,1e-6);EXPECT_NEAR(xyz[17],.3420201,1e-6);

    bridge::Packet again{{},{}};beams.append(again,bundle,wanted);
    EXPECT_TRUE(again.data.empty()); // still demanded: the transient local sample serves late subscribers
    bridge::Packet none{{},{}};beams.append(none,bundle,other);
    EXPECT_TRUE(none.data.empty());
    bridge::Packet back{{},{}};beams.append(back,bundle,wanted);
    EXPECT_FALSE(back.data.empty()); // demanded again after a gap
}

/// @brief 격자 변경 시 새 광선 정보 발행
TEST(Messages,LidarBeamsFollowAChangedGrid) {
    const std::vector<Return> returns(6,Return{10,0,0,10});
    const bridge::Demand wanted{"/ets2/lidar/L_F/beams"};
    bridge::LidarBeamPublisher beams;
    bridge::Packet first{{},{}};beams.append(first,grid_lidar({returns}),wanted);
    ASSERT_FALSE(first.data.empty());
    // The same three columns, now at -15, 0 and 15 deg: a new table with the new directions.
    const auto narrow=grid_lidar({returns},{-15,15,15});
    bridge::Packet changed{{},{}};beams.append(changed,narrow,wanted);
    const auto table=decode<sensor_msgs::msg::PointCloud2>(changed,"/ets2/lidar/L_F/beams");
    ASSERT_EQ(table.data.size(),72u);
    std::array<float,18> xyz{};std::memcpy(xyz.data(),table.data.data(),72);
    // Row 0, column 0 by hand: (cos 10 cos 15, -cos 10 sin 15, -sin 10).
    EXPECT_NEAR(xyz[0],.9512513,1e-6);EXPECT_NEAR(xyz[1],-.2548870,1e-6);EXPECT_NEAR(xyz[2],-.1736482,1e-6);
    bridge::Packet same{{},{}};beams.append(same,narrow,wanted);
    EXPECT_TRUE(same.data.empty());
}

/// @brief 광선 방향과 거리로 원래 점 좌표 복원
TEST(Messages,LidarRangeAndBeamsRebuildThePoints) {
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const auto bundle=grid_lidar({{{12.344f,0,0,12},{nan,2,1,nan},{nan,3,2,300},{250.f,0,3,240},{nan,1,UINT32_MAX,nan},{.006f,0,0,.006f}}});
    const bridge::Demand demand{"/ets2/lidar/L_F/range","/ets2/lidar/L_F/beams"};
    const auto packet=bridge::sensor_messages(bundle,"session",demand,0,9,grid_rig(1),nullptr,1);
    bridge::LidarBeamPublisher publisher;bridge::Packet latched{{},{}};publisher.append(latched,bundle,demand);
    const auto image=decode<sensor_msgs::msg::Image>(packet,"/ets2/lidar/L_F/range");
    const auto table=decode<sensor_msgs::msg::PointCloud2>(latched,"/ets2/lidar/L_F/beams");
    std::array<uint16_t,6> cm{};std::memcpy(cm.data(),image.data.data(),12);
    std::array<float,18> xyz{};std::memcpy(xyz.data(),table.data.data(),72);
    // Beam 3 (elevation 20, azimuth -30) at 250 m: 250 * (cos 20 cos 30, -cos 20 sin 30, sin 20).
    const V point{203.4494,-117.4616,85.5050};
    for(size_t k=0;k<3;++k) EXPECT_NEAR(xyz[9+k]*cm[3]/100.0,point[k],1e-3);
    // Beam 0 (elevation -10, azimuth -30) at 12.344 m within half a centimetre of range.
    const auto first=direction_deg(-10,-30);
    for(size_t k=0;k<3;++k) EXPECT_NEAR(xyz[k]*cm[0]/100.0,first[k]*12.344,.005);
}

/// @brief 압축된 라이다 거리의 무손실 복원과 발행 주기 확인
TEST(Messages,LidarCompressedRangeLosslessAndScheduled) {
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const auto bundle=grid_lidar({{{12.344f,0,0,12},{nan,2,1,nan},{nan,3,2,300},{250.f,0,3,240},{nan,1,UINT32_MAX,nan},{.006f,0,0,.006f}}});
    const bridge::Demand demand{"/ets2/lidar/L_F/range/compressed"};
    const auto packet=bridge::sensor_messages(bundle,"session",demand,0,9,grid_rig(1),nullptr,1);
    const auto comp=decode<sensor_msgs::msg::CompressedImage>(packet,"/ets2/lidar/L_F/range/compressed");
    expect_stamp(comp.header.stamp,5240000);EXPECT_EQ(comp.header.frame_id,"L_F");
    EXPECT_EQ(comp.format,"16UC1; delta_zigzag_shuffle;2x3");
    ASSERT_EQ(comp.data.size(),12u);
    std::array<uint16_t,6> decoded{};
    for(size_t r=0;r<2;++r) {
        uint16_t acc=0;
        for(size_t c=0;c<3;++c) {
            const size_t i=r*3+c;
            const uint16_t z=static_cast<uint16_t>(comp.data[i])|(static_cast<uint16_t>(comp.data[6+i])<<8);
            const uint16_t d=static_cast<uint16_t>((z>>1)^static_cast<uint16_t>(-static_cast<int16_t>(z&1)));
            acc=static_cast<uint16_t>(acc+d);decoded[i]=acc;
        }
    }
    EXPECT_EQ(decoded,(std::array<uint16_t,6>{1234,65535,65535,25000,65535,1}));

    // Schedule: 2 Hz moving (0.5 s), 0.5 Hz standstill (2.0 s), same-timestamp siblings accepted together.
    bridge::MotionSchedule sched(2.0,0.5);
    const bridge::M eye{1,0,0,0,1,0,0,0,1};
    EXPECT_TRUE(sched.due(1000000,{0,0,0},eye));
    EXPECT_TRUE(sched.due(1000000,{0,0,0},eye));     // sibling LiDAR at same sim_us
    EXPECT_FALSE(sched.due(1200000,{5,0,0},eye));    // 0.2 s < 0.5 s even moving
    EXPECT_TRUE(sched.due(1500000,{5,0,0},eye));     // 0.5 s moving
    EXPECT_FALSE(sched.due(2000000,{5.02,0,0},eye)); // 0.5 s standstill (< 2.0 s)
    EXPECT_TRUE(sched.due(3500000,{5.02,0,0},eye));  // 2.0 s standstill
}

/// @brief 정차 시 미리보기 발행 빈도 축소
TEST(Messages,PreviewsSlowDownWhileStanding) {
    // preview_hz 2, preview_still_hz 0.2: standing, one preview per 5 s, accepted from 4.75 s
    // (half a 0.5 s preview period early); moving, every preview the core renders.
    bridge::PreviewSchedule previews(2.0,0.2);
    ASSERT_TRUE(previews.slows());
    const bridge::M eye{1,0,0,0,1,0,0,0,1};
    const double turn=2*std::numbers::pi/180;
    const bridge::M turned{std::cos(turn),-std::sin(turn),0,std::sin(turn),std::cos(turn),0,0,0,1};
    EXPECT_TRUE(previews.due("C_FN",1000000,{0,0,0},eye));
    EXPECT_TRUE(previews.due("C_FW",1000000,{0,0,0},eye));    // each camera has its own schedule
    EXPECT_TRUE(previews.due("C_FN",1483000,{1,0,0},eye));    // moved 1 m: 0.483 s after the last
    EXPECT_FALSE(previews.due("C_FN",2000000,{1.02,0,0},eye)); // 2 cm: standing, 0.517 s
    EXPECT_FALSE(previews.due("C_FN",6200000,{1.02,0,0},eye)); // standing, 4.717 s < 4.75 s
    EXPECT_TRUE(previews.due("C_FN",6483000,{1.02,0,0},eye));  // standing, 5.0 s
    EXPECT_TRUE(previews.due("C_FN",6983000,{1.02,0,0},turned)); // turned 2 degrees: moving
    EXPECT_FALSE(previews.due("C_FW",2000000,{0,0,0},eye));    // C_FW still stands since 1.0 s
    EXPECT_TRUE(previews.due("C_FW",6000000,{0,0,0},eye));     // its own 5.0 s

    // Without preview_still_hz below preview_hz nothing changes.
    bridge::PreviewSchedule same(2.0,2.0);
    EXPECT_FALSE(same.slows());
    EXPECT_TRUE(same.due("C_FN",1000000,{0,0,0},eye));
    EXPECT_TRUE(same.due("C_FN",1100000,{0,0,0},eye));
    // preview_still_hz 0: nothing while standing.
    bridge::PreviewSchedule none(2.0,0.0);
    EXPECT_TRUE(none.due("C_FN",1000000,{0,0,0},eye));
    EXPECT_FALSE(none.due("C_FN",100000000,{0,0,0},eye));
    EXPECT_TRUE(none.due("C_FN",100500000,{0.5,0,0},eye));
}

namespace {
// One view with only an 8x8 half-resolution preview, the ego at ego_x along the world x axis.
bridge::SensorBundle preview_bundle(uint64_t sim_us,double ego_x) {
    const std::array<double,16> projection{1.5,0,0,0, 0,2,0,0, 0,0,-1,-.2, 0,0,-1,0};
    const std::array<double,12> identity{1,0,0,0, 0,1,0,0, 0,0,1,0};
    const json sdk={{"paused",false},{"frame_id",sim_us/1000},{"render_time_us",sim_us},{"simulation_time_us",sim_us},{"paused_simulation_time_us",sim_us}};
    const json metadata={
        {"geometry_pass",{{"sdk_at_compile",sdk},
            {"camera_at_compile",{{"projection_modifier_flag",0},{"camera_rotation_row_major",identity},{"camera_world_xyz",{ego_x,3.0,-20.0}},{"projection_row_major",projection}}},
            {"ego_at_compile",{{"pose_physics",{{"position_m",{ego_x,1.0,-20.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}}}},
        {"images",{{{"file","mirror0_preview_ldr.bin"},{"width",8},{"height",8},{"row_bytes",32}}}},
        {"geometry_gpu",{{"viewports",{{{"x",0},{"y",0},{"width",16},{"height",16}}}}}},{"sensor_dimensions",{16,16}}};
    bridge::Bytes blobs(8*8*4,128);
    const json manifest={{"stream_id",9},{"render_frame_id",sim_us/1000},{"files",{{{"file","mirror0_preview_ldr.bin"},{"offset",0},{"length",blobs.size()}}}},
        {"views",{{{"camera","mirror0"},{"metadata",metadata}}}}};
    const auto text=manifest.dump();const uint64_t length=text.size();
    bridge::Bytes input(8);std::memcpy(input.data(),&length,8);input.insert(input.end(),text.begin(),text.end());input.insert(input.end(),blobs.begin(),blobs.end());
    return bridge::decode_bundle(std::move(input));
}
}

/// @brief 정차 중 생략한 영상의 카메라 정보도 함께 제외
TEST(Messages,StandingPreviewsAreLeftOutWithTheirCameraInfo) {
    ASSERT_TRUE(SUCCEEDED(CoInitializeEx(nullptr,COINIT_MULTITHREADED)));
    struct ComEnd {~ComEnd(){CoUninitialize();}} com;
    Microsoft::WRL::ComPtr<IWICImagingFactory> imaging;
    ASSERT_TRUE(SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&imaging))));
    const json rig={{"base_origin",base},{"views",{{{"slot",0},{"basis","cabin"},{"camera_id","C_FN"},{"position",{.5,2.5,-1.0}},{"quaternion_wxyz",{1.0,0.0,0.0,0.0}}}}}};
    const bridge::Demand demand{"/ets2/camera/C_FN/preview/image/compressed","/ets2/camera/C_FN/preview/camera_info"};
    bridge::PreviewSchedule previews(2.0,0.2);
    const auto published=[&](uint64_t us,double x) {
        const auto packet=bridge::sensor_messages(preview_bundle(us,x),"session",demand,0,9,rig,imaging.Get(),1,nullptr,&previews);
        const bool image=has_topic(packet,"/ets2/camera/C_FN/preview/image/compressed");
        EXPECT_EQ(image,has_topic(packet,"/ets2/camera/C_FN/preview/camera_info"))<<us;
        return image;
    };
    EXPECT_TRUE(published(5000000,10));
    EXPECT_FALSE(published(5500000,10));  // standing 0.5 s
    EXPECT_TRUE(published(6000000,11));   // moved 1 m
    EXPECT_FALSE(published(10500000,11)); // standing 4.5 s
    EXPECT_TRUE(published(11000000,11));  // standing 5.0 s
}

/// @brief 독립 JPEG 디코더로 미리보기 영상 복원 오차 확인
TEST(Messages,PreviewJpegDecodesWithAnIndependentDecoder) {
    // 64x48 RGBA in 32x24 quadrants: red, green, blue, and a grey ramp 64 + 4 per column.
    constexpr uint32_t width=64,height=48;
    std::vector<uint8_t> rgba(size_t(width)*height*4);
    const auto truth=[](uint32_t x,uint32_t y)->std::array<int,3> {
        if(y<24) return x<32?std::array{220,30,30}:std::array{30,200,40};
        if(x<32) return {40,50,210};
        const int grey=64+4*int(x-32);return {grey,grey,grey};
    };
    for(uint32_t y=0;y<height;++y) for(uint32_t x=0;x<width;++x) {
        const auto c=truth(x,y);auto* p=rgba.data()+(size_t(y)*width+x)*4;
        p[0]=uint8_t(c[0]);p[1]=uint8_t(c[1]);p[2]=uint8_t(c[2]);p[3]=255;
    }
    ASSERT_TRUE(SUCCEEDED(CoInitializeEx(nullptr,COINIT_MULTITHREADED)));
    struct ComEnd {~ComEnd(){CoUninitialize();}} com;
    Microsoft::WRL::ComPtr<IWICImagingFactory> imaging;
    ASSERT_TRUE(SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&imaging))));
    const auto jpeg=bridge::encode_jpeg(imaging.Get(),rgba,width,height);
    ASSERT_GE(jpeg.size(),4u);
    EXPECT_LT(jpeg.size(),size_t(width)*height*3/2);
    EXPECT_EQ(jpeg[0],0xFF);EXPECT_EQ(jpeg[1],0xD8);EXPECT_EQ(jpeg[jpeg.size()-2],0xFF);EXPECT_EQ(jpeg.back(),0xD9);
    // Baseline DCT frame (SOF0): what every JPEG viewer decodes.
    bool baseline=false;
    for(size_t i=2;i+3<jpeg.size() && jpeg[i]==0xFF;) {
        const uint8_t marker=jpeg[i+1];
        if(marker==0xC0) {baseline=true;break;}
        if(marker==0xDA) break;
        i+=2+((size_t(jpeg[i+2])<<8)|jpeg[i+3]);
    }
    EXPECT_TRUE(baseline);
    tjhandle decoder=tj3Init(TJINIT_DECOMPRESS);ASSERT_NE(decoder,nullptr);
    struct DecoderEnd {tjhandle h;~DecoderEnd(){tj3Destroy(h);}} decoder_end{decoder};
    ASSERT_EQ(tj3DecompressHeader(decoder,jpeg.data(),jpeg.size()),0)<<tj3GetErrorStr(decoder);
    EXPECT_EQ(tj3Get(decoder,TJPARAM_JPEGWIDTH),int(width));EXPECT_EQ(tj3Get(decoder,TJPARAM_JPEGHEIGHT),int(height));
    EXPECT_EQ(tj3Get(decoder,TJPARAM_PRECISION),8);EXPECT_EQ(tj3Get(decoder,TJPARAM_COLORSPACE),int(TJCS_YCbCr));
    std::vector<uint8_t> rgb(size_t(width)*height*3);
    ASSERT_EQ(tj3Decompress8(decoder,jpeg.data(),jpeg.size(),rgb.data(),int(width*3),TJPF_RGB),0)<<tj3GetErrorStr(decoder);
    const auto pixel=[&](uint32_t x,uint32_t y){const auto* p=rgb.data()+(size_t(y)*width+x)*3;return std::array<int,3>{p[0],p[1],p[2]};};
    // Quadrant centres, at least 8 pixels from any 4:2:0 chroma block that straddles a quadrant edge.
    for(const auto& [x,y]:{std::pair{16u,12u},std::pair{48u,12u},std::pair{16u,36u},std::pair{48u,36u}}) {
        const auto got=pixel(x,y),want=truth(x,y);
        for(size_t c=0;c<3;++c) EXPECT_NEAR(got[c],want[c],10)<<x<<","<<y<<" channel "<<c;
    }
    double error=0;
    for(uint32_t y=0;y<height;++y) for(uint32_t x=0;x<width;++x) {
        const auto got=pixel(x,y),want=truth(x,y);
        for(size_t c=0;c<3;++c) error+=std::abs(got[c]-want[c]);
    }
    EXPECT_LT(error/(double(width)*height*3),6.0);
}

namespace {
// The core's job_target JSON (ot/native/job_target.hpp) for one memory image of the core's fixture
// (ot/test/job_target_fixture.json, the bytes job_probe.py also read).
json core_job_target(const char* scenario,uint64_t frame,uint64_t stamp_us) {
    struct Memory {
        std::map<uintptr_t,std::vector<uint8_t>> regions;
        bool read(uintptr_t a,void* out,size_t n) const {
            auto it=regions.upper_bound(a);
            if(it==regions.begin()) return false;
            --it;
            if(a<it->first || a+n>it->first+it->second.size()) return false;
            std::memcpy(out,it->second.data()+(a-it->first),n);return true;
        }
    };
    std::ifstream schema_file(ETS2_OT_SCHEMA),fixture_file(ETS2_JOB_FIXTURE);
    const auto schema=json::parse(schema_file),fixture=json::parse(fixture_file);
    const auto hex=[](const json& v){return static_cast<uintptr_t>(std::stoull(v.get<std::string>(),nullptr,16));};
    Memory memory;
    for(const auto& s:fixture.at("scenarios")) {
        if(s.at("name")!=scenario) continue;
        for(const auto& r:s.at("regions")) {
            auto& bytes=memory.regions[hex(r.at("address"))];bytes.assign(r.at("size").get<size_t>(),0);
            for(const auto& run:r.at("data")) {
                const auto text=run.at(1).get<std::string>();const auto offset=run.at(0).get<size_t>();
                for(size_t i=0;i<text.size()/2;++i) bytes.at(offset+i)=static_cast<uint8_t>(std::stoul(text.substr(2*i,2),nullptr,16));
            }
        }
    }
    EXPECT_FALSE(memory.regions.empty())<<scenario;
    const auto image_base=hex(fixture.at("image").at("base"));
    ot::job::Static scanned;scanned.economy_rva=hex(fixture.at("image").at("economy_rva"));scanned.resolved=true;
    ot::job::ClassNames classes;
    const auto reading=ot::job::read(memory,ot::ImageRange{image_base,image_base+hex(fixture.at("image").at("size"))},ot::job::Layout::from_schema(schema),&scanned,classes);
    return ot::job::reading_json(reading,frame,stamp_us);
}
}

/// @brief 화물 작업 목표 변경을 감지해 선택한 주차면 정보 전달
TEST(Messages,JobTargetFromTheCoreReadingOnChange) {
    using ets2_msgs::msg::JobTarget;
    const auto expect_spot=[](const ets2_msgs::msg::JobSpot& spot,const json& core,const std::string& what) {
        EXPECT_EQ(spot.valid,core.at("valid").get<bool>())<<what;
        for(const auto& [value,key]:std::initializer_list<std::pair<double,const char*>>{{spot.x_m,"x"},{spot.y_m,"y"},{spot.z_m,"z"},{spot.yaw_rad,"yaw"}}) {
            if(spot.valid) EXPECT_DOUBLE_EQ(value,core.at(key).get<double>())<<what<<" "<<key;
            else EXPECT_TRUE(std::isnan(value))<<what<<" "<<key;
        }
    };
    // Easy selected, the trailer coupled 0.4 m beside the easy spot.
    const auto core=core_job_target("easy_selected",1234,us);
    ASSERT_TRUE(core.at("available").get<bool>());ASSERT_TRUE(core.at("job").get<bool>());
    auto state=telemetry();state["job_target"]=core;
    bridge::JobTargetPublisher publisher;bridge::Packet packet;publisher.append(packet,state);
    const auto m=decode<JobTarget>(packet,"/ets2/game/job_target");
    expect_stamp(m.header.stamp,us);EXPECT_EQ(m.header.frame_id,"world");EXPECT_EQ(m.sdk_frame,1234u);
    EXPECT_TRUE(m.available);EXPECT_EQ(m.error,"");EXPECT_TRUE(m.economy);EXPECT_EQ(m.game_time_min,core.at("game_time_min").get<int64_t>());
    EXPECT_TRUE(m.job);EXPECT_EQ(m.source_company_id,"tradeaux");EXPECT_EQ(m.target_company_id,"kaarfor");
    EXPECT_EQ(m.start_time_min,4860900);EXPECT_EQ(m.planned_distance_km,512);EXPECT_EQ(m.time_lower_limit_min,4861400);EXPECT_EQ(m.time_upper_limit_min,4862300);
    EXPECT_TRUE(m.trailer_loaded);EXPECT_FALSE(m.company_trailer);
    for(size_t i=0;i<4;++i) expect_spot(m.spots[i],core.at("spots").at(i),"spot "+std::to_string(i));
    EXPECT_TRUE(m.spots[JobTarget::SPOT_EASY].valid);EXPECT_TRUE(m.spots[JobTarget::SPOT_MEDIUM].valid);
    EXPECT_FALSE(m.spots[JobTarget::SPOT_HARD].valid);EXPECT_FALSE(m.spots[JobTarget::SPOT_RIGID].valid);
    expect_spot(m.source_spot,core.at("source_spot"),"source");
    EXPECT_EQ(m.selected_target,JobTarget::SPOT_EASY);EXPECT_EQ(m.selected_target_name,"easy");EXPECT_EQ(m.choice_flag,1);
    const auto& t=core.at("trailer");
    EXPECT_TRUE(m.trailer_present);EXPECT_TRUE(m.trailer_coupled);EXPECT_EQ(m.trailer_chain,1);
    EXPECT_DOUBLE_EQ(m.trailer_x_m,t.at("x").get<double>());EXPECT_DOUBLE_EQ(m.trailer_y_m,t.at("y").get<double>());
    EXPECT_DOUBLE_EQ(m.trailer_z_m,t.at("z").get<double>());EXPECT_DOUBLE_EQ(m.trailer_yaw_rad,t.at("yaw").get<double>());
    EXPECT_NEAR(m.parking_reference_local_z_m,7.05,1e-4);
    EXPECT_DOUBLE_EQ(m.parking_reference_x_m,t.at("reference").at(0).get<double>());EXPECT_DOUBLE_EQ(m.parking_reference_y_m,t.at("reference").at(1).get<double>());
    EXPECT_DOUBLE_EQ(m.parking_reference_z_m,t.at("reference").at(2).get<double>());EXPECT_DOUBLE_EQ(m.parking_reference_yaw_rad,t.at("reference_yaw").get<double>());
    // Runtime state (core 0.71.0): the core's values of this scene (the fixture's bytes, which job_probe.py
    // reads alike: ot_job_target_test), field for field.
    const auto& hud=core.at("hud");const auto& coupling=core.at("coupling");
    EXPECT_TRUE(m.hud_read);EXPECT_EQ(m.hud_activation,hud.at("activation").get<uint32_t>());EXPECT_EQ(m.hud_job_state,hud.at("job_state").get<uint32_t>());
    EXPECT_EQ(m.hud_parked_spot,hud.at("parked_spot").get<int64_t>());EXPECT_EQ(m.hud_parked_spot,-1);
    EXPECT_TRUE(m.marker_read);EXPECT_EQ(m.parking_marker,JobTarget::MARKER_GREEN);
    for(size_t i=0;i<4;++i) EXPECT_DOUBLE_EQ(m.parking_marker_rgba[i],core.at("marker").at("rgba").at(i).get<double>());
    EXPECT_TRUE(m.coupling_read);EXPECT_EQ(m.coupling_state,coupling.at("state").get<uint32_t>());EXPECT_EQ(m.coupling_state,JobTarget::COUPLING_COUPLED);
    EXPECT_DOUBLE_EQ(m.legs_fraction,coupling.at("legs_fraction").get<double>());EXPECT_FALSE(m.attach_disabled);EXPECT_FALSE(m.detach_disabled);
    EXPECT_TRUE(m.trailer_attached);
    EXPECT_TRUE(m.job_flags_read);EXPECT_FALSE(m.auto_load_used);EXPECT_FALSE(m.auto_park_used);EXPECT_FALSE(m.auto_park_not_placed);EXPECT_EQ(m.delivered_spot,0u);
    // The fixture puts the check point 0.4 m beside the easy spot with the nose 3 degrees off.
    const auto& easy=m.spots[JobTarget::SPOT_EASY];
    EXPECT_NEAR(std::hypot(m.parking_reference_x_m-easy.x_m,m.parking_reference_y_m-easy.y_m),0.412,2e-3);
    EXPECT_NEAR(std::abs(std::remainder(m.parking_reference_yaw_rad-easy.yaw_rad,2*std::numbers::pi)),3*std::numbers::pi/180,1e-3);
    // The same content in a later frame, with another time and read count: nothing.
    auto later=state;later["frame_id"]=1300;later["job_target"]["frame"]=1300;later["job_target"]["paused_simulation_time_us"]=us+500000;
    later["job_target"]["reads"]=99;
    packet={};publisher.append(packet,later);EXPECT_EQ(count_messages(packet,"/ets2/game/job_target"),0u);
    // The trailer moved: published, with the reading's own stamp and frame.
    auto moved=later;moved["job_target"]["trailer"]["x"]=t.at("x").get<double>()+0.5;
    packet={};publisher.append(packet,moved);
    const auto after=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_DOUBLE_EQ(after.trailer_x_m,t.at("x").get<double>()+0.5);EXPECT_EQ(after.sdk_frame,1300u);expect_stamp(after.header.stamp,us+500000);
    // Before the selection, no economy (the main menu): the core's own readings.
    const auto before=core_job_target("coupled_before_selection",1400,us);
    auto pending=telemetry();pending["job_target"]=before;
    packet={};publisher.append(packet,pending);
    const auto none=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_EQ(none.selected_target,JobTarget::SELECTED_NONE);EXPECT_EQ(none.selected_target_name,"none");EXPECT_TRUE(none.trailer_coupled);
    EXPECT_EQ(none.hud_activation,before.at("hud").at("activation").get<uint32_t>());EXPECT_EQ(none.hud_activation,JobTarget::ACTIVATION_JOB_DELIVERY);
    EXPECT_EQ(none.parking_marker,JobTarget::MARKER_WHITE);
    auto menu=telemetry();menu["job_target"]=core_job_target("no_economy",1500,us);
    packet={};publisher.append(packet,menu);
    const auto empty=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_TRUE(empty.available);EXPECT_FALSE(empty.economy);EXPECT_FALSE(empty.job);EXPECT_EQ(empty.game_time_min,-1);EXPECT_EQ(empty.start_time_min,-1);
    EXPECT_FALSE(empty.trailer_present);EXPECT_EQ(empty.trailer_chain,0);EXPECT_TRUE(std::isnan(empty.trailer_x_m));
    EXPECT_TRUE(std::isnan(empty.parking_reference_local_z_m));EXPECT_EQ(empty.selected_target,JobTarget::SELECTED_NONE);
    for(const auto& s:empty.spots) EXPECT_FALSE(s.valid);
    // No economy: no runtime group read, every value unknown.
    const auto expect_runtime_unknown=[](const JobTarget& j,const std::string& what) {
        EXPECT_FALSE(j.hud_read)<<what;EXPECT_EQ(j.hud_activation,JobTarget::VALUE_UNKNOWN)<<what;EXPECT_EQ(j.hud_job_state,JobTarget::VALUE_UNKNOWN)<<what;
        EXPECT_EQ(j.hud_parked_spot,-1)<<what;EXPECT_FALSE(j.marker_read)<<what;EXPECT_EQ(j.parking_marker,JobTarget::MARKER_UNKNOWN)<<what;
        for(const auto v:j.parking_marker_rgba) EXPECT_TRUE(std::isnan(v))<<what;
        EXPECT_FALSE(j.coupling_read)<<what;EXPECT_EQ(j.coupling_state,JobTarget::VALUE_UNKNOWN)<<what;EXPECT_TRUE(std::isnan(j.legs_fraction))<<what;
        EXPECT_FALSE(j.attach_disabled)<<what;EXPECT_FALSE(j.detach_disabled)<<what;EXPECT_FALSE(j.trailer_attached)<<what;
        EXPECT_FALSE(j.job_flags_read)<<what;EXPECT_FALSE(j.auto_park_used)<<what;EXPECT_EQ(j.delivered_spot,0u)<<what;
    };
    expect_runtime_unknown(empty,"no economy");
    // A double trailer: the check point is the rear trailer's.
    const auto double_core=core_job_target("double_medium_selected",1600,us);
    auto double_trailer=telemetry();double_trailer["job_target"]=double_core;
    packet={};publisher.append(packet,double_trailer);
    const auto rear=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_EQ(rear.trailer_chain,2);EXPECT_NEAR(rear.parking_reference_local_z_m,6.2,1e-4);EXPECT_EQ(rear.selected_target_name,"medium");
    // This scene's other runtime values (the core's reading of the fixture).
    EXPECT_EQ(rear.hud_activation,double_core.at("hud").at("activation").get<uint32_t>());EXPECT_EQ(rear.hud_job_state,double_core.at("hud").at("job_state").get<uint32_t>());
    EXPECT_EQ(rear.coupling_state,double_core.at("coupling").at("state").get<uint32_t>());EXPECT_DOUBLE_EQ(rear.legs_fraction,double_core.at("coupling").at("legs_fraction").get<double>());
    EXPECT_EQ(rear.attach_disabled,double_core.at("coupling").at("attach_disabled").get<bool>());EXPECT_TRUE(rear.attach_disabled);
    EXPECT_EQ(rear.auto_load_used,double_core.at("auto_load_used").get<bool>());EXPECT_TRUE(rear.auto_load_used);
    EXPECT_EQ(rear.delivered_spot,double_core.at("delivered_spot").get<uint32_t>());EXPECT_EQ(rear.delivered_spot,2u);
    // A core 0.70.0 reading (no runtime keys): its values as before, the runtime ones unknown.
    auto older=double_trailer;
    for(const auto* key:{"hud","marker","coupling","job_flags_read","auto_load_used","auto_park_used","auto_park_not_placed","delivered_spot"}) older["job_target"].erase(key);
    older["job_target"]["trailer"].erase("attached");
    packet={};publisher.append(packet,older);
    const auto from_older=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_EQ(from_older.trailer_chain,2);EXPECT_EQ(from_older.selected_target_name,"medium");EXPECT_TRUE(from_older.job);
    expect_runtime_unknown(from_older,"core 0.70.0");
    // A state without job_target (Tier 0, a core before 0.70.0): one message saying so, then nothing.
    packet={};publisher.append(packet,telemetry());
    const auto old=decode<JobTarget>(packet,"/ets2/game/job_target");
    EXPECT_FALSE(old.available);EXPECT_NE(old.error.find("core before 0.70.0"),std::string::npos);EXPECT_EQ(old.header.frame_id,"world");
    EXPECT_EQ(old.sdk_frame,1234u);expect_stamp(old.header.stamp,us);EXPECT_FALSE(old.job);EXPECT_FALSE(old.trailer_present);
    for(const auto& s:old.spots) {EXPECT_FALSE(s.valid);EXPECT_TRUE(std::isnan(s.x_m));}
    expect_runtime_unknown(old,"no job_target");
    packet={};publisher.append(packet,telemetry());EXPECT_EQ(count_messages(packet,"/ets2/game/job_target"),0u);
    const auto status=publisher.status();
    EXPECT_EQ(status.at("published"),7);EXPECT_EQ(status.at("available"),false);EXPECT_TRUE(status.at("coupling_state").is_null());
    // The trajectory contract's constants (docs/42 C5; no publisher yet). 0.10.0: the yard exit source.
    static_assert(ets2_msgs::msg::Trajectory::SOURCE_YARD_PARK==1 && ets2_msgs::msg::Trajectory::SOURCE_YARD_COUPLE==2 &&
                  ets2_msgs::msg::Trajectory::SOURCE_LEARNED==3 && ets2_msgs::msg::Trajectory::SOURCE_RULE==4 &&
                  ets2_msgs::msg::Trajectory::SOURCE_YARD_EXIT==5);
    static_assert(JobTarget::VALUE_UNKNOWN==0xFFFFFFFFu && JobTarget::COUPLING_COUPLED==5 && JobTarget::ACTIVATION_JOB_DELIVERY==0xE &&
                  JobTarget::ACTIVATION_AUTOPARK_OFFER==0xD && JobTarget::MARKER_GREEN==2);
    static_assert(ets2_msgs::msg::Trajectory::GOAL_NONE==0 && ets2_msgs::msg::Trajectory::GOAL_TRAILER_SPOT==1 && ets2_msgs::msg::Trajectory::GOAL_KINGPIN==2);
    static_assert(JobTarget::SELECTED_NONE==0xFFFFFFFFu && JobTarget::SPOT_RIGID==3);
}
/// @brief 볼보 FH 8×4(구동축 2개, 조향·리프트 보조축)의 실제 SDK 구성에서 기준축과 구동계 제원 확인
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(VehicleProfileTest, TandemDriveAxlesUseTheForemostAndCarryThePowertrain) {
    std::ifstream file(ETS2_VOLVO_8X4);json truck;file>>truck;
    const json rig={{"truck_id","vehicle.scania.s_2016"},{"base_link_wheels",{2,3}},{"views",json::array()}};
    EXPECT_THROW(bridge::resolve_vehicle(rig,truck,json::array({3})),bridge::SensorMountMismatch);
    const auto vehicle=bridge::resolve_vehicle(rig,truck,json::array());
    EXPECT_EQ(vehicle.configuration.at("base_link_wheels"),json::array({4,5}));
    EXPECT_NEAR(vehicle.base[2],2.104,1e-3);
    ASSERT_EQ(vehicle.wheels.size(),8u);
    EXPECT_NEAR(vehicle.wheels[0].position[0],3.897,1e-3);EXPECT_NEAR(vehicle.wheels[2].position[0],1.373,1e-3);
    EXPECT_NEAR(vehicle.wheels[4].position[0],0,1e-9);EXPECT_NEAR(vehicle.wheels[6].position[0],-1.345,1e-3);
    const auto& powertrain=vehicle.configuration.at("powertrain");
    ASSERT_EQ(powertrain.at("forward_ratios").size(),14u);
    EXPECT_NEAR(powertrain.at("forward_ratios").at(0).get<double>(),32.04,1e-3);EXPECT_NEAR(powertrain.at("forward_ratios").at(13).get<double>(),.78,1e-3);
    EXPECT_NEAR(powertrain.at("differential_ratio").get<double>(),3.08,1e-3);EXPECT_EQ(powertrain.at("retarder_steps"),4);
}
/// @brief 트럭이 로드되기 전에는 기다리고(SDK의 빈 속성 목록, 코어의 미수신 응답), 다른 오류는 그대로 전달
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-vehicle)
TEST(VehicleProfileTest, WaitsForATruckAndKeepsOtherErrors) {
    std::ifstream file(ETS2_VOLVO_8X4);json truck;file>>truck;
    int reads=0,waits=0;
    const auto loading=[&]()->json {
        if(++reads==1) throw bridge::CoreError("No SDK truck configuration has been received");
        return reads==2?json{{"truck_generation",1},{"attributes",json::array()}}:truck;
    };
    EXPECT_EQ(bridge::await_truck(loading,[&]{++waits;return true;}),truck);
    EXPECT_EQ(waits,2);
    reads=0;
    EXPECT_TRUE(bridge::await_truck(loading,[]{return false;}).is_null());
    EXPECT_THROW(bridge::await_truck([]()->json{throw bridge::CoreError("Unknown command");},[]{return true;}),bridge::CoreError);
}

int main(int argc,char** argv) {
    testing::InitGoogleTest(&argc,argv);
    return RUN_ALL_TESTS();
}
