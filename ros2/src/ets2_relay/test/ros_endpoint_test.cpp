/// 검증 수준: 통합 시험
/// @covers ../../../../bridge/windows/ros_endpoint.hpp
// RosEndpoint without the game: a fake core records what the endpoint forwards.
#include "ros_endpoint.hpp"
#include "ros_cdr.hpp"
#include "windows_support.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <set>
#include <ets2_msgs/srv/drive_control.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <mutex>

using namespace std::chrono_literals;
using bridge::json;

namespace {
struct FakeCore {
    std::mutex mutex;std::vector<json> calls;
    json operator()(json request) {std::lock_guard lock(mutex);calls.push_back(request);return {{"accepted",true},{"epoch",7},{"reason","armed"}};}
    std::vector<json> snapshot() {std::lock_guard lock(mutex);return calls;}
};
template<class F> bool spin_until(const rclcpp::Node::SharedPtr& node,F done,std::chrono::milliseconds limit=3s) {
    const auto until=std::chrono::steady_clock::now()+limit;
    while(std::chrono::steady_clock::now()<until) {if(done()) return true;rclcpp::spin_some(node);std::this_thread::sleep_for(5ms);}
    return done();
}
uint64_t steady_ns(std::chrono::nanoseconds offset=0ns) {
    return static_cast<uint64_t>((std::chrono::steady_clock::now().time_since_epoch()+offset).count());
}
}

/// @brief 릴레이의 센서 요청과 주행 명령을 양방향 전달
TEST(RosEndpoint,PublishesDemandsAndForwardsDrive) {
    FakeCore core;
    std::mutex paths_mutex;std::vector<bridge::OverlayMarks> paths;
    bridge::RosEndpoint endpoint(0,nullptr,[&](json request){return core(std::move(request));},
        [&](const bridge::OverlayMarks& marks){std::lock_guard lock(paths_mutex);paths.push_back(marks);});
    auto node=std::make_shared<rclcpp::Node>("ros_endpoint_test");

    // A subscription becomes sensor demand within the 200 ms poll.
    std::string received;
    auto config=node->create_subscription<std_msgs::msg::String>("/ets2/sensors/config",rclcpp::QoS(1).reliable().transient_local(),
        [&](std_msgs::msg::String::SharedPtr message){received=message->data;});
    ASSERT_TRUE(spin_until(node,[&]{return endpoint.demand()->contains("/ets2/sensors/config");}));
    EXPECT_FALSE(endpoint.demand()->contains("/ets2/camera/C_FN/image_raw"));

    // Relay-serialized bytes arrive as the typed message.
    bridge::Packet packet;
    bridge::append_cdr(packet,"/ets2/sensors/config",64,[](bridge::Cdr& c){c<<std::string("relay-config");});
    endpoint.publish(packet);
    ASSERT_TRUE(spin_until(node,[&]{return received=="relay-config";}));
    bridge::Packet broken;broken.data.resize(8);
    broken.meta["messages"].push_back({{"topic","/ets2/sensors/config"},{"offset",4},{"length",8}});
    EXPECT_THROW(endpoint.publish(broken),std::runtime_error);

    // Arm goes through the service to the core and returns its epoch.
    auto client=node->create_client<ets2_msgs::srv::DriveControl>("/ets2/drive/control");
    ASSERT_TRUE(spin_until(node,[&]{return client->service_is_ready();}));
    auto arm=std::make_shared<ets2_msgs::srv::DriveControl::Request>();arm->owner="test";arm->arm=true;arm->axes=2;
    auto future=client->async_send_request(arm);
    ASSERT_TRUE(spin_until(node,[&]{return future.wait_for(0s)==std::future_status::ready;}));
    const auto reply=future.get();
    EXPECT_TRUE(reply->success);EXPECT_EQ(reply->epoch,7u);
    const auto armed=core.snapshot().back();
    EXPECT_EQ(armed.at("action"),"arm");EXPECT_EQ(armed.at("drive_owner"),"test");EXPECT_EQ(armed.at("axes"),2);

    // A fresh command is forwarded with a 200 ms window; a stale one is dropped.
    auto commands=node->create_publisher<ets2_msgs::msg::DriveCommand>("/ets2/drive/command",rclcpp::QoS(1).best_effort());
    ASSERT_TRUE(spin_until(node,[&]{return commands->get_subscription_count()>0;}));
    ets2_msgs::msg::DriveCommand command;command.owner="test";command.epoch=7;command.axes=2;command.throttle=.3f;
    command.sequence=1;
    ASSERT_TRUE(spin_until(node,[&]{
        command.sent_steady_ns=steady_ns(-200ms);commands->publish(command);
        return endpoint.diagnostics().at("stale_commands").get<uint64_t>()>0;}));
    EXPECT_TRUE(core.snapshot().back().at("action")=="arm");
    command.sequence=2;command.sent_steady_ns=steady_ns();
    const auto forwarded=[&]{for(const auto& call:core.snapshot()) if(call.at("action")=="command") return call;return json{};};
    ASSERT_TRUE(spin_until(node,[&]{
        if(!forwarded().is_null()) return true;
        command.sent_steady_ns=steady_ns();commands->publish(command);return false;}));
    const auto sent=forwarded();
    EXPECT_EQ(sent.at("sequence"),2);EXPECT_EQ(sent.at("axes"),2);EXPECT_TRUE(sent.contains("deadline_ms"));
    EXPECT_FALSE(sent.contains("retarder"));

    // With the auxiliary brakes the retarder step and engine brake travel along; a step
    // out of range or the retarder without the pedals is rejected here.
    const auto rejected_after=[&](uint8_t axes,int8_t step) {
        const auto before=endpoint.diagnostics().at("rejected_commands").get<uint64_t>();
        command.axes=axes;command.retarder_step=step;
        return spin_until(node,[&]{
            command.sent_steady_ns=steady_ns();commands->publish(command);
            return endpoint.diagnostics().at("rejected_commands").get<uint64_t>()>before;});
    };
    command.sequence=3;EXPECT_TRUE(rejected_after(4,0));EXPECT_TRUE(rejected_after(6,6));
    command.axes=6;
    command.retarder_step=3;command.engine_brake=true;command.sequence=5;
    const auto with_retarder=[&]{for(const auto& call:core.snapshot()) if(call.at("action")=="command" && call.contains("retarder")) return call;return json{};};
    ASSERT_TRUE(spin_until(node,[&]{
        if(!with_retarder().is_null()) return true;
        command.sent_steady_ns=steady_ns();commands->publish(command);return false;}));
    EXPECT_EQ(with_retarder().at("axes"),6);EXPECT_EQ(with_retarder().at("retarder"),3);EXPECT_EQ(with_retarder().at("engine_brake"),true);

    // Turn signal presses: each count the relay has not seen in this epoch becomes one press,
    // repeated or dropped commands neither repeat nor lose one.
    const auto presses=[&](int side) {int n=0;for(const auto& call:core.snapshot()) if(call.at("action")=="signal" && call.at("side")==side) ++n;return n;};
    command.left_signal_presses=2;command.right_signal_presses=1;
    for(int i=0;i<5;++i) {command.sequence=6+i;command.sent_steady_ns=steady_ns();commands->publish(command);spin_until(node,[]{return false;},20ms);}
    ASSERT_TRUE(spin_until(node,[&]{return presses(-1)==2 && presses(1)==1;}));
    for(const auto& call:core.snapshot()) if(call.at("action")=="signal") {EXPECT_EQ(call.at("drive_owner"),"test");EXPECT_EQ(call.at("epoch"),7);}
    command.left_signal_presses=3;command.sequence=20;command.sent_steady_ns=steady_ns();commands->publish(command);
    ASSERT_TRUE(spin_until(node,[&]{return presses(-1)==3;}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(presses(-1),3);EXPECT_EQ(presses(1),1);
    EXPECT_EQ(endpoint.diagnostics().at("signal_presses").get<uint64_t>(),4u);
    // Activate presses: the same rule in a count of their own (core 0.67.0, loader 0.49.0).
    const auto activations=[&]{int n=0;for(const auto& call:core.snapshot()) if(call.at("action")=="activate") ++n;return n;};
    EXPECT_EQ(activations(),0);
    command.activate_presses=2;
    for(int i=0;i<5;++i) {command.sequence=30+i;command.sent_steady_ns=steady_ns();commands->publish(command);spin_until(node,[]{return false;},20ms);}
    ASSERT_TRUE(spin_until(node,[&]{return activations()==2;}));
    for(const auto& call:core.snapshot()) if(call.at("action")=="activate") {EXPECT_EQ(call.at("drive_owner"),"test");EXPECT_EQ(call.at("epoch"),7);}
    // Resent until it arrives: a repeated count presses nothing more.
    const auto resend_until=[&](int count) {
        return spin_until(node,[&]{if(activations()==count) return true;++command.sequence;command.sent_steady_ns=steady_ns();commands->publish(command);return false;});
    };
    command.activate_presses=3;command.sequence=40;
    ASSERT_TRUE(resend_until(3));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(activations(),3);EXPECT_EQ(endpoint.diagnostics().at("activate_presses").get<uint64_t>(),3u);
    // A new epoch starts from the count in its first command; no press for the counts before it.
    command.epoch=8;command.activate_presses=10;
    for(int i=0;i<3;++i) {command.sequence=50+i;command.sent_steady_ns=steady_ns();commands->publish(command);spin_until(node,[]{return false;},20ms);}
    ASSERT_TRUE(spin_until(node,[&]{for(const auto& call:core.snapshot()) if(call.at("action")=="command" && call.at("epoch")==8) return true;return false;}));
    command.activate_presses=11;command.sequence=60;
    ASSERT_TRUE(resend_until(4));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(activations(),4);EXPECT_EQ(presses(-1),3);
    command.epoch=7;
    const auto console=endpoint.diagnostics(false);
    EXPECT_TRUE(console.at("trace_epoch_seq_sent_ns_at_ns_stage").empty());
    const auto diagnostics=endpoint.diagnostics();
    // A received sequence can be distinguished from an IPC-accepted command.
    std::set<uint64_t> received_seq;bool accepted=false;
    for(const auto& e:diagnostics.at("trace_epoch_seq_sent_ns_at_ns_stage")) {
        if(e.at(4)=="received") received_seq.insert(e.at(1).get<uint64_t>());
        if(e.at(4)=="accepted") {
            EXPECT_TRUE(received_seq.contains(e.at(1).get<uint64_t>()));
            EXPECT_GE(e.at(3).get<uint64_t>(),e.at(2).get<uint64_t>());
            accepted=true;
        }
    }
    EXPECT_TRUE(accepted);
    EXPECT_GE(diagnostics.at("stale_commands").get<uint64_t>(),1u);
    EXPECT_GE(diagnostics.at("forwarded_commands").get<uint64_t>(),1u);
    EXPECT_LT(diagnostics.at("command_age").at("max_ms").get<double>(),50.0);

    EXPECT_TRUE(endpoint.capture_wanted());

    // HUD path: a publisher requests the overlay; base_link paths reach the sink
    // with their stamp, other frames are rejected here.
    EXPECT_FALSE(endpoint.overlay_wanted());
    auto overlay=node->create_publisher<nav_msgs::msg::Path>("/ets2/overlay/path",rclcpp::QoS(1).best_effort());
    ASSERT_TRUE(spin_until(node,[&]{return endpoint.overlay_wanted();}));
    nav_msgs::msg::Path path;path.header.frame_id="map";path.poses.resize(2);path.poses[1].pose.position.x=80;
    path.header.stamp.sec=12;path.header.stamp.nanosec=345678000;
    const auto delivered=[&]{std::lock_guard lock(paths_mutex);return paths.size();};
    ASSERT_TRUE(spin_until(node,[&]{overlay->publish(path);return endpoint.diagnostics().at("rejected_overlay_paths").get<uint64_t>()>0;}));
    EXPECT_EQ(delivered(),0u);
    path.header.frame_id="base_link";
    ASSERT_TRUE(spin_until(node,[&]{overlay->publish(path);return delivered()>0;}));
    {
        std::lock_guard lock(paths_mutex);
        EXPECT_EQ(paths.front().frame,"base_link");EXPECT_EQ(paths.front().stamp_us,12345678u);
        ASSERT_EQ(paths.front().strokes.size(),1u);
        ASSERT_EQ(paths.front().strokes[0].points.size(),2u);EXPECT_EQ(paths.front().strokes[0].points[1][0],80);
        EXPECT_FLOAT_EQ(paths.front().strokes[0].width_m,3.5f);EXPECT_EQ(paths.front().ttl_ms,300u);
    }
    // An empty path is a clear request: it reaches the sink (any frame) instead of being rejected.
    const auto rejected=endpoint.diagnostics().at("rejected_overlay_paths").get<uint64_t>();
    path.header.frame_id="world";path.poses.clear();
    ASSERT_TRUE(spin_until(node,[&]{overlay->publish(path);std::lock_guard lock(paths_mutex);return paths.back().strokes.empty();}));
    EXPECT_EQ(endpoint.diagnostics().at("rejected_overlay_paths").get<uint64_t>(),rejected);
    // HUD marks: each LINE_STRIP marker is a stroke (scale.x road width, scale.y screen width
    // in pixels, the half of which is the stroke's minimum); other types are ignored.
    auto marks=node->create_publisher<visualization_msgs::msg::MarkerArray>("/ets2/hud/road",rclcpp::QoS(1).best_effort());
    visualization_msgs::msg::MarkerArray array;
    // Two road strokes, a scene sphere and a scene line (Foxglove only: not painted).
    for(int i=0;i<4;++i) {
        visualization_msgs::msg::Marker m;m.header.frame_id="world";m.header.stamp.sec=20;
        m.type=i==2?visualization_msgs::msg::Marker::SPHERE:visualization_msgs::msg::Marker::LINE_STRIP;m.ns=i>=2?"scene/x":"road/test";m.action=visualization_msgs::msg::Marker::ADD;
        m.scale.x=i?.4:.2;m.scale.y=i?8:4;m.color.r=1;m.color.g=i?.6f:1;m.color.b=1;m.color.a=.7f;m.pose.orientation.w=1;m.pose.position.x=i?10:0;
        m.points.resize(2);m.points[1].y=i?3:0;m.points[1].x=i?0:50;
        array.markers.push_back(m);
    }
    ASSERT_TRUE(spin_until(node,[&]{marks->publish(array);std::lock_guard lock(paths_mutex);return paths.back().strokes.size()==2;}));
    {
        std::lock_guard lock(paths_mutex);const auto& m=paths.back();
        EXPECT_EQ(m.frame,"world");EXPECT_EQ(m.stamp_us,20000000u);
        EXPECT_FLOAT_EQ(m.strokes[1].width_m,.4f);EXPECT_FLOAT_EQ(m.strokes[1].min_px,4);EXPECT_FLOAT_EQ(m.strokes[1].rgba[1],.6f);
        EXPECT_EQ(m.strokes[1].points[0][0],10);EXPECT_EQ(m.strokes[1].points[1][1],3); // marker pose applied
    }
    array.markers.resize(1);array.markers[0].action=visualization_msgs::msg::Marker::DELETEALL;
    ASSERT_TRUE(spin_until(node,[&]{marks->publish(array);std::lock_guard lock(paths_mutex);return paths.back().strokes.empty();}));
}

namespace {
// Holds each drive command call while `hold` is set, like a pipe busy with a slow reply;
// records every call with the core's clock (GetTickCount64) at the call.
struct HeldCore {
    std::mutex mutex;std::condition_variable released;bool hold=false;std::vector<std::pair<json,uint64_t>> calls;
    json operator()(json request) {
        std::unique_lock lock(mutex);calls.emplace_back(request,bridge::ticks());
        if(request.at("action")=="command") released.wait(lock,[&]{return !hold;});
        return {{"accepted",true},{"epoch",7}};
    }
    void set_hold(bool value) {{std::lock_guard lock(mutex);hold=value;}released.notify_all();}
    std::vector<std::pair<json,uint64_t>> snapshot() {std::lock_guard lock(mutex);return calls;}
    size_t commands(int64_t sequence=-1) {
        size_t n=0;for(const auto& [call,at]:snapshot()) n+=call.at("action")=="command" && (sequence<0 || call.at("sequence")==sequence);return n;
    }
};
}

/// @brief 전송 대기 시간이 지난 명령의 남은 유효 시간 계산
TEST(RosEndpoint,CommandsThatWaitedForThePipeAgeAndKeepTheirWindow) {
    HeldCore core;
    // A longer age limit than the default 50 ms, so a command can wait 100 ms and still go.
    const char* args[]={"ros_endpoint_test","--ros-args","-p","max_command_age_ms:=150.0"};
    bridge::RosEndpoint endpoint(4,const_cast<char**>(args),[&](json request){return core(std::move(request));});
    auto node=std::make_shared<rclcpp::Node>("ros_endpoint_wait_test");
    auto commands=node->create_publisher<ets2_msgs::msg::DriveCommand>("/ets2/drive/command",rclcpp::QoS(1).best_effort());
    ASSERT_TRUE(spin_until(node,[&]{return commands->get_subscription_count()>0;}));
    ets2_msgs::msg::DriveCommand command;command.owner="test";command.epoch=7;command.axes=2;command.throttle=.3f;
    const auto send=[&](uint64_t sequence) {command.sequence=sequence;command.sent_steady_ns=steady_ns();commands->publish(command);};
    const auto stale=[&]{return endpoint.diagnostics().at("stale_commands").get<uint64_t>();};
    const auto hold_on=[&](uint64_t sequence) {
        core.set_hold(true);
        return spin_until(node,[&]{if(core.commands(sequence)) return true;send(sequence);return false;});
    };

    // The pipe holds command 1 for 250 ms. Command 2 arrives fresh and waits in the slot past
    // the 150 ms limit: it is dropped as stale, not forwarded with a new window.
    ASSERT_TRUE(hold_on(1));
    for(int i=0;i<3;++i) {send(2);std::this_thread::sleep_for(5ms);}
    std::this_thread::sleep_for(250ms);
    const auto stale_before=stale();
    core.set_hold(false);
    ASSERT_TRUE(spin_until(node,[&]{return stale()>stale_before;}));
    spin_until(node,[]{return false;},100ms);
    EXPECT_EQ(core.commands(2),0u);
    EXPECT_EQ(core.commands(),1u);

    // Command 4 waits 100 ms behind command 3: it goes, and its window still ends 200 ms
    // after receipt (the old code granted 200 ms from the forward, ~300 ms from receipt).
    ASSERT_TRUE(hold_on(3));
    for(int i=0;i<3;++i) {send(4);std::this_thread::sleep_for(5ms);}
    const auto received=bridge::ticks();
    std::this_thread::sleep_for(100ms);
    core.set_hold(false);
    ASSERT_TRUE(spin_until(node,[&]{return core.commands(4)>0;}));
    for(const auto& [call,at]:core.snapshot()) if(call.at("action")=="command" && call.at("sequence")==4) {
        // GetTickCount64 ticks in ~16 ms steps; the executor adds a few ms.
        EXPECT_LE(call.at("deadline_ms").get<uint64_t>(),received+200+40);
        EXPECT_GT(call.at("deadline_ms").get<uint64_t>(),at);
    }

    // A turn signal press rides on command 5: the command goes down the pipe first.
    command.left_signal_presses=1;
    ASSERT_TRUE(spin_until(node,[&]{
        for(const auto& [call,at]:core.snapshot()) if(call.at("action")=="signal") return true;
        send(5);return false;}));
    const auto calls=core.snapshot();
    const auto first=[&](const char* action) {
        for(size_t i=0;i<calls.size();++i) if(calls[i].first.at("action")==action && (std::string_view(action)!="command" || calls[i].first.at("sequence")==5)) return i;
        return calls.size();
    };
    EXPECT_LT(first("command"),first("signal"));
    // Every forwarded window is one the core accepts: after its now, at most now+200.
    for(const auto& [call,at]:calls) if(call.at("action")=="command") {
        EXPECT_GT(call.at("deadline_ms").get<uint64_t>(),at);EXPECT_LE(call.at("deadline_ms").get<uint64_t>(),at+200);
    }
}

// A core that answers like core 0.67.0 (refuses the press action) until made new, or like the
// loader refusing a pedal control without the pedals.
struct ControlCore {
    std::mutex mutex;std::vector<json> calls;bool old=true;std::string refuse; // refuse: a control the loader turns down
    json operator()(json request) {
        std::lock_guard lock(mutex);calls.push_back(request);
        if(request.value("action","")=="press") {
            if(old) throw std::runtime_error("Unknown driving action");
            return {{"accepted",request.at("control")!=refuse},{"control",request.at("control")}};
        }
        return {{"accepted",true},{"epoch",7},{"reason","armed"}};
    }
    std::vector<std::string> pressed() {
        std::lock_guard lock(mutex);std::vector<std::string> names;
        for(const auto& call:calls) if(call.value("action","")=="press") names.push_back(call.at("control"));
        return names;
    }
    bool commanded(uint64_t epoch) {
        std::lock_guard lock(mutex);
        for(const auto& call:calls) if(call.value("action","")=="command" && call.at("epoch")==epoch) return true;
        return false;
    }
    void reset(bool make_old,std::string turn_down="") {std::lock_guard lock(mutex);old=make_old;refuse=std::move(turn_down);calls.clear();}
};

/// @brief 게임 조작 버튼 입력을 필드 순서에 맞게 전달
TEST(RosEndpoint,ForwardsGameControlPressesInFieldOrder) {
    ControlCore core;
    bridge::RosEndpoint endpoint(0,nullptr,[&](json request){return core(std::move(request));});
    auto node=std::make_shared<rclcpp::Node>("ros_endpoint_control_test");
    auto commands=node->create_publisher<ets2_msgs::msg::DriveCommand>("/ets2/drive/command",rclcpp::QoS(1).best_effort());
    ASSERT_TRUE(spin_until(node,[&]{return commands->get_subscription_count()>0;}));
    ets2_msgs::msg::DriveCommand command;command.owner="test";command.epoch=7;command.axes=2;command.throttle=.3f;command.sequence=0;
    const auto send=[&]{++command.sequence;command.sent_steady_ns=steady_ns();commands->publish(command);};
    const auto diagnostics=[&]{return endpoint.diagnostics();};
    // The first command of the epoch sets the counts: nothing is pressed for them.
    command.attach_presses=5;command.horn_presses=2;
    ASSERT_TRUE(spin_until(node,[&]{send();return core.commanded(7);}));
    // Core 0.67.0 (or loader 0.49.0): each new count is tried and counted as rejected.
    command.attach_presses=6;
    ASSERT_TRUE(spin_until(node,[&]{send();return diagnostics().at("rejected_control_presses").get<uint64_t>()==1;}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(diagnostics().at("control_presses").get<uint64_t>(),0u);
    EXPECT_EQ(diagnostics().at("control_presses_by_name").at("attach").at("rejected"),1);
    EXPECT_EQ(core.pressed(),(std::vector<std::string>{"attach"}));
    // Core 0.68.0 with loader 0.50.0: one command with several new counts goes in field order
    // (attach, parking brake, gears, ..., engine, cruise control), each control's presses together.
    core.reset(false);
    command.attach_presses=7;command.parking_brake_presses=1;command.reverse_presses=2;command.engine_presses=1;command.cruise_resume_presses=1;
    ASSERT_TRUE(spin_until(node,[&]{send();return core.pressed().size()==6;}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(core.pressed(),(std::vector<std::string>{"attach","parkingbrake","reverse","reverse","engine","cruiectrlres"}));
    {
        std::lock_guard lock(core.mutex);
        for(const auto& call:core.calls) if(call.value("action","")=="press") {EXPECT_EQ(call.at("drive_owner"),"test");EXPECT_EQ(call.at("epoch"),7);}
    }
    EXPECT_EQ(diagnostics().at("control_presses").get<uint64_t>(),6u);
    // The loader turns a press down (e.g. the parking brake without the pedals): rejected, not retried.
    core.reset(false,"parkingbrake");
    command.parking_brake_presses=2;
    ASSERT_TRUE(spin_until(node,[&]{send();return core.pressed().size()==1;}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(core.pressed().size(),1u);
    EXPECT_EQ(diagnostics().at("control_presses_by_name").at("parkingbrake").at("rejected"),1);
    // More new counts than the loader's queue (8): the rest follow with later commands, none lost.
    core.reset(false);
    command.light_presses=12;
    ASSERT_TRUE(spin_until(node,[&]{send();return core.pressed().size()==12;}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_EQ(core.pressed().size(),12u);
    // A new epoch starts from its first command's counts.
    core.reset(false);
    command.epoch=8;command.light_presses=40;command.horn_presses=9;
    for(int i=0;i<3;++i) {send();spin_until(node,[]{return false;},20ms);}
    ASSERT_TRUE(spin_until(node,[&]{return core.commanded(8);}));
    spin_until(node,[]{return false;},200ms);
    EXPECT_TRUE(core.pressed().empty());
}

int main(int argc,char** argv) {
    // The test node publishes drive commands and HUD paths on the relay's topics. In the
    // relay's domain (pixi: 42) they would reach a running relay, so the test runs only in
    // the domain its CMakeLists.txt gives it (ENV through run_test.py).
    char* domain=nullptr;size_t length=0;
    const bool found=_dupenv_s(&domain,&length,"ROS_DOMAIN_ID")==0 && domain;
    const std::string value=found?domain:"";free(domain);
    if(value!=ETS2_TEST_ROS_DOMAIN) {
        std::fprintf(stderr,"ros_endpoint_test: ROS_DOMAIN_ID is '%s', expected %s; refusing to publish on another domain\n",value.c_str(),ETS2_TEST_ROS_DOMAIN);
        return 1;
    }
    std::printf("ros_endpoint_test: ROS_DOMAIN_ID=%s\n",value.c_str());
    testing::InitGoogleTest(&argc,argv);
    return RUN_ALL_TESTS();
}
