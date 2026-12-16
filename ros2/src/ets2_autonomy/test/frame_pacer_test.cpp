/// 검증 수준: 단위 시험
// drive_speed's frame timing (control/frame_pacer.hpp) over DDS: a frame follows a new state within a few
// ms, never sooner than the minimum spacing after the last frame, without state at its window's end, and
// with state faster than the grid at the grid's period on average.
// The single-frame cases run 10 times: the lower bounds hold in every run, the delays in the median.
#include "control/frame_pacer.hpp"
#include "control/node_spin.hpp"
#include <std_msgs/msg/u_int64.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

namespace {
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
constexpr FramePacing pacing{20ms,17ms,20ms,2ms};
constexpr auto tolerance=4ms;
constexpr int runs=10;

class FramePacerTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {if(!rclcpp::ok()) rclcpp::init(0,nullptr);}
    static void TearDownTestSuite() {rclcpp::shutdown();}
    void SetUp() override {
        node=std::make_shared<rclcpp::Node>("frame_pacer_test");
        source=std::make_shared<rclcpp::Node>("frame_pacer_test_source");
        sub=node->create_subscription<std_msgs::msg::UInt64>("/frame_pacer_test/state",rclcpp::QoS(1),[this](std_msgs::msg::UInt64::SharedPtr) {arrived=Clock::now();});
        pub=source->create_publisher<std_msgs::msg::UInt64>("/frame_pacer_test/state",rclcpp::QoS(1));
        for(const auto until=Clock::now()+5s;Clock::now()<until && !(sub->get_publisher_count() && pub->get_subscription_count());) std::this_thread::sleep_for(10ms);
        ASSERT_TRUE(sub->get_publisher_count() && pub->get_subscription_count());
    }
    Clock::time_point wait(FramePacer& pacer,bool complete=true) {
        return pacer.wait([&](Clock::time_point since) {return arrived>since;},[&] {return complete;});
    }
    // One frame: the state published at after the last frame's start (none: no state); the frame's start
    // and the state's publish time.
    std::pair<Clock::time_point,Clock::time_point> frame(FramePacer& pacer,Clock::time_point last,std::optional<Clock::duration> after,bool complete=true) {
        std::atomic<int64_t> published{0};
        std::jthread sender;
        if(after) sender=std::jthread([&,at=last+*after] {
            std::this_thread::sleep_until(at);
            published=Clock::now().time_since_epoch().count();
            pub->publish(std_msgs::msg::UInt64{});
        });
        const auto start=wait(pacer,complete);
        if(sender.joinable()) sender.join();
        return {start,Clock::time_point(Clock::duration(published.load()))};
    }
    static Clock::duration median(std::vector<Clock::duration> v) {std::sort(v.begin(),v.end());return v[v.size()/2];}
    const TimerResolution resolution;
    rclcpp::Node::SharedPtr node,source;
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr sub;
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr pub;
    Clock::time_point arrived{};
};

/// @brief 허용된 시간 안에 상태가 도착하면 즉시 제어 시작
TEST_F(FramePacerTest,AStateInTheWindowStartsAFrameAtOnce) {
    FramePacer pacer(node,pacing);
    auto last=wait(pacer);
    std::vector<Clock::duration> delay;
    for(int i=0;i<runs;++i) {
        const auto [start,published]=frame(pacer,last,21ms);
        EXPECT_GE(start,published);
        EXPECT_GE(start-last,pacing.min_spacing);
        delay.push_back(start-published);last=start;
    }
    EXPECT_LE(median(delay),tolerance);
}

/// @brief 상태가 너무 일찍 도착해도 최소 제어 간격 확보
TEST_F(FramePacerTest,AnEarlyStateWaitsForTheMinimumSpacing) {
    FramePacer pacer(node,pacing);
    auto last=wait(pacer);
    std::vector<Clock::duration> spacing;
    for(int i=0;i<runs;++i) {
        const auto [start,published]=frame(pacer,last,5ms);
        EXPECT_GE(start-last,pacing.min_spacing);
        spacing.push_back(start-last);last=start;
    }
    EXPECT_LE(median(spacing),pacing.period+tolerance);
}

/// @brief 상태 입력이 없을 때 대기 시간 상한에서 제어 시작
TEST_F(FramePacerTest,WithoutStateTheFrameStartsAtTheWindowsEnd) {
    FramePacer pacer(node,pacing);
    auto last=wait(pacer);
    std::vector<Clock::duration> late;
    for(int i=0;i<runs;++i) {
        const auto [start,published]=frame(pacer,last,std::nullopt);
        EXPECT_GE(start-last,pacing.period+pacing.late);
        late.push_back(start-last-pacing.period-pacing.late);last=start;
    }
    EXPECT_LE(median(late),tolerance);
}

/// @brief 불완전한 프레임은 추가 입력 대기 후 처리
TEST_F(FramePacerTest,AnIncompleteFrameWaitsTheSettleTime) {
    FramePacer pacer(node,pacing);
    auto last=wait(pacer);
    std::vector<Clock::duration> late;
    for(int i=0;i<runs;++i) {
        const auto [start,published]=frame(pacer,last,21ms,false);
        EXPECT_GE(start-published,pacing.settle);
        late.push_back(start-published-pacing.settle);last=start;
    }
    EXPECT_LE(median(late),tolerance);
}

// The game's 60 Hz state: frames at the 20 ms period on average, none closer than the minimum spacing.
/// @brief 60 Hz 상태 입력에서 평균 제어 주기 20 ms 유지
TEST_F(FramePacerTest,StateAt60HzKeepsThePeriod) {
    FramePacer pacer(node,pacing);
    std::atomic<bool> done{false};
    std::jthread sender([&] {
        for(auto at=Clock::now();!done;at+=std::chrono::microseconds(16667)) {std::this_thread::sleep_until(at);pub->publish(std_msgs::msg::UInt64{});}
    });
    std::vector<Clock::time_point> starts;
    for(const auto until=Clock::now()+2s;Clock::now()<until;) starts.push_back(wait(pacer));
    done=true;
    ASSERT_GT(starts.size(),50u);
    for(size_t i=2;i<starts.size();++i) EXPECT_GE(starts[i]-starts[i-1],pacing.min_spacing);
    const double mean_ms=std::chrono::duration<double,std::milli>(starts.back()-starts[1]).count()/double(starts.size()-2);
    EXPECT_NEAR(mean_ms,20,.5);
}
}
