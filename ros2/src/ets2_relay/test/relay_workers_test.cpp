/// 검증 수준: 구성요소 시험
/// @covers ../../../../bridge/windows/relay_workers.hpp
#include "relay_workers.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

// A Win32 timed wait without a raised timer resolution ends on the 15.6 ms system tick, so a
// consumer that sleeps between empty pops sees a hand-off of up to one tick. A waiting pop must
// wake on the push itself.
/// @brief 대기 중인 소비자가 새 메시지를 받기까지 지연의 중앙값 검사
TEST(LatestQueue,WaitingPopWakesOnPushWithinAFewMilliseconds) {
    bridge::LatestQueue<int> queue;
    std::vector<double> latency_ms;
    std::jthread consumer([&]{
        for(int i=0;i<20;++i) {int value{};uint64_t pushed_us{};
            if(queue.pop_wait(value,1s,&pushed_us)) latency_ms.push_back((bridge::microseconds()-pushed_us)/1000.0);}
    });
    for(int i=0;i<20;++i) {std::this_thread::sleep_for(20ms);queue.push(i);}
    consumer.join();
    ASSERT_EQ(latency_ms.size(),20u);
    std::sort(latency_ms.begin(),latency_ms.end());
    EXPECT_LT(latency_ms[latency_ms.size()/2],2.0);
}

/// @brief 큐가 닫히면 대기 시간이 끝나기 전에 소비자가 깨어나는지 검사
TEST(LatestQueue,CloseWakesAWaitingPopBeforeItsTimeout) {
    bridge::LatestQueue<int> queue;
    std::atomic<uint64_t> returned_us{0};bool got=true;
    std::jthread consumer([&]{int value{};got=queue.pop_wait(value,10s);returned_us=bridge::microseconds();});
    std::this_thread::sleep_for(50ms);
    const auto closed_us=bridge::microseconds();queue.close();
    consumer.join();
    EXPECT_FALSE(got);
    EXPECT_LT((returned_us-closed_us)/1000.0,1000.0);
}

/// @brief 세 번째 메시지 도착 시 가장 오래된 메시지를 반환하고 최근 두 건 유지
TEST(LatestQueue,KeepsTheNewestTwoAndHandsBackTheDropped) {
    bridge::LatestQueue<int> queue;int retired=0;
    EXPECT_FALSE(queue.push(1,&retired));EXPECT_FALSE(queue.push(2,&retired));
    EXPECT_TRUE(queue.push(3,&retired));EXPECT_EQ(retired,1);
    int value{};
    ASSERT_TRUE(queue.pop_wait(value,0ms));EXPECT_EQ(value,2);
    ASSERT_TRUE(queue.pop(value));EXPECT_EQ(value,3);
    EXPECT_FALSE(queue.pop_wait(value,0ms));
}
