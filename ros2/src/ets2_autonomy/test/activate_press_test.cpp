/// 검증 수준: 단위 시험
// drive_speed's path for the planner's activate requests (control/activate_press.hpp): the planner's
// count on /ets2/planning/activate into DriveCommand's activate_presses, only while armed.
#include "control/activate_press.hpp"
#include <gtest/gtest.h>

/// @brief 첫 요청 횟수를 기준값으로 삼아 중복 입력 방지
TEST(ActivatePresses,TheFirstCountIsABaseline) {
    ActivatePresses a;
    EXPECT_FALSE(a.update(std::nullopt,true));                         // no message yet
    EXPECT_FALSE(a.update(4u,true));                                    // a planner that asked before
    EXPECT_EQ(a.presses,0u);
    EXPECT_FALSE(a.update(4u,true));                                    // the same count again
    EXPECT_EQ(a.presses,0u);
}

/// @brief 활성 상태에서 증가한 횟수만큼 버튼 동작 전달
TEST(ActivatePresses,EachRiseWhileArmedIsOnePress) {
    ActivatePresses a;
    a.update(0u,true);
    EXPECT_TRUE(a.update(1u,true));EXPECT_EQ(a.presses,1u);
    EXPECT_FALSE(a.update(1u,true));EXPECT_EQ(a.presses,1u);            // repeated: no press
    EXPECT_TRUE(a.update(2u,true));EXPECT_EQ(a.presses,2u);
    // A jump is one press, not a burst.
    EXPECT_TRUE(a.update(7u,true));EXPECT_EQ(a.presses,3u);
    EXPECT_FALSE(a.update(7u,true));EXPECT_EQ(a.presses,3u);
    // A message missed in between: the next rise still counts once.
    EXPECT_TRUE(a.update(9u,true));EXPECT_EQ(a.presses,4u);
}

/// @brief 기능이 꺼져 있을 때 받은 요청은 다시 켜도 실행하지 않음
TEST(ActivatePresses,RisesOutsideASessionAreNeverPressed) {
    ActivatePresses a;
    a.update(0u,false);
    EXPECT_FALSE(a.update(1u,false));EXPECT_FALSE(a.update(2u,false));
    EXPECT_EQ(a.presses,0u);
    // Armed again: the count already seen is not pressed later; a new one is.
    EXPECT_FALSE(a.update(2u,true));EXPECT_EQ(a.presses,0u);
    EXPECT_TRUE(a.update(3u,true));EXPECT_EQ(a.presses,1u);
}

/// @brief 계획기 재시작 시 새 요청 횟수를 기준으로 재설정
TEST(ActivatePresses,ARestartedPlannerIsANewBaseline) {
    ActivatePresses a;
    a.update(0u,true);a.update(1u,true);a.update(2u,true);
    ASSERT_EQ(a.presses,2u);
    EXPECT_FALSE(a.update(0u,true));EXPECT_EQ(a.presses,2u);             // counts from 0 again
    EXPECT_TRUE(a.update(1u,true));EXPECT_EQ(a.presses,3u);
    // The counter keeps counting up for the relay across sessions (one object for the node's life).
    a.update(1u,false);
    EXPECT_TRUE(a.update(2u,true));EXPECT_EQ(a.presses,4u);
}
