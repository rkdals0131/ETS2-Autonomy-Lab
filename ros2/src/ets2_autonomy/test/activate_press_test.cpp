// drive_speed's path for the planner's activate requests (control/activate_press.hpp): the planner's
// count on /ets2/planning/activate into DriveCommand's activate_presses, only while armed.
#include "control/activate_press.hpp"
#include <gtest/gtest.h>

TEST(ActivatePresses,TheFirstCountIsABaseline) {
    ActivatePresses a;
    EXPECT_FALSE(a.update(std::nullopt,true));                         // no message yet
    EXPECT_FALSE(a.update(4u,true));                                    // a planner that asked before
    EXPECT_EQ(a.presses,0u);
    EXPECT_FALSE(a.update(4u,true));                                    // the same count again
    EXPECT_EQ(a.presses,0u);
}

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

TEST(ActivatePresses,RisesOutsideASessionAreNeverPressed) {
    ActivatePresses a;
    a.update(0u,false);
    EXPECT_FALSE(a.update(1u,false));EXPECT_FALSE(a.update(2u,false));
    EXPECT_EQ(a.presses,0u);
    // Armed again: the count already seen is not pressed later; a new one is.
    EXPECT_FALSE(a.update(2u,true));EXPECT_EQ(a.presses,0u);
    EXPECT_TRUE(a.update(3u,true));EXPECT_EQ(a.presses,1u);
}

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
