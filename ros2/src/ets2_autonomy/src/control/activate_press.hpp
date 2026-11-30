#pragma once
// The planner's activate presses (/ets2/planning/activate, std_msgs/UInt32: the presses it has asked
// since it started; planning/toll_activate.hpp, a manual toll booth) as DriveCommand's
// activate_presses, which the relay turns into presses of the game's activate input (Enter by
// default): one for each count it has not seen in the owner's epoch. drive_speed counts its own
// presses up for its lifetime, as the turn signal's (turn_signal.hpp). No ROS here.
// - The planner's first count seen is a baseline: nothing is pressed for it. A count lower than the
//   last one seen (a restarted planner counts from 0 again) is a new baseline.
// - A rise while armed (in a session) is one press, however large: the planner asks one at a time,
//   seconds apart, and a jump never turns into a burst of Enter presses.
// - A rise outside a session (the standby, or before the first frame of one) is taken as seen and
//   never pressed later: Enter also acts at fuel stations and company gates.
#include <cstdint>
#include <optional>

struct ActivatePresses {
    uint32_t presses=0;   // DriveCommand activate_presses

    // count: the planner's latest count (none before its first message); armed: in a session.
    // Returns true when this call adds a press.
    bool update(std::optional<uint32_t> count,bool armed) {
        if(!count) return false;
        const bool rise=seen_ && *count>*seen_;
        seen_=*count;
        if(!rise || !armed) return false;
        ++presses;
        return true;
    }
private:
    std::optional<uint32_t> seen_;
};
