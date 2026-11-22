#pragma once
// drive_speed's turn signal lane change (cruise mode with LCC): the request from the turn signal
// lever, why it waits, when it starts, and the change under way until merged. No ROS here; the
// caller reads the target lane, merges and logs.
// - The lever being on to one side is the request, whenever it went on (before engaging, before
//   the side lane appears); hazards (both on) are none. It waits until the change can start, one
//   change per time the lever goes on: after a change the lever has to go off (or to the other
//   side) and on again for the next.
// - A change can start while LCC steers on the followed lane (the provider's file, not a side
//   lane), with the truck on it and no change under way. It then waits, in this order, for: a
//   lane on that side; that lane one lane over (the truck's offset from it between 0.5 and 1.6
//   of its width, on the far side: a left lane has the truck right of it, offset < 0); the
//   assistance's own signal on for 3 s (the driver's starts as soon as the gap allows); the gap
//   (lane_gap.hpp).
// - The lever going off while a request waits withdraws it.
// - The change runs until its merge is done or LCC stops steering. Done: the merge reached the
//   target lane's centre while LCC steered. Interrupted: LCC stopped steering first (the driver's
//   steering, the truck off the merge's path, LCC off); the caller resets the merge with it, so
//   "no merge" alone does not tell the two apart.
#include "lane_gap.hpp"
#include <chrono>
#include <cstdint>
#include <string>

struct LaneChangeRequest {
    using Clock=std::chrono::steady_clock;
    int request=0;          // the side requested and waiting this frame, 0 none
    int changing=0;         // the side of the change under way, 0 none
    std::string waiting;    // why the request waits ("" not waiting or not checked yet)
    uint64_t blocker=0;     // the vehicle in the gap while it waits for one
    int interrupted=0;      // the side of the last change if it was interrupted, 0 none; kept until the next change starts

    // The target lane as the caller found it: exists, the truck's offset from it, its width.
    struct Target {bool exists=false;double offset=0,width=0;};
    struct Events {
        bool withdrawn=false;     // the lever went off while a request waited
        bool wait_changed=false;  // waiting has a new reason (log it)
        bool start=false;         // the change starts now (changing: its side)
    };

    // Once per frame. signal: the lever (-1 left, 1 right, 0 off, hazards or unknown); allowed:
    // cruise mode with LCC enabled; ready: LCC steers on the followed lane and the truck is on it;
    // own_signal: the assistance set the current signal (TurnSignalControl::by == 2).
    // read_target(side) -> Target and gap() -> LaneGap are called only when the request is checked,
    // in that order and only as far as the checks go.
    template<class ReadTarget,class Gap>
    Events update(int signal,Clock::time_point now,bool allowed,bool ready,bool own_signal,ReadTarget&& read_target,Gap&& gap) {
        using namespace std::chrono_literals;
        Events e;
        if(signal!=previous_signal_) {
            e.withdrawn=request && !signal;
            previous_signal_=signal;used_=0;waiting.clear();blocker=0;since_=now;
        }
        request=signal && signal!=used_ && allowed?signal:0;
        const auto wait=[&](const std::string& problem,uint64_t id=0) {
            e.wait_changed=problem!=waiting;
            waiting=problem;blocker=id;
        };
        if(request && ready && !changing) {
            const Target target=read_target(request);
            if(!target.exists) wait("no lane on that side");
            else if(!(target.offset*request>.5*target.width && target.offset*request<1.6*target.width)) wait("that lane is not beside the truck");
            else if(own_signal && now-since_<3s) wait("turn signal on for 3 s");
            else if(const auto g=gap();!g.free()) wait(lane_gap_text(g),g.id);
            else {
                changing=request;used_=request;request=0;waiting.clear();blocker=0;interrupted=0;
                e.start=true;
            }
        }
        return e;
    }
    // The change that ended this frame: its side (0 none) and whether it was interrupted.
    struct Ended {int side=0;bool interrupted=false;};
    // After LCC's state for the frame (merging: a merge is left after the caller's reset and done
    // checks; steering: LCC is Active). The change ends when its merge is done (merging false)
    // while LCC steers, or is interrupted when LCC stopped steering, whatever is left of the merge.
    Ended finish(bool merging,bool steering) {
        if(!changing || (merging && steering)) return {};
        const Ended ended{changing,!steering};
        changing=0;interrupted=ended.interrupted?ended.side:0;
        return ended;
    }
private:
    int previous_signal_=0,used_=0;
    Clock::time_point since_{};
};
