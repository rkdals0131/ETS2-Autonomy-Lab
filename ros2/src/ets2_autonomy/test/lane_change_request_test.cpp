// drive_speed's turn signal lane change request (control/lane_change_request.hpp). The reference
// below is the node's code before the move (gt_drive_node.cpp, 2026-11-22) with its log lines
// collected, except the end's line: the node chose "interrupted" by a merge being left, but it
// resets the merge when LCC stops steering, so an interrupted change read "done"; the reference
// now says interrupted when LCC stopped steering (2026-11-23). Random frames must give the same
// state and the same lines. Then the rules one by one, and the end with LCC's state and the merge
// as the node runs them.
#include "control/lane_change_request.hpp"
#include "control/lane_merge.hpp"
#include "control/lcc_state.hpp"
#include <gtest/gtest.h>
#include <optional>
#include <random>
#include <vector>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

namespace {
// One frame's world as the node sees it.
struct Frame {
    int signal=0;bool allowed=true,ready=true,own=false;
    LaneChangeRequest::Target target{true,-3.5,3.5};
    LaneGap gap{};
};

struct Before {
    int change_request=0,previous_signal=0,signal_used=0,changing=0;std::string change_waiting;uint64_t change_blocker=0;
    Clock::time_point signal_since{};
    std::vector<std::string> lines;
    // From "Turn signal" to the start's log line; merge_length stands for merge->length.
    void frame(const Frame& f,Clock::time_point now,bool cruise_engage,bool lcc,bool lcc_active,double merge_length) {
        const int signal=f.signal;
        if(signal!=previous_signal) {
            if(change_request && !signal) lines.push_back("Lane change request withdrawn");
            previous_signal=signal;signal_used=0;change_waiting.clear();change_blocker=0;signal_since=now;
        }
        change_request=signal && signal!=signal_used && cruise_engage && lcc?signal:0;
        const char* side_name=change_request<0?"left":"right";
        const auto wait=[&](const std::string& problem,uint64_t blocker=0) {
            if(problem!=change_waiting) lines.push_back(std::string("Lane change to the ")+side_name+" waits: "+problem);
            change_waiting=problem;change_blocker=blocker;
        };
        if(change_request && lcc_active && !changing && f.ready) {
            if(!f.target.exists) wait("no lane on that side");
            else {
                if(!(f.target.offset*change_request>.5*f.target.width && f.target.offset*change_request<1.6*f.target.width)) {
                    wait("that lane is not beside the truck");
                } else if(f.own && now-signal_since<3s) {
                    wait("turn signal on for 3 s");
                } else if(const auto problem=lane_gap_text(f.gap);!problem.empty()) {
                    wait(problem,f.gap.id);
                } else {
                    changing=change_request;signal_used=change_request;change_request=0;change_waiting.clear();change_blocker=0;
                    lines.push_back(std::string("Lane change to the ")+side_name+" over "+std::to_string(merge_length)+" m");
                }
            }
        }
    }
    void finish(bool merge,bool active) {
        if(changing && (!merge || !active)) {
            lines.push_back(std::string("Lane change to the ")+(changing<0?"left":"right")+(active?" done":" interrupted"));changing=0;
        }
    }
};

// The node's use of LaneChangeRequest, with the same log lines.
struct After {
    LaneChangeRequest change;
    std::vector<std::string> lines;
    int reads=0,gaps=0;
    void frame(const Frame& f,Clock::time_point now,bool cruise_engage,bool lcc,bool lcc_active,double merge_length) {
        const auto e=change.update(f.signal,now,cruise_engage && lcc,lcc_active && f.ready,f.own,[&](int){++reads;return f.target;},[&]{++gaps;return f.gap;});
        if(e.withdrawn) lines.push_back("Lane change request withdrawn");
        if(e.wait_changed) lines.push_back(std::string("Lane change to the ")+(change.request<0?"left":"right")+" waits: "+change.waiting);
        if(e.start) lines.push_back(std::string("Lane change to the ")+(change.changing<0?"left":"right")+" over "+std::to_string(merge_length)+" m");
    }
    void finish(bool merge,bool active) {
        if(const auto ended=change.finish(merge,active);ended.side) lines.push_back(std::string("Lane change to the ")+(ended.side<0?"left":"right")+(ended.interrupted?" interrupted":" done"));
    }
};

const auto t0=Clock::time_point{}+1h;
} // namespace

TEST(LaneChangeRequest,SameAsDriveSpeedsCodeOnRandomFrames) {
    std::mt19937 random(5);
    std::uniform_real_distribution<double> u(0,1);
    for(int run=0;run<300;++run) {
        Before before;After after;
        Frame f;bool merge=false;auto now=t0;
        for(int i=0;i<400;++i) {
            now+=std::chrono::milliseconds(int(u(random)*400));
            if(u(random)<.1) f.signal=u(random)<.4?0:u(random)<.5?-1:1;
            if(u(random)<.1) f.own=u(random)<.4;
            if(u(random)<.1) f.ready=u(random)<.8;
            if(u(random)<.1) f.target={u(random)<.8,(u(random)-.5)*12,3.5};
            if(u(random)<.2) f.gap=u(random)<.5?LaneGap{}:LaneGap{LaneGap::Kind(1+int(u(random)*3)),u(random)*40,uint64_t(1+u(random)*3)};
            const bool cruise=u(random)<.95,lcc=u(random)<.95,active=u(random)<.9;
            before.frame(f,now,cruise,lcc,active,42);after.frame(f,now,cruise,lcc,active,42);
            if(before.changing && u(random)<.1) merge=false;
            if(u(random)<.3) merge=true;
            const bool active_after=u(random)<.9;
            before.finish(merge,active_after);after.finish(merge,active_after);
            ASSERT_EQ(after.change.request,before.change_request)<<run<<" "<<i;
            ASSERT_EQ(after.change.changing,before.changing)<<run<<" "<<i;
            ASSERT_EQ(after.change.waiting,before.change_waiting)<<run<<" "<<i;
            ASSERT_EQ(after.change.blocker,before.change_blocker)<<run<<" "<<i;
        }
        ASSERT_EQ(after.lines,before.lines)<<run;
    }
}

TEST(LaneChangeRequest,DriverSignalOnBeforeEngagingStartsOnceReady) {
    After a;Frame f;f.signal=-1;
    // On before engaging (not allowed: standby, or LCC off): no request yet.
    a.frame(f,t0,false,true,false,40);
    EXPECT_EQ(a.change.request,0);
    // Engaged, LCC still searching: requested, not checked.
    a.frame(f,t0+1s,true,true,false,40);
    EXPECT_EQ(a.change.request,-1);EXPECT_EQ(a.reads,0);
    // LCC steers on the followed lane: a lane left, one lane over, gap free: starts.
    a.frame(f,t0+2s,true,true,true,40);
    EXPECT_EQ(a.change.changing,-1);EXPECT_EQ(a.change.request,0);
    EXPECT_EQ(a.lines,(std::vector<std::string>{"Lane change to the left over "+std::to_string(40.0)+" m"}));
    // The lever still on: no second request, and nothing checked while the change runs.
    a.finish(true,true);
    a.frame(f,t0+3s,true,true,true,40);
    EXPECT_EQ(a.change.request,0);EXPECT_EQ(a.reads,1);
    a.finish(false,true);
    EXPECT_EQ(a.lines.back(),"Lane change to the left done");EXPECT_EQ(a.change.changing,0);
    a.frame(f,t0+4s,true,true,true,40);
    EXPECT_EQ(a.change.request,0);EXPECT_EQ(a.reads,1);
}

TEST(LaneChangeRequest,SignalWithdrawnWhileWaiting) {
    After a;Frame f;f.signal=1;f.target={true,3.5,3.5};f.gap={LaneGap::Behind,12.4,77};
    a.frame(f,t0,true,true,true,40);
    EXPECT_EQ(a.change.waiting,"vehicle behind at 12 m");EXPECT_EQ(a.change.blocker,77u);
    EXPECT_EQ(a.lines,(std::vector<std::string>{"Lane change to the right waits: vehicle behind at 12 m"}));
    a.frame(f,t0+20ms,true,true,true,40);
    EXPECT_EQ(a.lines.size(),1u);                                     // the same reason: logged once
    f.signal=0;a.frame(f,t0+40ms,true,true,true,40);
    EXPECT_EQ(a.lines.back(),"Lane change request withdrawn");
    EXPECT_EQ(a.change.request,0);EXPECT_EQ(a.change.waiting,"");EXPECT_EQ(a.change.blocker,0u);
    // Withdrawn only when a request waited: a lever going off without one logs nothing.
    After b;Frame g;g.signal=1;b.frame(g,t0,false,true,true,40);g.signal=0;b.frame(g,t0+1s,false,true,true,40);
    EXPECT_TRUE(b.lines.empty());
}

TEST(LaneChangeRequest,NoLaneOrNotBesideTheTruck) {
    After a;Frame f;f.signal=-1;f.target={false,0,0};
    a.frame(f,t0,true,true,true,40);
    EXPECT_EQ(a.change.waiting,"no lane on that side");EXPECT_EQ(a.gaps,0);
    // A left lane: the truck right of it by 0.5 to 1.6 of its width, both ends excluded.
    for(const auto& [offset,beside]:std::vector<std::pair<double,bool>>{{-1.75,false},{-1.76,true},{-5.58,true},{-5.62,false},{3.5,false}}) {
        After b;Frame g;g.signal=-1;g.target={true,offset,3.5};
        b.frame(g,t0,true,true,true,40);
        EXPECT_EQ(b.change.changing==-1,beside)<<offset;
        if(!beside) EXPECT_EQ(b.change.waiting,"that lane is not beside the truck")<<offset;
    }
}

TEST(LaneChangeRequest,OwnSignalShowsFor3sTheDriversDoesNot) {
    After a;Frame f;f.signal=1;f.target={true,3.5,3.5};f.own=true;
    a.frame(f,t0,true,true,true,40);
    EXPECT_EQ(a.change.waiting,"turn signal on for 3 s");EXPECT_EQ(a.gaps,0);
    a.frame(f,t0+2999ms,true,true,true,40);
    EXPECT_EQ(a.change.changing,0);
    a.frame(f,t0+3s,true,true,true,40);
    EXPECT_EQ(a.change.changing,1);
    // The 3 s count from when the lever went on, even before the assistance engaged.
    After b;Frame g;g.signal=1;g.target={true,3.5,3.5};g.own=true;
    b.frame(g,t0,false,false,false,40);
    b.frame(g,t0+3s,true,true,true,40);
    EXPECT_EQ(b.change.changing,1);
    // The driver's: at once.
    After c;Frame h;h.signal=1;h.target={true,3.5,3.5};
    c.frame(h,t0,true,true,true,40);
    EXPECT_EQ(c.change.changing,1);
}

TEST(LaneChangeRequest,SecondChangeNeedsTheLeverOffAndOnAgain) {
    After a;Frame f;f.signal=-1;
    a.frame(f,t0,true,true,true,40);a.finish(false,true);           // changed (merge done at once)
    ASSERT_EQ(a.lines.size(),2u);
    for(int i=1;i<10;++i) a.frame(f,t0+i*1s,true,true,true,40);
    EXPECT_EQ(a.change.changing,0);EXPECT_EQ(a.change.request,0);EXPECT_EQ(a.reads,1);
    f.signal=0;a.frame(f,t0+10s,true,true,true,40);
    f.signal=-1;a.frame(f,t0+11s,true,true,true,40);
    EXPECT_EQ(a.change.changing,-1);EXPECT_EQ(a.reads,2);
    // To the other side directly: a new request too.
    a.finish(false,true);
    f.signal=1;f.target={true,3.5,3.5};a.frame(f,t0+12s,true,true,true,40);
    EXPECT_EQ(a.change.changing,1);
    // Hazards are no request (and reset the count like off).
    After h;Frame g;g.signal=0;h.frame(g,t0,true,true,true,40);
    EXPECT_EQ(h.change.request,0);EXPECT_EQ(h.reads,0);
}

TEST(LaneChangeRequest,ChangeEndsWhenLccStopsSteering) {
    After a;Frame f;f.signal=-1;
    a.frame(f,t0,true,true,true,40);
    a.finish(true,true);EXPECT_EQ(a.change.changing,-1);
    // The driver steers (LCC yields): the merge is reset with it, and the change is interrupted,
    // not done.
    a.finish(false,false);
    EXPECT_EQ(a.lines.back(),"Lane change to the left interrupted");EXPECT_EQ(a.change.changing,0);
    EXPECT_EQ(a.change.interrupted,-1);
    // Kept until the next change starts, which clears it; that one done leaves it clear.
    f.signal=0;a.frame(f,t0+1s,true,true,true,40);
    EXPECT_EQ(a.change.interrupted,-1);
    f.signal=1;f.target={true,3.5,3.5};a.frame(f,t0+2s,true,true,true,40);
    EXPECT_EQ(a.change.changing,1);EXPECT_EQ(a.change.interrupted,0);
    a.finish(false,true);
    EXPECT_EQ(a.lines.back(),"Lane change to the right done");EXPECT_EQ(a.change.interrupted,0);
    // LCC stopping on the frame a merge is still left: interrupted too.
    f.signal=0;a.frame(f,t0+3s,true,true,true,40);f.signal=-1;f.target={true,-3.5,3.5};a.frame(f,t0+4s,true,true,true,40);
    a.finish(true,false);
    EXPECT_EQ(a.lines.back(),"Lane change to the left interrupted");EXPECT_EQ(a.change.interrupted,-1);
}

// The end of a change as gt_drive_node.cpp runs it each frame: LCC's state (lcc_state.hpp), the
// merge reset when LCC stops steering, the merge's done check, then finish().
TEST(LaneChangeRequest,DoneOrInterruptedWithLccAndTheMerge) {
    struct Node {
        LaneChangeRequest change;LccState lcc;std::optional<LaneMerge> merge;
        LaneChangeRequest::Ended ended;
        // One frame: the truck at lane distance s and offset from the target lane.
        void frame(double s,double offset,bool driver_steering) {
            const auto fit=lane_fit(offset,0,merge?merge->at(s).offset:0,3.5,20);
            const auto step=lcc.update(true,true,true,driver_steering,fit,false);
            if(step.merge_reset) merge.reset();
            else if(step.merge_start) merge=LaneMerge::start(s,offset,0,20);
            if(merge && merge->done(s)) merge.reset();
            if(const auto e=change.finish(merge.has_value(),lcc.state==Lcc::Active);e.side) ended=e;
        }
        // Engaged and steering on the followed lane, then a change to the left starts from
        // 3.5 m right of the target lane (the node's start: the merge from there).
        void start() {
            frame(0,0,false);
            ASSERT_EQ(lcc.state,Lcc::Active);
            Frame f;f.signal=-1;
            ASSERT_TRUE(change.update(f.signal,t0,true,true,false,[&](int){return f.target;},[&]{return f.gap;}).start);
            merge=LaneMerge::start(1,-3.5,0,20,.5,2);
        }
    };
    // Steered all the way: done once the merge is done, the truck on the target lane's centre.
    Node done;done.start();
    const double length=done.merge->length;
    double s=1;
    for(;done.change.changing && s<300;s+=.4) done.frame(s,done.merge?done.merge->at(s).offset:0,false);
    EXPECT_EQ(done.ended.side,-1);EXPECT_FALSE(done.ended.interrupted);EXPECT_EQ(done.change.interrupted,0);
    EXPECT_EQ(done.lcc.state,Lcc::Active);
    EXPECT_GE(s,1+length);                                               // not before the merge's length
    // The driver steers halfway: LCC yields, the merge is reset, interrupted.
    Node taken;taken.start();
    for(s=1;s<10;s+=.4) taken.frame(s,taken.merge->at(s).offset,false);
    ASSERT_EQ(taken.change.changing,-1);
    taken.frame(s,taken.merge->at(s).offset,true);
    EXPECT_EQ(taken.lcc.state,Lcc::Yield);EXPECT_FALSE(taken.merge.has_value());
    EXPECT_EQ(taken.ended.side,-1);EXPECT_TRUE(taken.ended.interrupted);EXPECT_EQ(taken.change.interrupted,-1);
    // The truck leaves the merge's path (over half a lane off it): LCC searches, interrupted.
    Node off;off.start();
    off.frame(1.4,off.merge->at(1.4).offset+2,false);
    EXPECT_EQ(off.lcc.state,Lcc::Search);
    EXPECT_EQ(off.ended.side,-1);EXPECT_TRUE(off.ended.interrupted);
}
