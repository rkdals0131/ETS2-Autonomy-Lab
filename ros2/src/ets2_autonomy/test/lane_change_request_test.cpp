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
#include "control/turn_signal.hpp"
#include <gtest/gtest.h>
#include <functional>
#include <numbers>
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

// Bug A (2026-12-01 02:30:43): the planner wanted right, drive_speed pressed the lever, the game
// showed it three frames later, and in that frame the request was checked with the attribution
// of the frame before (off), so the assistance's own signal read as the driver's and the change
// started at once. gt_drive_node.cpp now observes the lever before the request: the frames below
// run in the node's order (observe, request, then the press for the planner's wish).
TEST(LaneChangeRequest,OwnSignalIsOwnFromTheFrameTheLeverChanges) {
    struct Result {Clock::time_point on{},started{};std::string waited;int by_at_start=0;};
    const auto run=[](bool observe_first) {
        TurnSignalControl signals;LaneChangeRequest change;int lever=0;Result r;bool on=false,started=false;
        const LaneChangeRequest::Target beside{true,3.5,3.5};
        for(int i=0;i<300 && !started;++i) {                            // 50 Hz frames
            const auto now=t0+i*20ms;const double t=i*.02;
            if(i==3) lever=1;                                           // the press of frame 0 shows in frame 3
            if(lever && !on) {on=true;r.on=now;}
            if(observe_first) signals.observe(t,lever);
            const auto e=change.update(lever,now,true,true,signals.by==2,[&](int){return beside;},[]{return LaneGap{};});
            if(change.waiting.size()) r.waited=change.waiting;
            if(e.start) {started=true;r.started=now;}
            signals.update(t,1,lever);                                  // the planner wants right from frame 0
            if(e.start) r.by_at_start=signals.by;
        }
        return r;
    };
    const auto fixed=run(true);
    EXPECT_EQ(fixed.waited,"turn signal on for 3 s");
    EXPECT_EQ(fixed.started-fixed.on,3s);                               // its own 3 s from the lever's frame
    // The order before: started in the lever's frame, then attributed to the assistance (the
    // recording's AssistState: lane_change_active 1 with turn_signal_by 2 in the same message).
    const auto before=run(false);
    EXPECT_EQ(before.started,before.on);
    EXPECT_EQ(before.by_at_start,2);
}

// A junction's turn signal (2026-12-01, docs/39): the planner wants -2/2, drive_speed presses the
// lever as for a lane change, but the request reads it through lane_change_signal(): no lane change
// however long it is on beside a free lane. A switch to the lane change's signal on the same side
// (the lever stays on) is a new request with its own 3 s; the driver's lever starts at once, as
// before. Frames in the node's order (gt_drive_node.cpp): the lever observed with the planner's
// request, the request, then the press; a press shows on the lever in the next frame.
TEST(LaneChangeRequest,JunctionTurnSignalStartsNoLaneChange) {
    struct Node {
        TurnSignalControl signals;LaneChangeRequest change;int lever=0,press=0;
        std::vector<int> starts;
        void frame(int i,std::optional<int> wanted) {
            const auto now=t0+i*20ms;const double t=i*.02;
            if(press) {lever=lever==press?0:press;press=0;}
            signals.observe(t,lever,wanted);
            const LaneChangeRequest::Target beside{true,3.5*(lever<0?-1:1),3.5};
            if(change.update(signals.lane_change_signal(lever),now,true,!change.changing,signals.by==2,[&](int){return beside;},[]{return LaneGap{};}).start) starts.push_back(i);
            const auto before=signals.left+signals.right;const auto left=signals.left;
            signals.update(t,wanted,lever);
            if(signals.left+signals.right!=before) press=signals.left!=left?-1:1;
        }
    };
    Node a;
    for(int i=0;i<600;++i) a.frame(i,2);                              // 12 s of the turn signal right
    EXPECT_EQ(a.lever,1);EXPECT_EQ(a.signals.right,1u);EXPECT_EQ(a.signals.by,2);EXPECT_TRUE(a.signals.turn);
    EXPECT_TRUE(a.starts.empty());EXPECT_EQ(a.change.request,0);EXPECT_EQ(a.change.waiting,"");
    // The planner now wants a lane change to the right: the lever stays on, the request starts 3 s later.
    for(int i=600;i<800;++i) a.frame(i,1);
    EXPECT_EQ(a.signals.right,1u);EXPECT_FALSE(a.signals.turn);
    ASSERT_EQ(a.starts.size(),1u);EXPECT_EQ(a.starts[0],750);
    // Left, and the planner gone with it on (the dead-man turns it off): never a lane change.
    Node b;
    for(int i=0;i<300;++i) b.frame(i,-2);
    for(int i=300;i<400;++i) b.frame(i,std::nullopt);
    EXPECT_EQ(b.lever,0);EXPECT_EQ(b.signals.left,2u);EXPECT_TRUE(b.starts.empty());
    // The driver's lever on while the planner wants its turn signal: the driver's request, at once, and
    // never pressed.
    Node c;c.lever=1;
    for(int i=0;i<10;++i) c.frame(i,2);
    EXPECT_EQ(c.signals.by,1);EXPECT_FALSE(c.signals.turn);
    ASSERT_EQ(c.starts.size(),1u);EXPECT_EQ(c.starts[0],0);
    EXPECT_EQ(c.signals.left+c.signals.right,0u);
    // The driver's lever to the other side of the assistance's turn signal: the driver's at once too.
    Node d;
    for(int i=0;i<100;++i) d.frame(i,2);
    ASSERT_EQ(d.lever,1);
    d.lever=-1;
    for(int i=100;i<110;++i) d.frame(i,2);
    EXPECT_EQ(d.signals.by,1);ASSERT_EQ(d.starts.size(),1u);EXPECT_EQ(d.starts[0],100);
}

namespace {
// A lane along x, 1 m apart, from x0 to x1 at y(x).
LanePath lane_on(const std::function<double(double)>& y,double x0=-100,double x1=600,double width=4.5) {
    std::vector<std::array<double,2>> xy;
    for(double x=x0;x<=x1;x+=1) xy.push_back({x,y(x)});
    return LanePath(xy,width);
}
} // namespace

// Problem C (2026-12-01 02:31:21): the driver signalled right into an exit lane already splitting
// off at 7.2 degrees, 3.17 m beside (lane 4.5 m); the merge planned 207 m while the lane went
// away. Before a start the target is sampled against the followed lane over the merge's stretch.
TEST(LaneChangeRequest,TargetLaneMustStayBesideOverTheMerge) {
    const auto followed=lane_on([](double){return 0.0;});
    // The recording's merge: 3.17 m off the target, heading 7.2 degrees against it, 23.7 m/s,
    // drive_speed's lane change settings (0.9 m/s^2, 4 s): about 207 m.
    const double split=7.2*std::numbers::pi/180;
    const auto merge=LaneMerge::start(100,3.17,split,23.7,.9,4);
    EXPECT_NEAR(merge.length,207,3);
    // Splitting off from x = 0 at 7.2 degrees: one lane over at the start, 7.2 m (1.6 widths)
    // away 32 m later.
    const auto exit=lane_on([&](double x){return -3.17-std::tan(split)*x;},0);
    EXPECT_EQ(lane_along(followed,exit,0,merge.length,1),LaneAlong::Leaves);
    EXPECT_EQ(lane_along(followed,exit,0,25,1),LaneAlong::Beside);         // a short stretch still beside
    // Parallel, one lane to the right (and to the left).
    const auto right=lane_on([](double){return -4.5;}),left=lane_on([](double){return 4.5;});
    const auto parallel=LaneMerge::start(100,4.5,0,23.7,.9,4).length;
    EXPECT_EQ(lane_along(followed,right,100,parallel,1),LaneAlong::Beside);
    EXPECT_EQ(lane_along(followed,left,100,parallel,-1),LaneAlong::Beside);
    EXPECT_EQ(lane_along(followed,left,100,parallel,1),LaneAlong::Merges); // the wrong side
    // An on-ramp lane that ends by joining ours: 4.5 m right until x = 60, then over 120 m into
    // our lane (the recording's first change at 02:30:43 went into such a lane: the truck was back
    // on its own lane after it). From x = 0 (s 100): joins within the merge.
    const auto ramp=lane_on([](double x){return x<60?-4.5:x<180?-4.5*(180-x)/120:0.0;});
    EXPECT_GT(parallel,120);
    EXPECT_EQ(lane_along(followed,ramp,100,parallel,1),LaneAlong::Merges);
    EXPECT_EQ(lane_along(followed,ramp,0,parallel,1),LaneAlong::Beside);    // from x = -100: done before it bends in
    // A target lane that ends 60 m ahead; our own lane ending instead is no reason.
    const auto ending=lane_on([](double){return -4.5;},-100,60);
    EXPECT_EQ(lane_along(followed,ending,100,parallel,1),LaneAlong::Ends);
    const auto short_followed=lane_on([](double){return 0.0;},-100,60);
    EXPECT_EQ(lane_along(short_followed,right,100,parallel,1),LaneAlong::Beside);
    // The request waits with the reason (and never asks for the gap); the driver's signal too.
    After a;Frame f;f.signal=1;f.target={true,3.17,4.5,LaneAlong::Leaves};
    a.frame(f,t0,true,true,true,207);
    EXPECT_EQ(a.change.waiting,"that lane leaves this one within the lane change");
    EXPECT_EQ(a.change.changing,0);EXPECT_EQ(a.gaps,0);
    f.target.along=LaneAlong::Merges;a.frame(f,t0+20ms,true,true,true,207);
    EXPECT_EQ(a.change.waiting,"that lane merges with this one within the lane change");
    f.target.along=LaneAlong::Beside;a.frame(f,t0+40ms,true,true,true,207);
    EXPECT_EQ(a.change.changing,1);
}

// S48 (the sim's koln exits): an exit lane beside the followed one that splits off late in the merge,
// when the merge's path is already on it, is a target (LeavesAfterMerge: the route's change into it
// starts); lane_beside (the planner's overtake and keep right) still says Leaves. One that splits off
// early, with the path between the two lanes, stays Leaves.
TEST(LaneChangeRequest,ExitLaneThatSplitsOffAfterThePathIsOnIt) {
    const auto followed=lane_on([](double){return 0.0;});
    const auto merge=LaneMerge::start(100,4.5,0,23.7,.9,4);   // from x = 0 (s 100)
    const double L=merge.length,split=15*std::numbers::pi/180;
    const auto late=lane_on([&](double x){return x<.8*L?-4.5:-4.5-std::tan(split)*(x-.8*L);});
    EXPECT_EQ(lane_beside(followed,late,100,L,1),LaneAlong::Leaves);
    EXPECT_EQ(lane_along(followed,late,100,L,1),LaneAlong::LeavesAfterMerge);
    EXPECT_EQ(lane_along(followed,late,100,L,1,&merge),LaneAlong::LeavesAfterMerge);
    const auto early=lane_on([&](double x){return x<.2*L?-4.5:-4.5-std::tan(7*std::numbers::pi/180)*(x-.2*L);});
    EXPECT_EQ(lane_along(followed,early,100,L,1),LaneAlong::Leaves);
    // The request starts toward it with no reason.
    After a;Frame f;f.signal=1;f.target={true,4.5,4.5,LaneAlong::LeavesAfterMerge};
    a.frame(f,t0,true,true,true,L);
    EXPECT_EQ(a.change.waiting,"");EXPECT_EQ(a.change.changing,1);
}

// plan_lane_change (S48): an exit lane that splits off within the planned change at 15 m/s; a shorter
// merge (higher lateral acceleration, up to 1.8 m/s^2) stays on the lanes; one that splits off at once
// fits none and stays Leaves with the first merge.
TEST(LaneChangeRequest,ShorterChangeIntoAnExitLaneThatSplitsOffSoon) {
    const auto followed=lane_on([](double){return 0.0;});
    const auto first=LaneMerge::start(100,4.5,0,15,.9,4);
    const double L=first.length;
    const auto soon=lane_on([&](double x){return x<.3*L?-4.5:-4.5-std::tan(8*std::numbers::pi/180)*(x-.3*L);});
    ASSERT_EQ(lane_along(followed,soon,100,L,1,&first),LaneAlong::Leaves);
    const auto plan=plan_lane_change(followed,soon,100,4.5,0,15,.9,4,1);
    EXPECT_TRUE(plan.shortened);EXPECT_EQ(plan.along,LaneAlong::LeavesAfterMerge);
    EXPECT_LT(plan.merge.length,L);EXPECT_GE(plan.merge.length,15*2.5-1e-9);
    const auto at_once=lane_on([&](double x){return x<0?-4.5:-4.5-std::tan(20*std::numbers::pi/180)*x;});
    const auto none=plan_lane_change(followed,at_once,100,4.5,0,15,.9,4,1);
    EXPECT_FALSE(none.shortened);EXPECT_EQ(none.along,LaneAlong::Leaves);EXPECT_DOUBLE_EQ(none.merge.length,L);
    // A lane beside all along: the first merge as before.
    const auto beside=lane_on([](double){return -4.5;});
    const auto plain=plan_lane_change(followed,beside,100,4.5,0,15,.9,4,1);
    EXPECT_FALSE(plain.shortened);EXPECT_EQ(plain.along,LaneAlong::Beside);EXPECT_DOUBLE_EQ(plain.merge.length,L);
}
