/// 검증 수준: 구성요소 시험
// drive_speed's turn signal lane change request (control/lane_change_request.hpp): the rules one
// by one, the end with LCC's state and the merge as the node runs them, and the target lane's
// stretch over the merge.
#include "control/lane_change_request.hpp"
#include "control/lane_merge.hpp"
#include "control/lcc_state.hpp"
#include "control/turn_signal.hpp"
#include "on_ramp_geometry.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numbers>
#include <optional>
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

/// 신경망이 실제로 옆 차로에 들어간 경우만 3초 전 전환하며 소등 후 재요청하지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(LaneChangeRequest,NeuralCrossing) {
    LanePath from({{0,0},{100,0}},3.5),left({{0,3.5},{100,3.5}},3.5);
    EXPECT_FALSE(entered_adjacent(from,left,10,1.,10,-1));
    EXPECT_FALSE(entered_adjacent(from,left,10,2.,10,1));
    After a;Frame f;f.own=true;
    a.frame(f,t0,true,true,true,40);
    f.signal=-1;a.frame(f,t0+100ms,true,true,true,40);
    EXPECT_EQ(a.change.changing,0);
    f.target.offset=-1.5;
    ASSERT_TRUE(entered_adjacent(from,left,10,2.,10,-1));
    f.target.policy=LaneChangeRequest::Policy::Entered;
    a.frame(f,t0+2s,true,true,true,40);
    EXPECT_EQ(a.change.changing,-1);
    EXPECT_EQ(a.change.finish(true,true,false).side,0);
    EXPECT_EQ(a.change.finish(true,true,true).side,-1);
    f.signal=0;
    a.frame(f,t0+3s,true,true,true,40);
    EXPECT_EQ(a.change.changing,0);EXPECT_EQ(a.change.request,0);
}

/// 카셀 다차로 출구에서 3초 대기 직후 진입한 경우에도 실제 안착으로 완료한다.
/// 규칙 조향은 예정된 병합 거리를 유지하고, 소등 전에는 다음 차로로 옮기지 않는다.
/// [구성요소 시험](../../../../docs/requirements.md#req-ets-trajectory)
TEST(LaneChangeRequest,SettlesAfterNotice) {
    using Policy=LaneChangeRequest::Policy;
    for(const auto policy:{Policy::Approaching,Policy::None}) {
        After a;Frame f;f.own=true;f.signal=1;f.target={true,4.5,4.5};f.target.policy=policy;
        a.frame(f,t0,true,true,true,130);
        a.frame(f,t0+2990ms,true,true,true,130);
        EXPECT_EQ(a.change.changing,0);
        a.frame(f,t0+3s,true,true,true,130);
        ASSERT_EQ(a.change.changing,1);
        const auto settle=[&](double offset) {
            return a.change.finish(true,true,lane_fit(offset,-.03,offset,4.5,20.).settled).side;
        };
        EXPECT_EQ(settle(2.1),0);
        EXPECT_EQ(settle(1.4),policy==Policy::Approaching?1:0);
        a.frame(f,t0+4s,true,true,true,130);
        EXPECT_EQ(a.change.request,0);
        EXPECT_EQ(a.change.changing,policy==Policy::Approaching?0:1);
    }
}

/// @brief 활성화 전 운전자가 켠 신호를 준비 완료 후 한 번만 처리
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

/// @brief 간격 대기 중 방향지시를 끄면 변경 요청 철회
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

/// @brief 목표 차로가 없거나 아직 나란하지 않을 때 대기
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

/// @brief 자동 방향지시에만 3초 준비 시간 적용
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

/// @brief 운전자 신호를 껐다 켜야 다음 차로 변경 가능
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

/// @brief 차로 유지 조향 해제 시 진행 중인 변경도 종료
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
/// @brief 차로 유지 상태와 합류 진행도에 따라 완료와 중단 구분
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
/// @brief 레버가 바뀐 첫 프레임부터 제어기의 지시등을 식별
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
/// @brief 회전 지시등을 차로 변경 입력으로 처리하지 않음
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
/// @brief 합류 구간 전체에서 목표 차로가 나란히 이어져야 변경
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
/// @brief 진입한 뒤 갈라지는 출구 차로의 변경 허용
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
/// @brief 출구까지 남은 길이에 따라 차로 변경 거리 단축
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
    // Leaving at once (20 deg from the truck on): no shorter change fits, the first merge stays (the
    // planned change against the lanes: the target's normal tilted at its split makes it 85 m, not L).
    EXPECT_FALSE(none.shortened);EXPECT_EQ(none.along,LaneAlong::Leaves);
    EXPECT_DOUBLE_EQ(none.merge.length,plan_lane_change(followed,at_once,100,4.5,0,15,.9,4,1,.9).merge.length);
    // A lane beside all along: the first merge as before.
    const auto beside=lane_on([](double){return -4.5;});
    const auto plain=plan_lane_change(followed,beside,100,4.5,0,15,.9,4,1);
    EXPECT_FALSE(plain.shortened);EXPECT_EQ(plain.along,LaneAlong::Beside);EXPECT_DOUBLE_EQ(plain.merge.length,L);
}

// S49 (the sim's koln exit): the assistance's own request that waits for a vehicle beside or ahead
// while the target lane has little room left slows the truck to go behind it; one behind, a long
// room or the driver's signal do not. The target lane going after that says so.
/// @brief 간격이 부족하면 앞차 뒤로 진입 공간 확보
TEST(LaneChangeRequest,LittleRoomMakesAGapBehindTheVehicle) {
    After a;Frame f;f.signal=1;f.own=true;f.target={true,4.5,4.5,LaneAlong::Beside,8};
    f.gap={LaneGap::Beside,0,7,18};
    a.frame(f,t0,true,true,true,100);a.frame(f,t0+3s,true,true,true,100);   // past the own signal's 3 s
    EXPECT_TRUE(a.change.making_gap);EXPECT_EQ(a.change.waiting,"vehicle beside; slowing to go behind it");
    EXPECT_DOUBLE_EQ(a.change.gap_speed(),14);     // its 18 m/s less 4
    // The erfurt exit in the simulator: the vehicle beside at 11 m/s, the truck held at half its 80 km/h.
    f.gap={LaneGap::Beside,0,7,11};a.frame(f,t0+3050ms,true,true,true,100);
    EXPECT_LT(a.change.gap_speed(),11);
    f.gap={LaneGap::Behind,3,7,17};a.frame(f,t0+3100ms,true,true,true,100);
    EXPECT_FALSE(a.change.making_gap);EXPECT_TRUE(std::isnan(a.change.gap_speed()));
    f.gap={LaneGap::Beside,0,7,18};f.target.room_s=30;a.frame(f,t0+3200ms,true,true,true,100);
    EXPECT_FALSE(a.change.making_gap);
    f.target={true,4.5,4.5,LaneAlong::Leaves,2};a.frame(f,t0+3300ms,true,true,true,100);
    EXPECT_EQ(a.change.waiting,"that lane leaves this one within the lane change; no gap came in time");
    After d;Frame g;g.signal=1;g.target={true,4.5,4.5,LaneAlong::Beside,8};g.gap={LaneGap::Beside,0,7,18};
    d.frame(g,t0,true,true,true,100);
    EXPECT_FALSE(d.change.making_gap);EXPECT_EQ(d.change.waiting,"vehicle beside");
}

// lane_room: how far an exit lane stays one lane over; a parallel lane filled to the provider's
// distance goes on, one that really ends stops there.
/// @brief 목표 차로가 갈라지거나 끝날 때까지의 가용 거리 산출
TEST(LaneChangeRequest,LaneRoomUntilTheTargetLeavesOrEnds) {
    const auto followed=lane_on([](double){return 0.0;},-100,900);
    const double split=7*std::numbers::pi/180;
    // Beside until x = 200, then away at 7 deg: 1.6 widths (7.2 m) about 22 m later.
    const auto exit=lane_on([&](double x){return x<200?-4.5:-4.5-std::tan(split)*(x-200);});
    EXPECT_NEAR(lane_room(followed,exit,100,1,600),222,5);   // from x = 0 (s 100)
    auto parallel=lane_on([](double){return -4.5;});
    parallel.end_reason="distance_limit";
    EXPECT_TRUE(std::isinf(lane_room(followed,parallel,100,1,800)));
    parallel.end_reason="lane_ends";                          // its last point at x = 600
    EXPECT_NEAR(lane_room(followed,parallel,100,1,800),600,5);
}

// The recorded on-ramp (on_ramp_geometry.hpp). The truck on the acceleration lane's centre at main
// s 480, 75 m before its end, 18 m/s: the left lane is one width away there (left file s 99.6). A
// change at 18 m/s takes at least 4 s (drive_speed's lane_change_min_s), 72 m, so from left s 99.6 it
// reaches left s 172 and beyond, where the lanes are less than half a width (2.25 m) apart (main s 541
// on, the acceleration lane bending in): Merges, the request waits, and the truck merges where the
// lane ends. With the provider's lane_end (merge left) on the followed lane it is the followed lane
// that bends in, and the change can start.
/// @brief 가속 차로가 본선으로 휘기 전에 변경 완료
TEST(LaneChangeRequest,OutOfAnAccelerationLaneBeforeItBendsIn) {
    LanePath followed(on_ramp::main,on_ramp::width),target(on_ramp::left,on_ramp::width);
    followed.start_s=on_ramp::main_start_s;
    const auto c=followed.local(480-on_ramp::main_start_s);
    const auto p=target.project(c.x,c.y);
    EXPECT_NEAR(p.s,480-380.4,1);
    const double offset=target.offset(c.x,c.y,p.s);
    EXPECT_NEAR(offset,-4.5,.1);
    const double heading_error=std::remainder(c.heading-target.heading(p.s),2*std::numbers::pi);
    const auto plan=[&] {return plan_lane_change(followed,target,p.s,offset,heading_error,18,.9,4,-1);};
    EXPECT_GE(plan().merge.length,72);
    EXPECT_EQ(plan().along,LaneAlong::Merges);
    followed.lane_ends={{on_ramp::lane_end_s,-1}};
    EXPECT_EQ(plan().along,LaneAlong::Beside);
    // An end merging to the right says nothing about the left lane; nor does one already behind.
    followed.lane_ends={{on_ramp::lane_end_s,1}};
    EXPECT_EQ(plan().along,LaneAlong::Merges);
    followed.lane_ends={{450,-1}};
    EXPECT_EQ(plan().along,LaneAlong::Merges);
}

// The provider's lane_end events (bridge/map_lane_provider/README.md: "merge" "left", "right", or null
// for a lane that ends without one), as LanePath reads them, sorted by s.
/// @brief 지도 파일의 차로 종료와 합류 이벤트 해석
TEST(LaneChangeRequest,LaneEndEventsFromTheLaneFile) {
    const auto file=std::filesystem::temp_directory_path()/"ets2_lane_end_events.json";
    {std::ofstream out(file,std::ios::trunc);out<<R"({"frame_id":"world","lane_width_m":4.5,"path_id":74,"revision":60,"start_s":10,
        "points":[[0,0],[100,0],[200,0]],"events":[{"type":"lane_end","s":160.5,"merge":null},{"type":"lane_end","s":123.79,"merge":"left"},
        {"type":"lanes","s":134.9,"rank":2,"count":3},{"type":"lane_end","s":140,"merge":"right"}]})";}
    const LanePath lane(file.string());
    ASSERT_EQ(lane.lane_ends.size(),3u);
    EXPECT_DOUBLE_EQ(lane.lane_ends[0].s,123.79);EXPECT_EQ(lane.lane_ends[0].merge,-1);
    EXPECT_DOUBLE_EQ(lane.lane_ends[1].s,140);EXPECT_EQ(lane.lane_ends[1].merge,1);
    EXPECT_DOUBLE_EQ(lane.lane_ends[2].s,160.5);EXPECT_EQ(lane.lane_ends[2].merge,0);
    // At this lane's own distances (provider s less start_s 10): the left end at 113.79.
    EXPECT_TRUE(ends_into(lane,-1,100,120));
    EXPECT_FALSE(ends_into(lane,-1,115,200));
    EXPECT_TRUE(ends_into(lane,1,115,200));
    EXPECT_FALSE(ends_into(lane,0,0,200));
    std::filesystem::remove(file);
}
