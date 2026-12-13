#pragma once
// The lane change maneuver as a state machine (plan stage 2): what a lane change is doing,
// one state at a time, for the behavior tree's ChangeLane action and the status board.
//   Idle -> Signal: a lane change is wanted (driver's signal, route exit, overtake)
//   Signal -> WaitGap: the turn signal has been on long enough (min_signal_s; the driver's
//     own signal counts from when it went on)
//   WaitGap -> Execute: the executor moves over (drive_speed's lane change in progress)
//   Execute -> Done: the executor finished (no lane change in progress any more, not
//     interrupted)
//   any -> Abort: the reason went away before Execute (signal off, target lane gone), or the
//     executor gave up (its lane change interrupted: LCC stopped steering before the merge
//     was done). A target lane seen in this lane change and then missing for less than
//     lane_gone_hold_s keeps Signal and WaitGap with the signal on (S49: one side lane file that
//     failed to read, or the provider looking for its side lane again, at most every 2 s, aborted
//     the route's change and the restart took 4-9 s); a lane missing when the change begins aborts
//     at once (the exit lane not there yet), unless early: the route's exit is near (behavior.hpp:
//     route_early_s), and the signal goes on before its lane is there, so the change can start as
//     soon as it is (S49: koln's ramp lane 100 m long before its split, at 21 m/s).
//   Done -> Idle (-> Signal): a reason other than the driver's signal (route, overtake, keep
//     right, policy) that still wants the same side after the change: another lane that way.
//     Once the truck follows the new lane (followed) and the lever is off (the executor takes a
//     lever state once: its own signal has to go off and on again, and turn_signal() wants off
//     in Done), the state machine starts over with a full signal time. The driver's signal
//     holds Done while it stays on (one change per time the driver signals).
//   Abort -> Idle (-> Signal): a reason other than the driver's signal whose change aborted for
//     want of a lane on that side and that still wants that side: once a lane is there,
//     continuously for restart_hold_s (a side lane file that comes and goes does not restart it
//     every tick), and the lever is off, the state machine starts over with a full signal time.
//     Other aborts hold while the reason stays on that side (the driver turning the assistance's
//     signal off, the executor's change interrupted), and the driver's signal holds Abort while it
//     stays on (drive_speed's own request waits for the lane and moves; Execute follows it).
//   Done -> Idle (-> Signal): a reason other than the driver's signal that wants the other side,
//     with no change under way, once the truck follows the new lane: over again to that side (S49:
//     an automatic overtake's Done to the left held while the route wanted the right lane back, and
//     the koln runs missed the exit). Not from Abort: a route change aborted for want of a lane
//     fails its tree branch, the overtake below it wants the other side, and the two took turns
//     every tick (S49 stuttgart); an abort holds while a reason stays, as before.
// In shadow mode the executor is drive_speed and only the driver's signal moves it; a route
// or overtake lane change waits in WaitGap with "would start" once the gap is free.
#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace planning {

class LaneChangeFsm {
public:
    enum State {Idle,Signal,WaitGap,Execute,Done,Abort,Count};
    static constexpr std::array<const char*,Count> names{"Idle","Signal","WaitGap","Execute","Done","Abort"};
    struct Input {
        double t;
        bool wanted;          // the reason still holds
        int side;             // -1 left, 1 right
        bool target_lane;     // a lane exists on that side
        std::string gap;      // gap_problem(): "" when free
        int active;           // executor: side in progress, 0 none
        bool driver;          // the driver's signal is the reason (its on time is signal_since)
        double signal_since;  // when that signal went on
        int interrupted=0;    // executor: side of its last lane change if interrupted, 0 none
        int lever=0;          // the turn signal lever now (-1, 0, 1; hazards 0)
        bool followed=false;  // the truck is on the followed lane (after a change: the planner's lane is the new one)
        bool early=false;     // signal before the target lane is there (the route's exit near: behavior.hpp)
    };
    double min_signal_s=3;
    // An abort for want of a lane (non-driver reasons): the lane there this long before over again.
    double restart_hold_s=.5;
    // A target lane seen in Signal or WaitGap and then missing this long aborts; shorter keeps the
    // state (the planner reads the side lane files once a second, the provider looks for a side
    // lane it lost at most every 2 s: a missing lane is seen for up to 2 s).
    double lane_gone_hold_s=2.5;

    State state() const {return state_;}
    int side() const {return side_;}
    double signal_remaining_s(double t,int side) const {
        if(side!=side_) return min_signal_s;
        if(state_==Signal) return std::max(0.,min_signal_s-(t-since_));
        return state_==WaitGap?0.:min_signal_s;
    }
    const std::string& note() const {return note_;}
    // The last update held a new lane change until the lever is off.
    bool waits_for_lever_off() const {return lever_off_;}
    // Abort for want of a lane on that side (it starts over once the lane is there, or early).
    bool waits_for_lane() const {return state_==Abort && no_lane_;}
    void reset() {state_=Idle;side_=0;note_.clear();again_=false;no_lane_=false;lane_since_=NAN;lane_seen_=false;lane_gone_since_=NAN;lever_off_=false;}

    // Once per planner tick, after the behavior tree said what it wants.
    State update(const Input& in) {
        lever_off_=false;
        // The executor moving over decides, whatever was planned.
        if(state_!=Execute && in.active!=0 && (state_==Idle || in.active==side_ || state_==Done || state_==Abort)) return go(Execute,in.active,"moving over");
        if(state_==Idle || state_==Done || state_==Abort) {
            // A finished or failed lane change holds until its reason goes (the driver's signal
            // stays on after the change); then Idle, and a new reason starts over.
            if(!in.wanted) {if(state_!=Idle) reset();return state_;}
            // Another lane to the same side for a reason other than the driver's signal: once the
            // truck follows the new lane and the lever is off, over again.
            bool again=false,restart=false,other=false;
            // Another side wanted for a reason other than the driver's signal: over again to it.
            if(state_==Done && !in.driver && in.side!=side_ && in.active==0) {
                if(!in.followed) {note_="in the new lane";return state_;}
                other=true;
            }
            if(state_==Done && !in.driver && in.side==side_ && in.active==0) {
                const std::string need=std::string("another lane to the ")+(side_<0?"left":"right")+" is needed";
                if(!in.followed) {note_="in the new lane";return state_;}
                if(in.lever==side_) {note_=need+": turn signal off first";lever_off_=true;return state_;}
                again=true;
            }
            // Aborted for want of a lane, a reason other than the driver's signal still wanting that
            // side: once the lane has been there for restart_hold_s and the lever is off, over again.
            if(state_==Abort && no_lane_ && !in.driver && in.side==side_ && in.active==0) {
                if(!in.target_lane && !in.early) {lane_since_=NAN;note_="no lane on that side";return state_;}
                if(in.target_lane && !std::isfinite(lane_since_)) lane_since_=in.t;
                if(in.target_lane && in.t-lane_since_<restart_hold_s) {note_="a lane on that side now";return state_;}
                if(in.lever==side_) {note_="a lane on that side now: turn signal off first";lever_off_=true;return state_;}
                restart=true;
            }
            if(state_!=Idle && !again && !restart && !other) return state_;
            go(Signal,in.side,"turn signal on");since_=in.driver?in.signal_since:in.t;again_=again;
        }
        if((state_==Signal || state_==WaitGap) && in.wanted && in.side!=side_) return go(Abort,side_,"the other side wanted");
        switch(state_) {
        case Signal:
            if(!in.wanted) return go(Abort,side_,"reason gone");
            if(!in.target_lane) {if(in.early) note_="no lane on that side yet: signalling";else if(lane_gone(in)) return abort_no_lane();break;}
            lane_seen_=true;lane_gone_since_=NAN;
            if(in.t-since_>=min_signal_s) go(WaitGap,side_,in.gap.empty()?"gap free":"waiting: "+in.gap);
            else note_=again_?std::string("another lane to the ")+(side_<0?"left":"right")+" is needed: signalling":"signalling";
            break;
        case WaitGap:
            if(!in.wanted) return go(Abort,side_,"reason gone");
            if(!in.target_lane) {if(in.early) note_="no lane on that side yet";else if(lane_gone(in)) return abort_no_lane();break;}
            lane_seen_=true;lane_gone_since_=NAN;
            note_=in.gap.empty()?"gap free, would start":"waiting: "+in.gap;
            break;
        case Execute:
            if(in.active==0) return in.interrupted==side_?go(Abort,side_,"interrupted before the new lane"):go(Done,side_,"in the new lane");
            break;
        default: break;
        }
        return state_;
    }
private:
    State go(State s,int side,std::string note) {
        if(s==Signal) lane_seen_=false;
        state_=s;side_=side;note_=std::move(note);no_lane_=false;lane_since_=NAN;lane_gone_since_=NAN;return state_;
    }
    // Signal, WaitGap: the target lane this tick. Missing: whether to abort (never seen in this
    // change, or missing for lane_gone_hold_s), else the note says so and the state holds.
    bool lane_gone(const Input& in) {
        if(!lane_seen_) return true;
        if(!std::isfinite(lane_gone_since_)) lane_gone_since_=in.t;
        if(in.t-lane_gone_since_>=lane_gone_hold_s) return true;
        note_="no lane on that side for now";
        return false;
    }
    State abort_no_lane() {go(Abort,side_,"no lane on that side");no_lane_=true;return state_;}
    State state_=Idle;
    int side_=0;
    double since_=0;
    std::string note_;
    bool lever_off_=false;
    bool again_=false;   // this lane change is another one to the same side (the status says so)
    bool no_lane_=false; // Abort for want of a lane on that side
    double lane_since_=NAN;   // since when that lane is there again (Abort, no_lane_)
    bool lane_seen_=false;    // the target lane was there in this change's Signal or WaitGap
    double lane_gone_since_=NAN;   // since when it is missing (Signal, WaitGap)
};

} // namespace planning
