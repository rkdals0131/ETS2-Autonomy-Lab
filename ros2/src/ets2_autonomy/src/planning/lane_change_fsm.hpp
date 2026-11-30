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
//     was done)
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
//     Other aborts hold while the reason stays (the driver turning the assistance's signal off,
//     the executor's change interrupted, the other side wanted), and the driver's signal holds
//     Abort while it stays on (drive_speed's own request waits for the lane and moves; Execute
//     follows it).
// In shadow mode the executor is drive_speed and only the driver's signal moves it; a route
// or overtake lane change waits in WaitGap with "would start" once the gap is free.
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
    };
    double min_signal_s=3;
    // An abort for want of a lane (non-driver reasons): the lane there this long before over again.
    double restart_hold_s=1;

    State state() const {return state_;}
    int side() const {return side_;}
    const std::string& note() const {return note_;}
    void reset() {state_=Idle;side_=0;note_.clear();again_=false;no_lane_=false;lane_since_=NAN;}

    // Once per planner tick, after the behavior tree said what it wants.
    State update(const Input& in) {
        // The executor moving over decides, whatever was planned.
        if(state_!=Execute && in.active!=0 && (state_==Idle || in.active==side_ || state_==Done || state_==Abort)) return go(Execute,in.active,"moving over");
        if(state_==Idle || state_==Done || state_==Abort) {
            // A finished or failed lane change holds until its reason goes (the driver's signal
            // stays on after the change); then Idle, and a new reason starts over.
            if(!in.wanted) {if(state_!=Idle) reset();return state_;}
            // Another lane to the same side for a reason other than the driver's signal: once the
            // truck follows the new lane and the lever is off, over again.
            bool again=false,restart=false;
            if(state_==Done && !in.driver && in.side==side_ && in.active==0) {
                const std::string need=std::string("another lane to the ")+(side_<0?"left":"right")+" is needed";
                if(!in.followed) {note_="in the new lane";return state_;}
                if(in.lever==side_) {note_=need+": turn signal off first";return state_;}
                again=true;
            }
            // Aborted for want of a lane, a reason other than the driver's signal still wanting that
            // side: once the lane has been there for restart_hold_s and the lever is off, over again.
            if(state_==Abort && no_lane_ && !in.driver && in.side==side_ && in.active==0) {
                if(!in.target_lane) {lane_since_=NAN;note_="no lane on that side";return state_;}
                if(!std::isfinite(lane_since_)) lane_since_=in.t;
                if(in.t-lane_since_<restart_hold_s) {note_="a lane on that side now";return state_;}
                if(in.lever==side_) {note_="a lane on that side now: turn signal off first";return state_;}
                restart=true;
            }
            if(state_!=Idle && !again && !restart) return state_;
            go(Signal,in.side,"turn signal on");since_=in.driver?in.signal_since:in.t;again_=again;
        }
        if((state_==Signal || state_==WaitGap) && in.wanted && in.side!=side_) return go(Abort,side_,"the other side wanted");
        switch(state_) {
        case Signal:
            if(!in.wanted) return go(Abort,side_,"reason gone");
            if(!in.target_lane) return abort_no_lane();
            if(in.t-since_>=min_signal_s) go(WaitGap,side_,in.gap.empty()?"gap free":"waiting: "+in.gap);
            else note_=again_?std::string("another lane to the ")+(side_<0?"left":"right")+" is needed: signalling":"signalling";
            break;
        case WaitGap:
            if(!in.wanted) return go(Abort,side_,"reason gone");
            if(!in.target_lane) return abort_no_lane();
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
    State go(State s,int side,std::string note) {state_=s;side_=side;note_=std::move(note);no_lane_=false;lane_since_=NAN;return state_;}
    State abort_no_lane() {go(Abort,side_,"no lane on that side");no_lane_=true;return state_;}
    State state_=Idle;
    int side_=0;
    double since_=0;
    std::string note_;
    bool again_=false;   // this lane change is another one to the same side (the status says so)
    bool no_lane_=false; // Abort for want of a lane on that side
    double lane_since_=NAN;   // since when that lane is there again (Abort, no_lane_)
};

} // namespace planning
