#pragma once
// The behavior tree's nodes (BehaviorTree.CPP 4) over a planning::World, and the per-tick
// bookkeeping between the tree and the lane change state machine. The tree itself is XML
// (config/behavior.xml), so its shape changes without a rebuild. Each tick: begin(), the tree
// ticks (conditions read the world; ChangeLane records which side it wants and why), end()
// steps the state machine once and writes the decision.
#include "planning/barrier_stop.hpp"
#include "planning/destination_stop.hpp"
#include "planning/junction_yield.hpp"
#include "planning/lane_change_fsm.hpp"
#include "planning/low_speed_zone.hpp"
#include "planning/obstacle_stop.hpp"
#include "planning/signal_stop.hpp"
#include "planning/stop_sign.hpp"
#include "planning/toll_activate.hpp"
#include "planning/world.hpp"
#include "control/stop_reason.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <cstdio>
#include <string>

namespace planning {

// Returning to the right lane after overtaking (KeepRightReady, keep_right_ready below): no vehicle
// slower than the set speed less the overtake margin within range_m ahead in the right lane, and
// the conditions true continuously for hold_s. since: when they began to hold; last: the last tick
// the node was reached (a gap restarts the hold).
struct KeepRight {
    double range_m=150,hold_s=6;
    double since=NAN,last=NAN;
};

struct Context {
    World w;
    LaneChangeFsm fsm;
    SlowLead slow;
    double signal_since=0;     // when the driver's current signal went on
    // Overtaking: "auto" changes lane by itself, "confirm" proposes and waits for the driver's
    // signal on that side (which the driver intent branch then follows).
    std::string overtake_policy="confirm";
    // Written by the tree in a tick; the reason of the lane change under way.
    int want_side=0;std::string want_reason,decision,active_reason;
    // Traffic lights (signal_stop.hpp): the settings, this tick's decision (the SignalStop node),
    // whether the planner acts on it (signals: the stop point is published and the route and
    // overtake lane changes do not start within signal_no_change_m of a stop), else it only shows it.
    SignalStopSettings signal_settings;
    SignalStopDecision signal_stop;
    bool signals=false;
    double signal_no_change_m=80;
    // Back to the right lane after overtaking (KeepRightReady); the policy is overtake_policy's.
    KeepRight keep_right;
    // Barriers (barrier_stop.hpp) and the route's end (destination_stop.hpp), as the lights:
    // the settings, this tick's decision (the BarrierStop and DestinationStop nodes) and whether
    // the planner acts on it (barriers, destination_stop), else it only shows it.
    BarrierStopSettings barrier_settings;
    BarrierStopDecision barrier_stop;
    bool barriers=false;
    DestinationStopSettings destination_settings;
    DestinationStopDecision destination_stop;
    bool destination_stops=false;
    // Paying at a manual toll booth (toll_activate.hpp), decided in the BarrierStop node after the
    // barrier: the settings, the decision with its press counter, and whether the planner presses
    // (toll_activate together with barriers), else it only shows it.
    TollActivateSettings toll_settings;
    TollActivate toll;
    bool toll_activate=false;
    // Giving way at junctions (junction_yield.hpp), as the lights: the settings, this tick's decision
    // (the JunctionYield node) and whether the planner acts on it (yields), else it only shows it.
    YieldSettings yield_settings;
    YieldDecision yield_stop;
    bool yields=false;
    // With the AI's exit intent looked at (yield_settings.intent shadow or on, junction_yield.hpp): the
    // decision the other way, every tick with its own hold (shadow: with the intent, on: without it), for
    // the record ("would the truck have gone"). Empty with the intent off.
    YieldDecision yield_other;
    // C9 (junction_yield.hpp's C9 rules, yield_settings.c9) with yield_compare (the planner's
    // junction_c9_compare): the decision without C9 too, every tick with its own hold, and in the decision
    // words where it differs ("junction without C9: ..."), for the record. Empty otherwise.
    bool yield_compare=false;
    YieldDecision yield_plain;
    // With trace (the planner's debug record, planner_debug.hpp): what this tick's yield decision looked
    // at (junction_yield.hpp's YieldTrace), cleared by begin(). Off: nothing is gathered.
    bool trace=false;
    YieldTrace yield_trace;
    // Stop signs (stop_sign.hpp), as the lights: the settings, this tick's decision (the StopSign
    // node, before JunctionYield, which decides on going once the stop is made) and whether the
    // planner acts on it (stop_signs), else it only shows it.
    StopSignSettings stop_sign_settings;
    StopSignDecision stop_sign;
    bool stop_signs=false;
    // Obstacles on the lane (obstacle_stop.hpp), as the lights; obstacle_emergency: ObstacleAhead held last tick.
    // The stop takes part only while it acts (ObstacleStopDecision::acts: in a low-speed zone, slow enough).
    ObstacleStopSettings obstacle_settings;
    ObstacleStopDecision obstacle_stop;
    bool obstacles=false,obstacle_emergency=false;
    // The low-speed zones (low_speed_zone.hpp): the settings, the company yards (the yard library's, set by
    // the node) and this tick's map (the ObstacleStop node).
    LowSpeedZoneSettings zone_settings;
    std::vector<YardArea> yards;
    ZoneMap zones;
    bool obstacle_acts() const {return obstacle_stop.stop && obstacle_stop.acts;}
    // Where a junction without a stop line has its stop position (world.hpp's junction_conflict_stops,
    // applied where the lane files are read: the planner node).
    JunctionStopSettings junction_stop_settings;
    // The turn signal for a junction's turn (junction_yield.hpp's JunctionSignal: max(30 m, 3 s at the
    // speed) ahead of a blinker span, held to its end): commanded with turn_blinkers
    // (turn_signal_command), else only shown. A lane change's own signal comes first. junction_side:
    // this tick's side (begin()).
    bool turn_blinkers=false;
    JunctionSignal junction_signal;
    int junction_side=0;
    // The learned tactical policy (docs/38, planning/policy_decision.hpp): "off", "shadow" (it
    // decides and is compared; the tree commands as without it) or "command" (the Policy branch
    // takes the place of Overtake and Keep right). The last decision's wanted side (-1, 0, 1) and
    // whether it is valid (the model ran); held between decisions.
    std::string policy="off";
    int policy_side=0;bool policy_ready=false;
    // A route lane change whose exit is this near signals before its lane is there (end(), S49).
    double route_early_s=10,route_early_m=150;
    // When the state machine entered WaitGap (World::t; NaN while it is not there), kept by end():
    // the policy mask's wait limit (docs/38, policy_io.hpp).
    double wait_gap_since=NAN;
    // The planner commands the turn signal (planner parameter command, or policy:=command): a
    // lever change on the side it commands, not attributed yet, is its own (DriverSignal).
    bool commands_signal=false;

    void begin() {want_side=0;want_reason.clear();decision.clear();junction_side=junction_signal.update(w);yield_trace.clear();}
    void end() {
        const auto& lane=w.side(want_side==0?fsm.side():want_side);
        // The driver turning the assistance's signal off says no to its lane change.
        const bool wanted=want_side!=0 && !(want_reason!="driver" && w.signal_cancelled);
        // Why it waits: a target lane that does not stay one lane over along the change
        // (lane_along_problem, as drive_speed's request), else the gap.
        std::string problem=want_side!=0 && lane?lane_along_problem(w,*lane,want_side):"";
        if(problem.empty() && want_side!=0 && lane) problem=gap_problem(w,*lane);
        LaneChangeFsm::Input in{w.t,wanted,want_side,want_side!=0 && w.side(want_side).has_value(),
                                problem,w.change_active,want_reason=="driver",signal_since,w.change_interrupted};
        // Another lane to the same side after Done (lane_change_fsm.hpp): the lever and the truck on
        // the planner's followed lane.
        in.lever=w.signal;in.followed=fsm.state()==LaneChangeFsm::Done && on_followed_lane(w);
        // The route's exit within route_early_s at the speed (at least route_early_m): signal before its
        // lane is there (lane_change_fsm.hpp early).
        in.early=want_reason=="route" && route_distance(w)<std::max(route_early_m,route_early_s*std::max(0.0,w.speed));
        const auto before=fsm.state();const std::string waited=fsm.note();const int waited_side=fsm.side();
        fsm.update(in);
        // A route lane change that ends without moving over (the exit passed, or the route no longer
        // wants it, whatever is wanted instead): the decision says so with what it waited for (S49).
        const bool waiting=before==LaneChangeFsm::Signal || before==LaneChangeFsm::WaitGap;
        const std::string not_made=waiting && fsm.state()==LaneChangeFsm::Abort && (!wanted || want_reason!="route") && active_reason=="route"
            ?std::string("the route's lane change to the ")+(waited_side<0?"left":"right")+" not made ("+waited+")":"";
        if(fsm.state()!=LaneChangeFsm::WaitGap) wait_gap_since=NAN;
        else if(!std::isfinite(wait_gap_since)) wait_gap_since=w.t;
        if(wanted) active_reason=want_reason;
        // drive_speed moving over: its change is the decision while it lasts, whatever the tree wants
        // now (after the provider's reset the followed lane is the target and the tree keeps it).
        if(fsm.state()==LaneChangeFsm::Execute && decision=="keep lane") decision.clear();
        if(decision.empty() && fsm.state()!=LaneChangeFsm::Idle)
            decision=std::string("lane change ")+(fsm.side()<0?"left":"right")+(want_reason.empty()?"":" ("+want_reason+")")+": "+fsm.note();
        if(!not_made.empty()) decision+="; "+not_made;
        // The light ahead, when there is one (no numbers: the node prints the decision on change).
        if(signal_stop.light) decision+=std::string("; traffic light: ")+(signal_stop.stop?"stop":"go")+" ("+signal_stop.reason+")"+(signals?"":" [shown only]");
        if(barrier_stop.barrier) decision+=std::string("; barrier: ")+(barrier_stop.stop?"stop":"go")+" ("+barrier_stop.reason+")"+(barriers?"":" [shown only]");
        if(!toll.status.empty()) decision+="; barrier: "+toll.status+(barriers && toll_activate?"":" [shown only]");
        if(destination_stop.stop) decision+=std::string("; ")+(destination_stop.arrived?destination_stop.reason:"destination: stop")+(destination_stops?"":" [shown only]");
        if(stop_sign.junction) decision+="; stop sign: "+stop_sign.reason+(stop_signs?"":" [shown only]");
        if(obstacle_stop.stop && !obstacle_emergency)
            decision+=std::string("; obstacle: stop")+(!obstacle_stop.acts?" [shown only: "+obstacle_stop.shown_why+"]":obstacles?"":" [shown only]");
        if(yield_stop.junction) decision+=std::string("; junction: ")+yield_words(yield_stop)+" ("+yield_stop.reason+")"+(yields?"":" [shown only]");
        if(yield_settings.c9 && yield_compare && (yield_stop.junction || yield_plain.junction) && yield_stop.stop!=yield_plain.stop)
            decision+=std::string("; junction without C9: ")+(yield_plain.stop?"yield":"go")+" ("+yield_plain.reason+")";
        if(const int side=junction_side)
            decision+=std::string("; turn signal ")+(side<0?"left":"right")+" for the junction"+(turn_blinkers?"":" [shown only]");
    }
    // The planner's speed cap (/ets2/planning/speed_cap): the yield's (C9: Slow, the approach
    // cap, the creep) when the planner acts on it; INFINITY none.
    double speed_cap() const {return yields && yield_settings.c9 && yield_stop.junction?yield_stop.cap_mps:INFINITY;}
    // Any stop kind on: the planner publishes the stop point.
    bool stops_on() const {return signals || barriers || destination_stops || yields || stop_signs || obstacles;}
    // The stop in force: the nearest stop line among the enabled kinds that want a stop; reason
    // as StopPoint's (control/stop_reason.hpp), stop_reason::none for none.
    // At the same line the kind taken first stays (the stop sign before the yield at its junction).
    struct Stop {uint8_t reason=0;double s=NAN,distance_m=NAN;uint64_t prefab_uid=0;uint32_t number=0;};
    Stop stop_in_force() const {
        Stop out;
        const auto take=[&out](bool on,bool stop,uint8_t reason,double s,double distance,uint64_t uid,uint32_t number) {
            if(on && stop && std::isfinite(s) && !(std::isfinite(out.s) && s>=out.s)) out={reason,s,distance,uid,number};
        };
        take(signals,signal_stop.stop,stop_reason::traffic_light,signal_stop.s,signal_stop.distance_m,signal_stop.prefab_uid,signal_stop.number);
        take(barriers,barrier_stop.stop,stop_reason::barrier,barrier_stop.s,barrier_stop.distance_m,barrier_stop.prefab_uid,barrier_stop.number);
        take(destination_stops,destination_stop.stop,stop_reason::destination,destination_stop.s,destination_stop.distance_m,0,0);
        take(stop_signs,stop_sign.stop,stop_reason::stop_sign,stop_sign.s,stop_sign.distance_m,stop_sign.prefab_uid,0);
        take(yields,yield_stop.stop,stop_reason::yield,yield_stop.s,yield_stop.distance_m,yield_stop.prefab_uid,0);
        take(obstacles,obstacle_acts(),stop_reason::obstacle,obstacle_stop.s,obstacle_stop.distance_m,0,0);
        return out;
    }
    // A stop in force within signal_no_change_m of the front bumper.
    bool stop_near() const {
        return signal_stop.stop && std::isfinite(signal_stop.distance_m) && signal_stop.distance_m<=signal_no_change_m;
    }
};

// What the planner publishes on /ets2/planning/stop this tick (ets2_msgs/StopPoint's fields):
// the stop in force (Context::stop_in_force); nothing with all stop kinds off. other_path_id/
// other_s: the same stop on the lane files beside (side_stop_lines, barrier_side_stop_lines,
// destination_side_stop_lines, yield_side_stop_lines, stop_sign_side_stop_lines; an obstacle has
// none: it is on the followed lane), index for index.
struct StopOutput {
    uint64_t path_id=0;double s=NAN;uint8_t reason=0;uint64_t prefab_uid=0;uint32_t number=0;
    std::vector<uint64_t> other_path_id;std::vector<double> other_s;
};
inline std::optional<StopOutput> stop_output(const Context& c) {
    if(!c.stops_on()) return std::nullopt;
    StopOutput out;
    out.path_id=c.w.lane?uint64_t(c.w.lane->path_id):0;
    const auto stop=c.stop_in_force();
    if(stop.reason!=stop_reason::none) {
        out.s=stop.s;out.reason=stop.reason;out.prefab_uid=stop.prefab_uid;out.number=stop.number;
        const auto lines=stop.reason==stop_reason::traffic_light?side_stop_lines(c.w,c.signal_stop,c.signal_settings):
                         stop.reason==stop_reason::barrier?barrier_side_stop_lines(c.w,c.barrier_stop,c.barrier_settings):
                         stop.reason==stop_reason::yield?yield_side_stop_lines(c.w,c.yield_stop,c.yield_settings):
                         stop.reason==stop_reason::stop_sign?stop_sign_side_stop_lines(c.w,c.stop_sign,c.yield_settings):
                         stop.reason==stop_reason::destination?destination_side_stop_lines(c.w,c.destination_stop):std::vector<SideStopLine>{};
        for(const auto& line:lines) {out.other_path_id.push_back(line.path_id);out.other_s.push_back(line.s);}
    }
    return out;
}

inline const char* side_name(int s) {return s<0?"left":s>0?"right":"none";}

// KeepRightReady: back to the right lane. Holds when, continuously for keep_right.hold_s: ACC is on
// (the set speed is the yardstick), a lane exists to the right, no lane change is under way (the
// state machine's or drive_speed's), the right lane stays one lane over along the change and
// keep_right.range_m beyond (lane_beside_problem) and its gap is free (gap_problem, both as LaneFree), no
// vehicle slower than the set speed less the overtake margin (SlowLead's) is within
// keep_right.range_m ahead of the front bumper in the right lane, and the route does not want a
// lane to the left within route_range. Its own lane change keeps it holding through Signal and
// WaitGap (the conditions still checked, the hold not) and Execute; after it (Done, Abort) it
// fails once so the state machine goes back to Idle, and the hold starts again. A tick in which the
// node is not reached (a branch above won) restarts the hold.
inline bool keep_right_ready(Context& c,double route_range) {
    auto& k=c.keep_right;const auto& w=c.w;
    if(std::isfinite(k.last) && w.t-k.last>.5) k.since=NAN;
    k.last=w.t;
    const auto fail=[&k] {k.since=NAN;return false;};
    const auto state=c.fsm.state();
    const bool ours=c.fsm.side()==1 && c.active_reason=="keep right";
    const bool changing=state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap || state==LaneChangeFsm::Execute;
    if(ours && state==LaneChangeFsm::Execute) {k.since=NAN;return true;}
    if(ours && (state==LaneChangeFsm::Done || state==LaneChangeFsm::Abort)) return fail();
    if(changing && !ours) return fail();
    // drive_speed's own lane change (a request waiting for a gap, or moving over): only ours to the right.
    const bool own=changing && ours;
    if(own?(w.change_active<0 || w.change_request<0):(w.change_active!=0 || w.change_request!=0)) return fail();
    if(!w.acc || !w.right) return fail();
    if(!lane_beside_problem(w,*w.right,1,1,k.range_m).empty()) return fail();   // as LaneFree (P1-12 F): the change and its range
    if(!gap_problem(w,*w.right).empty()) return fail();
    if(slower_vehicle_ahead(w,*w.right,k.range_m,w.set_speed-c.slow.margin_mps)) return fail();
    if(route_side(w,route_range)<0) return fail();
    // Not into a lane that misses the route's exit nearer than this one (as the overtake's RouteAllows,
    // S49: de-city's keep right moved back into the lane the route wanted to leave, and the route
    // moved left again).
    if(!route_allows(w,1,route_range)) return fail();
    if(std::isnan(k.since)) k.since=w.t;
    return own || w.t-k.since>=k.hold_s;
}

// The turn signal the planner wants when it commands (-1 left, 0 off, 1 right): its own lane
// change's side from the signal until the truck is over, else off (drive_speed never touches
// the driver's own signal, so off is safe to send all the time).
inline int turn_signal(const Context& c) {
    const auto s=c.fsm.state();
    const bool own=c.active_reason!="driver" && (s==LaneChangeFsm::Signal || s==LaneChangeFsm::WaitGap || s==LaneChangeFsm::Execute);
    return own?c.fsm.side():0;
}

// What the planner publishes on /ets2/planning/turn_signal when it commands: its lane change's signal
// (turn_signal: -1, 1), else with turn_blinkers the turn signal for a junction's turn as -2 left, 2
// right (Context::junction_side, this tick's JunctionSignal), else 0. drive_speed presses the lever
// the same for both, but takes a +-2 as no lane change request (control/turn_signal.hpp's turn,
// lane_change_signal): a turn signal never starts a lane change.
inline int turn_signal_command(const Context& c) {
    if(const int lane=turn_signal(c)) return lane;
    if(c.turn_blinkers && c.junction_side) return 2*c.junction_side;
    return 0;
}

// ChangeLane(side, reason): wants a lane change this tick; running while the state machine
// works on it, success when done, failure when aborted.
class ChangeLane : public BT::StatefulActionNode {
public:
    ChangeLane(const std::string& name,const BT::NodeConfig& config,Context& c):StatefulActionNode(name,config),c_(c) {}
    static BT::PortsList providedPorts() {return {BT::InputPort<int>("side"),BT::InputPort<std::string>("reason")};}
    BT::NodeStatus onStart() override {return want();}
    BT::NodeStatus onRunning() override {return want();}
    void onHalted() override {}
private:
    BT::NodeStatus want() {
        const int side=getInput<int>("side").value_or(0);
        if(side==0) return BT::NodeStatus::FAILURE;
        c_.want_side=side;c_.want_reason=getInput<std::string>("reason").value_or("");
        if(c_.fsm.side()!=side) return BT::NodeStatus::RUNNING;
        switch(c_.fsm.state()) {
        case LaneChangeFsm::Done: return BT::NodeStatus::SUCCESS;
        // A change of a reason other than the driver's signal that waits for its lane keeps the branch
        // (S49b: a route change aborted for want of a lane failed its branch, the overtake below took
        // the want, and the route change could not start over when its lane came: origin t28n2).
        case LaneChangeFsm::Abort: return c_.fsm.waits_for_lane() && c_.want_reason!="driver"?BT::NodeStatus::RUNNING:BT::NodeStatus::FAILURE;
        default: return BT::NodeStatus::RUNNING;
        }
    }
    Context& c_;
};

inline void register_nodes(BT::BehaviorTreeFactory& f,Context& c) {
    using BT::NodeStatus;
    const auto ok=[](bool b) {return b?NodeStatus::SUCCESS:NodeStatus::FAILURE;};
    f.registerSimpleCondition("AssistEngaged",[&c,ok](BT::TreeNode&) {return ok(c.w.acc || c.w.lcc);});
    f.registerSimpleCondition("CollisionImminent",[&c,ok](BT::TreeNode& n) {
        const double limit=n.getInput<double>("ttc_s").value_or(2.0);
        const double ttc=lead_ttc(c.w);
        if(ttc<limit) {char text[64];std::snprintf(text,sizeof text,"emergency: lead %.1f s away",ttc);c.decision=text;}
        return ok(ttc<limit);
    },{BT::InputPort<double>("ttc_s")});
    // The driver's own signal (one the assistance turned on is its plan, not the driver's intent).
    // The obstacle stop with its obstacle within the distance to stop from the front bumper (1 s of
    // reaction plus braking at decel_mps2 times World::brake_factor, plus a margin); once it holds, until
    // the stop ends.
    f.registerSimpleCondition("ObstacleAhead",[&c,ok](BT::TreeNode& n) {
        const double decel=n.getInput<double>("decel_mps2").value_or(4)*rig_brake_share(c.w.brake_factor),margin=n.getInput<double>("margin_m").value_or(8);
        const double v=std::max(0.0,c.w.speed),stop=v+v*v/(2*decel)+margin;
        const auto& o=c.obstacle_stop;
        c.obstacle_emergency=c.obstacle_acts() && (c.obstacle_emergency || o.obstacle_m<=stop);
        if(c.obstacle_emergency) c.decision=std::string("emergency: obstacle on the lane")+(c.obstacles?"":" [shown only]");
        return ok(c.obstacle_emergency);
    },{BT::InputPort<double>("decel_mps2"),BT::InputPort<double>("margin_m")});
    // A lever change not attributed yet (signal_by 0: drive_speed's AssistState has not caught up
    // with the lever) on the side the planner itself commands (a lane change's or a junction's turn
    // signal) is its own press, not the driver's.
    f.registerSimpleCondition("DriverSignal",[&c,ok](BT::TreeNode& n) {
        const int commanded=turn_signal_command(c);
        const bool own_pending=c.commands_signal && c.w.signal_by==0 && (commanded>0)-(commanded<0)==c.w.signal;
        const bool driver=c.w.signal!=0 && c.w.signal_by!=2 && !own_pending;
        if(driver) n.setOutput("side",c.w.signal);
        return ok(driver);
    },{BT::OutputPort<int>("side")});
    f.registerSimpleCondition("RouteExitLane",[&c,ok](BT::TreeNode& n) {
        const int side=route_side(c.w,n.getInput<double>("range_m").value_or(1500));
        if(side!=0) n.setOutput("side",side);
        return ok(side!=0);
    },{BT::InputPort<double>("range_m"),BT::OutputPort<int>("side")});
    f.registerSimpleCondition("SlowLead",[&c,ok](BT::TreeNode&) {return ok(c.slow.update(c.w));});
    // A lane on that side, one lane over for the overtake (lane_beside_problem: the change, the lead's gap
    // and the change back; not while already moving over to it) and its gap free. Without the first,
    // the third drive's overtakes (11:12:07, 11:12:16, 11:14:22, 11:14:50) signalled for a lane that
    // merged with, left or ended beside the followed one, drive_speed waited ("within the lane change")
    // and the planner withdrew them after 1-4 s.
    f.registerSimpleCondition("LaneFree",[&c,ok](BT::TreeNode& n) {
        const int side=n.getInput<int>("side").value_or(-1);
        const auto& lane=c.w.side(side);
        if(!lane) return ok(false);
        const bool moving=c.fsm.state()==LaneChangeFsm::Execute && c.fsm.side()==side;
        return ok((moving || lane_beside_problem(c.w,*lane,side,2,c.w.lead?c.w.lead_gap:0).empty()) && gap_problem(c.w,*lane).empty());
    },{BT::InputPort<int>("side")});
    // Not against the route (route_allows): the lane on that side does not miss the route's exit
    // within range_m nearer than the followed lane does.
    f.registerSimpleCondition("RouteAllows",[&c,ok](BT::TreeNode& n) {
        return ok(route_allows(c.w,n.getInput<int>("side").value_or(-1),n.getInput<double>("range_m").value_or(1500)));
    },{BT::InputPort<int>("side"),BT::InputPort<double>("range_m")});
    f.registerSimpleCondition("OvertakePolicy",[&c,ok](BT::TreeNode& n) {return ok(c.overtake_policy==n.getInput<std::string>("is").value_or(""));},
        {BT::InputPort<std::string>("is")});
    f.registerSimpleAction("ProposeOvertake",[&c](BT::TreeNode& n) {
        c.decision=std::string("overtake possible: signal ")+side_name(n.getInput<int>("side").value_or(-1))+" to confirm";
        return NodeStatus::SUCCESS;
    },{BT::InputPort<int>("side")});
    // Back to the right lane after overtaking (keep_right_ready); route_range_m as RouteExitLane's.
    f.registerSimpleCondition("KeepRightReady",[&c,ok](BT::TreeNode& n) {return ok(keep_right_ready(c,n.getInput<double>("route_range_m").value_or(1500)));},
        {BT::InputPort<double>("route_range_m")});
    f.registerSimpleAction("ProposeKeepRight",[&c](BT::TreeNode&) {
        c.decision="keep right possible: signal right to confirm";
        return NodeStatus::SUCCESS;
    });
    // Leaves that only say what the planner would do: the executor is drive_speed (an obstacle's
    // braking is its stop point, ObstacleStop's).
    f.registerSimpleAction("EmergencyBrake",[](BT::TreeNode&) {return NodeStatus::SUCCESS;});
    f.registerSimpleAction("Standby",[&c](BT::TreeNode&) {c.decision="standby (assistance off)";return NodeStatus::SUCCESS;});
    f.registerSimpleAction("KeepLane",[&c](BT::TreeNode&) {if(c.decision.empty()) c.decision="keep lane";return NodeStatus::SUCCESS;});
    f.registerNodeType<ChangeLane>("ChangeLane",std::ref(c));
    // The traffic light decision (signal_stop.hpp), every tick: always succeeds; the decision is in
    // the context (the status line, the stop point, StopNotNear).
    f.registerSimpleAction("SignalStop",[&c](BT::TreeNode&) {
        c.signal_stop=signal_stop(c.w,c.signal_settings,c.signal_stop);
        return NodeStatus::SUCCESS;
    });
    // The barrier decision (barrier_stop.hpp) and the destination's (destination_stop.hpp), every
    // tick, the same way; after the barrier, the manual booth's payment (toll_activate.hpp: its press
    // counter goes up only with barriers and toll_activate on).
    f.registerSimpleAction("BarrierStop",[&c](BT::TreeNode&) {
        c.barrier_stop=barrier_stop(c.w,c.barrier_settings,c.barrier_stop);
        c.toll.update(c.w,c.barrier_stop,c.toll_settings,c.barriers && c.toll_activate);
        return NodeStatus::SUCCESS;
    });
    // An obstacle the LiDAR sees on the lane (obstacle_stop.hpp) with this tick's low-speed zones, every
    // tick, the same way.
    f.registerSimpleAction("ObstacleStop",[&c](BT::TreeNode&) {
        c.zones=zone_map(c.w,c.yards,c.zone_settings);
        c.obstacle_stop=obstacle_stop(c.w,c.obstacle_settings,c.obstacle_stop,c.zones);
        if(!c.obstacle_acts()) c.obstacle_emergency=false;
        return NodeStatus::SUCCESS;
    });
    f.registerSimpleAction("DestinationStop",[&c](BT::TreeNode&) {
        c.destination_stop=destination_stop(c.w,c.destination_settings,c.destination_stop);
        return NodeStatus::SUCCESS;
    });
    // Stop signs (stop_sign.hpp), every tick, the same way; before JunctionYield, which decides on
    // going once the stop is made.
    f.registerSimpleAction("StopSign",[&c](BT::TreeNode&) {
        c.stop_sign=stop_sign(c.w,c.stop_sign_settings,c.stop_sign);
        return NodeStatus::SUCCESS;
    });
    // Giving way at the junctions ahead (junction_yield.hpp), every tick, the same way; with the AI's exit
    // intent looked at, also the decision the other way (Context::yield_other).
    f.registerSimpleAction("JunctionYield",[&c](BT::TreeNode&) {
        c.yield_stop=junction_yield(c.w,c.yield_settings,c.yield_stop,c.trace?&c.yield_trace:nullptr);
        if(c.yield_settings.c9 && c.yield_compare) {
            auto plain=c.yield_settings;plain.c9=false;
            c.yield_plain=junction_yield(c.w,plain,c.yield_plain);
        } else c.yield_plain={};
        if(c.yield_settings.intent==YieldSettings::Intent::Off) c.yield_other={};
        else {
            auto other=c.yield_settings;
            other.intent=other.intent==YieldSettings::Intent::On?YieldSettings::Intent::Off:YieldSettings::Intent::On;
            c.yield_other=junction_yield(c.w,other,c.yield_other);
        }
        return NodeStatus::SUCCESS;
    });
    // No stop the planner acts on (the one in force: the nearest of the enabled kinds) within
    // signal_no_change_m: a route or overtake lane change may start. One already moving over
    // (Execute) carries on.
    f.registerSimpleCondition("StopNotNear",[&c,ok](BT::TreeNode& n) {
        const auto stop=c.stop_in_force();
        const bool blocked=stop.reason!=stop_reason::none && std::isfinite(stop.distance_m) && stop.distance_m<=c.signal_no_change_m && c.fsm.state()!=LaneChangeFsm::Execute;
        // No distance in the words: the node prints the decision when it changes.
        if(blocked && c.decision.empty())
            c.decision=n.getInput<std::string>("for").value_or("a")+" lane change held: stopping at "+
                       (stop.reason==stop_reason::traffic_light?"a traffic light":stop.reason==stop_reason::barrier?"a barrier":
                        stop.reason==stop_reason::yield?"a junction to give way":stop.reason==stop_reason::stop_sign?"a stop sign":
                        stop.reason==stop_reason::obstacle?"an obstacle":"the destination");
        return ok(!blocked);
    },{BT::InputPort<std::string>("for")});
    // The learned policy (docs/38): PolicyCommands holds while it commands (the Overtake and Keep
    // right branches are skipped under an Inverter of it); PolicyWants holds when its last valid
    // decision wants a side, which it puts on side. With the policy off neither ever holds, and the
    // tree is as without them.
    f.registerSimpleCondition("PolicyCommands",[&c,ok](BT::TreeNode&) {return ok(c.policy=="command");});
    f.registerSimpleCondition("PolicyWants",[&c,ok](BT::TreeNode& n) {
        const bool wants=c.policy=="command" && c.policy_ready && c.policy_side!=0;
        if(wants) n.setOutput("side",c.policy_side);
        return ok(wants);
    },{BT::OutputPort<int>("side")});
}

} // namespace planning
