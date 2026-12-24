#pragma once
// The behavior tree's nodes (BehaviorTree.CPP 4) over a planning::World, and the per-tick
// bookkeeping between the tree and the lane change state machine. The tree itself is XML
// (config/behavior.xml), so its shape changes without a rebuild. Each tick: begin(), the tree
// ticks (conditions read the world; ChangeLane records which side it wants and why), end()
// steps the state machine once and writes the decision.
#include "planning/barrier_stop.hpp"
#include "planning/destination_stop.hpp"
#include "planning/exit_approach.hpp"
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
// within range_m ahead in the right lane that the truck reaches within clear_s (the German rule of thumb:
// back to the right where 20 s can be driven without slowing down), and the conditions true
// continuously for hold_s. free_accel_mps2: a loaded truck picking up speed on a motorway.
// since: when they began to hold; last: the last tick the node was reached (a gap restarts the hold); failed: the condition that failed at that tick
// (keep_right_ready's names; "hold": all true for less than hold_s), "" when it held.
struct KeepRight {
    double range_m=150,hold_s=6,clear_s=20,free_accel_mps2=.3;
    double since=NAN,last=NAN;
    std::string failed;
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
    // Past a lead that stands or crawls (StandingLead, standing_lead_side): since when the lead has been below
    // acc_leads::lead_moving_mps, the last tick the node was reached (a gap restarts it), the condition that failed
    // at that tick ("" when it held), and whether at that tick the lead had stood its hold_s and was in no queue at
    // a stop (held; keep right's exception to standing); the policy is overtake_policy's.
    struct Standing {double since=NAN,last=NAN;std::string failed;bool held=false;} standing;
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
    // The stop takes part only while it acts (ObstacleStopDecision::acts: its line reachable).
    ObstacleStopSettings obstacle_settings;
    ObstacleStopDecision obstacle_stop;
    bool obstacles=false,obstacle_emergency=false;
    const perception::LocalObstacleMap* near_map=nullptr;   // this tick's PlannerInput::near_map
    // The low-speed zones (low_speed_zone.hpp): the settings, the company yards (the yard library's, set by
    // the node) and this tick's map (the ObstacleStop node).
    LowSpeedZoneSettings zone_settings;
    std::vector<YardArea> yards;
    ZoneMap zones;
    bool obstacle_acts() const {return obstacle_stop.stop && obstacle_stop.acts;}
    // Where a junction without a stop line has its stop position (world.hpp's junction_conflict_stops,
    // applied where the lane files are read: the planner node).
    JunctionStopSettings junction_stop_settings;
    // The speed toward an exit whose lanes are still to be crossed (exit_approach.hpp).
    ExitApproachSettings exit_settings;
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
    // A trajectory planner's lane choice that takes the place of the tree's lane change command
    // (published_lever): the neural policy's lever in the planner's neural drive, the policy's in sim_city; nullopt: the tree's.
    std::optional<int> planner_lever;

    void begin() {want_side=0;want_reason.clear();decision.clear();junction_side=junction_signal.update(w);yield_trace.clear();}
    void end();
    // The planner's speed cap (/ets2/planning/speed_cap): the lower of the yield's (C9: Slow, the approach
    // cap, the creep) when the planner acts on it, the low-speed zone speed's (zone_cap) and the exit's
    // (exit_cap); INFINITY none.
    double yield_cap() const {return yields && yield_settings.c9 && yield_stop.junction?yield_stop.cap_mps:INFINITY;}
    ZoneSpeedCap zone_cap() const {
        if(!w.lane || zones.path_id!=w.lane->path_id) return {};
        return zone_speed_cap(zones,w.path_s+w.gap_front_m,zone_settings);
    }
    double exit_cap() const {return exit_approach(w,exit_settings).cap;}
    double speed_cap() const {return std::min({yield_cap(),zone_cap().cap,exit_cap()});}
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
std::optional<StopOutput> stop_output(const Context& c);

inline const char* side_name(int s) {return s<0?"left":s>0?"right":"none";}

// KeepRightReady: back to the right lane. Holds when, continuously for keep_right.hold_s: ACC is on
// (the set speed is the yardstick), the truck moves (acc_leads::lead_moving_mps or faster: standing or
// crawling it is in a queue, at a stop or in a toll plaza, not past an overtake; standing behind a lead that StandingLead
// has held, Context::standing.held, it may: there the free right lane is the way past the lead where StandingLead does not
// take the right, and that lead's hold stands for keep right's own), the road is one keep right applies on (keep_right_road: a motorway or
// expressway, or outside urban areas), a lane exists to the right, no lane change is under way (the
// state machine's or drive_speed's), the right lane stays one lane over along the change and
// keep_right.range_m beyond (lane_beside_problem) and its gap is free (gap_problem, both as LaneFree), no
// vehicle within keep_right.range_m ahead in the right lane is reached within keep_right.clear_s
// (vehicle_reached_ahead), and the route does not want a
// lane to the left within route_range. Its own lane change keeps it holding through Signal and
// WaitGap (the conditions still checked but the gap, which the state machine's WaitGap waits for; the
// hold not) and Execute; after it (Done, Abort) it
// fails once so the state machine goes back to Idle, and the hold starts again. A tick in which the
// node is not reached (a branch above won) restarts the hold.
bool keep_right_ready(Context& c,double route_range);

// StandingLead: the side of a lane change past the lead, else 0. The lead (ACC on, within SlowLead's range_m) below
// acc_leads::lead_moving_mps (standing or crawling) continuously for SlowLead's hold_s, not in a queue at a stop
// (lead_queued, with the predictor's held_gap_m between queued vehicles), into a same-direction lane beside that
// stays one lane over for the change, the lead's gap and the change back (lane_beside_problem, as LaneFree) and that
// the route allows up to the change back (route_allows within that manoeuvre's length, at most route_range). The
// gap is not asked for: standing, the truck signals and the
// state machine waits for it in WaitGap. The left lane first; the right one only where keep right does not apply
// (keep_right_road: in towns, off motorways). Its own change keeps its side through Signal, WaitGap and Execute.
int standing_lead_side(Context& c,double route_range);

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

// Who the lever command comes from: none (0), the tree's lane change, the tree's junction turn signal, or a
// trajectory planner's lane choice (the neural policy's lever in the planner's neural drive, sim_city's trajectory policy).
enum class LeverBy {None,Tree,Junction,Neural};
inline const char* lever_by_name(LeverBy b) {
    switch(b) {
        case LeverBy::None: return "none";
        case LeverBy::Tree: return "tree";
        case LeverBy::Junction: return "junction";
        case LeverBy::Neural: return "neural";
    }
    return "?";
}
struct LeverCommand {int command=0;LeverBy by=LeverBy::None;};
// The lever command when a trajectory planner's lane choice (-1 left, 0 keep, 1 right) takes the place of the
// tree's lane change command: its side, else the tree's junction turn signal (-2/2), else 0. Without one
// (nullopt), the tree's command. executing: drive_speed moves over (the state machine's Execute); the tree's
// lane change command (-1/1) then stays until the change is done, whatever the trajectory planner's lever.
// lever_off: the state machine holds its next lane change until the lever is off; the tree's command then.
inline LeverCommand lever_command(int tree_command,std::optional<int> planner_lever,bool executing,bool lever_off=false) {
    const auto tree_by=[](int command) {return command==0?LeverBy::None:std::abs(command)==2?LeverBy::Junction:LeverBy::Tree;};
    if(!planner_lever || (executing && std::abs(tree_command)==1) || lever_off) return {tree_command,tree_by(tree_command)};
    if(*planner_lever!=0) return {*planner_lever>0?1:-1,LeverBy::Neural};
    if(std::abs(tree_command)==2) return {tree_command,LeverBy::Junction};
    return {};
}
// The command the planner publishes: the tree's, or with Context::planner_lever that lever in place of the
// tree's lane change. The trajectory planner leaves its lane only for the route, a pass or a merge: while it
// keeps the lane, the return to the right lane stays the tree's.
inline LeverCommand published_lever(const Context& c) {
    const bool returning=c.planner_lever==0 && c.active_reason=="keep right";
    return lever_command(turn_signal_command(c),returning?std::nullopt:c.planner_lever,c.fsm.state()==LaneChangeFsm::Execute,c.fsm.waits_for_lever_off());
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

void register_nodes(BT::BehaviorTreeFactory& f,Context& c);

} // namespace planning
