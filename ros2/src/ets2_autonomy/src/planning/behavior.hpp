#pragma once
// The behavior tree's nodes (BehaviorTree.CPP 4) over a planning::World, and the per-tick
// bookkeeping between the tree and the lane change state machine. The tree itself is XML
// (config/behavior.xml), so its shape changes without a rebuild. Each tick: begin(), the tree
// ticks (conditions read the world; ChangeLane records which side it wants and why), end()
// steps the state machine once and writes the decision.
#include "planning/lane_change_fsm.hpp"
#include "planning/signal_stop.hpp"
#include "planning/world.hpp"
#include <behaviortree_cpp/bt_factory.h>
#include <cstdio>
#include <string>

namespace planning {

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

    void begin() {want_side=0;want_reason.clear();decision.clear();}
    void end() {
        const auto& lane=w.side(want_side==0?fsm.side():want_side);
        // The driver turning the assistance's signal off says no to its lane change.
        const bool wanted=want_side!=0 && !(want_reason!="driver" && w.signal_cancelled);
        LaneChangeFsm::Input in{w.t,wanted,want_side,want_side!=0 && w.side(want_side).has_value(),
                                want_side!=0 && lane?gap_problem(w,*lane):"",w.change_active,want_reason=="driver",signal_since,w.change_interrupted};
        fsm.update(in);
        if(wanted) active_reason=want_reason;
        if(decision.empty() && fsm.state()!=LaneChangeFsm::Idle)
            decision=std::string("lane change ")+(fsm.side()<0?"left":"right")+(want_reason.empty()?"":" ("+want_reason+")")+": "+fsm.note();
        // The light ahead, when there is one (no numbers: the node prints the decision on change).
        if(signal_stop.light) decision+=std::string("; traffic light: ")+(signal_stop.stop?"stop":"go")+" ("+signal_stop.reason+")"+(signals?"":" [shown only]");
    }
    // A stop in force within signal_no_change_m of the front bumper.
    bool stop_near() const {
        return signal_stop.stop && std::isfinite(signal_stop.distance_m) && signal_stop.distance_m<=signal_no_change_m;
    }
};

// What the planner publishes on /ets2/planning/stop this tick (ets2_msgs/StopPoint's fields);
// nothing with signals off.
struct StopOutput {uint64_t path_id=0;double s=NAN;uint8_t reason=0;uint64_t prefab_uid=0;uint32_t number=0;};
inline std::optional<StopOutput> stop_output(const Context& c) {
    if(!c.signals) return std::nullopt;
    StopOutput out;
    out.path_id=c.w.lane?uint64_t(c.w.lane->path_id):0;
    if(c.signal_stop.stop) {out.s=c.signal_stop.s;out.reason=1;out.prefab_uid=c.signal_stop.prefab_uid;out.number=c.signal_stop.number;}
    return out;
}

inline const char* side_name(int s) {return s<0?"left":s>0?"right":"none";}

// The turn signal the planner wants when it commands (-1 left, 0 off, 1 right): its own lane
// change's side from the signal until the truck is over, else off (drive_speed never touches
// the driver's own signal, so off is safe to send all the time).
inline int turn_signal(const Context& c) {
    const auto s=c.fsm.state();
    const bool own=c.active_reason!="driver" && (s==LaneChangeFsm::Signal || s==LaneChangeFsm::WaitGap || s==LaneChangeFsm::Execute);
    return own?c.fsm.side():0;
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
        case LaneChangeFsm::Abort: return BT::NodeStatus::FAILURE;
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
    // An obstacle no GT vehicle explains on the lane within the distance to stop: 1 s of
    // reaction plus braking at decel_mps2, plus a margin.
    f.registerSimpleCondition("ObstacleAhead",[&c,ok](BT::TreeNode& n) {
        const double decel=n.getInput<double>("decel_mps2").value_or(4),margin=n.getInput<double>("margin_m").value_or(8);
        const double v=std::max(0.0,c.w.speed),stop=v+v*v/(2*decel)+margin;
        const bool hit=std::isfinite(c.w.blocked_m) && c.w.blocked_m<=stop;
        if(hit) {char text[80];std::snprintf(text,sizeof text,"emergency: obstacle on the lane %.0f m ahead",c.w.blocked_m);c.decision=text;}
        return ok(hit);
    },{BT::InputPort<double>("decel_mps2"),BT::InputPort<double>("margin_m")});
    f.registerSimpleCondition("DriverSignal",[&c,ok](BT::TreeNode& n) {
        const bool driver=c.w.signal!=0 && c.w.signal_by!=2;
        if(driver) n.setOutput("side",c.w.signal);
        return ok(driver);
    },{BT::OutputPort<int>("side")});
    f.registerSimpleCondition("RouteExitLane",[&c,ok](BT::TreeNode& n) {
        const int side=route_side(c.w,n.getInput<double>("range_m").value_or(1500));
        if(side!=0) n.setOutput("side",side);
        return ok(side!=0);
    },{BT::InputPort<double>("range_m"),BT::OutputPort<int>("side")});
    f.registerSimpleCondition("SlowLead",[&c,ok](BT::TreeNode&) {return ok(c.slow.update(c.w));});
    f.registerSimpleCondition("LaneFree",[&c,ok](BT::TreeNode& n) {
        const int side=n.getInput<int>("side").value_or(-1);
        const auto& lane=c.w.side(side);
        return ok(lane && gap_problem(c.w,*lane).empty());
    },{BT::InputPort<int>("side")});
    f.registerSimpleCondition("OvertakePolicy",[&c,ok](BT::TreeNode& n) {return ok(c.overtake_policy==n.getInput<std::string>("is").value_or(""));},
        {BT::InputPort<std::string>("is")});
    f.registerSimpleAction("ProposeOvertake",[&c](BT::TreeNode& n) {
        c.decision=std::string("overtake possible: signal ")+side_name(n.getInput<int>("side").value_or(-1))+" to confirm";
        return NodeStatus::SUCCESS;
    },{BT::InputPort<int>("side")});
    // Leaves that only say what the planner would do (shadow): the executor is drive_speed.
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
    // No stop the planner acts on within signal_no_change_m: a route or overtake lane change may
    // start. One already moving over (Execute) carries on.
    f.registerSimpleCondition("StopNotNear",[&c,ok](BT::TreeNode& n) {
        const bool blocked=c.signals && c.stop_near() && c.fsm.state()!=LaneChangeFsm::Execute;
        // No distance in the words: the node prints the decision when it changes.
        if(blocked && c.decision.empty()) c.decision=n.getInput<std::string>("for").value_or("a")+" lane change held: stopping at a traffic light";
        return ok(!blocked);
    },{BT::InputPort<std::string>("for")});
}

} // namespace planning
