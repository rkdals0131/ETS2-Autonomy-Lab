#pragma once
// config/behavior.xml을 한 번 실행할 때 begin()이 요청을 비우고 end()가 차로 변경 상태를 한 번 갱신한다.
#include "planning/barrier_stop.hpp"
#include "planning/destination_stop.hpp"
#include "planning/exit_approach.hpp"
#include "planning/junction_flow.hpp"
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

// 오른쪽으로 복귀하면 clear_s 동안 감속 없이 갈 수 있어야 한다. 판단이 끊기면 hold_s를 다시 센다.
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
    // signals가 꺼지면 신호는 표시만 한다. 켜면 정지선을 발행하고 그 근처의 차로 변경을 보류한다.
    SignalStopSettings signal_settings;
    SignalStopDecision signal_stop;
    bool signals=false;
    double signal_no_change_m=80;
    // Back to the right lane after overtaking (KeepRightReady); the policy is overtake_policy's.
    KeepRight keep_right;
    // 정지 대기열이 아닌 앞차가 계속 느린지 추적한다. 판단이 끊기면 다시 센다.
    struct Standing {double since=NAN,last=NAN;std::string failed;bool held=false;} standing;
    // 차단기와 목적지도 신호처럼 표시 여부와 정지 명령을 구분한다.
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
    FlowSettings flow;
    JunctionWait junction_wait;
    double wait_since=NAN;
    bool junction_speed_cap=false;
    JunctionCapSettings junction_cap;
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
    // 차로 변경 신호를 먼저 내고, 교차로 신호는 turn_blinkers가 켜진 경우에만 조작한다.
    bool turn_blinkers=false;
    JunctionSignal junction_signal;
    int junction_side=0;
    // shadow는 비교만 하고 command는 추월과 복귀를 대신한다. 다음 판단까지 유효한 방향을 유지한다.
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

    void begin() {want_side=0;want_reason.clear();decision.clear();junction_side=junction_signal.update(w);}
    void end();
    ZoneSpeedCap zone_cap() const {
        if(!w.lane || zones.path_id!=w.lane->path_id) return {};
        return zone_speed_cap(zones,w.path_s+w.gap_front_m,zone_settings);
    }
    double exit_cap() const {return exit_approach(w,exit_settings).cap;}
    double speed_cap() const {return std::min(zone_cap().cap,exit_cap());}
    // Any stop kind on: the planner publishes the stop point.
    bool stops_on() const {return signals || barriers || destination_stops || junction_wait.active() || stop_signs || obstacles;}
    // 실제 정지선만 비교한다. 거리가 같으면 먼저 확인한 사유를 유지한다.
    struct Stop {uint8_t reason=0;double s=NAN,distance_m=NAN;uint64_t prefab_uid=0;uint32_t number=0;};
    Stop stop_command() const {
        Stop out;
        const auto take=[&out](bool on,bool stop,uint8_t reason,double s,double distance,uint64_t uid,uint32_t number) {
            if(on && stop && std::isfinite(s) && !(std::isfinite(out.s) && s>=out.s)) out={reason,s,distance,uid,number};
        };
        take(signals,signal_stop.stop,stop_reason::traffic_light,signal_stop.s,signal_stop.distance_m,signal_stop.prefab_uid,signal_stop.number);
        take(barriers,barrier_stop.stop,stop_reason::barrier,barrier_stop.s,barrier_stop.distance_m,barrier_stop.prefab_uid,barrier_stop.number);
        take(destination_stops,destination_stop.stop,stop_reason::destination,destination_stop.s,destination_stop.distance_m,0,0);
        take(stop_signs,stop_sign.stop,stop_reason::stop_sign,stop_sign.s,stop_sign.distance_m,stop_sign.prefab_uid,0);
        take(obstacles,obstacle_acts(),stop_reason::obstacle,obstacle_stop.s,obstacle_stop.distance_m,0,0);
        return out;
    }
    // 양보 위치는 차로 변경 판단과 신경망 관측에만 합친다. ACC에 보내는 정지 명령은 따로 고른다.
    Stop stop_in_force() const {
        const auto stop=stop_command();
        if(junction_wait.active() && (!std::isfinite(stop.s) || junction_wait.s<stop.s))
            return {stop_reason::yield,junction_wait.s,junction_wait.distance_m,junction_wait.prefab_uid,0};
        return stop;
    }
    // A stop in force within signal_no_change_m of the front bumper.
    bool stop_near() const {
        return signal_stop.stop && std::isfinite(signal_stop.distance_m) && signal_stop.distance_m<=signal_no_change_m;
    }
};

// /ets2/planning/stop은 실제 정지 명령과 인접 차로의 대응 위치를 함께 보낸다.
struct StopOutput {
    uint64_t path_id=0;double s=NAN;uint8_t reason=0;uint64_t prefab_uid=0;uint32_t number=0;
    std::vector<uint64_t> other_path_id;std::vector<double> other_s;
};
std::optional<StopOutput> stop_output(const Context& c);

inline const char* side_name(int s) {return s<0?"left":s>0?"right":"none";}

// 우측 차로의 연속성, 앞차와의 간격, 경로를 확인한다. 변경 중에는 상태 기계가 간격을 기다린다.
// 정체 중에는 복귀하지 않는다. 정지한 앞차를 지나야 할 때는 앞차 대기 시간을 인정한다.
bool keep_right_ready(Context& c,double route_range);

// 정지한 앞차를 지나는 동안과 복귀할 때까지 차로와 경로가 이어져야 한다.
// 좌측을 먼저 살피고 우측 통행 의무가 없는 도로에서만 우측을 고려한다. 간격은 WaitGap에서 기다린다.
int standing_lead_side(Context& c,double route_range);

// The turn signal the planner wants when it commands (-1 left, 0 off, 1 right): its own lane
// change's side from the signal until the truck is over, else off (drive_speed never touches
// the driver's own signal, so off is safe to send all the time).
inline int turn_signal(const Context& c) {
    const auto s=c.fsm.state();
    const bool own=c.active_reason!="driver" && (s==LaneChangeFsm::Signal || s==LaneChangeFsm::WaitGap || s==LaneChangeFsm::Execute);
    return own?c.fsm.side():0;
}

// ±1은 차로 변경이고 ±2는 회전 표시만 한다. 회전 표시로 차로 변경을 시작하지 않는다.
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
