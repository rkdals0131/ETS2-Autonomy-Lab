// Planner (plan stage 2): the behavior tree (config/behavior.xml, planning/behavior.hpp) and
// the lane change state machine over the world model, ticked at 10 Hz, with each tick's tree
// and state machine on /ets2/planning/behavior (BehaviorStatus) for the Foxglove status board.
// Shadow mode (default): it decides and shows; drive_speed still decides and executes (the
// turn signal lane change), and nothing here commands the truck. With command:=true it sets
// the turn signal for its own lane changes (/ets2/planning/turn_signal): drive_speed presses
// the lever, and the assistance's signal starts drive_speed's turn signal lane change after
// 3 s when the gap allows.
// The world model comes from ground truth (the GT adapter below): drive_speed's assistance
// state, the driver's turn signal, the GT ego pose, traffic and trailer, and the map provider's
// lane files (the followed lane, the lanes beside, route events from --route, traffic light
// events) and the game's traffic light states (/ets2/ground_truth/semaphores).
// Traffic lights (planning/signal_stop.hpp), barriers (planning/barrier_stop.hpp, the lane files'
// toll_gate events) and the GPS route's end (planning/destination_stop.hpp, the route file next to
// the lane file): decided every tick and shown in the status; with signals:=true, barriers:=true,
// destination_stop:=true (each default false) the nearest stop of the kinds turned on is published
// on /ets2/planning/stop (StopPoint) for drive_speed.
#include "control/drive_session.hpp"
#include "planning/behavior.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/behavior_status.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unordered_map>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

namespace {
// What each node returned in a tick: control nodes put finished children back to idle before
// the tick ends, so the statuses are caught as they change.
class TickRecorder : public BT::StatusChangeLogger {
public:
    explicit TickRecorder(BT::TreeNode* root):StatusChangeLogger(root) {}
    std::unordered_map<const BT::TreeNode*,BT::NodeStatus> seen;
    void callback(BT::Duration,const BT::TreeNode& node,BT::NodeStatus,BT::NodeStatus status) override {
        if(status!=BT::NodeStatus::IDLE) seen[&node]=status;
    }
    void flush() override {}
};

// Depth-first nodes with their parent's index.
void flatten(const BT::TreeNode* node,int parent,std::vector<std::pair<const BT::TreeNode*,int>>& out) {
    const int index=int(out.size());
    out.push_back({node,parent});
    if(const auto* control=dynamic_cast<const BT::ControlNode*>(node)) for(const auto* child:control->children()) flatten(child,index,out);
    else if(const auto* decorator=dynamic_cast<const BT::DecoratorNode*>(node)) if(decorator->child()) flatten(decorator->child(),index,out);
}

std::optional<LanePath> read_lane(const std::string& file) {
    try {return LanePath(file);} catch(const std::exception&) {return std::nullopt;} // no lane on that side, or a file being replaced
}
std::string side_file(const std::string& path,const char* side) {
    const auto dot=path.rfind('.');
    return path.substr(0,dot)+"."+side+(dot==std::string::npos?"":path.substr(dot));
}
} // namespace

int main(int argc,char** argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    int result=0;
    try {
        StopSignal stop(argc,argv);
        auto node=std::make_shared<rclcpp::Node>("ets2_planner");
        const auto tree_file=node->declare_parameter<std::string>("tree",ament_index_cpp::get_package_share_directory("ets2_autonomy")+"/config/behavior.xml");
        const auto path_file=node->declare_parameter<std::string>("path_file","");
        const bool command=node->declare_parameter("command",false);
        planning::Context c;
        c.overtake_policy=node->declare_parameter<std::string>("overtake_policy","confirm");
        if(c.overtake_policy!="auto" && c.overtake_policy!="confirm") throw std::runtime_error("overtake_policy must be auto or confirm");
        // Traffic lights (planning/signal_stop.hpp). signals:=false (default): decided and shown
        // in the status only; true: the stop point on /ets2/planning/stop for drive_speed, and no
        // route or overtake lane change starts within signal_no_change_m of a stop.
        c.signals=node->declare_parameter("signals",false);
        c.signal_settings.range_m=node->declare_parameter("signal_range_m",c.signal_settings.range_m);
        c.signal_settings.stop_margin_m=node->declare_parameter("stop_margin_m",c.signal_settings.stop_margin_m);
        c.signal_settings.amber_decel_mps2=node->declare_parameter("amber_decel_mps2",c.signal_settings.amber_decel_mps2);
        c.signal_settings.unknown_decel_mps2=node->declare_parameter("unknown_decel_mps2",c.signal_settings.unknown_decel_mps2);
        c.signal_no_change_m=node->declare_parameter("signal_no_change_m",c.signal_no_change_m);
        // A light without an entry this close is not in the game; a far unknown light needs no stop
        // below this deceleration yet (signal_stop.hpp).
        c.signal_settings.absent_near_m=node->declare_parameter("signal_absent_near_m",c.signal_settings.absent_near_m);
        c.signal_settings.unknown_wait_decel_mps2=node->declare_parameter("signal_unknown_wait_decel_mps2",c.signal_settings.unknown_wait_decel_mps2);
        for(const double v:{c.signal_settings.range_m,c.signal_settings.stop_margin_m,c.signal_settings.amber_decel_mps2,c.signal_settings.unknown_decel_mps2,c.signal_no_change_m,
                            c.signal_settings.absent_near_m,c.signal_settings.unknown_wait_decel_mps2})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("signal_range_m, stop_margin_m, amber_decel_mps2, unknown_decel_mps2, signal_no_change_m, signal_absent_near_m and "
                                                                  "signal_unknown_wait_decel_mps2 must be finite and nonnegative");
        // Barriers (planning/barrier_stop.hpp) and the route's end (planning/destination_stop.hpp):
        // off, decided and shown only; on, their stops take part in the stop point and in the hold
        // of route and overtake lane changes, as the lights'.
        c.barriers=node->declare_parameter("barriers",false);
        c.barrier_settings.range_m=node->declare_parameter("barrier_range_m",c.barrier_settings.range_m);
        c.barrier_settings.line_before_m=node->declare_parameter("barrier_line_before_m",c.barrier_settings.line_before_m);
        c.destination_stops=node->declare_parameter("destination_stop",false);
        c.destination_settings.near_m=node->declare_parameter("destination_near_m",c.destination_settings.near_m);
        for(const double v:{c.barrier_settings.range_m,c.barrier_settings.line_before_m,c.destination_settings.near_m})
            if(!std::isfinite(v) || v<0) throw std::runtime_error("barrier_range_m, barrier_line_before_m and destination_near_m must be finite and nonnegative");
        // Back to the right lane after overtaking (KeepRightReady): nobody slower within this range
        // ahead in the right lane, for this long.
        c.keep_right.range_m=node->declare_parameter("keep_right_range_m",c.keep_right.range_m);
        c.keep_right.hold_s=node->declare_parameter("keep_right_hold_s",c.keep_right.hold_s);
        if(!std::isfinite(c.keep_right.range_m) || c.keep_right.range_m<0 || !std::isfinite(c.keep_right.hold_s) || c.keep_right.hold_s<0)
            throw std::runtime_error("keep_right_range_m and keep_right_hold_s must be finite and nonnegative");
        const auto started=Clock::now();
        const auto seconds=[&](Clock::time_point t) {return std::chrono::duration<double>(t-started).count();};
        // GT adapter: messages into the world model, each with its arrival time for staleness.
        ets2_msgs::msg::AssistState::SharedPtr assist;Clock::time_point assist_time{},pose_time{},traffic_time{},blocked_time{},trailer_time{};
        int last_signal=0;
        auto as=node->create_subscription<ets2_msgs::msg::AssistState>("/ets2/drive/assist",rclcpp::QoS(10),
            [&](ets2_msgs::msg::AssistState::SharedPtr m){assist=std::move(m);assist_time=Clock::now();});
        auto ps=node->create_subscription<ets2_msgs::msg::PowertrainState>("/ets2/vehicle/powertrain",rclcpp::QoS(1),[&](ets2_msgs::msg::PowertrainState::SharedPtr m) {
            const int signal=m->turn_signal_left!=m->turn_signal_right?(m->turn_signal_left?-1:1):0;
            if(signal!=last_signal) {last_signal=signal;c.signal_since=seconds(Clock::now());}
            c.w.signal=signal;
        });
        auto vs=node->create_subscription<ets2_msgs::msg::VehicleState>("/ets2/vehicle/state",rclcpp::QoS(1),
            [&](ets2_msgs::msg::VehicleState::SharedPtr m){c.w.speed=m->speed_mps;});
        auto es=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/ego/pose",rclcpp::QoS(1),[&](geometry_msgs::msg::PoseStamped::SharedPtr m) {
            const auto& p=m->pose.position;const auto& q=m->pose.orientation;
            c.w.x=p.x;c.w.y=p.y;c.w.z=p.z;c.w.yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));pose_time=Clock::now();
        });
        auto ts=node->create_subscription<ets2_msgs::msg::TrafficState>("/ets2/ground_truth/traffic",rclcpp::QoS(1),[&](ets2_msgs::msg::TrafficState::SharedPtr m) {
            c.w.objects.clear();
            const auto n=m->id.size();
            if(!m->available || m->x.size()!=n || m->y.size()!=n || m->yaw.size()!=n || m->speed_mps.size()!=n ||
               m->length_m.size()!=n || m->width_m.size()!=n) return;
            for(size_t i=0;i<n;++i)
                // AI trailers are entries of their own (core 0.65.0): one more box each. The new
                // arrays (accel, towed_by, model, kind) may be empty from an older relay.
                c.w.objects.push_back({m->id[i],m->x[i],m->y[i],m->yaw[i],m->speed_mps[i],m->length_m[i],m->width_m[i],
                                       i<m->z.size()?m->z[i]:NAN,i<m->height_m.size()?m->height_m[i]:NAN,i<m->towed_by.size()?m->towed_by[i]:0});
            traffic_time=Clock::now();
        });
        // A connected trailer (the relay sends its pose only then) puts the lane change gap's rear
        // 15 m behind the truck, as in drive_speed.
        auto trs=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/trailer/pose",rclcpp::QoS(1),
            [&](geometry_msgs::msg::PoseStamped::SharedPtr m) {
                const auto& q=m->pose.orientation; // drive_speed ignores an invalid one the same way
                if(m->header.frame_id=="world" && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)) trailer_time=Clock::now();
            });
        auto bs=node->create_subscription<std_msgs::msg::Float32>("/ets2/perception/blocked_m",rclcpp::QoS(1),[&](std_msgs::msg::Float32::SharedPtr m){c.w.blocked_m=m->data;blocked_time=Clock::now();});
        // The game's traffic lights near the truck (core 0.65.0): the latest message's entries, joined
        // to the lane's traffic_light events by key every tick. A message with misaligned arrays or
        // not available counts as one without entries.
        // Positions (x, y) only when the message's arrays carry them (the barriers' position match).
        std::vector<planning::SemaphoreEntry> semaphores;Clock::time_point semaphores_time{};bool semaphores_received=false;
        auto ss=node->create_subscription<ets2_msgs::msg::SemaphoreState>("/ets2/ground_truth/semaphores",rclcpp::QoS(1),[&](ets2_msgs::msg::SemaphoreState::SharedPtr m) {
            semaphores.clear();semaphores_time=Clock::now();semaphores_received=true;
            const auto n=m->prefab_uid.size();
            if(!m->available || m->number.size()!=n || m->kind.size()!=n || m->state.size()!=n || m->time_remaining_s.size()!=n || m->green_s.size()!=n ||
               m->amber_s.size()!=n || m->red_s.size()!=n || m->red_amber_s.size()!=n || m->cycle_s.size()!=n || m->offset_s.size()!=n) return;
            const bool placed=m->x.size()==n && m->y.size()==n;
            for(size_t i=0;i<n;++i)
                semaphores.push_back({m->prefab_uid[i],m->number[i],m->kind[i],m->state[i],m->time_remaining_s[i],m->green_s[i],m->amber_s[i],
                                      m->red_s[i],m->red_amber_s[i],m->cycle_s[i],m->offset_s[i],placed?m->x[i]:NAN,placed?m->y[i]:NAN});
        });
        auto status=node->create_publisher<ets2_msgs::msg::BehaviorStatus>("/ets2/planning/behavior",rclcpp::QoS(1));
        auto stop_point=node->create_publisher<ets2_msgs::msg::StopPoint>("/ets2/planning/stop",rclcpp::QoS(1));
        auto turn_signal=node->create_publisher<std_msgs::msg::Int8>("/ets2/planning/turn_signal",rclcpp::QoS(1));

        BT::BehaviorTreeFactory factory;
        planning::register_nodes(factory,c);
        auto tree=factory.createTreeFromFile(tree_file);
        std::vector<std::pair<const BT::TreeNode*,int>> nodes;
        flatten(tree.rootNode(),-1,nodes);
        TickRecorder recorder(tree.rootNode());
        ets2_msgs::msg::BehaviorStatus message;
        for(const auto& [n,parent]:nodes) {message.node_name.push_back(n->name());message.node_kind.push_back(n->registrationName());message.node_parent.push_back(parent);}
        for(const auto* name:planning::LaneChangeFsm::names) message.fsm_state.push_back(name);
        message.shadow=!command;
        std::cout<<(command?"Planner (commands the turn signal): ":"Planner (shadow): ")<<tree_file<<", "<<nodes.size()<<" nodes -> /ets2/planning/behavior"
                 <<"; stops -> /ets2/planning/stop: traffic lights "<<(c.signals?"on":"shown only")<<", barriers "<<(c.barriers?"on":"shown only")
                 <<", destination "<<(c.destination_stops?"on":"shown only")<<std::endl;

        auto next_lanes=Clock::now();std::string last_decision;
        auto timer=node->create_wall_timer(100ms,[&] {
            const auto now=Clock::now();
            auto& w=c.w;
            w.t=seconds(now);
            // drive_speed's state is current only while it publishes (an armed session).
            const bool live=assist && now-assist_time<=500ms;
            w.acc=live && assist->acc_active;w.lcc=live && assist->lcc_state!=0;
            w.set_speed=live?assist->set_speed_mps:0;w.grade=live && std::isfinite(assist->grade)?assist->grade:0;
            w.lead=live && assist->lead_valid;w.lead_gap=live?assist->lead_gap_m:0;w.lead_speed=live?assist->lead_speed_mps:0;w.lead_id=live?assist->lead_id:0;
            // A session that ends (no more AssistState) during a lane change interrupts it.
            w.change_interrupted=live?assist->lane_change_interrupted:w.change_active;
            w.change_request=live?assist->lane_change_request:0;w.change_active=live?assist->lane_change_active:0;
            w.signal_by=live?assist->turn_signal_by:(w.signal!=0?1:0);w.signal_cancelled=live && assist->turn_signal_cancelled;
            // drive_speed's gap numbers (lane_gap.hpp): its front bumper (0 in the standby's
            // AssistState: the old 6 m), 15 m behind with a trailer (pose within 200 ms), else 3 m.
            w.gap_front_m=live && assist->truck_front_m>0?assist->truck_front_m:6;w.gap_rear_m=now-trailer_time<=200ms?15:3;
            if(now-traffic_time>500ms) w.objects.clear();
            if(now-blocked_time>500ms) w.blocked_m=NAN;
            // The provider's lanes, once a second; the truck's place on the followed lane every tick.
            if(!path_file.empty() && now>=next_lanes) {
                next_lanes=now+1s;
                w.lane=read_lane(path_file);w.left=read_lane(side_file(path_file,"left"));w.right=read_lane(side_file(path_file,"right"));
                w.route.clear();w.lights.clear();w.left_lights.clear();w.right_lights.clear();
                w.barriers.clear();w.left_barriers.clear();w.right_barriers.clear();w.lane_end_reason.clear();
                try {
                    std::ifstream input(path_file);
                    const auto data=nlohmann::json::parse(input);
                    if(data.contains("end_reason") && data.at("end_reason").is_string()) w.lane_end_reason=data.at("end_reason").get<std::string>();
                    for(const auto& e:data.value("events",nlohmann::json::array())) {
                        if(e.value("type","")=="route_lane_mismatch")
                            w.route.push_back({e.value("s",0.0),e.value("lanes_ok",std::vector<int>{}),e.value("lane",0)});
                        else if(auto light=planning::traffic_light_event(e)) w.lights.push_back(std::move(*light));
                        else if(auto barrier=planning::barrier_event(e)) w.barriers.push_back(std::move(*barrier));
                    }
                } catch(const std::exception&) {}
                // The side lanes' traffic lights, for the stop point on those lanes (StopPoint's
                // other_path_id/other_s).
                for(const char* side:{"left","right"}) {
                    auto& lights=side[0]=='l'?w.left_lights:w.right_lights;
                    auto& barriers=side[0]=='l'?w.left_barriers:w.right_barriers;
                    if(!(side[0]=='l'?w.left:w.right)) continue;
                    try {
                        std::ifstream input(side_file(path_file,side));
                        const auto data=nlohmann::json::parse(input);
                        // Only a file of the path just loaded (the provider may have replaced it since).
                        if(data.value("path_id",0LL)!=(side[0]=='l'?w.left:w.right)->path_id) continue;
                        for(const auto& e:data.value("events",nlohmann::json::array())) {
                            if(auto light=planning::traffic_light_event(e)) lights.push_back(std::move(*light));
                            else if(auto barrier=planning::barrier_event(e)) barriers.push_back(std::move(*barrier));
                        }
                    } catch(const std::exception&) {}
                }
                // The GPS route's end (the provider's --game-route file next to the lane file,
                // <name>.route.json). A missing, unavailable or half-written file gives none.
                w.route_goal.reset();
                try {
                    std::ifstream input(side_file(path_file,"route"));
                    if(input) w.route_goal=planning::route_goal_from_json(nlohmann::json::parse(input));
                } catch(const std::exception&) {}
            }
            if(w.lane && now-pose_time<=500ms) w.path_s=w.lane->start_s+w.lane->project(w.x,w.y).s;
            w.semaphores_age_s=semaphores_received?std::chrono::duration<double>(now-semaphores_time).count():INFINITY;
            planning::join_semaphores(w.lights,semaphores);
            planning::join_barriers(w.barriers,semaphores,w.lane,c.barrier_settings.match_m);
            c.begin();recorder.seen.clear();
            tree.tickOnce();
            c.end();
            message.header.stamp=node->now();message.header.frame_id="";
            message.node_status.assign(nodes.size(),0);
            for(size_t i=0;i<nodes.size();++i) {
                const auto found=recorder.seen.find(nodes[i].first);
                const auto s=found!=recorder.seen.end()?found->second:nodes[i].first->status();
                message.node_status[i]=s==BT::NodeStatus::RUNNING?1:s==BT::NodeStatus::SUCCESS?2:s==BT::NodeStatus::FAILURE?3:0;
            }
            message.fsm_active=c.fsm.state();message.fsm_note=c.fsm.note();message.decision=c.decision;
            status->publish(message);
            if(command) {std_msgs::msg::Int8 wanted;wanted.data=int8_t(planning::turn_signal(c));turn_signal->publish(wanted);}
            auto stop=planning::stop_output(c);
            // All stop kinds off: for the first 3 s a cancel (s NaN), so that a stop a planner started
            // before with them on (the launcher restarts it on a switch change) does not stay in
            // force in drive_speed, which keeps a stop until a newer message cancels it.
            if(!stop && w.t<3) stop=planning::StopOutput{};
            if(stop) {
                ets2_msgs::msg::StopPoint point;
                point.header.stamp=message.header.stamp;point.header.frame_id="";
                point.path_id=stop->path_id;point.s=stop->s;point.reason=stop->reason;point.prefab_uid=stop->prefab_uid;point.number=stop->number;
                point.other_path_id=stop->other_path_id;point.other_s=stop->other_s;
                stop_point->publish(point);
            }
            if(c.decision!=last_decision) {std::cout<<"Decision: "<<c.decision<<std::endl;last_decision=c.decision;}
        });
        while(rclcpp::ok() && !stop.requested()) rclcpp::spin_some(node),std::this_thread::sleep_for(5ms);
    } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;result=1;}
    rclcpp::shutdown();
    return result;
}
