#pragma once
#include "control/defaults.hpp"
#include "control/kinematic_axles.hpp"
#include "control/lcc_state.hpp"
#include "control/neural_drive.hpp"
#include "planning/behavior.hpp"
#include "planning/lane_files.hpp"
#include "planning/neural_scene.hpp"
#include <functional>
#include <memory>
#include <mutex>

namespace planning {

// 구동축 좌표의 차량 관측과 제어기가 마지막으로 발행한 피드백.
struct PlanningEgo {
    double x=0,y=0,z=0,yaw=0,speed=0,accel=0,yaw_rate=0;
    bool pose_fresh=true,armed=false,acc=false,driver_throttle=false;
    Lcc lcc=Lcc::Off;
    double grade=0,mass_kg=NAN,curve_lateral_mps2=NAN;
    double steering_applied=NAN,set_speed=0,speed_limit=NAN;
    int signal=0,signal_by=0;
    bool signal_cancelled=false;
    int change_requested=0,change_active=0,change_interrupted=0;
    uint64_t lead_id=0;
    double lead_gap=0,lead_speed=0;
    std::optional<KinematicAxles> axles;
    bool tag_down=false,trailer=false;
    double front_m=6,rear_m=0,trailer_extension_m=0;
    control::RigModel rig;   // the policy plans with the reference tractor of tag_down: steering crosses as the same curvature
    double hitch=0,second_hitch=NAN,hook_x=NAN,trailer_l2_m=7.851,trailer_length_m=13.6;
    control::TrailerLink lead,tail;
};

struct LocalLanes {
    std::shared_ptr<const LaneFiles> files;
    std::optional<LaneInUse> in_use;
    std::vector<scene::Lane> extra;
};

struct PlanningInput {
    double t=0;
    int64_t stamp_ns=0;
    PlanningEgo ego;
    std::optional<RouteGoal> nav_route;
    LocalLanes local_lanes;
    std::vector<TrafficObject> objects;
    std::vector<uint64_t> parked;
    std::vector<AiIntent> intents;
    bool intents_known=false;
    double traffic_age_s=0,blocked_m=NAN;
    std::vector<SemaphoreEntry> semaphores;
    double semaphores_age_s=0;
    bool semaphores_usable=true;
    const perception::LocalObstacleMap* near_map=nullptr;
    double near_age_s=INFINITY;
    scene::NearSettings near_settings;
    driving_style::Values style=driving_style::brisk;
    DrivingParameters speed_settings;
    bool pilot_rule=true;
    neural::Settings lever_settings{1.0};
    bool policy_drives=false,request_scene=false;
    // Where the executor holds the truck for crossing traffic, the provider's s on one of its paths.
    struct JunctionWait {long long path_id=0;double s=NAN;} junction_wait;
    scene::Settings scene_settings=scene::policy_settings();
    // 규칙 주행 학습 표본은 그래프 차로를 직접 관측한다.
    bool graph_samples=false;
};

struct PlanningOutput {
    int followed=0,tree_command=0;
    bool lanes_changed=false;
    LeverCommand lever;
    std::optional<int> policy_lever,newest_lever;
    std::string branch;
    const char* lever_held=nullptr;
    std::optional<StopOutput> stop;
    double speed_cap=INFINITY;
    nlohmann::json scene;
    std::string wait;
};

// 지도와 교통의 취득, 정책 프로세스와의 통신은 호출자가 맡는다.
// 트리의 노드가 context를 참조한다. 분기에서는 트리와 뮤텍스를 제외한 상태만 복사한다.
struct PlanningState {
    Context context;
protected:
    neural::LeverWatch lever_watch_;
    bool policy_requested_=false;
    double next_lanes_=0;
    std::pair<long long,int> read_for_{};
    std::shared_ptr<const LaneFiles> files_;
    int followed_=0;
    long long path_id_=-1;
    double path_s_=NAN;
    std::optional<LanePath> navigation_;
    scene::Past past_;
};

class PlannerCore : public PlanningState {
public:
    PlannerCore();
    // SIL에서 원본과 대상이 모두 실행을 멈춘 정책 요청 경계에서만 호출한다.
    void restore(const PlannerCore& src);
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    bool lanes_due(double t,const std::optional<LaneInUse>& in_use);
    void receive_policy(const nlohmann::json& answer);
    using BeforeTree=std::function<void(const PlanningOutput&)>;
    PlanningOutput tick(const PlanningInput& input,const BeforeTree& before_tree={});
    // 10 Hz 틱 사이에 추가 관측이 필요한 학습 표본용. 트리를 다시 실행하지 않는다.
    nlohmann::json make_scene(const PlanningInput& input,std::string& wait) const;
private:
    std::mutex lever_mutex_;
};

} // namespace planning
