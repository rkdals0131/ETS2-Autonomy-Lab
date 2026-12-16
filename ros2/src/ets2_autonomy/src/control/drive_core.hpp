#pragma once
#include "control/activate_press.hpp"
#include "control/autopilot.hpp"
#include "control/defaults.hpp"
#include "control/drive_debug.hpp"
#include "control/hud_path.hpp"
#include "control/junction_turn.hpp"
#include "control/kinematic_axles.hpp"
#include "control/lane_change_request.hpp"
#include "control/lcc_mpc.hpp"
#include "control/lead_tracker.hpp"
#include "control/make_room.hpp"
#include "control/maneuver.hpp"
#include "control/planner_cap.hpp"
#include "control/policy_drive.hpp"
#include "control/speed_limit_preview.hpp"
#include "control/turn_signal.hpp"
#include "planning/zone_detour_runner.hpp"
#include <chrono>
#include <functional>
#include <memory>

namespace control {

// 파일, 메모리 지도, 기록 재생이 공급하는 도로 관측. 어느 차로를 쓸지는 DriveCore가 결정한다.
struct DriveMap {
    virtual ~DriveMap()=default;
    virtual std::unique_ptr<LanePath> load(int side)=0;
    virtual void extend(junction_turn::Turns&,LanePath&,int) {}
    virtual void limits(int,long long,std::vector<SpeedLimitEvent>& events,double& start) {events.clear();start=NAN;}
    virtual std::vector<junction_turn::Span> spans(int,long long) {return {};}
    virtual junction_turn::Scene scene() {return {};}
    std::unique_ptr<LanePath> read(int side) {
        try {return load(side);} catch(const std::exception&) {return {};}
    }
    std::pair<std::unique_ptr<LanePath>,int> find(double x,double y,double yaw,std::string& problem);
};

// 외부 궤적 추종을 비교할 때만 사용한다. 직접 제어에서는 이 입력을 읽지 않는다.
struct TrajectoryComparison {
    std::optional<int> lever;
    std::function<void(const LanePath&)> project;
    std::function<std::optional<LaneMerge::Reference>(double)> reference;
    std::function<bool(const LanePath&,double,double,int)> moved;
    std::function<void(LccMpc::Input&)> lateral;
    std::function<double(double)> accel;
};

struct DriveTiming {double lateral_ms=0,junction_ms=0,lcc_ms=0,acc_ms=0;};

struct DriveInput {
    using Clock=std::chrono::steady_clock;
    // now는 정책 stamp와 같은 단조 시계, t는 현재 제어 세션 시작부터의 초다.
    Clock::time_point now{};
    double t=0,dt=.02,signal_t=0;
    DrivingParameters settings;
    uint8_t axes=7;
    bool ground_truth=true,resident=true,pilot_mode=false,cruise_engage=false,brake_pulse=false;
    double set_speed=0;
    bool preview_on=true,cap_on=true,paths_on=false,conflicts_on=false,make_room_on=false;
    double preview_deceleration=LimitPreviewSettings{}.deceleration_mps2;
    std::string turn_predictor="velocity";
    const prediction::PlannedPaths* planned=nullptr;
    bool direct=false;
    mppi::Settings policy_settings;
    const mppi::State& policy;
    const std::vector<TrafficObject>& actors;
    DriveMap* map=nullptr;
    DriveTiming* timing=nullptr; // 실행 시간 계측 전용
    DriveInput(const mppi::State& state,const std::vector<TrafficObject>& traffic):policy(state),actors(traffic) {}

    double ego_x=0,ego_y=0,ego_z=0,ego_yaw=0,speed=0,acceleration=0,steering_applied=0;
    KinematicAxles axles{3.158,0};
    bool trailer=false,tag_down=false;
    double hitch=0,trailer_extension_m=0;
    double steering_manual=0,throttle_manual=0,brake_manual=0;
    std::optional<int> lever,wanted_signal,displayed_gear;
    std::optional<bool> parking_brake;
    std::optional<uint32_t> activate_requests;
    double speed_limit=NAN,air_pressure_psi=NAN;
    double engine_rpm=0,mass_prior_kg=0,throttle_applied=0,brake_applied=0;
    int gear=0,retarder_applied=-1;
    bool actuation_valid=false,gear_known=false;
    // 비동기 작업자의 소유권과 대기는 어댑터에 있다.
    bool zone_everywhere=false;
    double zone_t=0;
    std::function<planning::ZoneRunnerOutput(const RigModel&,const planning::ZoneRunnerInput&)> zone;
    // 명시적인 비교 실험 전용. 기본 주행에서는 모두 끈다.
    const TrajectoryComparison* comparison=nullptr;
    double virtual_lead_range_m=0;
};

struct DriveCommand {
    float steering=0,throttle=0,brake=0;
    int8_t retarder_step=0;
    bool engine_brake=false;
    uint32_t left_signal_presses=0,right_signal_presses=0,activate_presses=0;
    uint32_t gear_up_presses=0,gear_reverse_presses=0,engine_presses=0,parking_brake_presses=0;
};

struct DriveOutput {
    DriveCommand command;
    std::string release,detail,log;
    std::optional<bool> zone_ended;
    mppi::Why why=mppi::Why::Off;
    double age_s=INFINITY,request=NAN,direct_target=NAN;
    bool held=false;
    AccMpc::Output acc;
    LeadTracker::Lead lead;
    double lead_ahead=INFINITY,front_offset=0,grade=NAN;
    double speed_target=0,cruise_target=0,preview_cap=INFINITY;
    double steering_target=0,wheel_angle=0,wheel_rate=0;
    driving_style::Values style{};
    double style_lateral=0;
    autopilot::Target pilot{};
    Lcc lcc=Lcc::Off,previous_lcc=Lcc::Off;
    bool steering=false,lane_frame=false,creeping=false;
    LateralController::Output goal{};
    LaneMerge::Reference reference{0,0,0};
    hud::Points mpc_points;
    junction_turn::Frame junction;
    LaneChangeRequest::Events change;
    LaneChangeRequest::Ended change_ended;
    double change_length=0,change_offset=0;
    bool lane_found=false,takeover=false,comparison_refind=false,kept=false;
    int refound=0;
    bool dropped_far=false,resume=false,release_held=false;
    acc_leads::HoldRelease::Output hold_release;
    MakeRoomCall room_call=MakeRoomCall::None;
    double reverse_m=0;
    bool reversing=false,reverse_failed=false;
    std::optional<ManeuverState> reverse_end;
    drive_debug::Frame debug;
};

// 각 인스턴스가 한 차량의 모든 제어 상태를 소유한다. begin은 재무장 시에만 호출한다.
struct DriveEpoch;
class DriveCore {
public:
    DriveCore();
    ~DriveCore();
    void begin(double speed,double trailer_extension_m=0);
    DriveOutput tick(const DriveInput& frame);

    // 대기와 야드에서도 관측하는 상태는 재무장 때 보존한다.
    std::unique_ptr<LanePath> lane;
    int lane_side=0;
    std::string lane_problem;
    TurnSignalControl turn_signals;
    ActivatePresses activate_presses;
    StopPointState stop_points;
    PlannerCap planner_cap;
    junction_turn::Turns junction_turns;
    double travelled=0;
    // 제어기가 사용하는 현재 차로와 예고 정보를 HUD와 지도 어댑터에서도 참조한다.
    std::vector<SpeedLimitEvent> limits;
    double start_limit=NAN;
    std::vector<junction_turn::Span> spans;
    LaneChangeRequest lane_change;
    std::optional<LaneMerge> merge;
private:
    std::unique_ptr<DriveEpoch> epoch_;
};

} // namespace control
