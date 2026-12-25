#include "control/drive_core.hpp"
#include "control/curve_speed.hpp"
#include "control/lane_change_log.hpp"
#include "control/lane_source.hpp"
#include "control/lead_selection.hpp"
#include "control/road_grade.hpp"
#include "control/speed_pid.hpp"
#include "control/stale_hold.hpp"
#include "planning/junction_yield.hpp"
#include <sstream>

namespace control {
using namespace std::chrono_literals;
using Clock=DriveInput::Clock;

std::pair<std::unique_ptr<LanePath>,int> DriveMap::find(double x,double y,double yaw,std::string& problem) {
    std::pair<std::unique_ptr<LanePath>,int> best{nullptr,0};double best_d=0;
    problem.clear();
    for(const int side:{0,-1,1}) {
        std::unique_ptr<LanePath> fresh;
        try {fresh=load(side);if(!fresh) continue;}
        catch(const std::exception& e) {if(!side) problem=is_no_lane_error(e.what())?std::string(e.what()):std::string("lane file unusable: ")+e.what();continue;}
        const auto p=fresh->track(x,y,yaw);
        if(p.d<=fresh->width/2 && fresh->remaining()>50) {if(!best.first || p.d<best_d) {best_d=p.d;best={std::move(fresh),side};}}
        else if(!side) problem="lane file is "+std::to_string(p.d)+" m from the truck, "+std::to_string(fresh->remaining())+" m ahead";
    }
    if(best.first) problem.clear();
    return best;
}

// 세션을 해제하면 폐기하는 상태. 매 프레임 전달받는 관측과 시각만 사용한다.
struct DriveEpoch {
    SpeedPid speed_pid;
    VirtualEps eps;
    LeadTracker vehicle_tracker;
    AccMpc acc_mpc;
    LccMpc lcc_mpc;
    RoadGrade grade;
    acc_leads::LeadChoice lead_choice;
    cut_in::History traffic_history;
    acc_leads::HoldRelease hold_release;
    LeadTracker::Lead last_lead;
    StopPointBrake stop_brake;
    curve_lead::Gate curve_lead_gate;
    bool neural_curve_floor=false,neural_arrival_hold=false;
    neural::RequestJerk neural_jerk;
    double next_lane_read=.5,next_limit_read=0,next_junction_read=0;
    long long limit_events_path=-1,junction_events_path=-1;
    double limit_said_s=NAN,limit_said_mps=NAN,last_stop_s=NAN;
    std::string junction_cap_said="(none)";
    ObstacleThrottleRelease obstacle_release;
    CrawlSpeed turn_crawl;
    bool turn_crawling=false;
    LccState lcc_machine;
    bool was_on_lane=false,was_kept=false,keep_said=false;
    lane_change_log::Log change_log;
    double change_start_offset=0;
    TrajReference neural_ref;
    RigPath rig_path;
    double next_rig_path=0,rig_path_ms=NAN;
    std::optional<LaneMerge> rig_merge;long long rig_merge_path=0;   // the last merge, until the lane changes: the trailer follows it later
    bool neural_ref_last=false,neural_driving=false,lost_policy_road=false;
    long long neural_off_path=0;
    neural::DirectDrive direct;
    DriverSteering driver_stick;
    autopilot::StartSequence start_sequence;
    autopilot::Arrival arrival,park;
    autopilot::SteerWatch steer_watch;
    autopilot::Target pilot{};
    autopilot::ArrivalAt arrival_at;
    MakeRoom make_room;
    std::optional<Maneuver> room,zone_drive;
    bool toll_plaza=false;
    double zone_hold_s=NAN;
    uint32_t zone_up=0,zone_up_base=0,room_reverse=0,room_up=0,room_reverse_base=0,room_up_base=0;
    bool pilot_started=false,no_move_said=false;
    std::optional<Clock::time_point> lane_wait_since,no_move_since;
    std::string file_problem;
    std::array<long long,3> file_ids{};
    bool files_checked=false;
    neural::Why last_why=neural::Why::Off;
    bool said=false;
    bool changed(neural::Why why) {
        const bool result=!said || last_why!=why;
        last_why=why;said=true;return result;
    }
    bool update_lane(DriveCore& owner,const DriveInput& frame,DriveOutput& result,std::ostream& log,
                     const std::array<double,2>& rear,int signal,bool driver_steering);
    void plan_rig_path(DriveCore& owner,const DriveInput& frame,const LateralController::Output& goal,bool neural_ref_on,std::ostream& log);
    // 판단이 정한 선(차로 변경, 신경망의 선, 차로 중심)과, 조향이 따라가는 선(차체가 차로 안에 들도록 푼 경로).
    LaneMerge::Reference decided(const DriveCore& owner,double s,bool neural_ref_on) const;
    LaneMerge::Reference reference(const DriveCore& owner,double s,double window_m,bool neural_ref_on) const;
    void maneuvers(DriveCore& owner,const DriveInput& frame,DriveOutput& result,std::ostream& log,SteerCycle& steer_cycle,
                   const std::array<double,2>& rear,bool start_done,double stopping_mps2,double planner_hold_m);
    DriveOutput tick(DriveCore& owner,const DriveInput& frame);
};

DriveCore::DriveCore() {begin(0);}
// 분기할 때 재무장하지 않는다. MPC의 최적화 상태와 조향 연결 시점도 보존한다.
DriveCore::DriveCore(const DriveCore& src):
    lane(src.lane?std::make_unique<LanePath>(*src.lane):nullptr),lane_side(src.lane_side),lane_problem(src.lane_problem),
    turn_signals(src.turn_signals),activate_presses(src.activate_presses),stop_points(src.stop_points),
    planner_cap(src.planner_cap),junction_turns(src.junction_turns),travelled(src.travelled),
    limits(src.limits),start_limit(src.start_limit),spans(src.spans),lane_change(src.lane_change),merge(src.merge),
    epoch_(std::make_unique<DriveEpoch>(*src.epoch_)) {}
DriveCore::~DriveCore()=default;

void DriveCore::begin(double speed,double trailer_extension_m) {
    auto next=std::make_unique<DriveEpoch>();
    if(epoch_) next->acc_mpc.keep_learnt(epoch_->acc_mpc);
    epoch_=std::move(next);
    epoch_->speed_pid.previous_speed=speed;
    MakeRoomSettings room_settings;
    room_settings.rear_m=planning::body_rear_m(true)+trailer_extension_m;
    epoch_->make_room=MakeRoom(room_settings);
    merge.reset();lane_change={};
    limits.clear();spans.clear();start_limit=NAN;
}

DriveOutput DriveCore::tick(const DriveInput& frame) {return epoch_->tick(*this,frame);}
double DriveCore::path_offset(double s) const {return epoch_->reference(*this,s,1,epoch_->neural_ref_last).offset;}

LaneMerge::Reference DriveEpoch::decided(const DriveCore& owner,double s,bool neural_ref_on) const {
    if(neural_ref_on) if(const auto r=neural_ref.reference(s)) return *r;
    return owner.merge?owner.merge->at(s):LaneMerge::Reference{0,0,0};
}

LaneMerge::Reference DriveEpoch::reference(const DriveCore& owner,double s,double window_m,bool neural_ref_on) const {
    if(owner.lane) if(const auto r=rig_path.at(s,*owner.lane,window_m)) return {r->offset,r->heading,r->curvature};
    return decided(owner,s,neural_ref_on);
}

void DriveEpoch::plan_rig_path(DriveCore& owner,const DriveInput& frame,const LateralController::Output& goal,bool neural_ref_on,std::ostream& log) {
    const auto& lane=*owner.lane;
    auto& merge=owner.merge;
    const double window=frame.settings.curvature_window_m;
    if(frame.t<next_rig_path && rig_path.at(goal.s,lane,window)) return;
    next_rig_path=frame.t+.1;
    const auto& set=rig_path.settings();
    RigPath::Input in;
    in.lane=&lane;in.s=goal.s;in.offset=goal.offset;in.heading=goal.heading_error;in.speed=frame.speed;in.rig=frame.rig;
    in.curvature=frame.rig.curvature(frame.rig.front_per_unit*(std::isfinite(frame.steering_applied)?frame.steering_applied:0));
    in.trailer=frame.trailer;in.hitch=frame.hitch;in.following=frame.following_hitches;
    const double half=lane.width/2,rig_length=frame.trailer?frame.rig.trailer_rear_behind_base_m():0;
    in.wanted=[&](double s) {
        RigPath::Wanted w{{},set.pull_m,half,-half};
        const auto turn=owner.junction_turns.edges(lane,s);
        if(turn) w={{},set.pull_m,turn->left,turn->right,turn->tractor_left,turn->tractor_right,half,-half};
        const auto reach=[&](double offset) {
            w.left=std::max(w.left,offset+half);w.right=std::min(w.right,offset-half);
            w.tractor_left=std::max(w.tractor_left,offset+half);w.tractor_right=std::min(w.tractor_right,offset-half);
            w.lane_left=std::max(w.lane_left,offset+half);w.lane_right=std::min(w.lane_right,offset-half);
        };
        const auto line=[&](const LaneMerge::Reference& r) {w.line={r.offset,r.heading,r.curvature};w.pull_m=set.change_pull_m;};
        if(rig_merge) {
            if(!rig_merge->done(s)) line(rig_merge->at(std::max(s,rig_merge->s0)));
            // The trailer comes to s from where the merge was a rig's length before.
            reach(rig_merge->at(std::max(s-rig_length,rig_merge->s0)).offset);
        }
        if(neural_ref_on) if(const auto r=neural_ref.reference(s)) {
            line(*r);
            if(!turn) {reach(r->offset);reach(neural_ref.reference(s-rig_length)->offset);}
        }
        return w;
    };
    const auto begin=Clock::now();
    const bool solved=rig_path.update(in);
    rig_path_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    if(solved) return;
    log<<"Rig path: none from "<<goal.offset<<" m, "<<goal.heading_error<<" rad off path "<<lane.path_id<<'\n';
    if(!merge && !neural_ref_on && !rig_path.at(goal.s,lane,window)) merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.speed);
}

static int64_t stamp_ns(Clock::time_point now) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
}

bool DriveEpoch::update_lane(DriveCore& owner,const DriveInput& frame,DriveOutput& result,std::ostream& log,
                             const std::array<double,2>& rear,int signal,bool driver_steering) {
    auto& lane=owner.lane;
    auto& lane_side=owner.lane_side;
    auto& lane_problem=owner.lane_problem;
    auto& merge=owner.merge;
    auto& lane_change=owner.lane_change;
    auto& turn_signals=owner.turn_signals;
    const auto& wanted_signal=frame.wanted_signal;
    const auto& neural_state=frame.policy;
    const auto& axles=frame.axles;
    const auto* settings=&frame.settings;
    const bool lcc=frame.axes&1,resident=frame.resident;
    const auto lcc_state=lcc_machine.state;
    const auto find_lane=[&] {return frame.map->find(rear[0],rear[1],frame.ego_yaw,lane_problem);};
    // 지도 갱신 때 같은 물리 차로를 다른 파일에서 받더라도 진행 중인 병합은 이어간다.
    if(resident && lcc && frame.map && frame.t>=next_lane_read) {
        next_lane_read=frame.t+.25;
        bool moved=!lane;
        std::string problem;
        if(lane) try {frame.map->extend(*lane,lane_side);} catch(const std::exception& e) {moved=true;problem=e.what();}
        if(lane_side!=0 && problem.starts_with("Cannot open lane file ")) problem="side lane gone with the main reset";
        const bool keep_lane=lane && neural::keep_lane(*lane,moved,lane_side,driver_steering,neural_ref_last,
                                                     rear[0],rear[1]);
        if(moved && lane_side==0 && is_no_lane_error(problem)) {
            if(problem!=file_problem) log<<"Lane file: "<<problem<<"; dropping path "<<lane->path_id<<'\n';
            lane.reset();merge.reset();lane_problem=problem;files_checked=false;
        } else if((!lane || !(was_on_lane || was_kept)) && !keep_lane) {
            if(auto [fresh,side]=find_lane();fresh) {lane=std::move(fresh);lane_side=side;result.lane_found=true;}
            problem.clear();files_checked=false;
        } else if(moved) {
            const auto [x,y]=rear;
            auto over=take_over_lane(*frame.map,*lane,x,y);
            const auto& seen=over.seen;
            if(over.lane) {
                if(merge) merge->s0+=over.ds;
                log<<"Lane file: took path "<<over.lane->path_id<<" revision "<<over.lane->revision<<" from the "<<drive_debug::side_name(over.side)<<" file (path "
                         <<lane->path_id<<" revision "<<lane->revision<<": "<<problem<<")"<<'\n';
                lane=std::move(over.lane);lane_side=over.side;result.takeover=true;
                problem.clear();files_checked=false;
            } else {
                if(problem!=file_problem || !files_checked || seen[1]!=file_ids[1])
                    log<<"Lane file: "<<problem<<"; keeping path "<<lane->path_id<<" revision "<<lane->revision<<" ("<<std::lround(lane->remaining())
                             <<" m left"<<(lane->end_reason.empty()?"":", "+lane->end_reason)<<") until a file has the lane the truck is on (files: main path "
                             <<seen[1]<<", left "<<seen[0]<<", right "<<seen[2]<<")"<<'\n';
                file_ids=seen;files_checked=true;
            }
        } else files_checked=false;
        file_problem=problem;
    }

    if(const auto lever=frame.lever) turn_signals.observe(frame.signal_t,*lever,wanted_signal);
    std::unique_ptr<LanePath> target;LateralController::Output to{};LaneMerge planned{};LaneAlong planned_along=LaneAlong::Beside;bool planned_short=false;
    // 교차로용 방향지시등은 차로 변경 요청에서 제외한다.
    const int wanted_side=turn_signals.lane_change_signal(signal);
    // The main file stays on the lane the truck came from until the truck is well across. Back from a side
    // lane before that, the target is the main file's own lane.
    const bool returning=lane_side!=0 && wanted_side==-lane_side;
    const auto change=lane_change.update(wanted_side,frame.now,resident && lcc,
                                         lcc_state==Lcc::Active && lane && (lane_side==0 || returning) && (was_on_lane || returning),turn_signals.by==2,
        [&](int side) {
            target=frame.map?frame.map->read(returning?0:side):nullptr;
            const auto [x,y]=rear;
            if(!target) return LaneChangeRequest::Target{};
            to=LateralController::update(*target,x,y,frame.ego_yaw,frame.speed,axles.wheelbase(),lateral_settings(*settings));
            const bool requested=neural::lane_control(neural_state,neural::age(neural_state,stamp_ns(frame.now)),
                                                    frame.policy_settings,neural_driving,driver_steering) &&
                                 neural_state.answer->lever==side && wanted_signal==side;
            const bool entered=turn_signals.by==2 && requested &&
                entered_adjacent(*lane,*target,x,y,to.s,side);
            // 이미 진입한 경우 현재 진입각으로 두 번째 병합을 시작하지 않는다.
            const auto plan=plan_lane_change(*lane,*target,to.s,to.offset,entered?0.:to.heading_error,frame.speed,
                                             settings->lane_change_lateral_acceleration_mps2,settings->lane_change_min_s,side);
            planned=plan.merge;planned_along=plan.along;planned_short=plan.shortened;
            const double room_s=lane_room(*lane,*target,to.s,side,600)/std::max(1.0,frame.speed);
            using Policy=LaneChangeRequest::Policy;
            const auto policy=entered?Policy::Entered:requested?Policy::Approaching:Policy::None;
            return LaneChangeRequest::Target{true,to.offset,target->width,planned_along,room_s,to.heading_error,lane_change_max_heading,policy};
        },
        [&] {
            return lane_gap(frame.actors,*target,to.s,frame.axles.front_x+settings->front_overhang_m-axles.rear_x,(frame.trailer?lane_gap_rear_trailer_m+frame.trailer_extension_m:lane_gap_rear_cab_m),
                            std::max(0.0,frame.speed),frame.ego_z,grade.grade);
        });
    if(change.withdrawn) log<<"Lane change request withdrawn"<<(change.withdrawn_waiting.empty()?"":" (it waited: "+change.withdrawn_waiting+")")<<'\n';
    if(change.wait_changed) log<<"Lane change to the "<<(lane_change.request<0?"left":"right")<<" waits: "<<lane_change.waiting<<'\n';
    result.change=change;
    if(change.start) {
        result.change_length=planned.length;result.change_offset=to.offset;neural_off_path=0;
        merge=planned;change_start_offset=to.offset;
        lane=std::move(target);lane_side=returning?0:lane_change.changing;
        log<<"Lane change to the "<<(lane_change.changing<0?"left":"right")<<" over "<<merge->length<<" m"
                 <<(planned_along==LaneAlong::LeavesAfterMerge?" (into a lane that leaves this one after the change: the path stays on the lanes)":"")
                 <<(planned_short?" (shortened to stay on the lanes)":"")<<'\n';
    }

    // 직접 제어 중에는 운전자가 조향하거나 차로 끝을 지날 때에만 옆 차로를 다시 찾는다.
    const bool neural_ref_on=lane && neural_driving && !neural_state.invalid && neural_state.answer && neural_state.answer->path.size()>=2;
    if(neural_ref_on) {
        const auto [x,y]=rear;
        const auto p=lane->project(x,y,std::max(0.0,lane->progress-30),lane->progress+100);
        if(p.d>lane->width/2) {
            const double offset=lane->offset(x,y,p.s);
            const int left_to=offset>0?-1:1;
            const double front_m=frame.axles.front_x+settings->front_overhang_m-axles.rear_x;
            // Before 546c216 an off-lane truck searched again unless a
            // lane change was still approaching its target from the same side.
            const bool refind=frame.replay_pre_546c216 ?
                !(lane_change.changing && offset*change_start_offset>0 &&
                  std::abs(offset)<=std::abs(change_start_offset)+lane->width/2) :
                neural::refind(*lane,p.s,front_m,left_to,driver_steering,[&](double provider) {return lane->lane_s(provider);});
            std::pair<std::unique_ptr<LanePath>,int> found{nullptr,0};
            const auto& branch=neural_state.answer->branch;
            const bool lost=(branch=="v3-hybrid" || branch=="v3-raw") && !driver_steering &&
                neural::diverged(offset,frame.ego_yaw-lane->heading(p.s),lane->width,lane_change.changing!=0);
            if((refind || lost) && frame.map) found=find_lane();
            if(lost) {
                auto& fresh=found.first;
                if(!fresh || std::cos(frame.ego_yaw-fresh->heading(fresh->progress))<std::cos(along_lane_rad)) {
                    log<<"V3: lost path "<<lane->path_id<<" at offset "<<offset<<" m, no aligned replacement\n";
                    lost_policy_road=true;
                    lane_problem="no lane: diverged from policy road";
                    lane.reset();merge.reset();neural_ref.clear();neural_off_path=0;
                    return false;
                }
                merge.reset();
            }
            if(auto& [fresh,side]=found;fresh) {
                result.refound=left_to;
                log<<"Neural policy: the truck left path "<<lane->path_id<<" to the "<<(left_to<0?"left":"right")<<" ("<<offset<<" m): lane in use path "
                         <<fresh->path_id<<" from the "<<drive_debug::side_name(side)<<" file ("<<(driver_steering?"the driver steers":lost?"diverged from road":"the lane ends under the truck")<<")"<<'\n';
                lane=std::move(fresh);lane_side=side;result.lane_found=true;neural_off_path=0;
            } else if(neural_off_path!=lane->path_id) {
                neural_off_path=lane->path_id;result.kept=true;
                log<<"Neural policy: the truck left path "<<lane->path_id<<" to the "<<(left_to<0?"left":"right")<<" ("<<offset<<" m): keeping it as the lane in use"
                         <<(lane_change.changing?" (the lane change's target)":" (no lane change to that side under way)")<<'\n';
            }
        } else neural_off_path=0;
        neural_ref.project(*lane,neural_state.answer->path);
    } else {neural_ref.clear();neural_off_path=0;}
    return neural_ref_on;
}

void DriveEpoch::maneuvers(DriveCore& owner,const DriveInput& frame,DriveOutput& result,std::ostream& log,SteerCycle& steer_cycle,
                           const std::array<double,2>& rear,bool start_done,double stopping_mps2,double planner_hold_m) {
    auto& lane=owner.lane;
    const auto& stop_points=owner.stop_points;
    const auto& junction=result.junction;
    const auto* settings=&frame.settings;
    const auto& parking_brake=frame.parking_brake;
    auto& command=result.command;
    const double session_t=frame.t;
    const auto execute=[&](Maneuver& maneuver) {
        control::ManeuverInput m;
        m.t_s=session_t;m.x_m=frame.ego_x;m.y_m=frame.ego_y;m.yaw_rad=frame.ego_yaw;m.speed_mps=frame.speed;
        m.steer_applied=std::isfinite(frame.steering_applied)?frame.steering_applied:0;
        m.gear_known=frame.displayed_gear.has_value();m.gear_displayed=frame.displayed_gear.value_or(0);
        m.hitch_rad=frame.trailer?frame.hitch:NAN;m.parking_brake=parking_brake;m.engine_rpm=frame.engine_rpm;
        m.driver_stick=frame.steering_manual;m.driver_throttle=frame.throttle_manual;m.driver_brake=frame.brake_manual;
        auto mo=maneuver.update(m);
        if(settings->relative_steering) {
            if(!std::isfinite(frame.steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
            steer_cycle.want(SteerSource::Maneuver,mo.steer_unit,0);
        } else command.steering=float(std::clamp(mo.steer_unit,-1.0,1.0));
        command.throttle=float(std::clamp(mo.throttle,0.0,1.0));command.brake=float(std::clamp(mo.brake,0.0,1.0));
        command.retarder_step=0;command.engine_brake=false;
        return mo;
    };
    if(start_done && frame.make_room_on) {
        const bool trailer=frame.trailer;
        const double hitch=trailer?frame.hitch:NAN;
        const double v=frame.speed;
        make_room.record(frame.ego_x,frame.ego_y,frame.ego_yaw,hitch,v);
        // Not while the neural policy drives: the reverse is decided on the turn's plan, which the neural policy does not follow.
        if((!room || !room->controlling()) && !direct.now) {
            const auto d=make_room.decide(session_t,frame.ego_x,frame.ego_y,frame.ego_yaw,hitch,v,junction.plan,junction.inside,junction.deciding,junction.turn,frame.actors);
            result.room_call=d.call;result.reverse_m=d.step_m;
            if(!d.text.empty()) log<<"Make room: "<<d.text<<'\n';
            if(d.call==control::MakeRoomCall::Reverse) {
                control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
                room.emplace(frame.rig,ms);
                if(const auto problem=room->set(d.reverse);!problem.empty()) {
                    log<<"Make room: reverse refused: "<<problem<<'\n';make_room.finished(frame.ego_x,frame.ego_y);room.reset();result.reverse_failed=true;
                } else {room_reverse_base=room_reverse;room_up_base=room_up;}
            }
        }
        if(room && room->controlling()) {
            if(const auto who=make_room.behind_now(frame.ego_x,frame.ego_y,frame.actors)) room->cancel("vehicle "+std::to_string(who)+" behind");
            result.reversing=true;
            const auto mo=execute(*room);
            for(const auto& l:mo.log) log<<"Make room: "<<l<<'\n';
            room_reverse=room_reverse_base+mo.gear_reverse_presses;room_up=room_up_base+mo.gear_up_presses;
            if(lane) {const auto [rx,ry]=rear;lane->rewind(rx,ry,5);}
            if(control::maneuver_final(room->state())) {make_room.finished(frame.ego_x,frame.ego_y);result.reverse_end=room->state();}
        }
        command.gear_up_presses+=room_up;command.gear_reverse_presses=room_reverse;
    }
    zone_hold_s=NAN;
    if(frame.pilot_mode && start_done && frame.zone) {
        const bool trailer=frame.trailer;
        const double hitch=trailer?frame.hitch:NAN;
        const double v=frame.speed;
        const double applied=std::isfinite(frame.steering_applied)?frame.steering_applied:0;
        const bool holding=stop_points.active() && stop_points.stop().reason==::stop_reason::obstacle;
        const auto rig=frame.rig;
        planning::ZoneRunnerInput zi;
        zi.t_s=frame.zone_t;zi.enabled=lane!=nullptr;zi.zone=planning::low_speed_zone_from_stop(frame.zone_everywhere,holding);
        zi.x=frame.ego_x;zi.y=frame.ego_y;zi.yaw=frame.ego_yaw;zi.hitch=hitch;zi.front_rad=applied*rig.front_per_unit;zi.speed_mps=v;
        if(lane) {
            for(const auto& p:lane->points) if(p.s>=lane->progress-40 && p.s<=lane->progress+200) {
                if(zi.lane.empty()) zi.lane_s0=p.s;
                zi.lane.push_back({p.x,p.y});
            }
        }
        zi.decel_mps2=stopping_mps2;zi.margin_m=settings->stop_margin_m;
        zi.planner_hold_m=planner_hold_m;
        zi.actors=frame.actors;
        zi.driving=(zone_drive && zone_drive->controlling()) || (room && room->controlling());
        zi.barrier_stop=toll_plaza || (stop_points.active() && stop_points.stop().reason==::stop_reason::barrier);
        auto zo=frame.zone(rig,zi);
        for(const auto& l:zo.log) log<<l<<'\n';
        zone_hold_s=zo.hold_s;
        if(zo.drive && !zi.barrier_stop) {
            control::ManeuverSettings ms;ms.end_gear=1;ms.park_at_end=false;ms.park_at_stop=false;
            zone_drive.emplace(rig,ms);
            if(const auto problem=zone_drive->set(*zo.drive);!problem.empty()) {log<<"Zone detour: trajectory refused: "<<problem<<'\n';zone_drive.reset();}
            else zone_up_base=zone_up;
        }
        if(!zo.handover.empty() && !(zone_drive && zone_drive->controlling())) {
            for(const auto& line:park.update(session_t,true,parking_brake,"zone detour: "+zo.handover)) log<<line<<'\n';
            if(park.done()) {
                log<<"Autopilot: zone detour: "<<zo.handover<<"; stopped: control released, the driver takes over"<<'\n';
                result.release="autopilot_zone_detour";result.detail=zo.handover;return;
            }
        }
        if(zone_drive && zone_drive->controlling()) {
            if(const auto who=planning::vehicle_on_path(zone_drive->trajectory(),zone_drive->report().remaining_m>0?zone_drive->trajectory().points.back().s_m-zone_drive->report().remaining_m:0,25,frame.actors,1.0))
                zone_drive->cancel("vehicle "+std::to_string(who)+" on the detour");
            const auto mo=execute(*zone_drive);
            for(const auto& l:mo.log) log<<"Zone detour: "<<l<<'\n';
            zone_up=zone_up_base+mo.gear_up_presses;
            if(control::maneuver_final(zone_drive->state())) {
                log<<"Zone detour: "<<control::to_string(zone_drive->state())<<(zone_drive->reason().empty()?"":" ("+zone_drive->reason()+")")<<'\n';
                result.zone_ended=zone_drive->state()==control::ManeuverState::Done;
            }
        }
        command.gear_up_presses+=zone_up;
    }
}

DriveOutput DriveEpoch::tick(DriveCore& owner,const DriveInput& frame) {
    DriveOutput result;
    const auto cost_time=[&]{return frame.timing?Clock::now():Clock::time_point{};};
    const auto elapsed_ms=[](Clock::time_point since) {return std::chrono::duration<double,std::milli>(Clock::now()-since).count();};
    const auto lateral_start=cost_time();
    std::ostringstream log;
    auto& command=result.command;
    auto& dbg=result.debug;
    auto& lane=owner.lane;
    auto& lane_side=owner.lane_side;
    auto& lane_problem=owner.lane_problem;
    auto& lane_change=owner.lane_change;
    auto& merge=owner.merge;
    auto& turn_signals=owner.turn_signals;
    auto& activate_presses=owner.activate_presses;
    auto& junction_turns=owner.junction_turns;
    auto& limit_events=owner.limits;
    auto& junction_events=owner.spans;
    auto& stop_points=owner.stop_points;
    auto& planner_cap=owner.planner_cap;
    auto& travelled=owner.travelled;
    auto& mpc_points=result.mpc_points;
    const auto& neural_state=frame.policy;
    const auto& neural_settings=frame.policy_settings;
    const bool neural_drive=frame.direct;
    const auto* settings=&frame.settings;
    const auto now=frame.now;
    const auto now_ns=stamp_ns(now);
    const double session_t=frame.t,dt=frame.dt;
    const bool resident=frame.resident,pilot_mode=frame.pilot_mode,cruise_engage=frame.cruise_engage,ground_truth=frame.ground_truth;
    const bool acc=frame.axes&2,lcc=frame.axes&1;
    const bool mpc=settings->longitudinal=="mpc",lateral_mpc=settings->lateral=="mpc";
    const auto& axles=frame.axles;
    const double mass_prior_kg=frame.mass_prior_kg;
    const double set_speed=frame.set_speed;
    constexpr auto lane_end_id=lane_end_lead_id,stop_point_id=stop_point_lead_id;
    const Lcc& lcc_state=lcc_machine.state;
    auto ending=[&](std::string reason,std::string detail={}) {
        result.release=std::move(reason);result.detail=std::move(detail);
        result.log=log.str();return std::move(result);
    };
    const std::array<double,2> rear{frame.ego_x+axles.rear_x*std::cos(frame.ego_yaw),
                                    frame.ego_y+axles.rear_x*std::sin(frame.ego_yaw)};
    const auto read_limit_events=[&] {
        if(frame.map && (session_t>=next_limit_read || lane->path_id!=limit_events_path)) {
            next_limit_read=session_t+.25;limit_events_path=lane->path_id;
            frame.map->limits(lane_side,lane->path_id,limit_events,owner.start_limit);
        }
    };
    const double stopping_mps2=settings->stopping_deceleration_mps2*rig_brake_factor(mass_prior_kg);
    const auto style=driving_style::at_mass(style_values(*settings),driving_style::rig_mass_kg(mass_prior_kg,mpc?acc_mpc.output().mass_kg:NAN));
    const double style_lateral=driving_style::curve_lateral(style,frame.trailer);
    // The driver's steering overrides LCC (the loader passes it alone); LCC resumes 0.5 s
    // after the stick is let go and ACC keeps running. Steering for steering_takeover_s
    // ends both.
    if(driver_stick.update(frame.steering_manual,lcc,now,settings->steering_takeover_s)) {
        log<<"The driver steered for "<<settings->steering_takeover_s<<" s: ACC and LCC off"<<'\n';return ending("driver_steering");
    }
    const bool driver_steering=driver_stick.yields(lcc,now);
    if(!acc) speed_pid.integral=0;
    const int signal=frame.lever && std::abs(*frame.lever)==1?*frame.lever:0;
    const auto wanted_signal=frame.wanted_signal;
    const bool neural_ref_on=update_lane(owner,frame,result,log,rear,signal,driver_steering);
    if(lane) lost_policy_road=false;
    const auto ref_at=[&](double s) {return reference(owner,s,settings->curvature_window_m,neural_ref_on);};
    // ---- The frame's set speed (cruise speed, speed limit; the limits ahead below, with the
    // lane) and the GT's freshness.
    // The distance driven (the stop point's countdown in a gap); a long first frame counts 0.2 s.
    if(std::isfinite(frame.speed) && std::isfinite(dt)) travelled+=std::max(0.0,frame.speed)*std::clamp(dt,0.0,.2);
    if(ground_truth) grade.update(frame.ego_x,frame.ego_y,frame.ego_z);
    // The road's speed limit (SDK navigation; NaN: none applies or unknown).
    const double speed_limit=frame.speed_limit;
    // Autopilot: the set speed from the limit (the game's, else the lane file's at the reference point,
    // as of the last frame's progress) with the player's offset, at most the top speed (autopilot.hpp).
    if(pilot_mode) {
        double map_limit=NAN;
        if(lane) {read_limit_events();map_limit=map_limit_at(limit_events,owner.start_limit,lane->provider_s(lane->progress));}
        pilot=autopilot::target_speed(speed_limit,map_limit,{settings->speed_offset_percent,settings->speed_offset_kmh,settings->max_speed_kmh,settings->no_limit_speed_kmh});
    }
    auto speed_target=pilot_mode?pilot.mps:cruise_engage?set_speed:settings->target_speed_mps;
    // This frame's reasons (drive_debug.hpp): every cap as it is applied, the winner after the ACC.
    dbg.caps.set(drive_debug::Set,speed_target);
    // The road's speed limit with the tolerated excess caps the set speed; a lower limit is reached
    // on the ACC's set-speed ramp after the sign. Not in autopilot mode: its set speed is the limit's.
    if(!pilot_mode && std::isfinite(speed_limit)) {
        const double road=speed_limit*(1+settings->speed_limit_tolerance)-settings->speed_limit_margin_mps;
        dbg.caps.set(drive_debug::RoadLimit,road);
        speed_target=std::min(speed_target,road);
    }
    auto steering_target=settings->steering_target;double steering_rate=0;
    double remaining=0,lead_gap=std::numeric_limits<double>::infinity(),lead_ahead=lead_gap;
    std::optional<uint64_t> lead_id;double lead_speed=0;uint64_t lead_combination=0;
    curve_lead::Lead clead{};bool clead_active=false;
    // MPC lead: bumper-to-bumper gap; front_offset is the gap reference point to the front bumper.
    double front_offset=frame.axles.front_x+settings->front_overhang_m,cruise_target=speed_target;
    // ---- Lateral, LCC: the lane errors, LCC's state, the merge and the steering target
    // (with ACC: the curve speed and the lane end).
    // Lane errors (against the smoothed lane, at the rear point) and the LCC state. LCC
    // takes the lane once the truck is settled in it (lcc_state.hpp: 0.4 m inside the lane
    // edge counting the travel to turn back, 0.1 rad) and the driver has let go; it keeps
    // it while within half a lane width.
    // The axles come from the GT geometry; without GT (start mode without path_file) there
    // is no lane to use them on.
    // Junctions (junction_turn.hpp): the space a turn may use beside the lane (junction_paths), when to go into
    // it (turn_conflicts) and the speed cap through junctions (junction_speed_cap, applied with the curve speed
    // below). The lane file's junction events are read every 0.25 s, at once on a new path.
    const auto junction_start=cost_time();
    auto& junction=result.junction;
    const bool cap_on=frame.cap_on,paths_on=frame.paths_on,conflicts_on=frame.conflicts_on;
    toll_plaza=false;
    if(lane && (cap_on || paths_on || conflicts_on || neural_drive || frame.zone)) {
        if(frame.map && (session_t>=next_junction_read || lane->path_id!=junction_events_path)) {
            next_junction_read=session_t+.25;junction_events_path=lane->path_id;
            junction_events=frame.map->spans(lane_side,lane->path_id);
        }
        const double at=lane->provider_s(lane->progress);
        toll_plaza=junction_turn::in_toll_plaza(junction_events,at+front_offset,at);
    }
    if(lane && (cap_on || paths_on || conflicts_on)) {
        junction_turns.set_rig(frame.rig);
        junction_turn::Inputs in;
        in.t=frame.signal_t;in.front_m=frame.axles.front_x+settings->front_overhang_m-axles.rear_x;
        in.speed=frame.speed;in.deceleration=style.curve_deceleration_mps2;
        in.cap=cap_on;junction_turns.cap_settings(driving_style::junction_cap(style,junction_turns.settings().cap));in.paths=paths_on;
        in.actors=&frame.actors;in.ego_z=frame.ego_z;in.grade=grade.grade;in.stop_s=junction_stop_line(stop_points,last_stop_s);
        in.scene=[&] {return frame.map?frame.map->scene():junction_turn::Scene{};};
        // The neural policy steers along its own line.
        if(!neural_ref_on) in.path=[&](double s) {
            const auto offset=rig_path.offset_at(s,lane->path_id,lane->start_s);
            return offset?std::optional(*offset-decided(owner,s,false).offset):std::nullopt;
        };
        in.path_end_s=rig_path.end_s();
        // Turn conflicts: the truck's acceleration and hitch angle, its cap before the curve and
        // junction caps (set speed and road limit) for the decision's Go profile, and a planner stop the truck
        // keeps within 150 m (any reason but a yield or an obstacle: no creep past it). last_stop_s stays the planner's line.
        in.conflicts=conflicts_on;
        if(conflicts_on) {
            in.accel=frame.acceleration;
            in.trailer=frame.trailer;
            if(in.trailer) in.hitch=frame.hitch;
            in.set_speed=speed_target;
            in.predictor=frame.turn_predictor;in.planned=frame.planned;in.signals=frame.signals;
            in.must_stop=stop_points.active() && stop_points.stop().reason!=stop_reason::yield && std::isfinite(in.stop_s)
                         && in.stop_s-lane->provider_s(lane->progress)<150;
        }
        junction=junction_turns.update(*lane,junction_events,in);
        for(const auto& line:junction.log) log<<line<<'\n';
    }
    if(frame.timing) frame.timing->junction_ms+=elapsed_ms(junction_start);
    LateralController::Output goal{};LaneFit fit;
    if(lane) {
        const auto [rear_x,rear_y]=rear;
        goal=LateralController::update(*lane,rear_x,rear_y,frame.ego_yaw,frame.speed,axles.wheelbase(),lateral_settings(*settings));
        remaining=goal.remaining;
        // The neural policy handed back while LCC steered on its path: LCC merges onto the lane in use from where the truck is.
        if(neural::handback(neural_ref_last,neural_ref_on,lcc_state,merge,goal.s,goal.offset,goal.heading_error,frame.speed)) {
            log<<"Neural policy handed back: LCC merges onto path "<<lane->path_id<<" over "<<merge->length<<" m from "<<goal.offset<<" m"
                     <<(lane_change.changing?std::string(" (the lane change to the ")+(lane_change.changing<0?"left":"right")+" goes on)":std::string())<<'\n';
        }
        // On the lane (the merge's path during a merge or lane change, the neural policy's while it drives) and settled in it.
        fit=lane_fit(goal.offset,goal.heading_error,ref_at(goal.s).offset,lane->width,frame.speed);
    }
    neural_ref_last=neural_ref_on;
    // The autopilot drives: LCC keeps its lane while the truck still overlaps it and the lane goes on.
    const bool keep=pilot_mode && pilot_started && frame.speed>steer_watch.settings.standing_mps && (!lane || goal.remaining>0);
    const auto lcc_step=lcc_machine.update(lcc,bool(lane),resident,driver_steering,fit,result.lane_found,keep);
    const auto previous_lcc=lcc_step.previous;
    if(lcc_step.merge_reset) merge.reset();
    else if(lcc_step.merge_start) merge=LaneMerge::start(goal.s,goal.offset,goal.heading_error,frame.speed);
    if(merge && merge->done(goal.s)) merge.reset();
    const bool policy_settled=lane_change.changing && neural_ref_on && fit.settled &&
        neural::lane_control(neural_state,neural::age(neural_state,stamp_ns(frame.now)),frame.policy_settings,neural_driving,driver_steering);
    const auto change_ended=lane_change.finish(merge.has_value(),lcc_state==Lcc::Active,policy_settled);
    if(change_ended.side && !change_ended.interrupted) merge.reset();
    result.previous_lcc=previous_lcc;result.change_ended=change_ended;
    if(change_ended.side) log<<"Lane change to the "<<(change_ended.side<0?"left":"right")<<(change_ended.interrupted?" interrupted":" done")<<'\n';
    was_on_lane=lane && fit.on_lane;was_kept=lane && lcc_state==Lcc::Active;
    if(was_kept && !fit.on_lane && !keep_said) {
        keep_said=true;
        log<<"LCC: "<<goal.offset<<" m off the lane, heading error "<<goal.heading_error<<" rad: keeps steering on path "<<lane->path_id
                 <<" (the autopilot drives; it lets go beyond "<<lane->width/2+truck_half_width_m<<" m or "<<along_lane_rad<<" rad)"<<'\n';
    } else if(fit.on_lane) keep_said=false;
    if(lcc_state!=previous_lcc) {
        log<<"LCC: "<<(lcc_state==Lcc::Active?"steering":lcc_state==Lcc::Yield?"yields to the driver's steering":lcc_state==Lcc::Off?"off":"searching for a lane");
        if(lcc_state==Lcc::Search) {
            if(!lane) log<<" ("<<lane_problem<<")";
            else log<<" (offset "<<goal.offset<<" m, heading error "<<goal.heading_error<<" rad, lane width "<<lane->width<<" m)";
        }
        if(merge) log<<"; merging over "<<merge->length<<" m from "<<goal.offset<<" m";
        log<<'\n';
    } else if(result.lane_found && merge) log<<"LCC: new lane (path "<<lane->path_id<<"); merging over "<<merge->length<<" m from "<<goal.offset<<" m"<<'\n';
    // Start mode: a fixed lane that the truck left is not coming back.
    if(lcc_state==Lcc::Search && lane && !resident && !acc) throw std::runtime_error("LCC lane reference lost; releasing assistance");
    const bool steering=lcc_state==Lcc::Active,lane_frame=neural::lane_frame(bool(lane),fit,steering);
    if(!steering && !neural_driving) eps.reset();
    if(lane && merge) {rig_merge=merge;rig_merge_path=lane->path_id;}
    else if(!lane || lane->path_id!=rig_merge_path) rig_merge.reset();
    if(lane && steering && lateral_mpc) plan_rig_path(owner,frame,goal,neural_ref_on,log);
    else rig_path.reset();
    LaneMerge::Reference reference{0,0,0};
    double wheel_angle=0,wheel_rate=0;
    if(lane) {
        reference=ref_at(goal.s);
        if(lane_frame) front_offset-=axles.rear_x; // lane distances are from the rear point
        wheel_angle=goal.wheel_angle;wheel_rate=goal.wheel_rate;
        if(lateral_mpc) {
            LccMpc::Input in;
            in.enable=steering;in.speed_mps=frame.speed;
            in.lateral_error_m=goal.offset-reference.offset;in.heading_error_rad=goal.heading_error-reference.heading;
            for(int i=0;i<LccMpc::preview_points;++i) {
                const auto s=goal.s+i*LccMpc::preview_step_m;
                in.curvature_preview[i]=lane->curvature(s,settings->curvature_window_m)+ref_at(s).curvature;
            }
            in.wheel_angle_rad=settings->steering_angle_per_unit_rad*(std::isfinite(frame.steering_applied)?frame.steering_applied:0);
            in.wheelbase_m=axles.wheelbase();
            in.trailer_connected=frame.trailer;
            in.hitch_angle_rad=frame.hitch;
            const auto lcc_start=cost_time();
            const auto& out=lcc_mpc.update(in);
            if(frame.timing) frame.timing->lcc_ms+=elapsed_ms(lcc_start);
            // Status 4 (inputs out of range): the baseline steers this frame.
            if(in.enable && out.status!=LccMpc::BadInput) {wheel_angle=out.wheel_angle_rad;wheel_rate=out.wheel_rate_rad_s;}
            dbg.mpc_status=out.status;
            if(in.enable) dbg.steer=out.status!=LccMpc::BadInput?"mpc":"baseline";
            // Its plan in the world: sample i is i*dt ahead at the current speed, moved left
            // of the lane by the reference (the merge) plus the planned error.
            mpc_points.clear();
            if(in.enable && out.status==LccMpc::Mpc)
                for(int i=0;i<LccMpc::predicted_points;++i) {
                    const auto s=goal.s+std::max(0.0,frame.speed)*i*out.predicted_dt_s;
                    const auto c=lane->at(s);const auto h=lane->heading(s);
                    const auto r=ref_at(s).offset+out.predicted_offset_m[i];
                    mpc_points.push_back({c.x-std::sin(h)*r,c.y+std::cos(h)*r});
                }
        }
        dbg.baseline_wheel_rad=goal.wheel_angle;
        if(steering && dbg.steer.empty()) dbg.steer="baseline";
        if(steering) {
            steering_target=std::clamp(wheel_angle/settings->steering_angle_per_unit_rad,-1.0,1.0);
            steering_rate=wheel_rate/settings->steering_angle_per_unit_rad;
            if(acc) {
                const double a_lat=style_lateral;
                const double curve=curve_speed(*lane,goal.s,a_lat,style.curve_deceleration_mps2,700,5,10,settings->curve_early_s);
                dbg.caps.set(drive_debug::Curve,curve);
                speed_target=std::min(speed_target,curve);
                if(cap_on && std::isfinite(junction.cap)) {
                    dbg.caps.set(drive_debug::Junction,junction.cap);
                    dbg.junction_prefab=junction.cap_prefab;dbg.junction_radius_m=junction.cap_radius_m;dbg.junction_distance_m=junction.cap_distance_m;
                }
                if(cap_on && junction.cap<speed_target) {
                    if(junction.cap_prefab!=junction_cap_said) {
                        log<<"Junction speed cap: "<<std::lround(junction.cap*36)/10.0<<" km/h for junction "<<junction.cap_prefab<<" (R "
                                 <<std::lround(junction.cap_radius_m*10)/10.0<<" m, "<<(junction.cap_distance_m>0?std::to_string(std::lround(junction.cap_distance_m))+" m ahead":std::string("in it"))
                                 <<"), slowing from "<<std::lround(frame.speed*3.6)<<" km/h"<<'\n';
                        junction_cap_said=junction.cap_prefab;
                    }
                    speed_target=junction.cap;
                }
                cruise_target=speed_target;
                if(mpc) {
                    std::vector<curve_lead::Point> cpoints;
                    curve_lead::lane_points(*lane,goal.s,a_lat,cpoints);
                    if(cap_on && std::isfinite(junction.cap_span_mps) && std::isfinite(junction.cap_distance_m))
                        cpoints.push_back({junction.cap_distance_m,junction.cap_span_mps});
                    clead=curve_lead::choose(cpoints,style.curve_braking_mps2,settings->following_time_s,settings->curve_early_s);
                    clead_active=curve_lead_gate.update(clead,frame.speed);
                    if(clead_active) {dbg.curve_lead_gap=clead.gap;dbg.curve_lead_speed=clead.speed;}
                }
                const bool entry=lane_end_is_entry(lane->end_reason);
                if(mpc && frame.virtual_lead_range_m>0 && remaining>frame.virtual_lead_range_m) result.dropped_far=true;
                else if(mpc) {
                    const auto end=entry?stop_line_lead(remaining,front_offset,settings->stop_margin_m):lane_end_lead(remaining);
                    lead_gap=end.gap;lead_id=lane_end_id;lead_speed=0;lead_ahead=end.ahead;dbg.lane_end_gap=end.gap;
                } else {
                    const double end=entry?stop_line_speed(remaining,front_offset,settings->stop_margin_m,stopping_mps2)
                                          :std::sqrt(2*stopping_mps2*std::max(0.0,remaining-1));
                    dbg.caps.set(drive_debug::LaneEnd,end);
                    speed_target=std::min(speed_target,end);
                }
            }
        }
    }
    // The speed limits ahead on the lane in use (speed_limit_preview.hpp), with ACC and the truck
    // on the lane: a lower limit ahead lowers the set speed so that the front bumper is at it
    // 2 m before the sign, a passed one holds until the game's limit changes. It only lowers
    // the target: a higher limit ahead waits for the game's. The events are the lane file's
    // the lane came from (after a lane change the target lane's), only of the lane's path.
    if(frame.timing) frame.timing->lateral_ms+=elapsed_ms(lateral_start);
    double preview_cap=INFINITY;
    if(frame.preview_on && lane_frame && acc) {
        read_limit_events();
        LimitPreviewSettings preview_settings;
        preview_settings.deceleration_mps2=frame.preview_deceleration;
        preview_settings.tolerance=settings->speed_limit_tolerance;preview_settings.margin_mps=settings->speed_limit_margin_mps;
        // Autopilot: the limits ahead with its own rule, l (1 + p / 100) + k / 3.6 (speed_limit_preview.hpp).
        if(pilot_mode) {preview_settings.tolerance=settings->speed_offset_percent/100;preview_settings.margin_mps=-settings->speed_offset_kmh/3.6;}
        const double reference_s=lane->provider_s(lane->progress);
        const auto preview=limit_preview(limit_events,lane->provider_s(lane->progress+front_offset),reference_s,preview_settings);
        if(std::isfinite(preview.cap)) {
            dbg.caps.set(drive_debug::LimitPreview,preview.cap);
            dbg.preview_limit_mps=preview.limit_mps;dbg.preview_s=preview.s;dbg.preview_distance_m=preview.distance_m;dbg.preview_passed=preview.passed;
        }
        if(preview.cap<speed_target) {
            preview_cap=preview.cap;
            if(!preview.passed && (preview.s!=limit_said_s || preview.limit_mps!=limit_said_mps)) {
                log<<"Speed limit preview: limit "<<std::lround(preview.limit_mps*3.6)<<" in "<<std::lround(preview.distance_m)<<" m (s="<<preview.s
                         <<"), slowing from "<<std::lround(frame.speed*3.6)<<" km/h"<<'\n';
                limit_said_s=preview.s;limit_said_mps=preview.limit_mps;
            }
        }
        speed_target=std::min(speed_target,preview.cap);cruise_target=std::min(cruise_target,preview.cap);
    }
    // A waiting lane change of the assistance with little room left slows the truck to go behind
    // the vehicle in the way (lane_change_request.hpp gap_speed; its wait text says so).
    if(acc && lane_frame) {
        const double gap_cap=lane_change.gap_speed();
        if(std::isfinite(gap_cap)) {
            dbg.caps.set(drive_debug::LaneChangeGap,gap_cap);
            speed_target=std::min(speed_target,gap_cap);cruise_target=std::min(cruise_target,gap_cap);
        }
    }
    // Turn conflicts' cap (junction_turn.hpp): a junction turn's Slow, and its creep's speed (CrawlSpeed's
    // pedals drive the creep below).
    if(acc && lane_frame && std::isfinite(junction.conflict_cap)) {
        dbg.caps.set(drive_debug::Conflict,junction.conflict_cap);
        speed_target=std::min(speed_target,junction.conflict_cap);cruise_target=std::min(cruise_target,junction.conflict_cap);
    }
    // The planner's cap: the junction entry's Slow, approach cap or creep (junction_c9) and the low-speed
    // zone speed; a value older than 0.5 s is none, said once.
    const double planner_cap_now=planner_cap.update(std::chrono::duration<double>(now.time_since_epoch()).count());
    if(planner_cap.lapse) log<<"Planner speed cap: no value for "<<planner_cap.fresh_s<<" s, not applied"<<'\n';
    if(acc && lane_frame && std::isfinite(planner_cap_now)) {
        dbg.caps.set(drive_debug::Planner,planner_cap_now);
        speed_target=std::min(speed_target,planner_cap_now);cruise_target=std::min(cruise_target,planner_cap_now);
    }
    // The planner's stop point (stop_point.hpp) on the followed path while the truck is on the
    // lane: the MPC sees a stopped car placed so the front bumper stops stop_margin_m before
    // the line (the nearer of it and the lane end); the PID stops there on a speed ramp.
    // The entry for the followed path (the main one or a lane beside); none matching right
    // after a lane change: the last distance, counted down, for up to 3 s.
    // The reference point's provider arc length, as the stop's s.
    const double path_s=lane?lane->provider_s(lane->progress):NAN;
    auto stop_frame=stop_points.update(frame.signal_t,lane?std::optional<long long>(lane->path_id):std::nullopt,path_s,travelled);
    // The driver's throttle drops an obstacle stop's line at once (stop_point.hpp's ObstacleThrottleRelease).
    const bool obstacle_in_force=stop_points.active() && stop_points.stop().reason==stop_reason::obstacle;
    const auto obstacle_released=obstacle_release.update(obstacle_in_force,stop_points.stop().s,frame.throttle_manual);
    if(obstacle_released.began) log<<"Obstacle stop at s="<<obstacle_release.line()<<" released by the driver's throttle ("<<frame.throttle_manual<<")"<<'\n';
    if(obstacle_released.ended) log<<"Obstacle stop release ended: the planner's stop in force is "<<(obstacle_in_force?"a farther obstacle":"no obstacle stop")<<'\n';
    if(obstacle_released.drop) {stop_frame.s.reset();stop_frame.ahead.reset();stop_frame.held=stop_frame.held_notice=false;}
    if(stop_frame.stale_notice) log<<"No stop point message for over 1 s; holding the stop at s="<<stop_points.stop().s<<'\n';
    if(stop_frame.held_notice) log<<"Stop point not given for path "<<(lane?lane->path_id:0)<<"; keeping the line "<<*stop_frame.ahead<<" m ahead, counted down, for up to "<<stop_points.hold_s<<" s"<<'\n';
    // The line in the provider's arc length (a held distance counted down: from where the truck is).
    last_stop_s=!lane?NAN:stop_frame.ahead?path_s+*stop_frame.ahead:stop_frame.s?*stop_frame.s:NAN;
    double line_ahead_m=NAN;  // the planner's stop line from the reference point on the lane, NaN none placed
    // Turn conflicts: a junction turn's wait line (Wait, Blocked) nearer than the planner's line is the
    // line given instead, the same way (the planner's stays last_stop_s). A creep's end
    // is not given: CrawlSpeed stops there.
    const bool planner_line=lane_frame && acc && (stop_frame.ahead || stop_frame.s);
    const bool turn_wait=lane_frame && acc && std::isfinite(junction.wait_line_s) && !junction.creep && (!planner_line || junction.wait_line_s<last_stop_s);
    if(planner_line || turn_wait) {
        if(planner_line) {line_ahead_m=lane->lane_s(last_stop_s)-lane->progress;dbg.stop_line_m=line_ahead_m;}
        const double line_ahead=turn_wait?lane->lane_s(junction.wait_line_s)-lane->progress:line_ahead_m;
        if(turn_wait) {dbg.turn_wait=true;dbg.turn_line_m=line_ahead;}
        if(mpc) {
            const auto line=stop_line_lead(line_ahead,front_offset,settings->stop_margin_m);
            dbg.stop_line_gap=line.gap;
            if(frame.virtual_lead_range_m>0 && line_ahead>frame.virtual_lead_range_m) result.dropped_far=true;
            else if(line.gap<lead_gap) {lead_gap=line.gap;lead_id=stop_point_id;lead_speed=0;lead_ahead=line.ahead;}
        } else {
            const double line=stop_line_speed(line_ahead,front_offset,settings->stop_margin_m,stopping_mps2);
            dbg.caps.set(drive_debug::StopLine,line);
            speed_target=std::min(speed_target,line);
        }
    }
    const bool zone_holding=lane_frame && acc && std::isfinite(zone_hold_s);
    bool zone_override=false;
    if(zone_holding) {
        const double hold_remaining=std::max(0.,zone_hold_s-lane->progress);
        const double line_ahead=hold_remaining+front_offset+settings->stop_margin_m;
        if(mpc) {
            const auto line=stop_line_lead(line_ahead,front_offset,settings->stop_margin_m);
            dbg.zone_hold_m=hold_remaining;
            if(line.gap<lead_gap) {
                dbg.previous_stop_gap=dbg.stop_line_gap;dbg.stop_line_gap=line.gap;zone_override=true;dbg.zone_override=true;
                lead_gap=line.gap;lead_id=stop_point_id;lead_speed=0;lead_ahead=line.ahead;
            }
        } else speed_target=std::min(speed_target,stop_line_speed(line_ahead,front_offset,settings->stop_margin_m,settings->stopping_deceleration_mps2));
    }
    if(stop_points.active()) {
        const auto& point=stop_points.stop();
        dbg.stop=true;dbg.stop_reason=point.reason;dbg.stop_prefab=point.prefab_uid;dbg.stop_number=point.number;dbg.stop_path_id=point.path_id;
        dbg.stop_s=stop_frame.s?*stop_frame.s:point.s;dbg.stop_on_path=stop_frame.s.has_value();dbg.stop_held=stop_frame.held;
        if(stop_frame.ahead) dbg.stop_ahead_m=*stop_frame.ahead;
    }
    // ---- Autopilot: the start (autopilot.hpp's StartSequence: LCC steering, engine, parking brake, drive,
    // while the brake is held and the ACC is off), then the ACC's start once LCC steers (at most 10 s
    // after the sequence), given as the driver's resume (acc_leads.hpp's HoldRelease::start); after it,
    // nobody steering (SteerWatch: no throttle, then the brake to a stop and the parking brake).
    const auto parking_brake=frame.parking_brake;
    bool start_done=true;std::string pilot_wait;
    autopilot::SteerWatch::Output steer_out;
    const auto pilot_gear=autopilot::gear_direction(frame.gear_known || frame.displayed_gear.has_value(),frame.gear,frame.displayed_gear.value_or(0));
    if(pilot_mode) {
        // Why LCC does not steer (the log, the start's failure, the session's end).
        std::string no_lane;
        if(!lcc) no_lane="LCC off";
        else if(lcc_state!=Lcc::Active) {
            if(!lane) no_lane=lane_problem.empty()?std::string("no lane"):lane_problem;
            else if(driver_steering) no_lane="the driver steers";
            else {
                char text[240];
                if(lcc_machine.lost && keep)
                    std::snprintf(text,sizeof text,"offset %.2f m, heading error %.3f rad from the lane; LCC takes it within %.2f m of its centre and %.2f rad when the merge from there stays in the lane",
                                  goal.offset,goal.heading_error,lane->width/2,along_lane_rad);
                else std::snprintf(text,sizeof text,"offset %.2f m, heading error %.3f rad from the lane; LCC takes it within %.2f m of its centre and 0.1 rad",
                                   goal.offset,goal.heading_error,lane->width/2-.4);
                no_lane=text;
            }
        }
        autopilot::StartInputs si;
        si.t=session_t;si.speed=frame.speed;si.engine_rpm=frame.engine_rpm;si.parking_brake=parking_brake;
        si.gear=pilot_gear;si.lane=lcc && lcc_state==Lcc::Active;si.no_lane=no_lane;
        // Already at the destination: its stop line within 3 m of where the front bumper stops for it.
        si.at_destination=stop_points.active() && stop_points.stop().reason==stop_reason::destination && std::isfinite(line_ahead_m)
            && line_ahead_m-front_offset-settings->stop_margin_m<=3 && std::abs(frame.speed)<.5;
        for(const auto& line:start_sequence.update(si)) log<<line<<'\n';
        if(start_sequence.done() && !pilot_started) {
            if(!start_sequence.standing()) pilot_started=true;   // driving already: the ACC goes on as in cruise mode
            else if(lcc && lcc_state==Lcc::Active) {
                pilot_started=true;hold_release.start();
                log<<"Autopilot: starting at "<<std::lround(pilot.mps*3.6)<<" km/h (limit "
                         <<(std::isfinite(pilot.limit_mps)?std::to_string(std::lround(pilot.limit_mps*3.6))+" km/h from the "+pilot.source:std::string("unknown"))<<")"<<'\n';
            } else {
                pilot_wait="lane";
                if(!lane_wait_since) {
                    lane_wait_since=now;
                    log<<"Autopilot: waiting for LCC to take the lane ("<<no_lane<<")"<<'\n';
                }
                if(now-*lane_wait_since>10s)
                    for(const auto& line:start_sequence.abort(si,"no lane to steer on within 10 s: "+no_lane))
                        log<<line<<'\n';
            }
        }
        if(start_sequence.failed()) return ending("autopilot_start_failed",start_sequence.failure());
        // Standing, the ACC is off (the brake held) until LCC steers, so nothing (the driver's accelerator,
        // a stop cancelled, a lead pulling away) launches the truck before (the header's rule).
        start_done=start_sequence.done() && pilot_started;
        if(pilot_started && hold_release.start_pending()) pilot_wait="acc_hold";
        // Nobody steering while driving: LCC steers, yields to the driver's stick, the driver steers off the lane,
        // or the neural policy steered the last frame.
        if(pilot_started) {
            std::vector<std::string> lines;
            const bool steered=lcc && (lcc_state==Lcc::Active || lcc_state==Lcc::Yield || driver_steering || neural_driving);
            steer_out=steer_watch.update(session_t,steered,frame.speed,no_lane,lines);
            for(const auto& line:lines) log<<line<<'\n';
            if(steer_out.resumed) hold_release.start();
        }
    }
    // The ACC drives (its pedals and its step's enable) once the autopilot's start is done, and not while
    // nobody steers for over a second.
    const bool acc_run=acc && start_done && !steer_out.acc_off;
    // ---- Longitudinal: the lead, the lane end, then the command (steering, pedals, the
    // cruise button's brake pulse, the turn signal presses).
    // A stopped lead goes to the MPC only within the range its mode logic acts on (acc_leads.hpp,
    // Its follow range, plus 30 m while following or stopping; while launching out of HOLD
    // below 1 m/s the 8 m creep limit): the virtual cars (the nearer of the lane end and the stop
    // line) here, a stopped vehicle below.
    const uint8_t acc_mode_last=acc_mpc.output().mode;
    if(mpc) {
        const double range=acc_leads::stopped_lead_range(frame.speed,acc_mode_last,settings->following_time_s);
        dbg.stopped_lead_range_m=range;
        dbg.lane_end_withheld=std::isfinite(dbg.lane_end_gap) && dbg.lane_end_gap>range;
        dbg.stop_line_withheld=std::isfinite(dbg.stop_line_gap) && dbg.stop_line_gap>range;
        if(lead_id && !acc_leads::lead_given(lead_gap,0,frame.speed,acc_mode_last,settings->following_time_s)) {
            lead_id.reset();lead_gap=lead_ahead=std::numeric_limits<double>::infinity();
        }
    }
    // The lead from the traffic (lead_selection.hpp): along the lane when on it, else along
    // the heading; the PID's target lowered per vehicle ahead.
    LeadTracker::Lead vehicle;
    if(!ground_truth || !acc) vehicle_tracker.reset();
    else {
        const LeadFollowing follow{mpc,front_offset,frame.speed,frame.axles.front_x,settings->standstill_gap_m,settings->following_time_s,settings->following_gain};
        // From an infinite target, then the lower of it and the target so far (the same as from the
        // target so far): the PID's lead cap on its own for the record. The nearest vehicle alone;
        // the virtual car is weighed against it below.
        traffic_history.update(frame.t,frame.actors);
        // 차로 안에서 비켜 도는 거리는 앞차를 고르는 폭을 옮기지 않는다.
        const double swing=lane?ref_at(goal.s).offset-decided(owner,goal.s,neural_ref_on).offset:0;
        auto found=select_lead(frame.actors,{lane.get(),lane_frame,goal.offset-swing,frame.ego_x,frame.ego_y,frame.ego_yaw,frame.ego_z,grade.grade,merge.has_value(),&traffic_history,frame.t},follow,
                               {std::numeric_limits<double>::infinity(),std::nullopt,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity(),0});
        if(!mpc && std::isfinite(found.speed_target)) dbg.caps.set(drive_debug::Lead,found.speed_target);
        speed_target=std::min(speed_target,found.speed_target);
        dbg.vehicle_id=found.vehicle_id;dbg.vehicle_gap=found.vehicle_gap;dbg.vehicle_speed=found.vehicle_speed;
        const bool followed=found.id && last_lead.valid && last_lead.id==*found.id;
        // The nearest vehicle's acceleration also while a stop line is the lead: one braking to a stop counts where it stops.
        vehicle=vehicle_tracker.update(found.id,found.gap,found.speed,session_t,{},found.combination);
        if(mpc && found.id && !acc_leads::lead_given(found.gap,found.speed,frame.speed,acc_mode_last,settings->following_time_s,followed)) {
            dbg.vehicle_withheld=true;found.id.reset();found.gap=found.ahead=std::numeric_limits<double>::infinity();found.combination=0;
        }
        // The vehicle or the virtual car, whichever asks for the lower speed on the MPC's own
        // approach profile (a moving vehicle can hide a stop line it drives past); the PID has
        // no virtual car.
        if(mpc && lead_choice.update(found.id?found.gap:std::numeric_limits<double>::infinity(),found.speed,vehicle.accel_mps2,
                                     lead_id?lead_gap:std::numeric_limits<double>::infinity(),settings->following_time_s)) lead_combination=0;
        else {lead_id=found.id;lead_gap=found.gap;lead_ahead=found.ahead;lead_speed=found.speed;lead_combination=found.combination;}
        if(mpc && clead_active) {
            const double cur_accel=(lead_id && found.id && *lead_id==*found.id)?vehicle.accel_mps2:0.0;
            if(!lead_id || clead.aim<acc_leads::profile_speed(lead_gap,lead_speed,cur_accel,settings->following_time_s)) {
                lead_id=curve_lead_id;lead_gap=clead.gap;lead_speed=clead.speed;lead_ahead=clead.distance;lead_combination=0;
            }
        }
    }
    if(!steering || !acc_run) curve_lead_gate.on=false;
    if(lane) {
        const bool lane_end_hold=mpc && acc && lead_id==lane_end_id && acc_mpc.output().mode==AccMpc::Hold;
        // Autopilot: standing at the lane's end is the arrival below (the parking brake first; the route's
        // end is the destination). The lane's end reached: the reference point at it, or at an entry
        // where the truck stops for it (the front bumper stop_margin_m short).
        const bool pilot_arrival=pilot_mode && lane_end_hold;
        const double end_short=lane_end_is_entry(lane->end_reason)?front_offset+settings->stop_margin_m:0;
        if(steering && !pilot_arrival && (lane_end_hold || (remaining-end_short<=1 && (!acc || (!mpc && std::abs(frame.speed)<0.1))))) {log<<"Lane reference ended; releasing control"<<'\n';return ending("lane_end",lane_end_hold?"stopped at the lane end":"lane end");}
    }
    LeadTracker::Lead lead;
    if(lead_id && std::isfinite(lead_gap) && std::isfinite(lead_speed))
        lead={true,*lead_id,lead_combination,lead_gap,lead_speed,vehicle.valid && vehicle.id==*lead_id?vehicle.accel_mps2:0};
    last_lead=lead;
    const bool at_destination_stop=!zone_override && lead_id==stop_point_id && !turn_wait && stop_points.active() && stop_points.stop().reason==stop_reason::destination;
    const bool at_lane_end=lead_id==lane_end_id && lane;
    // The neural policy (control/neural_drive.hpp): its controls in place of LCC's steering and the ACC's request, or why not.
    const auto& neural_now=direct.now;
    if(!neural_drive) {direct.now.reset();direct.why=neural::Why::Off;}
    else {
        neural::Frame f;
        // LCC search alone is normal, including the policy's all-zero stop.
        // Settle on the provider's path before the lanes fan out. The
        // obstacle/zone detour guard remains limited to the plaza itself.
        f.toll_plaza=toll_plaza || (lane && !lane_change.changing &&
            lane->approaching_booth(lane->provider_s(lane->progress)+front_offset));
        f.no_lane=lost_policy_road;
        f.drive=true;f.make_room=room && room->controlling();
        f.zone_detour=zone_drive && zone_drive->controlling();
        f.acc_run=acc_run;f.acc_mpc=mpc;f.acc_emergency=mpc && acc_mpc.output().mode==AccMpc::Emergency;
        f.lcc=lcc;f.driver_steering=driver_steering;f.relative_steering=settings->relative_steering;f.steering_feedback=std::isfinite(frame.steering_applied);
        const auto why=direct.select(f,neural_state,now_ns,neural_settings,zone_holding);
        const std::string branch=f.answer?neural_state.answer->branch:std::string();
        if(changed(why)) {
            if(neural_now) log<<"Neural policy drives: branch "<<branch<<", answer "<<std::lround(f.answer_age_s*1000)<<" ms old"<<'\n';
            else {
                log<<"Neural policy does not drive: "<<neural::why_name(why);
                if(why==neural::Why::Stale) log<<" (answer "<<std::lround(f.answer_age_s*1000)<<" ms old, at most "<<std::lround(neural_settings.max_age_s*1000)<<")";
                else if(why==neural::Why::ChildExit && !neural_state.child_error.empty()) log<<" ("<<neural_state.child_error<<")";
                else if(why==neural::Why::Invalid) log<<" ("<<neural_state.invalid_why<<")";
                log<<"; the ACC and LCC drive"<<'\n';
            }
        }
        dbg.neural={{"why",neural::why_name(why)},{"age_s",f.answer?nlohmann::json(std::round(f.answer_age_s*1000)/1000):nlohmann::json()},{"branch",branch}};
        if(neural_now) {
            dbg.neural["steer"]=direct_steer(*neural_now);dbg.neural["accel"]=direct_accel(*neural_now,direct_brake_max_mps2,style.accel_mps2);
            dbg.neural["solve_ms"]=std::isfinite(neural_state.answer->solve_ms)?nlohmann::json(neural_state.answer->solve_ms):nlohmann::json();
        }
    }
    neural_driving=neural_now.has_value();
    // The message's float32 inputs and int8 retarder step take values already clamped to
    // their range (steering [-1, 1], pedals [0, 1], step 0..5: virtual_eps, speed_pid, acc_mpc).
    // The relative steering's commands (LCC, the neural policy, a maneuver below) step VirtualEps once, after the maneuvers.
    SteerCycle steer_cycle;
    command.steering=steering?float(steering_target):0.f;
    if(steering && settings->relative_steering) {
        if(!std::isfinite(frame.steering_applied)) throw std::runtime_error("Applied steering feedback is unavailable");
        steer_cycle.want(SteerSource::Lcc,steering_target,steering_rate);
    } else if(!steering && steer_out.hold_wheel && lcc && !driver_steering)
        command.steering=float(wheel_hold_input(settings->relative_steering,frame.steering_applied,frame.speed));
    // On a lane LCC steers along the policy's line; off one the policy's own steering is all there is.
    if(steering && neural_ref_on) direct.release();
    else if(const auto held=direct.steer(steer_cycle,neural_state,frame.speed,frame.steering_applied,style.accel_mps2))
        dbg.neural["held"]=*held;
    // The PID (speed_pid.hpp); the MPC below replaces its pedals.
    const auto effort=speed_pid.update(speed_target,frame.speed,dt,
        {settings->throttle_gain,settings->brake_gain,settings->speed_integral_gain,settings->speed_derivative_gain});
    command.throttle=acc_run?float(std::max(0.0,effort)):0.f;command.brake=acc_run?float(std::max(0.0,-effort)):0.f;
    if(mpc) {
        AccMpc::Input in;
        in.enable=acc_run;in.set_speed_mps=cruise_target;in.time_gap_s=settings->following_time_s;
        in.ego_speed_mps=frame.speed;in.ego_accel_mps2=frame.acceleration;
        in.lead_valid=lead.valid;in.lead_gap_m=lead.gap_m;in.lead_speed_mps=lead.speed_mps;in.lead_accel_mps2=lead.accel_mps2;
        // Resume from HOLD: the driver taps the accelerator.
        // Or a stop point that held the truck was cancelled (stop_point.hpp: the ACC leaves
        // HOLD by itself only for a real lead pulling away within 3 s), or what the truck stopped
        // for has gone (acc_leads.hpp's HoldRelease: a stop moved farther, a vehicle that
        // left or drives off after the 3 s), unless a stop point is in force that is not placed on
        // the lane (off it, no entry for the followed path).
        const bool stop_unplaced=stop_points.active() && !obstacle_released.drop && !(lane_frame && (stop_frame.ahead || stop_frame.s));
        const auto release=hold_release.update({session_t,acc_mode_last,lead.valid,
                                                lead.valid?lead.gap_m:std::numeric_limits<double>::infinity(),lead.speed_mps,stop_unplaced});
        result.hold_release=release;result.release_held=hold_release.held();
        if(release.released) {
            log<<"ACC resume: "<<release.why<<" (stopped "<<std::lround(release.gap_stop*10)/10.0<<" m behind it)"<<'\n';
            dbg.resume=release.why;
        }
        in.resume=!zone_holding && ((std::isfinite(frame.throttle_manual) && frame.throttle_manual>.2) || stop_frame.resume || release.resume);
        in.accel_max_mps2=style.accel_mps2;
        // Falling back to a gap has to end before the lane beside does: the comfortable braking of a curve.
        in.set_speed_brakes=lane_change.making_gap;
        in.set_speed_down_mps2=in.set_speed_brakes?std::max(style.set_speed_down_mps2,style.curve_braking_mps2):style.set_speed_down_mps2;
        if(neural_now) {
            // 유효한 신호 정지선으로 HOLD 중이면 정책의 양의 요청만으로 출발하지 않는다.
            // 신호 해제나 운전자 입력으로 들어온 재출발 요청은 보존한다.
            const bool signal_hold=acc_mode_last==AccMpc::Hold && !in.resume && !zone_override && !turn_wait &&
                lead_id==stop_point_id && stop_points.active() && stop_points.stop().reason==stop_reason::traffic_light;
            const bool waiting_for_turn=turn_wait && !zone_override && lead_id==stop_point_id;
            const auto adjusted=neural::request(in,*neural_now,acc_mode_last,dbg.vehicle_id?dbg.vehicle_gap:INFINITY,dbg.vehicle_speed,
                pilot_mode && acc_run && (at_destination_stop || at_lane_end),clead_active?&clead:nullptr,
                settings->curve_early_s,AccMpc::comfort_decel_mps2*rig_brake_factor(mass_prior_kg),
                waiting_for_turn?settings->stop_margin_m:NAN);
            if(signal_hold) {
                in.resume=false;
                in.accel_request_mps2=std::min(0.,in.accel_request_mps2);
                dbg.neural["signal_hold"]=true;
            }
            const bool urgent=adjusted.vehicle_brake || adjusted.curve_floor || waiting_for_turn || signal_hold ||
                acc_mode_last==AccMpc::Emergency || neural::lead_need(in)>acc_leads::approach_mps2;
            in.accel_request_mps2=neural_jerk.update(in.accel_request_mps2,frame.speed,dt,urgent);
            if(adjusted.vehicle_brake) dbg.neural["vehicle_brake"]=in.accel_request_mps2;
            if(adjusted.arrival_hold) dbg.neural["arrival_hold"]=true;
            if(adjusted.curve_floor) dbg.neural["curve_floor"]=in.accel_request_mps2;
            if(adjusted.arrival_hold && !neural_arrival_hold) log<<"Neural policy: holding at arrival"<<'\n';
            if(adjusted.curve_floor!=neural_curve_floor) log<<"Neural policy curve braking: "<<(adjusted.curve_floor?"on":"off")<<'\n';
            neural_arrival_hold=adjusted.arrival_hold;neural_curve_floor=adjusted.curve_floor;
        } else {
            neural_curve_floor=false;neural_arrival_hold=false;neural_jerk.reset();
            // The stop point's line as its deceleration asks (stop_point.hpp's StopPointBrake).
            const bool was=stop_brake.on();
            const double brake=stop_brake.update(acc_run && lead.valid && lead.id==stop_point_id,lead.gap_m,frame.speed,settings->stop_margin_m,
                                                 acc_mpc.output().a_des_mps2,acc_mpc.output().mode==AccMpc::Emergency,AccMpc::comfort_decel_mps2*rig_brake_factor(mass_prior_kg));
            if(std::isfinite(brake)) in.accel_request_mps2=brake;
            if(const double overlap=acc_leads::overlap_brake(dbg.vehicle_id?dbg.vehicle_gap:INFINITY,dbg.vehicle_speed,frame.speed,
                                                             AccMpc::comfort_decel_mps2*rig_brake_factor(mass_prior_kg));std::isfinite(overlap))
                in.accel_request_mps2=std::isfinite(in.accel_request_mps2)?std::min(in.accel_request_mps2,overlap):overlap;
            if(stop_brake.on() && !was) log<<"ACC braking for the stop point at "<<-brake<<" m/s^2 (the MPC asked "<<stop_brake.own()<<", "<<lead.gap_m<<" m gap at "<<frame.speed<<" m/s)"<<'\n';
        }
        in.engine_rpm=frame.engine_rpm;in.gear=frame.gear;
        in.pitch_rad=grade.grade;in.mass_prior_kg=mass_prior_kg;
        in.actuation_valid=frame.actuation_valid;
        in.throttle_applied=frame.throttle_applied;in.brake_applied=frame.brake_applied;
        in.retarder_applied=frame.retarder_applied;
        in.engine_torque_nm=frame.engine_torque_nm;in.output_torque_nm=frame.output_torque_nm;in.powertrain=frame.powertrain;
        result.request=in.accel_request_mps2;result.resume=in.resume;
        const auto acc_start=cost_time();
        const auto& out=acc_mpc.update(in,session_t);
        if(frame.timing) frame.timing->acc_ms+=elapsed_ms(acc_start);
        // A non-finite MPC output: its state is lost and does not come back; the session ends
        // without sending this frame (the release follows; the last command sent was finite).
        if(acc_run && out.status==AccMpc::NonFinite) {log<<"ACC MPC output not finite; releasing control"<<'\n';return ending("acc_fault","ACC MPC output not finite");}
        stop_points.holding(acc_run && out.mode==AccMpc::Hold && lead_id==stop_point_id && !turn_wait && !zone_override);
        const auto pedals=neural::actuators(out,acc_run,frame.axes&4);
        command.throttle=float(pedals.throttle);command.brake=float(pedals.brake);
        command.retarder_step=int8_t(pedals.retarder_step);command.engine_brake=pedals.engine_brake;
        // Autopilot: the arrival (autopilot.hpp), the ACC holding the truck at standstill at the planner's
        // destination stop or at the lane's end: the parking brake, then the session ends and the driver
        // drives on (destination_arrived at the destination stop and the route's end, else lane_end).
        if(pilot_mode && acc_run) {
            const bool standing=out.mode==AccMpc::Hold && std::abs(frame.speed)<.1;
            const bool holding=standing && (at_destination_stop || at_lane_end);
            if(holding) arrival_at=autopilot::arrival_at(at_destination_stop,lane?lane->end_reason:std::string());
            for(const auto& line:arrival.update(session_t,holding,parking_brake,arrival_at.where))
                log<<line<<'\n';
            if(arrival.done()) {
                const bool destination=arrival_at.reason=="destination_arrived";
                const std::string brake_words=arrival.parked()?"parking brake set":"parking brake not confirmed";
                log<<(destination?std::string("Destination reached"):"Stopped at "+arrival_at.where)<<", "<<brake_words<<": control released, the driver takes over"<<'\n';
                // The detail: the parking brake, and where unless the planner's destination stop.
                if(destination) return ending("destination_arrived",(arrival_at.where.rfind("the planner's",0)==0?std::string():arrival_at.where+": ")+brake_words);
                return ending("lane_end","stopped at "+arrival_at.where+": "+brake_words);
            }
            // A launch that does not move: the ACC in GO with throttle for 5 s and the truck standing (said once).
            if(pilot_started && out.mode==AccMpc::Go && out.throttle>.1 && std::abs(frame.speed)<.2) {
                if(!no_move_since) no_move_since=now;
                if(!no_move_said && now-*no_move_since>5s) {
                    no_move_said=true;
                    log<<"Autopilot: the ACC launches (throttle "<<out.throttle<<") but the truck stands for 5 s: parking brake "
                             <<(parking_brake?(*parking_brake?"on":"off"):"unknown")<<", gear "<<autopilot::gear_name(pilot_gear)
                             <<", air pressure "<<(frame.air_pressure_psi)<<" psi"<<'\n';
                }
            } else no_move_since.reset();
        }
    }
    // Turn conflicts' creep: CrawlSpeed holds the creep's speed with the pedals to its end, the front
    // bumper stop_margin_m before the line (the ACC's STOP gives no throttle below 1 m/s within 3 m of a
    // stopped lead, acc_leads.hpp), and holds the brake there. Not past the planner's line nearer than its end,
    // not in the ACC's emergency, not with a vehicle lead within 5 m beyond its end: the ACC's pedals then.
    const double creep_end=lane_frame && junction.creep && std::isfinite(junction.wait_line_s)
                           ?lane->lane_s(junction.wait_line_s)-lane->progress-front_offset-settings->stop_margin_m:NAN;
    const bool creeping=!zone_holding && !neural_now && acc_run && std::isfinite(creep_end) && !(planner_line && last_stop_s<=junction.wait_line_s)
                        && !(mpc && acc_mpc.output().mode==AccMpc::Emergency)
                        && !(lead.valid && lead_id!=stop_point_id && lead_id!=lane_end_id && lead.gap_m<std::max(0.0,creep_end)+5);
    // The planner's creep (C9 junction entry, junction_yield.hpp): its yield line (reason 4) moved
    // creep_max_m on with the creep's speed as its cap (at most 1.05 m/s) and the truck within 6 m of it: the
    // same pedals, to the line given (the same exceptions).
    const double planner_creep_end=planner_line && stop_points.active() && stop_points.stop().reason==4 && planner_cap_now<=1.05 && std::isfinite(line_ahead_m)
                                   ?line_ahead_m-front_offset-settings->stop_margin_m:NAN;
    const bool planner_creeping=!zone_holding && !neural_now && !creeping && acc_run && std::isfinite(planner_creep_end) && planner_creep_end<=6
                                && !(mpc && acc_mpc.output().mode==AccMpc::Emergency)
                                && !(lead.valid && lead_id!=stop_point_id && lead_id!=lane_end_id && lead.gap_m<std::max(0.0,planner_creep_end)+5);
    if(creeping || planner_creeping) {
        const double to_end=creeping?creep_end:planner_creep_end;
        const double creep=creeping?(std::isfinite(junction.conflict_cap)?junction.conflict_cap:1.0):planner_cap_now;
        const auto pedals=turn_crawl.update(to_end>.05?std::min(creep,std::sqrt(2*.5*std::max(0.0,to_end))):0.0,0.0,frame.speed,dt);
        command.throttle=float(pedals.throttle);command.brake=float(pedals.brake);command.retarder_step=0;command.engine_brake=false;
    } else if(turn_crawling) turn_crawl.reset();
    turn_crawling=creeping || planner_creeping;
    // Autopilot: the start holds the brake (the ACC is off until it is done and LCC steers); nobody steering
    // cuts the throttle, then brakes to a stop (the ACC off) and parks: the session ends once the parking
    // brake is on (autopilot_no_lane). The start's, the arrival's and the park's game control presses
    // (counted in this epoch; the relay presses each new count).
    if(pilot_mode) {
        if(acc && !start_done) {command.throttle=0;command.brake=std::max(command.brake,.3f);command.retarder_step=0;command.engine_brake=false;}
        else if(acc && steer_out.acc_off) {command.throttle=0;command.brake=std::max(command.brake,steer_out.brake);command.retarder_step=0;command.engine_brake=false;}
        else if(steer_out.throttle_off) command.throttle=0;
        if(steer_watch.stopped()) {
            for(const auto& line:park.update(session_t,true,parking_brake,"a standstill without steering")) log<<line<<'\n';
            if(park.done()) {
                const std::string brake_words=park.parked()?"parking brake set":"parking brake not confirmed";
                log<<"Autopilot: nobody steered ("<<steer_watch.why()<<"); stopped, "<<brake_words<<": control released, the driver takes over"<<'\n';
                return ending("autopilot_no_lane","nobody steered ("+steer_watch.why()+"): stopped, "+brake_words);
            }
        }
        command.engine_presses=start_sequence.engine_presses;command.gear_up_presses=start_sequence.gear_up_presses;
        command.parking_brake_presses=start_sequence.parking_brake_presses+arrival.parking_brake_presses+park.parking_brake_presses;
    }
    const double planner_hold_m=planner_line?line_ahead_m-front_offset-settings->stop_margin_m:NAN;
    maneuvers(owner,frame,result,log,steer_cycle,rear,start_done,stopping_mps2,planner_hold_m);
    if(!result.release.empty()) {result.log=log.str();return result;}
    if(const auto input=direct.step(steer_cycle,eps,frame.steering_applied,frame.speed,dt,eps_settings(*settings))) command.steering=float(*input);
    // A detour that started this frame replaced the neural policy's command: the neural policy has handed back (the gate says so from the next frame).
    if(neural_now && ((room && room->controlling()) || (zone_drive && zone_drive->controlling()))) {
        const auto why=room && room->controlling()?neural::Why::MakeRoom:neural::Why::ZoneDetour;
        direct.why=why;
        if(changed(why)) log<<"Neural policy does not drive: "<<neural::why_name(why)<<"; the maneuver drives"<<'\n';
        dbg.neural={{"why",neural::why_name(why)},{"age_s",dbg.neural.value("age_s",nlohmann::json())},{"branch",dbg.neural.value("branch","")}};
        neural_driving=false;
    }
    if(frame.brake_pulse) {command.throttle=0;command.brake=std::max(command.brake,.05f);}
    // The planner's turn signal as lever presses (the relay forwards new counts). A signal
    // the assistance turns on for a lane change (-1/1) starts the same turn signal lane change
    // as the driver's; one for a junction's turn (-2/2) does not.
    // Without a current request the assistance's own signal goes off (the planner stopped).
    if(const auto lever=frame.lever) turn_signals.update(frame.signal_t,wanted_signal,*lever);
    command.left_signal_presses=turn_signals.left;command.right_signal_presses=turn_signals.right;
    // Each lane change's record: the planner's lane change request is the neural policy's when the newest drive answer's lever
    // is that side (the planner's neural drive publishes the neural policy's lever in place of the tree's).
    {
        lane_change_log::Frame lf;
        lf.t=frame.signal_t;lf.planner=wanted_signal && std::abs(*wanted_signal)==1?*wanted_signal:0;
        lf.planner_neural=lf.planner && neural_drive && neural_state.answer && neural_state.answer->mode=="drive" && neural_state.answer->lever==lf.planner;
        lf.lever=signal;lf.lever_by=turn_signals.by;lf.started=result.change.start;lf.changing=lane_change.changing;lf.refound=result.refound;
        lf.ended=change_ended.side;lf.interrupted=change_ended.interrupted;lf.withdrawn=result.change.withdrawn;
        for(const auto& line:change_log.update(lf)) log<<line<<'\n';
        dbg.change_log=change_log.json();
    }
    // The planner's new activate request (a manual toll booth) as one press of the game's
    // activate input; the relay presses each count it has not seen in this epoch.
    if(activate_presses.update(frame.activate_requests,true)) log<<"Activate press "<<activate_presses.presses<<" (the planner: a manual toll booth)"<<'\n';
    command.activate_presses=activate_presses.presses;
    dbg.acc=acc;dbg.mpc=mpc;dbg.speed=frame.speed;dbg.target=mpc?cruise_target:speed_target;dbg.speed_limit_mps=speed_limit;
    if(mpc) dbg.acc_mode=acc_mpc.output().mode;
    dbg.lead=acc?drive_debug::lead_kind(lead_id):drive_debug::LeadKind::None;
    dbg.winner=drive_debug::winner(dbg.caps,acc,mpc,dbg.acc_mode,dbg.lead);
    dbg.lcc=lcc;dbg.on_lane=fit.on_lane;dbg.settled=fit.settled;dbg.driver_steering=driver_steering;
    if(steering) dbg.wheel_rad=wheel_angle;
    if(lane && rig_path.at(goal.s,*lane,1)) {dbg.rig_over_m=rig_path.over_m();dbg.rig_path_ms=rig_path_ms;}
    if(merge) {dbg.merge_length_m=merge->length;dbg.merge_left_m=merge->s0+merge->length-goal.s;}
    dbg.wide_turn=junction.wide;dbg.prediction=junction.prediction;
    dbg.trailer=frame.trailer;
    if(dbg.trailer) dbg.hitch_rad=frame.hitch;
    if(lane) {
        dbg.lane=true;dbg.path_id=lane->path_id;dbg.revision=lane->revision;dbg.side=lane_side;dbg.end_reason=lane->end_reason;
        dbg.start_s=lane->start_s;dbg.progress_m=lane->progress;dbg.provider_s=path_s;dbg.distance_m=goal.distance;dbg.remaining_m=remaining;dbg.width_m=lane->width;
    } else dbg.lane_problem=lane_problem;
    dbg.file_problem=file_problem;dbg.files_checked=files_checked && !file_problem.empty();dbg.file_path_id=file_ids;
    dbg.request=lane_change.request;dbg.changing=lane_change.changing;dbg.waiting=lane_change.waiting;dbg.planner_signal=wanted_signal;
    if(pilot_mode) {
        dbg.autopilot=true;dbg.pilot_limit_mps=pilot.limit_mps;dbg.pilot_source=pilot.source;dbg.pilot_capped=pilot.capped;
        dbg.pilot_start=autopilot::StartSequence::phase_name(start_sequence.phase());dbg.pilot_steps=start_sequence.steps();
        dbg.pilot_started=pilot_started;dbg.pilot_wait=pilot_wait;dbg.pilot_arrival=autopilot::Arrival::phase_name(arrival.phase());
        dbg.pilot_arrival_at=arrival.phase()==autopilot::Arrival::Phase::Driving?std::string():arrival_at.where;
        dbg.pilot_unsteered=autopilot::SteerWatch::state_name(steer_watch.state());
    }
    result.why=direct.why;result.age_s=neural::age(neural_state,now_ns);
    result.held=direct.was_held;
    if(neural_driving) result.direct_target=direct.join.target().steer;
    result.acc=acc_mpc.output();result.lead=lead;result.lead_ahead=lead_ahead;
    result.front_offset=front_offset;result.grade=grade.grade;
    result.speed_target=speed_target;result.cruise_target=cruise_target;result.preview_cap=preview_cap;
    result.steering_target=steering_target;result.wheel_angle=wheel_angle;result.wheel_rate=wheel_rate;
    result.style=style;result.style_lateral=style_lateral;result.pilot=pilot;
    result.lcc=lcc_state;result.steering=steering;result.lane_frame=lane_frame;result.creeping=creeping;
    result.goal=goal;result.reference=reference;
    result.log=std::move(log).str();
    return result;
}

} // namespace control
