#include "planning/planner_core.hpp"

namespace planning {

PlannerCore::PlannerCore() {register_nodes(factory,context);}

// 기본 트리는 매 주기에 처음부터 조건을 읽는다. ChangeLane의 진행 상태는
// context.fsm에 있고 onStart와 onRunning 모두 같은 판정을 수행한다.
void PlannerCore::restore(const PlannerCore& src) {
    tree.haltTree();
    PlanningState::operator=(src);
}

bool PlannerCore::lanes_due(double t,const std::optional<LaneInUse>& in_use) {
    if(in_use && files_ && std::pair{in_use->path_id,in_use->side}!=read_for_) {
        const bool known=std::any_of(files_->begin(),files_->end(),[&](const LaneFile& f) {
            return f.lane && f.lane->path_id==in_use->path_id;
        });
        if(!known) next_lanes_=t;
    }
    if(t+1e-9<next_lanes_) return false;
    next_lanes_=t+1;
    if(in_use) read_for_={in_use->path_id,in_use->side};
    return true;
}

void PlannerCore::receive_policy(const nlohmann::json& answer) {
    std::lock_guard lock(lever_mutex_);
    lever_watch_.receive(answer);
}

PlanningOutput PlannerCore::tick(const PlanningInput& input,const BeforeTree& before_tree) {
    PlanningOutput out;
    auto& c=context;
    auto& w=c.w;
    const auto& e=input.ego;
    w.t=input.t;w.x=e.x;w.y=e.y;w.z=e.z;w.yaw=e.yaw;w.speed=e.speed;w.accel=e.accel;
    w.acc=e.armed && e.acc;w.lcc=e.armed && e.lcc!=Lcc::Off;
    w.driver_throttle=e.armed && e.driver_throttle;
    w.set_speed=e.armed?e.set_speed:0;
    w.grade=e.armed && std::isfinite(e.grade)?e.grade:0;
    w.brake_factor=rig_brake_factor(e.armed?e.mass_kg:NAN);
    c.junction_cap=driving_style::junction_cap(driving_style::at_mass(input.style,e.armed?e.mass_kg:NAN),c.junction_cap);
    w.lead=e.armed && e.lead_id!=0;
    w.lead_id=w.lead?e.lead_id:0;w.lead_gap=w.lead?e.lead_gap:0;w.lead_speed=w.lead?e.lead_speed:0;
    w.change_interrupted=e.armed?e.change_interrupted:w.change_active;
    w.change_request=e.armed?e.change_requested:0;w.change_active=e.armed?e.change_active:0;
    if(e.signal!=w.signal) c.signal_since=w.t;
    w.signal=e.signal;w.signal_by=e.armed?e.signal_by:(w.signal?1:0);
    w.signal_cancelled=e.armed && e.signal_cancelled;
    w.gap_front_m=e.armed && e.front_m>0?e.front_m:6;
    w.gap_rear_m=e.trailer?lane_gap_rear_trailer_m+e.trailer_extension_m:lane_gap_rear_cab_m;
    w.traffic_age_s=input.traffic_age_s;
    if(w.traffic_age_s<=.5) {
        w.objects=input.objects;w.parked=input.parked;
    } else {w.objects.clear();w.parked.clear();}
    w.blocked_m=input.blocked_m;c.near_map=input.near_map;
    w.speed_limit_mps=e.speed_limit;
    if(!input.nav_route || !w.route_goal || input.nav_route->polyline!=w.route_goal->polyline) navigation_.reset();
    w.route_goal=input.nav_route;
    w.route_remaining_m=NAN;
    const auto& local=input.local_lanes;
    if(local.files) {
        const int followed=lane_in_use_file(*local.files,local.in_use,w.x,w.y);
        if(local.files!=files_ || followed!=followed_) {
            files_=local.files;followed_=followed;
            load_world_lanes(w,*files_,followed_,c.junction_stop_settings);
            out.lanes_changed=true;
        }
        out.followed=followed_;
    } else if(files_) {
        files_.reset();followed_=0;
        load_world_lanes(w,{},0,c.junction_stop_settings);
        out.lanes_changed=true;
    }
    if(!w.lane) {path_id_=-1;path_s_=w.path_s=NAN;}
    if(w.lane && e.pose_fresh) {
        w.path_s=lane_path_s(*w.lane,w.x,w.y,w.lane->path_id==path_id_?path_s_:NAN,20,w.yaw);
        path_id_=w.lane->path_id;path_s_=w.path_s;
    }
    // 입체 교차점에서 평면상 더 가까운 다른 구간으로 건너뛰지 않도록 차로 추적과 같은 방식으로
    // 직전 구간부터 찾는다. 차로 변경은 GPS 경로를 바꾸지 않는다.
    if(w.route_goal && e.pose_fresh) {
        const auto& line=w.route_goal->polyline;
        if(!navigation_ && std::any_of(line.begin(),line.end(),[&](const auto& a){return a!=line.front();}))
            navigation_.emplace(line,w.lane?w.lane->width:3.5);
        if(navigation_) {
            auto& nav=*navigation_;
            const double rear=e.axles?e.axles->rear_x:0;
            const auto pos=nav.ego_projection(e.x+rear*std::cos(e.yaw),e.y+rear*std::sin(e.yaw),
                                              nav.tracked?nav.progress:NAN,20,e.yaw);
            nav.progress=pos.s;nav.tracked=true;
            // 경로를 벗어나 재탐색해도 멀리 떨어져 있으면 끝점에 투영된 0 m를 도착으로 알리지 않는다.
            w.route_remaining_m=pos.d<LanePath::track_window_m?nav.remaining():INFINITY;
        }
    }
    w.semaphores_age_s=input.semaphores_age_s;
    w.semaphores_reach_m=input.semaphores_usable?semaphore_reach(input.semaphores,w.x,w.y):0;
    join_semaphores(w.lights,input.semaphores);
    join_barriers(w.barriers,input.semaphores,w.lane,c.barrier_settings.match_m);
    add_gate_barriers(w.barriers,input.semaphores,w.lane,c.barrier_settings.match_m,c.barrier_settings.gate);
    join_conflict_signals(w.conflicts,input.semaphores);
    const bool was_waiting=c.junction_wait.active();
    auto wait=input.junction_wait;
    wait.distance_m=NAN;
    if(w.lane && wait.path_id==w.lane->path_id && std::isfinite(wait.s))
        wait.distance_m=wait.s-w.path_s-w.gap_front_m;
    if(!wait.active() || wait.distance_m<0) wait={};
    if(!wait.active() || w.speed>=prediction::InteractionSettings{}.standing_ego_mps) c.wait_since=NAN;
    else if(!std::isfinite(c.wait_since) || wait.prefab_uid!=c.junction_wait.prefab_uid || wait.path_id!=c.junction_wait.path_id) c.wait_since=w.t;
    c.junction_wait=wait;
    if(before_tree) before_tree(out);
    {
        std::lock_guard lock(lever_mutex_);
        out.policy_lever=lever_watch_.at(input.stamp_ns,input.lever_settings);
        out.newest_lever=lever_watch_.lever;out.branch=lever_watch_.branch;
    }
    out.lever_held=!e.armed?"the standby":e.lcc==Lcc::Yield?"the driver steers":e.lcc==Lcc::Off?"LCC off":
                   barrier_plaza(w,c.zone_settings)?"a barrier's plaza":
                   w.lane && w.lane->approaching_booth(w.path_s+w.gap_front_m)?"truck booth approach":nullptr;
    c.planner_lever=input.policy_drives && !out.lever_held?out.policy_lever:std::nullopt;
    c.begin();tree.tickOnce();c.end();
    out.tree_command=turn_signal_command(c);
    out.lever=published_lever(c);
    out.speed_cap=c.speed_cap();
    out.stop=stop_output(c);
    // 플래너 재시작 직후 이전 정지 명령이 남지 않게 한다.
    if(!out.stop && (was_waiting || w.t<3)) out.stop=StopOutput{};

    if(e.pose_fresh) {
        std::vector<scene::Seen> seen;
        seen.reserve(w.objects.size());
        for(const auto& o:w.objects) seen.push_back({o.id,o.x,o.y,o.yaw,o.speed});
        past_.emplace_back(w.t,std::move(seen));
        while(!past_.empty() && past_.front().first<w.t-input.scene_settings.past_s-.1) past_.pop_front();
    }
    if(input.request_scene) out.scene=make_scene(input,out.wait);
    // 첫 관측을 보내는 주기에 관측 범위 밖 출구를 위해 규칙이 먼저
    // 점등하지 않는다. 가까운 필수 출구나 다음 주기의 미응답은 규칙을 따른다.
    if(!input.policy_drives || !e.armed) policy_requested_=false;
    else if(!policy_requested_ && !out.scene.is_null()) {
        policy_requested_=true;
        if(!out.newest_lever && !out.lever_held && !w.signal && !w.change_request &&
           out.lever.by==LeverBy::Tree && c.fsm.state()==LaneChangeFsm::Signal &&
           c.active_reason=="route" && route_distance(w)>input.scene_settings.route_ahead_m) out.lever={};
    }
    return out;
}

nlohmann::json PlannerCore::make_scene(const PlanningInput& input,std::string& wait) const {
    const auto& e=input.ego;
    const auto& w=context.w;
    wait.clear();
    if(!w.lane || w.lane->points.size()<2) wait="no lane file";
    else if(!e.pose_fresh) wait="no GT pose";
    else if(!std::isfinite(w.speed)) wait="no vehicle state (speed not finite)";
    else if(!e.axles) wait="no axle geometry";
    if(!wait.empty()) return nullptr;
    const double rear=e.axles->rear_x;
    scene::Ego ego;
    ego.t=input.t;ego.yaw=e.yaw;ego.z=e.z;ego.grade=w.grade;
    ego.x=e.x+rear*std::cos(e.yaw);ego.y=e.y+rear*std::sin(e.yaw);
    ego.v=e.speed;ego.a=e.accel;ego.yaw_rate=e.yaw_rate;ego.lift_axle_down=e.tag_down;
    ego.steer=e.armed && std::isfinite(e.steering_applied)?lcc_mpc_angle_per_unit_rad*control::same_curvature(e.steering_applied,e.rig,control::rig_model_for_tag_axle(e.tag_down)):0;
    ego.set_speed=w.set_speed>0?w.set_speed:e.speed_limit>0?e.speed_limit:50/3.6;
    ego.speed_limit=e.speed_limit;ego.lever=w.signal;
    if(e.trailer) {
        ego.hitch=e.hitch;ego.second_hitch=e.second_hitch;
        ego.trailer_c_m=std::isfinite(e.hook_x)?rear-e.hook_x:.478;
        ego.trailer_l2_m=e.trailer_l2_m;ego.trailer_length_m=e.trailer_length_m;
        ego.lead=e.lead;
        if(e.tail.wheelbase_m>0) {
            ego.tail=e.tail;
            ego.trailer_l2_m=ego.lead.wheelbase_m;ego.trailer_length_m=ego.lead.front_m+ego.lead.rear_m;
        }
    }
    const auto& speed=input.speed_settings;
    if(input.pilot_rule) {
        ego.rule.limit_tolerance=speed.speed_offset_percent/100;
        ego.rule.limit_margin_mps=-speed.speed_offset_kmh/3.6;
        ego.rule.limit_max_mps=speed.max_speed_kmh/3.6;
    } else {
        ego.rule.limit_tolerance=speed.speed_limit_tolerance;
        ego.rule.limit_margin_mps=speed.speed_limit_margin_mps;
    }
    ego.rule.limit_decel_mps2=LimitPreviewSettings{}.deceleration_mps2;
    const auto style=driving_style::at_mass(input.style,e.armed?e.mass_kg:NAN);
    ego.rule.curve_lateral_mps2=e.armed && e.curve_lateral_mps2>0?e.curve_lateral_mps2:driving_style::curve_lateral(style,e.trailer);
    ego.rule.curve_decel_mps2=style.curve_deceleration_mps2;
    const auto& route=*w.lane;
    const double route_s=route.ego_projection(ego.x,ego.y,w.path_s-route.start_s,std::abs(rear),ego.yaw).s;
    const double axle_s=route.start_s+route_s,front_s=axle_s+w.gap_front_m-rear;
    std::vector<scene::Lane> lanes;
    if(!input.graph_samples) {
        // rel은 현재 제어 차로 기준이다. on_route는 지도가 출구에 갈 수 없다고 알린
        // 차로를 구분한다. 이미 지난 분기도 경로가 갱신되기 전까지 같은 파일에 남아 있다.
        const auto add=[&](const LanePath& lane,const std::vector<Junction>& junctions,const char* prefix,int side) {
            const double end=scene::on_route_until(w,lane,junctions);
            for(auto& l:scene::lane_file_pieces(lane,junctions,prefix,side,true,2,end)) lanes.push_back(std::move(l));
        };
        add(route,w.junctions,"f",0);
        if(w.left) add(*w.left,w.left_junctions,"l",-1);
        if(w.right) add(*w.right,w.right_junctions,"r",1);
    }
    const auto& extra=input.local_lanes.extra;
    lanes.insert(lanes.end(),extra.begin(),extra.end());
    auto settings=input.scene_settings;
    if(!input.graph_samples) settings.past_match_s=.06;
    auto data=scene::build(context,ego,route,route_s,axle_s,front_s,lanes,scene::traffic_objects(w.objects),past_,settings);
    data["ego"]["following_time_s"]=speed.following_time_s;
    scene::exit_requirement(data,w);
    // The followed lane passes the required exit. Its own bends start after the change.
    if(const auto need=data.find("exit_need");need!=data.end() && std::abs(need->at("delta").get<int>())==1) {
        const auto& lane=need->at("delta").get<int>()>0?w.right:w.left;
        if(lane && lane->points.size()>1) {
            const double at=lane->ego_projection(ego.x,ego.y,w.path_s-lane->start_s,std::abs(rear),ego.yaw).s;
            const double step=settings.curve_step_m,end=std::min(at+settings.curve_ahead_m,lane->points.back().s);
            auto curves=nlohmann::json::array();
            for(double s=std::ceil((at+need->at("distance_m").get<double>())/step)*step;step>0 && s<=end;s+=step)
                if(const double k=std::abs(lane->curvature(s,settings.curve_window_m));k>1e-6) curves.push_back({s-at,k});
            data["exit_curves"]=std::move(curves);
        }
    }
    if(route.end_reason=="player_blocked" || route.end_reason=="road_end")
        data["road_end"]={{"reason",route.end_reason},{"distance_m",route.points.back().s-route_s}};
    data["pose"]={ego.x,ego.y,ego.yaw};
    data["route_s"]=route_s;data["axle_s"]=axle_s;data["front_s"]=front_s;
    data["ego"]["grade"]=ego.grade;
    if(e.rear_m>0) data["ego"]["size"]={{"front_m",w.gap_front_m-rear},{"rear_m",e.rear_m+rear},{"width_m",2.5}};
    if(input.near_map) {
        auto grid=scene::near_if_fresh(*input.near_map,w.t,input.near_age_s,ego,input.near_settings);
        if(grid) data["near"]=std::move(*grid);
    }
    return data;
}

} // namespace planning
