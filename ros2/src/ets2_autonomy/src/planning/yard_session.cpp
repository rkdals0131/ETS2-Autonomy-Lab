#include "planning/yard_session.hpp"
#include "control/stop_point.hpp"

namespace planning {

YardGameEvent parse_game_event(const std::string& text) {
    YardGameEvent e;
    try {
        const auto j=nlohmann::json::parse(text);
        e.id=j.value("id","");
        if(const auto a=j.find("attributes");a!=j.end() && a->is_object()) {
            if(const auto u=a->find("auto.park.used");u!=a->end() && u->is_boolean()) e.auto_park_used=u->get<bool>();
        }
    } catch(const std::exception&) {}
    return e;
}

YardPlanResult run_yard_plan(const YardPlanRequest& r) {
    const auto t0=std::chrono::steady_clock::now();
    YardPlanResult res;res.plan_id=r.plan_id;
    const auto elapsed=[&] {return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();};
    if(!r.map) {res.why="no yard file";res.ms=elapsed();return res;}
    if(r.candidates.empty()) {res.why="no goal";res.ms=elapsed();return res;}
    const bool all_prepared=std::all_of(r.candidates.begin(),r.candidates.end(),[](const YardPlanCandidate& c) {return c.prepared!=nullptr;});
    YardGrid grid;
    if(!all_prepared) {
        grid=build_yard_grid(*r.map,r.grid);
        if(grid.nx<=0 || grid.ny<=0) {res.why="the yard has no outline";res.ms=elapsed();return res;}
    }
    const bool couple=r.kind==YardPlanKind::Couple;
    for(const bool route_pass:{true,false}) {
        double best=std::numeric_limits<double>::infinity();
        for(std::size_t k=0;k<r.candidates.size();++k) {
            const auto& c=r.candidates[k];
            const bool first_group=std::any_of(r.candidates.begin(),r.candidates.end(),[](const YardPlanCandidate& q) {return q.on_route;});
            if(route_pass?!c.on_route:(first_group && c.on_route)) continue;
            const auto tc=std::chrono::steady_clock::now();
            std::shared_ptr<const YardPlanner> planner=c.prepared;
            double guides_ms=0;
            if(!planner) {
                auto ws=r.world;ws.clear_target=c.clear_target;
                auto world=std::make_shared<YardWorld>(build_yard_world(grid,*r.map,c.world_target,couple,r.model.trailer_rear_m,ws,r.extras));
                const auto& chassis=r.model.trailer_chassis;
                if(couple && chassis.half_width_m>0) {
                    world->nose=YardBox{c.goal.x_m,c.goal.y_m,c.goal.yaw_rad,
                                        std::max(r.model.trailer_front_m,chassis.front_m),std::max(r.model.trailer_rear_m,chassis.rear_m),
                                        std::max(r.model.trailer_half_width_m,chassis.half_width_m)};
                }
                auto fresh=std::make_shared<YardPlanner>(r.model,r.planner);
                fresh->prepare(world,c.goal);
                guides_ms=fresh->prepare_ms();
                planner=fresh;
            }
            auto p=planner->plan(r.start,r.replan,r.plan_id);
            if(p.ok && r.kind==YardPlanKind::Exit) {
                p.trajectory.source=control::TrajectorySource::YardExit;
                if(c.goal.mode==YardMode::Couple) p.trajectory.goal_kind=control::TrajectoryGoal::None;
            }
            if(p.ok && r.kind==YardPlanKind::Marker) p.trajectory.goal_kind=control::TrajectoryGoal::None;   // the session checks the marker itself
            if(p.ok && r.kind==YardPlanKind::FreePark && c.goal.mode==YardMode::Couple) {   // the tractor alone: no attach, the session checks the spot
                p.trajectory.goal_kind=control::TrajectoryGoal::None;p.trajectory.source=control::TrajectorySource::YardPark;
            }
            if(p.ok) {
                if(std::isfinite(c.tol_long_m)) p.trajectory.tol_long_m=c.tol_long_m;
                if(std::isfinite(c.tol_lat_m)) p.trajectory.tol_lat_m=c.tol_lat_m;
                if(std::isfinite(c.tol_yaw_rad)) p.trajectory.tol_yaw_rad=c.tol_yaw_rad;
            }
            char note[300];
            std::snprintf(note,sizeof note,"%s: %s, %.0f ms (%s), %.1f m, %d change(s) of direction%s",c.label.c_str(),p.ok?"ok":p.why.c_str(),p.ms,
                          c.prepared?"guides from the pre-plan":("guides "+std::to_string(int(std::lround(guides_ms)))+" ms").c_str(),p.length_m,p.cusps,p.stage==3?", two stages":"");
            res.notes.push_back(note);
            if(r.preplan) {
                YardCandidateResult e;e.selected=c.selected;e.label=c.label;e.ok=p.ok;e.why=p.why;e.plan=p;e.prepared=planner;
                e.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tc).count();
                res.each.push_back(std::move(e));
            }
            if(p.ok && p.length_m<best) {
                best=p.length_m;
                res.plan=std::move(p);res.chosen=int(k);res.label=c.label;res.ok=true;
            } else if(!p.ok && res.why.empty()) res.why=p.why;
            if(res.ok && r.first_ok && !r.preplan) break;
        }
        if(res.ok && !r.preplan) break;
    }
    if(res.ok) res.why.clear();
    else if(res.why.empty()) res.why="no plan";
    res.ms=elapsed();
    return res;
}

void YardSession::on_plan(YardPlanResult result) {
    if(result.plan_id!=0 && result.plan_id==preplan_id_) {
        if(result.plan_id==pending_id_) result_=result;
        store_preplan(std::move(result));
        return;
    }
    result_=std::move(result);
}

void YardSession::to_idle(const std::string& why) {
    if(state_==YardSessionState::Executing || state_==YardSessionState::Replanning || state_==YardSessionState::Uncoupling) return;
    if(state_!=YardSessionState::Idle) enter(YardSessionState::Idle,why);
    task_=YardTask::None;pending_id_=0;autopilot_ready_=false;in_spot_=false;in_spot_since_=-1;stop_preplans();
}

YardSessionOutput YardSession::update(const YardSessionInput& input) {
    YardSessionOutput out;
    t_=input.t_s;
    // The trailer seen before coupling stays in the LiDAR memory: the node drops its points once coupled.
    YardSessionInput cleaned;
    const YardSessionInput* frame=&input;
    if(const auto box=just_coupled(input)) {
        out.forget_cells.push_back(*box);
        cleaned=input;
        const auto n=std::erase_if(cleaned.lidar_cells,[&](const YardXy& c) {return yard_detail::inside_box(*box,c[0],c[1]);});
        frame=&cleaned;
        log_.push_back("Yard: coupled; "+std::to_string(n)+" LiDAR cell(s) in the trailer's box forgotten");
    }
    const YardSessionInput& in=*frame;
    observe(in);
    if(result_) {auto r=std::move(*result_);result_.reset();take_result(r,in,out);}
    track_maneuver(in,out);
    if(in.cancel) cancel(in,out,YardSessionState::Cancelled,in.cancel_why.empty()?std::string("cancelled by request"):in.cancel_why);
    step(in,out);
    if(state_!=YardSessionState::Executing) {detour_.reset();path_blocked_=false;stuck_since_=-1;path_info_=nullptr;}
    maybe_preplan(in,out);
    prev_selected_=in.job.selected;prev_job_=in.job.available && in.job.job;
    out.task=task_;out.state=state_;out.reason=reason_;out.autopilot_ready=autopilot_ready_;out.in_spot=in_spot_;
    out.marker_drive=can_drive_to_marker(in);
    if(const auto text=state_==YardSessionState::WaitChoice && t_-since_>=s_.preplan_standing_s?spots_text(in):std::string();text!=spots_said_) {
        spots_said_=text;
        if(!text.empty()) log_.push_back("Yard park: "+text);
    }
    out.status=status(in);
    for(auto& l:log_) out.log.push_back(std::move(l));
    log_.clear();
    return out;
}

void YardSession::observe(const YardSessionInput& in) {
    const bool job=in.job.available && in.job.job;
    if(prev_job_ && !job) job_gone_t_=t_;
    if(lib_ && !lib_->yards().empty()) {
        const int here=lib_->find_by_position(in.x_m,in.y_m).yard;
        if(prev_job_ && !job) job_end_yard_=here;
        else if(here!=job_end_yard_) job_end_yard_=-1;
    }
    for(const auto& e:in.events) {
        if(e.id=="job.delivered") {delivered_t_=t_;delivered_auto_=e.auto_park_used.value_or(false);log_.push_back(std::string("Yard: job.delivered (auto.park.used ")+(e.auto_park_used?(*e.auto_park_used?"true":"false"):"unknown")+")");}
        else if(e.id=="job.cancelled") {job_cancelled_t_=t_;log_.push_back("Yard: job.cancelled");}
    }
    if(std::isfinite(in.job.trailer_x) && std::isfinite(in.job.trailer_y)) {
        // A reading older than trailer_jump_age_s (the pose was unknown meanwhile) is no comparison.
        if(std::isfinite(prev_trailer_[0]) && t_-prev_trailer_t_<=s_.trailer_jump_age_s &&
           std::hypot(in.job.trailer_x-prev_trailer_[0],in.job.trailer_y-prev_trailer_[1])>s_.trailer_jump_m) {
            trailer_jump_t_=t_;
            if(task_!=YardTask::None)
                log_.push_back("Yard: the trailer moved "+fmt(std::hypot(in.job.trailer_x-prev_trailer_[0],in.job.trailer_y-prev_trailer_[1]))+" m in one reading");
        }
        prev_trailer_={in.job.trailer_x,in.job.trailer_y};prev_trailer_t_=t_;
    }
    // The runtime values: the job's auto_park_used going true, delivered_spot written, and the
    // changes of the values the judgments use (drive.log tells why without the recording).
    const auto& j=in.job;
    if(j.job_flags_read && job) {
        if(j.auto_park_used && !prev_auto_park_) {auto_park_t_=t_;log_.push_back("Yard: the job's auto_park_used is set (the game's automatic parking)");}
        if(j.delivered_spot!=0 && j.delivered_spot!=prev_delivered_spot_) {delivered_spot_t_=t_;log_.push_back("Yard: the job's delivered_spot is "+std::to_string(j.delivered_spot));}
        prev_auto_park_=j.auto_park_used;prev_delivered_spot_=j.delivered_spot;
    } else if(!job) {prev_auto_park_=false;prev_delivered_spot_=0;}
    const std::uint32_t act=j.hud_read?j.hud_activation:kYardUnknown;
    if(act!=prev_activation_) {
        if(task_==YardTask::Park) log_.push_back(std::string("Yard: HUD activation ")+(j.hud_read?std::to_string(act)+" ("+activation_name(act)+")":"unknown"));
        prev_activation_=act;
    }
    const std::uint8_t mk=j.marker_read?j.parking_marker:kMarkerUnknown;
    if(mk!=prev_marker_ && task_==YardTask::Park) log_.push_back(std::string("Yard: the parking marker is ")+marker_name(mk));
    prev_marker_=mk;
    const std::uint32_t cs=j.coupling_read?j.coupling_state:kYardUnknown;
    if(cs!=prev_coupling_ && task_!=YardTask::None) log_.push_back(std::string("Yard: coupling state ")+coupling_name(cs));
    prev_coupling_=cs;
}

YardFind YardSession::dest_yard(const YardSessionInput& in) const {
    std::vector<YardPose> poses;
    for(const auto& s:in.job.spots) if(s.valid) poses.push_back({s.x,s.y,s.yaw});
    if(poses.empty()) return {-1,-1,"the job has no drop spot"};
    return lib_->find_by_spots(poses,in.job.target_company_id);
}

YardFind YardSession::source_yard(const YardSessionInput& in) const {
    if(in.job.source_spot.valid) {
        auto f=lib_->find_by_spot({in.job.source_spot.x,in.job.source_spot.y,in.job.source_spot.yaw},in.job.source_company_id);
        if(f.found()) return f;
    }
    if(std::isfinite(in.job.trailer_x)) return lib_->find_by_position(in.job.trailer_x,in.job.trailer_y);
    return {-1,-1,"the trailer's pose is unknown"};
}

auto YardSession::want(const YardSessionInput& in) const -> Want {
    Want w;
    if(!lib_ || lib_->yards().empty()) {w.why="no yard library";return w;}
    const auto here=lib_->find_by_position(in.x_m,in.y_m,in.destination_prefab);
    const bool job=in.job.available && in.job.job;
    const bool cpl=coupled(in);
    if(in.arrived && !in.destination_prefab.empty()) {
        if(here.found() && lib_->yards()[std::size_t(here.yard)].kind!="company" && s_.free_park) {
            w.task=YardTask::FreePark;w.yard=here;
        } else w.why="no matching service destination";
        return w;
    }
    if(here.found() && lib_->yards()[std::size_t(here.yard)].kind!="company") {
        if(!in.arrived && !in.on_lane) {w.task=YardTask::Exit;w.yard=here;}
        else w.why="not entering a service site";
        return w;
    }
    if(job && cpl) {
        const auto dest=dest_yard(in);
        if(dest.found() && (in.arrived || (standing(in) && here.yard==dest.yard))) {w.task=YardTask::Park;w.yard=dest;return w;}
    }
    if(job && !cpl && in.job.trailer_present && std::isfinite(in.job.trailer_x) && std::isfinite(in.job.trailer_yaw)) {
        const auto src=source_yard(in);
        if(src.found() && here.found() && here.yard==src.yard) {w.task=YardTask::Couple;w.yard=src;return w;}
        w.why=src.found()?"the truck is not in the trailer's yard":"the trailer's yard: "+src.why;
    }
    const bool job_ended_here=here.found() && here.yard==job_end_yard_;
    const bool free_park=s_.free_park && !job && here.found() && std::abs(in.speed_mps)<s_.moved_on_mps && !job_ended_here;
    if(cpl && !in.on_lane && here.found() && !(free_park && in.arrived)) {w.task=YardTask::Exit;w.yard=here;return w;}
    if(free_park) {w.task=YardTask::FreePark;w.yard=here;return w;}
    if(w.why.empty()) w.why=!here.found()?here.why:cpl?(in.on_lane?"on a lane":"nothing to do"):job?"nothing to do":!s_.free_park?"no job":
                            job_ended_here?"no job (the job ended in this yard)":"no job, moving";
    return w;
}

void YardSession::enter(YardSessionState s,const std::string& why) {
    if(s!=state_) log_.push_back(std::string("Yard ")+to_string(task_)+": "+to_string(state_)+" -> "+to_string(s)+(why.empty()?"":" ("+why+")"));
    state_=s;since_=t_;reason_=why;
}

void YardSession::preplans_for(const Want& w,const YardSessionInput& in) {
    const auto same=[](const YardJobSpot& a,const YardJobSpot& b){return a.valid==b.valid && (!a.valid || (a.x==b.x && a.y==b.y && a.yaw==b.yaw));};
    if(w.task==YardTask::Park && yard_file_==preplans_yard_ && std::equal(in.job.spots.begin(),in.job.spots.end(),preplans_spots_.begin(),same)) {stop_preplans();return;}
    clear_preplans();
    preplans_yard_=w.task==YardTask::Park?yard_file_:std::string();preplans_spots_=in.job.spots;
}

void YardSession::begin_task(const Want& w,const YardSessionInput& in) {
    task_=w.task;yard_find_=w.yard;
    std::string error;
    yard_=lib_->map(w.yard.yard,&error);
    yard_file_=lib_->yards()[std::size_t(w.yard.yard)].file;
    autopilot_ready_=false;in_spot_=false;in_spot_since_=-1;reparks_=0;target_={};plan_info_={};judged_={};only_dropped_=false;
    preplans_for(w,in);marker_tries_=0;at_marker_info_={};free_spot_.reset();free_skipped_.clear();
    if(!yard_) {enter(YardSessionState::Failed,"yard file: "+error);return;}
    if(task_==YardTask::Park) {
        choice_t_=-1;
        if(in.job.selected!=kYardSelectedNone) choice_t_=t_;   // chosen already (a preset difficulty)
        enter(choice_t_>=0?YardSessionState::SkipCheck:YardSessionState::WaitChoice);
    } else enter(YardSessionState::Ready);
}

void YardSession::step(const YardSessionInput& in,YardSessionOutput& out) {
    switch(state_) {
    case YardSessionState::Idle: {
        const auto w=want(in);
        if(w.task!=YardTask::None) {begin_task(w,in);if(state_==YardSessionState::Ready && in.start) start(in,out);}
        else {task_=YardTask::None;reason_=w.why;}
        break;
    }
    case YardSessionState::Ready: {
        const auto w=want(in);
        if(w.task!=task_ || w.yard.yard!=yard_find_.yard) {enter(YardSessionState::Idle,"the "+std::string(to_string(task_))+" conditions are gone");task_=YardTask::None;break;}
        if(in.start) start(in,out);
        break;
    }
    case YardSessionState::WaitChoice: {
        const bool job=in.job.available && in.job.job;
        if(!job) {enter(YardSessionState::Idle,"the job is gone");task_=YardTask::None;break;}
        // NONE -> 0-3 (the player pressed Enter at the company's marker and chose).
        if(in.job.selected!=kYardSelectedNone) {
            choice_t_=t_;
            enter(YardSessionState::SkipCheck,std::string("chose ")+selected_name(in.job.selected)+
                  (in.job.hud_read?" (HUD activation "+std::to_string(in.job.hud_activation)+" before)":""));
            break;
        }
        // The start request: drive over the company's marker.
        if(in.start) {
            if(can_drive_to_marker(in)) {request(in,out,YardPlanKind::Marker,false);break;}
            reason_=marker_refusal(in);
        }
        break;
    }
    case YardSessionState::AtMarker:
        at_marker(in,out);
        break;
    case YardSessionState::SkipCheck: {
        const char* cue=skip_cue(in);
        if(cue) {judged_["skip"]={{"skipped",true},{"by",cue},{"t",t_}};enter(YardSessionState::Done,std::string("skipped (")+cue+")");break;}
        if(delivered_t_>=choice_t_-s_.skip_before_s && !delivered_auto_) {enter(YardSessionState::Done,"delivered");break;}
        if(t_-choice_t_<s_.skip_window_s) break;
        judged_["skip"]={{"skipped",false},{"by",in.job.job_flags_read?"auto_park_used false (job flags) and no other cue":"no cue (job flags unread: the job, the trailer's pose, job.delivered)"},{"t",t_}};
        if(s_.auto_start_parking) request(in,out,YardPlanKind::Park,false);
        else enter(YardSessionState::Ready,"waiting for the start request");
        break;
    }
    case YardSessionState::Planning:case YardSessionState::Replanning:
        // Waiting for the chosen spot's pre-plan longer than preplan_wait_s (its result lost): plan here.
        if(state_==YardSessionState::Planning && pending_id_!=0 && pending_id_==preplan_id_ && t_-since_>s_.preplan_wait_s) {
            log_.push_back("Yard park: no pre-plan result within "+fmt(s_.preplan_wait_s)+" s: planning the spot now");
            preplan_id_=0;preplan_sel_=kYardSelectedNone;pending_id_=0;
            request(in,out,YardPlanKind::Park,false);
        }
        break;
    case YardSessionState::Executing:
        if(task_==YardTask::Park && plan_kind_==YardPlanKind::Park) {
            if(delivered_t_>=plan_t_ && !delivered_auto_) {cancel(in,out,YardSessionState::Done,"delivered");break;}
            if(job_gone_t_>=plan_t_) {cancel(in,out,YardSessionState::Done,"the job is gone");break;}
        }
        if(task_==YardTask::Couple && (job_gone_t_>=plan_t_ || job_cancelled_t_>=plan_t_)) {cancel(in,out,YardSessionState::Cancelled,"the job is gone");break;}
        watch_path(in,out);
        break;
    case YardSessionState::Uncoupling:case YardSessionState::WaitDelivery: {
        if(const auto d=delivered(in)) {judged_["delivery"]={{"delivered",true},{"by",*d},{"t",t_}};enter(YardSessionState::Done,*d);break;}
        // The drop finished by the game's own coupling state with the job still running: only dropped.
        if(state_==YardSessionState::WaitDelivery && in.job.coupling_read && in.job.coupling_state==kCouplingNone && !coupled(in) && t_-since_>s_.deliver_grace_s) {
            only_dropped_=true;only_dropped_t_=t_;
            judged_["delivery"]={{"delivered",false},{"by","coupling state none (the drop ended) and the job still runs "+fmt(s_.deliver_grace_s)+" s later"},{"t",t_}};
            enter(YardSessionState::Failed,"the trailer is down but the job still runs: only dropped, not delivered (parking marker "+
                  std::string(marker_name(in.job.marker_read?in.job.parking_marker:kMarkerUnknown))+drop_where_+")");
            break;
        }
        if(t_-since_>s_.deliver_wait_s)
            enter(YardSessionState::Failed,state_==YardSessionState::Uncoupling?"the trailer was not dropped within "+fmt(s_.deliver_wait_s)+" s":
                                                                           "dropped in the spot, not delivered within "+fmt(s_.deliver_wait_s)+" s");
        break;
    }
    case YardSessionState::WaitLane:
        if(in.on_lane) {autopilot_ready_=true;enter(YardSessionState::Done,"on the lane: the autopilot may start");break;}
        if(t_-since_>s_.exit_lane_wait_s) enter(YardSessionState::Failed,"not on a lane after the exit");
        break;
    case YardSessionState::Done:case YardSessionState::Failed:case YardSessionState::Aborted:case YardSessionState::Cancelled: {
        if(state_==YardSessionState::Done && task_==YardTask::Exit) {
            if(std::abs(in.speed_mps)>s_.moved_on_mps || !lib_->find_by_position(in.x_m,in.y_m).found()) {autopilot_ready_=false;enter(YardSessionState::Idle,"left the yard");task_=YardTask::None;}
            break;
        }
        // Only dropped: failed, but delivered after all within deliver_wait_s (a late delivery): done. The
        // session stays failed that long (not the couple task the dropped trailer offers).
        if(state_==YardSessionState::Failed && only_dropped_ && task_==YardTask::Park) {
            if(const auto d=delivered(in)) {
                only_dropped_=false;judged_["delivery"]={{"delivered",true},{"by",*d+" (late)"},{"t",t_}};
                enter(YardSessionState::Done,*d+", "+fmt(t_-only_dropped_t_)+" s after the only-dropped verdict");break;
            }
            if(t_-only_dropped_t_<=s_.deliver_wait_s && !in.start) break;
            only_dropped_=false;
        }
        const auto w=want(in);
        if(w.task==YardTask::None || w.task!=task_) {
            // Done parking: the job ends; done coupling without the exit: the exit task next.
            if(state_!=YardSessionState::Done || w.task!=YardTask::Park) {enter(YardSessionState::Idle,w.task==YardTask::None?w.why:"a new task");task_=YardTask::None;autopilot_ready_=false;}
            break;
        }
        if(in.start) {
            log_.push_back(std::string("Yard ")+to_string(task_)+": started again");
            reparks_=0;
            if(task_==YardTask::Park) {
                if(in.job.selected==kYardSelectedNone) enter(YardSessionState::WaitChoice);
                else request(in,out,YardPlanKind::Park,false);
            } else start(in,out);
        }
        break;
    }
    }
    // Parking status.
    if(task_==YardTask::Park) {
        in_spot_=false;
        const auto e=spot_error(in);
        if(e) in_spot_=(*e)[0]<=s_.in_spot_m && std::abs((*e)[1])<=s_.in_spot_rad;
        if(in_spot_ && in_spot_since_<0) in_spot_since_=t_;
        if(!in_spot_) in_spot_since_=-1;
    }
}

void YardSession::start(const YardSessionInput& in,YardSessionOutput& out) {
    if(!standing(in)) {reason_="stop the truck first";return;}
    switch(task_) {
    case YardTask::Couple: request(in,out,YardPlanKind::Couple,false);break;
    case YardTask::Exit: request(in,out,YardPlanKind::Exit,false);break;
    case YardTask::Park: request(in,out,YardPlanKind::Park,false);break;
    case YardTask::FreePark: request(in,out,YardPlanKind::FreePark,false);break;
    case YardTask::None: break;
    }
}

const char* YardSession::skip_cue(const YardSessionInput& in) const {
    const double from=choice_t_-s_.skip_before_s;
    if(in.job.job_flags_read && in.job.auto_park_used) return "auto_park_used (job flags)";
    if(auto_park_t_>=from) return "auto_park_used (job flags)";
    if(job_gone_t_>=from) return "the job is gone";
    if(trailer_jump_t_>=from) return "the trailer moved at once";
    if(delivered_t_>=from && delivered_auto_) return "auto.park.used";
    return nullptr;
}

std::optional<std::string> YardSession::delivered(const YardSessionInput& in) const {
    const std::string spot=in.job.job_flags_read && in.job.delivered_spot!=0?", delivered_spot "+std::to_string(in.job.delivered_spot):"";
    if(delivered_t_>=plan_t_) return std::string(delivered_auto_?"delivered (job.delivered, auto.park.used)":"delivered (job.delivered)")+spot;
    if(job_gone_t_>=plan_t_ || !(in.job.available && in.job.job)) return "the job is gone"+spot;
    if(delivered_spot_t_>=plan_t_) return "delivered (delivered_spot "+std::to_string(in.job.delivered_spot)+", no job.delivered yet)";
    return std::nullopt;
}

std::optional<std::array<double,2>> YardSession::marker_local(const YardSessionInput& in) const {
    if(!yard_ || !yard_->marker.valid) return std::nullopt;
    const double dx=yard_->marker.x-in.x_m,dy=yard_->marker.y-in.y_m,c=std::cos(in.yaw_rad),sn=std::sin(in.yaw_rad);
    return std::array<double,2>{dx*c+dy*sn,-dx*sn+dy*c};
}

bool YardSession::can_drive_to_marker(const YardSessionInput& in) const {
    return s_.marker_drive && task_==YardTask::Park && state_==YardSessionState::WaitChoice && yard_ && yard_->marker.valid &&
           coupled(in) && !marker_inside(in) && in.job.selected==kYardSelectedNone;
}

std::string YardSession::marker_refusal(const YardSessionInput& in) const {
    if(!s_.marker_drive) return "the drive to the marker is off: drive over the company's marker, Enter, choose a difficulty";
    if(!yard_ || !yard_->marker.valid) return "the yard file has no marker: drive over the company's marker, Enter, choose a difficulty";
    if(marker_inside(in)) return std::string("the company's marker is under the tractor")+(in.job.hud_read?" (HUD activation "+std::to_string(in.job.hud_activation)+")":"")+": press Enter, choose a difficulty";
    if(!coupled(in)) return "not coupled";
    return "choose the parking spot first: Enter on the company's marker under the tractor, then a difficulty";
}

void YardSession::at_marker(const YardSessionInput& in,YardSessionOutput& out) {
    const bool job=in.job.available && in.job.job;
    if(!job) {enter(YardSessionState::Idle,"the job is gone");task_=YardTask::None;return;}
    if(in.job.selected!=kYardSelectedNone) {choice_t_=t_;enter(YardSessionState::SkipCheck,std::string("chose ")+selected_name(in.job.selected));return;}
    const auto p=marker_local(in);
    const std::string where=p?"marker "+fmt((*p)[0])+" m ahead of base_link, "+fmt((*p)[1])+" m left ("+std::string(marker_inside(in)?"inside":"outside")+
                               " the tractor's box), source "+yard_->marker.source:"no marker";
    at_marker_info_={{"t",t_},{"ahead_m",p?nlohmann::json((*p)[0]):nlohmann::json(nullptr)},{"left_m",p?nlohmann::json((*p)[1]):nlohmann::json(nullptr)},
                     {"inside",marker_inside(in)},{"source",yard_ && yard_->marker.valid?yard_->marker.source:""},
                     {"activation",in.job.hud_read?nlohmann::json(in.job.hud_activation):nlohmann::json(nullptr)}};
    if(!in.job.hud_read) {
        judged_["marker"]={{"by","HUD unread: the human looks"},{"t",t_}};
        enter(YardSessionState::WaitChoice,"at the company's marker ("+where+"); the HUD activation is unread: press Enter, choose a difficulty");
        return;
    }
    if(in.job.hud_activation==kActivationJobDelivery) {
        judged_["marker"]={{"by","HUD activation 14"},{"t",t_}};
        if(s_.press_enter_at_marker && standing(in) && !pressed_enter_) {
            out.press_activate=true;pressed_enter_=true;
            log_.push_back("Yard: pressing Enter at the marker (HUD activation 14, standing; "+where+")");
            enter(YardSessionState::WaitChoice,"Enter pressed at the marker (activation 14): choose a difficulty");
        } else enter(YardSessionState::WaitChoice,"at the company's marker, HUD activation 14: press Enter, choose a difficulty ("+where+")");
        return;
    }
    if(t_-since_<s_.marker_wait_s) return;
    judged_["marker"]={{"by","HUD activation "+std::to_string(in.job.hud_activation)+", not 14, "+fmt(s_.marker_wait_s)+" s after stopping"},{"t",t_}};
    const std::string why="at the computed marker but the HUD activation is "+std::to_string(in.job.hud_activation)+" ("+activation_name(in.job.hud_activation)+
                          "), not 14 ("+where+")"+(yard_ && yard_->marker.source=="company_point"?"; the marker is the company point (no comp_off locator): it may not be where the game's is":"")+
                          ": drive over the company's marker yourself, Enter, choose a difficulty";
    log_.push_back("Yard park: "+why);
    enter(YardSessionState::WaitChoice,why);
}

bool YardSession::near_start(const YardStart& a,const YardStart& b) const {
    const control::RigState first{0,0,0,a.hitch_rad,a.following_hitches},second{0,0,0,b.hitch_rad,b.following_hitches};
    return std::hypot(a.x_m-b.x_m,a.y_m-b.y_m)<=s_.preplan_reuse_m && angle_diff(a.yaw_rad,b.yaw_rad)<=s_.preplan_reuse_rad &&
           std::abs(control::max_articulation_error(first,second,m_))<=s_.preplan_reuse_hitch_rad;
}

void YardSession::maybe_preplan(const YardSessionInput& in,YardSessionOutput& out) {
    if(!s_.preplan || task_!=YardTask::Park || !yard_ || preplan_id_!=0 || !coupled(in) || !in.chain_ready) return;
    const bool before_choice=state_==YardSessionState::WaitChoice || state_==YardSessionState::AtMarker ||
                             (state_==YardSessionState::Executing && plan_kind_==YardPlanKind::Marker);
    if(!before_choice || in.job.selected!=kYardSelectedNone) {preplan_queue_.clear();return;}
    if(!preplan_queue_.empty()) {next_preplan(in,out);return;}
    if(state_==YardSessionState::Executing || !standing(in) || t_-since_<s_.preplan_standing_s) return;
    const auto here=start_of(in);
    if(preplan_start_ && near_start(here,*preplan_start_)) return;   // planned from here already
    queue_preplans(in,here,"standing here");
    next_preplan(in,out);
}

void YardSession::queue_preplans(const YardSessionInput& in,const YardStart& from,const std::string& why) {
    preplan_queue_.clear();
    for(std::uint32_t sel=0;sel<4;++sel) if(in.job.spots[sel].valid && !(preplans_[sel].have && near_start(from,preplans_[sel].start))) preplan_queue_.push_back(sel);
    preplan_start_=from;
    if(!preplan_queue_.empty()) log_.push_back("Yard park: pre-planning "+std::to_string(preplan_queue_.size())+" spot(s) one at a time ("+why+")");
}

void YardSession::next_preplan(const YardSessionInput& in,YardSessionOutput& out) {
    if(preplan_id_!=0 || preplan_queue_.empty() || !preplan_start_) return;
    const auto sel=preplan_queue_.front();preplan_queue_.erase(preplan_queue_.begin());
    const auto from=*preplan_start_;
    YardPlanRequest r;
    r.plan_id=++plan_id_;r.kind=YardPlanKind::Park;r.replan=false;r.map=yard_;r.model=m_;r.preplan=true;
    r.grid=s_.grid;r.world=s_.world;r.world.job_trailers_on_load_spots=s_.assume_load_trailers;r.planner=s_.planner;
    r.start=from;
    const auto st=control::state_from_base(from.x_m,from.y_m,from.yaw_rad,from.hitch_rad,m_,from.following_hitches);
    rig_keep_free(st,true,r.extras);
    obstacles(in,true,r.extras);
    YardPlanCandidate c;
    if(!spot_candidate(in,sel,c,false)) return;
    r.candidates.push_back(c);
    preplan_id_=r.plan_id;preplan_sel_=sel;preplan_req_=r;
    out.preplan=std::move(r);
}

void YardSession::store_preplan(YardPlanResult r) {
    preplan_id_=0;
    for(auto& e:r.each) {
        if(e.selected>3) continue;
        auto& p=preplans_[e.selected];
        p.have=true;p.ok=e.ok;p.why=e.why;p.label=e.label;p.plan=std::move(e.plan);p.prepared=e.prepared;p.t=t_;p.ms=e.ms;
        p.start=preplan_req_.start;p.vehicles=preplan_req_.extras.blocked;
        log_.push_back("Yard park: pre-plan "+std::to_string(r.plan_id)+" ("+e.label+"): "+(e.ok?"ok, "+fmt(p.plan.length_m)+" m, "+std::to_string(p.plan.cusps)+
                       " change(s) of direction":e.why)+", "+fmt(e.ms/1000)+" s");
    }
    preplan_sel_=kYardSelectedNone;
}

void YardSession::keep_result(const YardPlanResult& r) {
    if(r.plan_id==0 || r.plan_id!=unfinished_id_) return;
    unfinished_id_=0;
    if(r.plan_id!=last_request_.plan_id || last_request_.candidates.size()!=1) return;
    const auto& c=last_request_.candidates.front();
    if(c.selected>3) return;
    auto& p=preplans_[c.selected];
    if(!near_start(last_request_.start,p.start)) p.prepared.reset();
    p.have=true;p.ok=r.ok;p.why=r.why;p.label=c.label;p.plan=r.plan;p.t=t_;p.ms=r.ms;p.start=last_request_.start;p.vehicles=last_request_.extras.blocked;
}

bool YardSession::same_vehicles(const std::vector<YardBox>& a,const std::vector<YardBox>& b) {
    return std::is_permutation(a.begin(),a.end(),b.begin(),b.end(),[](const YardBox& p,const YardBox& q) {
        return std::hypot(p.x-q.x,p.y-q.y)<.05 && angle_diff(p.yaw,q.yaw)<.01 && std::abs(p.ahead-q.ahead)<.05 && std::abs(p.half-q.half)<.05;
    });
}

std::string YardSession::spots_text(const YardSessionInput& in) const {
    std::string out;
    const auto here=start_of(in);
    for(std::uint32_t k=0;k<4;++k) {
        if(!in.job.spots[k].valid) continue;
        const auto& p=preplans_[k];
        const bool running=(preplan_id_!=0 && preplan_sel_==k) || std::find(preplan_queue_.begin(),preplan_queue_.end(),k)!=preplan_queue_.end();
        out+=(out.empty()?"":"; ")+std::string(selected_name(k))+" ";
        if(running) out+="calculating";
        else if(!p.have || !near_start(here,p.start)) out+="not calculated from here";
        else out+=p.ok?"has a path ("+fmt(p.plan.length_m)+" m, "+std::to_string(p.plan.cusps)+" changes of direction)":"no path found ("+p.why+")";
    }
    return out;
}

void YardSession::rig_keep_free(const control::RigState& st,bool trailer,YardWorldExtras& x) const {
    const auto base=control::base_pose(st,m_);
    x.keep_free.push_back({base.x,base.y,base.yaw,m_.front_m,m_.rear_m,m_.half_width_m});
    if(trailer) control::visit_trailers(st,m_,[&](std::size_t,const control::RigPose& k,const control::TrailerLink& link) {
        x.keep_free.push_back({k.x,k.y,k.yaw,link.front_m,link.rear_m,link.half_width_m});
        const auto& box=link.chassis;
        if(box.half_width_m>0) x.keep_free.push_back({k.x,k.y,k.yaw,box.front_m,box.rear_m,box.half_width_m});
        return true;
    });
}

std::array<double,3> YardSession::kingpin(const YardSessionInput& in) const {
    const double yaw=in.job.trailer_yaw;
    if(std::isfinite(in.kingpin_x_m) && std::isfinite(in.kingpin_y_m)) return {in.kingpin_x_m,in.kingpin_y_m,yaw};
    return {in.job.trailer_x+s_.kingpin_ahead_m*std::cos(yaw),in.job.trailer_y+s_.kingpin_ahead_m*std::sin(yaw),yaw};
}

std::optional<YardBox> YardSession::couple_box(const YardSessionInput& in) const {
    const auto k=kingpin(in);
    if(!std::isfinite(k[0]) || !std::isfinite(k[1]) || !std::isfinite(k[2])) return std::nullopt;
    const auto& chassis=m_.trailer_chassis;
    return YardBox{k[0],k[1],k[2],std::max(m_.trailer_front_m,chassis.front_m)+s_.couple_keep_free_ahead_m,
                   std::max(m_.trailer_rear_m,chassis.rear_m),std::max(m_.trailer_half_width_m,chassis.half_width_m)+s_.couple_keep_free_side_m};
}

std::optional<YardBox> YardSession::just_coupled(const YardSessionInput& in) {
    const bool now=coupled(in),was=prev_coupled_.value_or(now);
    prev_coupled_=now;
    if(!now || was) return std::nullopt;
    return couple_box(in);
}

std::optional<YardBox> YardSession::traffic_box(const YardSessionInput& in,const YardTrafficBox& b) const {
    if(std::hypot(b.x-in.x_m,b.y-in.y_m)>s_.traffic_radius_m) return std::nullopt;
    const bool parked=b.kind=="parked_vehicle" || b.kind=="parked_trailer";
    if(!parked && !(std::abs(b.speed_mps)<=s_.traffic_standing_mps)) return std::nullopt;
    if(!(b.length_m>0) || !(b.width_m>0)) return std::nullopt;
    return YardBox{b.x,b.y,b.yaw,b.length_m/2+s_.traffic_margin_m,b.length_m/2+s_.traffic_margin_m,b.width_m/2+s_.traffic_margin_m};
}

void YardSession::obstacles(const YardSessionInput& in,bool trailer,YardWorldExtras& x) const {
    rig_keep_free(rig_state(in),trailer,x);   // after the places the caller keeps free
    if(!trailer) if(const auto box=couple_box(in);box && task_==YardTask::Couple) x.keep_free.push_back(*box);
    for(const auto& b:in.traffic) {
        auto box=traffic_box(in,b);
        if(!box) continue;
        // Beside the rig already: as close as it stands.
        for(int k=0;k<2 && yard_detail::overlaps_any(*box,x.keep_free);++k) {box->ahead-=s_.traffic_margin_m/2;box->behind-=s_.traffic_margin_m/2;box->half-=s_.traffic_margin_m/2;}
        x.blocked.push_back(*box);
    }
    x.cells=in.lidar_cells;x.cell_m=in.lidar_cell_m;
}

void YardSession::request(const YardSessionInput& in,YardSessionOutput& out,YardPlanKind kind,bool replan) {
    YardPlanRequest r;
    if(replan) {
        r=last_request_;
        if(last_chosen_>=0 && std::size_t(last_chosen_)<r.candidates.size()) r.candidates={r.candidates[std::size_t(last_chosen_)]};
        for(auto& c:r.candidates) c.prepared.reset();   // the pre-plan's world had the rig elsewhere
        r.extras={};r.preplan=false;
    }
    r.plan_id=++plan_id_;r.kind=kind;r.replan=replan;r.map=yard_;r.model=m_;
    r.grid=s_.grid;r.world=s_.world;r.world.job_trailers_on_load_spots=s_.assume_load_trailers;r.planner=s_.planner;
    if(kind==YardPlanKind::Marker) {r.planner.time_limit_s=std::min(r.planner.time_limit_s,s_.marker_time_limit_s);r.planner.fine_time_s=std::min(r.planner.fine_time_s,r.planner.time_limit_s);}
    const bool trailer=with_trailer(in,kind);
    if(trailer && !in.chain_ready) {
        if(replan) out.trajectory=control::Trajectory{};
        enter(kind==YardPlanKind::Marker?YardSessionState::WaitChoice:YardSessionState::Failed,"waiting for the connected trailers' geometry and poses");
        return;
    }
    r.start=start_of(in);
    if(!trailer) {r.start.hitch_rad=0;r.start.following_hitches={};}
    if(trailer && !std::isfinite(in.hitch_rad)) log_.push_back("Yard: no hitch angle; planning from a straight rig");
    obstacles(in,trailer,r.extras);
    std::optional<YardPlanResult> ready;bool wait_preplan=false;
    if(!replan) {
        r.candidates.clear();
        std::string why;
        switch(kind) {
        case YardPlanKind::Couple: why=couple_candidate(in,r);break;
        case YardPlanKind::Park: why=park_candidate(in,r,ready,wait_preplan,out.refused);break;
        case YardPlanKind::Exit: why=exit_candidates(in,r);break;
        case YardPlanKind::Marker: why=marker_candidates(in,r);break;
        case YardPlanKind::FreePark: why=free_park_candidates(in,r);break;
        }
        if(!why.empty()) {
            if(kind==YardPlanKind::Marker) {enter(YardSessionState::WaitChoice,"cannot drive to the marker: "+why);return;}
            if(out.refused && state_==YardSessionState::Failed) log_.push_back("Yard park: "+why);
            enter(YardSessionState::Failed,why);return;
        }
    }
    if(kind==YardPlanKind::Park && !replan && unfinished_id_!=0 && unfinished_id_==last_request_.plan_id && last_request_.candidates.size()==1 &&
       last_request_.candidates.front().selected==in.job.selected && near_start(r.start,last_request_.start) && same_vehicles(r.extras.blocked,last_request_.extras.blocked)) {
        plan_kind_=kind;pending_id_=unfinished_id_;plan_t_=t_;
        plan_info_={{"id",pending_id_},{"kind",to_string(kind)},{"replan",false},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",1}};
        enter(YardSessionState::Planning,"the plan of "+r.candidates.front().label+" started before goes on");
        return;
    }
    if(wait_preplan) {   // the chosen spot's pre-plan runs from where the truck stands: its result is the plan
        plan_kind_=kind;pending_id_=preplan_id_;plan_t_=t_;last_request_=preplan_req_;
        plan_info_={{"id",preplan_id_},{"kind",to_string(kind)},{"replan",false},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",1},{"from_preplan","running"}};
        enter(YardSessionState::Planning,"waiting for the pre-plan of "+r.candidates.front().label);
        return;
    }
    plan_kind_=kind;pending_id_=r.plan_id;plan_t_=t_;
    plan_info_={{"id",r.plan_id},{"kind",to_string(kind)},{"replan",replan},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",int(r.candidates.size())}};
    last_request_=r;
    enter(replan?YardSessionState::Replanning:YardSessionState::Planning,std::string("planning ")+to_string(kind)+(replan?" again":""));
    if(ready) {   // the pre-plan's trajectory (the truck stands where it was planned from)
        ready->plan_id=r.plan_id;ready->plan.trajectory.plan_id=r.plan_id;
        plan_info_["from_preplan"]=true;
        result_=std::move(*ready);
        return;
    }
    if(kind==YardPlanKind::Park && !r.candidates.empty() && r.candidates.front().prepared) plan_info_["guides_from_preplan"]=true;
    if(kind==YardPlanKind::Park && !replan) unfinished_id_=r.plan_id;
    out.plan=std::move(r);
}

std::string YardSession::couple_candidate(const YardSessionInput& in,YardPlanRequest& r) {
    if(!std::isfinite(in.job.trailer_x) || !std::isfinite(in.job.trailer_yaw)) return "the trailer's pose is unknown";
    const auto k=kingpin(in);
    const double ux=std::cos(k[2]),uy=std::sin(k[2]);
    YardPlanCandidate c;
    c.goal={YardMode::Couple,k[0],k[1],k[2]};
    c.world_target.depot=YardDepot::Load;c.world_target.x=k[0]-m_.trailer_rear_m*ux;c.world_target.y=k[1]-m_.trailer_rear_m*uy;c.world_target.yaw=k[2];
    c.label="kingpin";
    r.candidates.push_back(c);
    target_={{"kind","kingpin"},{"x",k[0]},{"y",k[1]},{"yaw",k[2]},{"label","the job's trailer"}};
    return {};
}

const YardSpot* YardSession::c6_spot(const YardJobSpot& js) const {
    for(const auto& sp:yard_->spots)
        if(std::hypot(sp.x-js.x,sp.y-js.y)<=s_.same_spot_m && std::abs(std::remainder(sp.yaw-js.yaw,2*std::numbers::pi))<=s_.same_spot_rad) return &sp;
    return nullptr;
}

bool YardSession::spot_candidate(const YardSessionInput& in,std::uint32_t sel,YardPlanCandidate& c,bool say) {
    if(sel>3 || !in.job.spots[sel].valid) return false;
    const auto& js=in.job.spots[sel];
    c.goal={YardMode::Park,js.x,js.y,js.yaw};
    const YardSpot* match=c6_spot(js);
    if(match) c.world_target=*match;
    else {
        c.world_target.x=js.x;c.world_target.y=js.y;c.world_target.yaw=js.yaw;c.world_target.difficulty=selected_name(sel);
        if(say) log_.push_back("Yard: the chosen spot is not in the yard file; planning to the job's spot");
    }
    c.label=std::string("spot ")+(match?std::to_string(match->index):"?")+" "+selected_name(sel);
    c.tol_long_m=c.tol_lat_m=s_.park_target_m;c.tol_yaw_rad=s_.park_target_rad;
    c.selected=sel;
    return true;
}

std::string YardSession::park_candidate(const YardSessionInput& in,YardPlanRequest& r,std::optional<YardPlanResult>& ready,bool& wait,bool& refused) {
    const auto sel=in.job.selected;
    if(sel>3) return "no spot chosen";
    const auto& js=in.job.spots[sel];
    if(!js.valid) return std::string("the chosen spot (")+selected_name(sel)+") is not valid";
    YardPlanCandidate c;
    spot_candidate(in,sel,c,true);
    const YardSpot* match=c6_spot(js);
    target_={{"kind","spot"},{"x",js.x},{"y",js.y},{"yaw",js.yaw},{"selected",selected_name(sel)},{"spot",match?nlohmann::json(match->index):nlohmann::json(nullptr)},
             {"difficulty",match?match->difficulty:selected_name(sel)},{"label",c.label}};
    // The pre-plan of this spot.
    preplan_queue_.clear();
    const auto& p=preplans_[sel];
    if(preplan_id_!=0 && preplan_sel_==sel && near_start(r.start,preplan_req_.start)) {
        wait=true;
        log_.push_back("Yard park: the pre-plan of "+c.label+" is running from where the truck stands: waiting for it");
    } else if(p.have) {
        const double d=std::hypot(r.start.x_m-p.start.x_m,r.start.y_m-p.start.y_m);
        const bool same=near_start(r.start,p.start);
        if(!p.ok && same && same_vehicles(r.extras.blocked,p.vehicles)) {
            refused=true;
            return "no path found to "+c.label+" from where the truck stands ("+p.why+", calculated "+fmt(t_-p.t)+" s ago in "+fmt(p.ms/1000)+" s): move the truck or choose another spot; "+spots_text(in);
        }
        if(p.ok && same) {
            YardPlanResult res;res.ok=true;res.chosen=0;res.label=c.label;res.plan=p.plan;res.ms=0;
            res.notes.push_back(c.label+": the pre-plan of "+fmt(t_-p.t)+" s ago ("+fmt(p.ms)+" ms then), the truck "+fmt(d)+" m from its start");
            if(std::isfinite(c.tol_long_m)) res.plan.trajectory.tol_long_m=c.tol_long_m;
            if(std::isfinite(c.tol_lat_m)) res.plan.trajectory.tol_lat_m=c.tol_lat_m;
            if(std::isfinite(c.tol_yaw_rad)) res.plan.trajectory.tol_yaw_rad=c.tol_yaw_rad;
            ready=std::move(res);
            log_.push_back("Yard park: the pre-plan of "+c.label+" is used (the truck "+fmt(d)+" m from where it was planned)");
        } else if(p.prepared && d<=s_.preplan_guides_m) {
            c.prepared=p.prepared;
            log_.push_back("Yard park: planning "+c.label+" on the pre-plan's world and guides (the truck "+fmt(d)+" m from its start"+(p.ok?"":"; the pre-plan failed: "+p.why)+")");
        }
    }
    r.candidates.push_back(c);
    return {};
}

static YardGoal goal_at_base(const control::RigModel& model,const YardPlannerSettings& settings,bool trailer,double x,double y,double yaw) {
    const double back=trailer?model.park_ref_behind_base_m():model.fifth_wheel_behind_base_m()+settings.couple_fifth_wheel_ahead_m;
    return {trailer?YardMode::Park:YardMode::Couple,x-back*std::cos(yaw),y-back*std::sin(yaw),control::wrap_angle(yaw)};
}

std::string YardSession::exit_candidates(const YardSessionInput& in,YardPlanRequest& r) {
    using namespace yard_session_detail;
    const bool trailer=coupled(in);
    const auto add=[&](double bx,double by,double yaw,const std::string& label,const std::string& lane,bool on_route,double width) {
        YardPlanCandidate c;
        c.goal=goal_at_base(m_,s_.planner,trailer,bx,by,yaw);
        c.world_target.x=c.goal.x_m;c.world_target.y=c.goal.y_m;c.world_target.yaw=c.goal.yaw_rad;
        c.clear_target=false;c.on_route=on_route;c.label=label;c.lane=lane;
        c.tol_long_m=s_.exit_tol_long_m;c.tol_yaw_rad=s_.exit_tol_yaw_rad;
        c.tol_lat_m=std::max(.2,std::min(s_.exit_tol_lat_m,width/2-.5));
        r.candidates.push_back(c);
    };
    for(std::size_t e=0;e<yard_->entrances.size();++e) {
        for(const auto& l:yard_->entrances[e].lanes_out) {
            if(l.pts.size()<2) continue;
            const double len=polyline_length(l.pts);
            double yaw=0;
            const double s=point_on(l.pts,std::min(std::clamp(s_.exit_distance_m,s_.exit_min_m,s_.exit_max_m),len),yaw);   // a branch shorter than that: its end
            const auto p=point_at(l.pts,s);
            bool on_route=std::find(in.route.lane_ids.begin(),in.route.lane_ids.end(),l.lane)!=in.route.lane_ids.end();
            if(!on_route && in.route.polyline.size()>=1) on_route=distance_to(in.route.polyline,p[0],p[1])<=s_.route_near_m;
            add(p[0],p[1],yaw,"lane "+l.lane+" (entrance "+std::to_string(e)+")",l.lane,on_route,l.width_m);
        }
    }
    if(yard_->kind!="company") {
        if(r.candidates.empty()) return "the service site has no outgoing lane";
        r.first_ok=true;
    }
    if(r.candidates.empty()) {
        for(std::size_t e=0;e<yard_->entrances.size();++e) {
            const auto& en=yard_->entrances[e];
            const double ux=std::cos(en.yaw_in),uy=std::sin(en.yaw_in);
            add(en.x-s_.exit_fallback_m*ux,en.y-s_.exit_fallback_m*uy,en.yaw_in+std::numbers::pi,"entrance "+std::to_string(e)+" axis (no lanes_out)","",false,3.5);
        }
        if(!r.candidates.empty()) log_.push_back("Yard: the yard file has no lanes_out; leaving along the entrance axis");
    }
    if(r.candidates.empty()) return "the yard has no entrance";
    std::size_t on_route=0;for(const auto& c:r.candidates) on_route+=c.on_route?1:0;
    target_={{"kind",r.candidates.front().lane.empty()?"entrance_axis":"lane"},{"candidates",r.candidates.size()},{"on_route",on_route}};
    return {};
}

std::string YardSession::free_park_candidates(const YardSessionInput& in,YardPlanRequest& r) {
    const auto rank=[](const std::string& d) {return d=="easy"?0:d=="medium"?1:d=="hard"?2:d=="rigid"?3:1;};
    struct Ranked {YardSpot spot;double distance,cost;std::string taken;};
    const bool service=yard_->kind!="company";
    const bool trailer=coupled(in);
    std::vector<Ranked> spots;
    for(const auto& marker:yard_->spots) {
        if(marker.depot!=(service?YardDepot::Service:YardDepot::Unload)) continue;
        const auto sp=service_base(marker,yard_->kind,m_,trailer);
        const double length=std::isfinite(sp.trailer_length_m)?sp.trailer_length_m:s_.world.trailer_length_m;
        const YardBox box=service?YardBox{sp.x,sp.y,sp.yaw,m_.front_m,trailer?m_.trailer_rear_behind_base_m():m_.rear_m,m_.half_width_m}
                                 :YardBox{sp.x,sp.y,sp.yaw,length,0,s_.world.trailer_half_width_m};
        Ranked q{sp,std::hypot(sp.x-in.x_m,sp.y-in.y_m),0,{}};
        q.cost=q.distance+s_.free_park_difficulty_m*rank(sp.difficulty);
        for(const auto& b:in.traffic) {
            const auto tb=traffic_box(in,b);
            if(!tb || yard_box_overlap(box,*tb)<=0) continue;
            q.taken=(b.kind.empty()?std::string("a standing vehicle"):"a "+b.kind)+" (id "+std::to_string(b.id)+") in it";
            break;
        }
        if(q.taken.empty()) {
            const auto cells=std::count_if(in.lidar_cells.begin(),in.lidar_cells.end(),[&](const YardXy& c) {return yard_detail::inside_box(box,c[0],c[1]);});
            if(cells>=s_.free_park_min_cells) q.taken=std::to_string(cells)+" LiDAR obstacle cells in it";
        }
        spots.push_back(q);
    }
    if(spots.empty()) return service?"no service position":"the yard file has no Unload spot";
    std::stable_sort(spots.begin(),spots.end(),[](const Ranked& a,const Ranked& b) {return a.cost<b.cost;});
    const auto name=[](const YardSpot& sp,double d) {return "spot "+std::to_string(sp.index)+" "+(sp.difficulty.empty()?std::string("unrated"):sp.difficulty)+" ("+fmt(d)+" m)";};
    free_skipped_.clear();
    nlohmann::json listed=nlohmann::json::array();
    for(const auto& q:spots) {
        if(!q.taken.empty()) {
            if(r.candidates.empty()) free_skipped_.push_back(name(q.spot,q.distance)+": "+q.taken);
            continue;
        }
        if(int(r.candidates.size())>=s_.free_park_candidates) continue;
        const auto& sp=q.spot;
        const double ux=std::cos(sp.yaw),uy=std::sin(sp.yaw);
        YardPlanCandidate c;
        if(service) {
            c.clear_target=false;
            c.goal=goal_at_base(m_,s_.planner,trailer,sp.x,sp.y,sp.yaw);
            c.goal.tractor=TractorTarget{sp.x,sp.y,s_.park_accept_m,s_.park_accept_rad};
        } else if(trailer) {
            c.goal={YardMode::Park,sp.x,sp.y,sp.yaw};
            c.tol_long_m=c.tol_lat_m=s_.park_target_m;c.tol_yaw_rad=s_.park_target_rad;
        } else {
            const double a=m_.rear_m-m_.fifth_wheel_behind_base_m()-s_.planner.couple_fifth_wheel_ahead_m;
            c.goal={YardMode::Couple,sp.x+a*ux,sp.y+a*uy,sp.yaw};
        }
        c.world_target=sp;c.label=name(sp,q.distance);
        r.candidates.push_back(c);
        listed.push_back(c.label);
    }
    if(r.candidates.empty()) {
        std::string why="no free spot:";
        for(const auto& q:spots) why+=" "+name(q.spot,q.distance)+": "+q.taken+";";
        why.pop_back();
        return why;
    }
    r.first_ok=true;
    std::string line="Yard free park ("+std::string(trailer?"the rig":"the tractor alone")+"): planning in order "+listed[0].get<std::string>();
    for(std::size_t k=1;k<listed.size();++k) line+=", "+listed[k].get<std::string>();
    if(!free_skipped_.empty()) {line+="; ranked before them but taken:";for(const auto& s:free_skipped_) line+=" "+s+";";line.pop_back();}
    log_.push_back(line);
    target_={{"kind","free_spot"},{"coupled",trailer},{"candidates",listed},{"skipped",free_skipped_}};
    return {};
}

std::optional<std::array<double,2>> YardSession::free_spot_error(const YardSessionInput& in) const {
    if(!free_spot_) return std::nullopt;
    const auto& sp=*free_spot_;
    if(yard_->kind!="company")
        return std::array<double,2>{std::hypot(in.x_m-sp.x,in.y_m-sp.y),control::wrap_angle(in.yaw_rad-sp.yaw)};
    if(coupled(in)) {
        if(!in.chain_ready) return std::nullopt;
        const auto p=in.park_point?*in.park_point:control::park_point_pose(rig_state(in),m_);
        double yaw=control::wrap_angle(p.yaw-sp.yaw);
        for(const double y:in.trailer_yaws) if(std::isfinite(y) && std::abs(control::wrap_angle(y-sp.yaw))>std::abs(yaw)) yaw=control::wrap_angle(y-sp.yaw);
        return std::array<double,2>{std::hypot(p.x-sp.x,p.y-sp.y),yaw};
    }
    const double rx=in.x_m-m_.rear_m*std::cos(in.yaw_rad),ry=in.y_m-m_.rear_m*std::sin(in.yaw_rad);
    return std::array<double,2>{std::hypot(rx-sp.x,ry-sp.y),control::wrap_angle(in.yaw_rad-sp.yaw)};
}

std::string YardSession::marker_candidates(const YardSessionInput& in,YardPlanRequest& r) {
    if(!yard_ || !yard_->marker.valid) return "the yard file has no marker";
    const double mx=yard_->marker.x,my=yard_->marker.y;
    const double toward=std::atan2(my-in.y_m,mx-in.x_m);
    std::vector<std::pair<double,std::string>> yaws{{toward,"toward the marker"},{in.yaw_rad,"the truck's heading"}};
    double best=s_.marker_road_m,road=kYardNaN;
    for(const auto& line:yard_->yard_roads) for(std::size_t k=0;k+1<line.size();++k) {
        const double dx=line[k+1][0]-line[k][0],dy=line[k+1][1]-line[k][1],l2=dx*dx+dy*dy;
        if(!(l2>0)) continue;
        const double t=std::clamp(((mx-line[k][0])*dx+(my-line[k][1])*dy)/l2,0.0,1.0);
        const double d=std::hypot(mx-line[k][0]-t*dx,my-line[k][1]-t*dy);
        if(d<best) {best=d;road=std::atan2(dy,dx);}
    }
    if(std::isfinite(road)) {
        if(angle_diff(road,toward)>std::numbers::pi/2) road+=std::numbers::pi;
        yaws.push_back({road,"along the yard road"});
    }
    const double mid=(m_.front_m-m_.rear_m)/2,back=m_.park_ref_behind_base_m();
    for(std::size_t k=0;k<yaws.size();++k) {
        const double yaw=control::wrap_angle(yaws[k].first);
        bool same=false;
        for(std::size_t q=0;q<k;++q) if(angle_diff(yaw,yaws[q].first)<10*std::numbers::pi/180) same=true;
        if(same) continue;
        const double ux=std::cos(yaw),uy=std::sin(yaw);
        const double bx=mx-mid*ux,by=my-mid*uy;
        YardPlanCandidate c;
        c.goal={YardMode::Park,bx-back*ux,by-back*uy,yaw};
        c.world_target.x=c.goal.x_m;c.world_target.y=c.goal.y_m;c.world_target.yaw=yaw;
        c.clear_target=false;c.label="marker ("+yaws[k].second+")";
        r.candidates.push_back(c);
    }
    ++marker_tries_;pressed_enter_=false;
    target_={{"kind","marker"},{"x",mx},{"y",my},{"source",yard_->marker.source},{"candidates",r.candidates.size()}};
    return {};
}

void YardSession::take_free_spot(const YardPlanResult& r) {
    if(plan_kind_!=YardPlanKind::FreePark || r.chosen<0 || std::size_t(r.chosen)>=last_request_.candidates.size()) return;
    const auto& c=last_request_.candidates[std::size_t(r.chosen)];
    free_spot_=c.world_target;
    std::string line="Yard free park: "+c.label+" chosen";
    if(!free_skipped_.empty()) {line+="; taken before it:";for(const auto& s:free_skipped_) line+=" "+s+";";line.pop_back();}
    if(r.chosen>0) {line+="; no plan before it:";for(int k=0;k<r.chosen && std::size_t(k)<r.notes.size();++k) line+=" "+r.notes[std::size_t(k)]+";";line.pop_back();}
    log_.push_back(line);
    target_["label"]=c.label;target_["spot"]=c.world_target.index;target_["difficulty"]=c.world_target.difficulty;
    target_["x"]=c.world_target.x;target_["y"]=c.world_target.y;target_["yaw"]=c.world_target.yaw;
}

void YardSession::take_result(const YardPlanResult& r,const YardSessionInput& in,YardSessionOutput& out) {
    if(detour_ && r.plan_id==detour_->plan_id) {take_detour(r,in,out);return;}
    keep_result(r);
    if(r.plan_id!=pending_id_ || pending_id_==0) {log_.push_back("Yard: plan "+std::to_string(r.plan_id)+" ignored (not the pending one)");return;}
    pending_id_=0;
    const bool replan=state_==YardSessionState::Replanning;
    if(m_!=last_request_.model || (plan_kind_!=YardPlanKind::Couple && coupled(in) && !in.chain_ready)) {
        request(in,out,plan_kind_,replan);
        return;
    }
    plan_info_["ok"]=r.ok;plan_info_["ms"]=r.ms;plan_info_["why"]=r.why;plan_info_["label"]=r.label;plan_info_["notes"]=r.notes;
    plan_info_["stage"]=r.plan.stage;plan_info_["cusps"]=r.plan.cusps;plan_info_["length_m"]=r.plan.length_m;plan_info_["search_ms"]=r.plan.ms;
    if(!r.ok) {
        if(replan) out.trajectory=control::Trajectory{};   // the maneuver waits standing: stop it, parking brake
        if(plan_kind_==YardPlanKind::Marker) {
            enter(YardSessionState::WaitChoice,"no plan to the company's marker ("+r.why+(yard_ && yard_->marker.source=="company_point"?"; the marker is the company point":"")+
                  "): drive over it yourself, Enter, choose a difficulty");
            return;
        }
        std::string why=r.why;
        if(plan_kind_==YardPlanKind::FreePark && !r.notes.empty()) {why.clear();for(const auto& n:r.notes) why+=(why.empty()?"":"; ")+n;}
        enter(YardSessionState::Failed,std::string("plan ")+to_string(plan_kind_)+" failed: "+why);
        return;
    }
    last_chosen_=r.chosen;
    if(r.chosen>=0 && std::size_t(r.chosen)<last_request_.candidates.size()) driven_goal_=last_request_.candidates[std::size_t(r.chosen)];
    take_free_spot(r);
    if(r.chosen>=0 && std::size_t(r.chosen)<last_request_.candidates.size() && (plan_kind_==YardPlanKind::Exit || plan_kind_==YardPlanKind::Marker)) {
        const auto& c=last_request_.candidates[std::size_t(r.chosen)];
        target_["label"]=c.label;target_["lane"]=c.lane;target_["on_route"]=c.on_route;
        if(plan_kind_==YardPlanKind::Exit) {target_["x"]=c.goal.x_m;target_["y"]=c.goal.y_m;target_["yaw"]=c.goal.yaw_rad;}
        else {target_["goal_x"]=c.goal.x_m;target_["goal_y"]=c.goal.y_m;target_["goal_yaw"]=c.goal.yaw_rad;}
    }
    active_plan_id_=r.plan_id;
    auto traj=r.plan.trajectory;traj.plan_id=r.plan_id;traj.stamp_s=t_;
    // The marker drive: pre-plan the spots from where it ends (its last point) while it drives.
    if(plan_kind_==YardPlanKind::Marker && s_.preplan && !traj.points.empty()) {
        const auto& e=traj.points.back();
        queue_preplans(in,{e.x_m,e.y_m,e.yaw_rad,std::isfinite(e.hitch_rad)?e.hitch_rad:0.0,std::isfinite(e.steer_wheel_rad)?e.steer_wheel_rad:0.0,e.following_hitches},"from the marker drive's end, while it drives");
    }
    drive(traj,in.lidar_cell_m);
    out.trajectory=std::move(traj);
    enter(YardSessionState::Executing,std::string("driving the ")+to_string(plan_kind_)+" plan "+std::to_string(r.plan_id)+" ("+r.label+")");
}

void YardSession::drive(control::Trajectory t,double cell_m) {
    sweep_.emplace(t,m_,cell_m,.1);
    active_plan_id_=t.plan_id;driven_=std::move(t);
    detour_.reset();path_blocked_=false;stuck_since_=-1;detour_why_.clear();
}

void YardSession::watch_path(const YardSessionInput& in,YardSessionOutput& out) {
    using M=control::ManeuverState;
    const auto& rep=in.maneuver;
    const auto& pts=driven_.points;
    path_info_=nullptr;
    if(!sweep_ || rep.plan_id!=driven_.plan_id || pts.empty() || (rep.state!=M::Prepare && rep.state!=M::Follow && rep.state!=M::Shift)) return;
    out.driven_plan=driven_.plan_id;
    const std::size_t now=std::min(rep.point,pts.size()-1);
    const auto back_from=[&](std::size_t k,double d) {const double s=pts[k].s_m-d;while(k>now && pts[k].s_m>s) --k;return k;};
    const auto on_from=[&](std::size_t k,double d) {const double s=pts[k].s_m+d;while(k+1<pts.size() && pts[k].s_m<s) ++k;return k;};

    YardWorldExtras x;obstacles(in,with_trailer(in,plan_kind_),x);
    auto world=last_request_.world;world.clear_target=driven_goal_.clear_target;
    std::string what="LiDAR obstacle";
    auto contact=sweep_->cells(blocking_cells(driven_goal_.world_target,plan_kind_==YardPlanKind::Couple,world,x),now);
    // Boxes hold a planning margin of their own; the way keeps clear of them by more than this.
    const double inside=s_.traffic_margin_m/2;
    for(auto b:x.blocked) {
        if(yard_detail::overlaps_any(b,x.keep_free)) continue;
        b.ahead-=inside;b.behind-=inside;b.half-=inside;
        const auto c=sweep_->box(b,now,contact?contact->point:pts.size()-1);
        if(c && (!contact || c->point<contact->point)) {contact=c;what="standing vehicle";}
    }
    // Moving traffic: wait for it to pass.
    std::optional<YardContact> crossing;
    const std::size_t soon=on_from(now,s_.planner.v_forward_mps*s_.crossing_s+s_.stop_gap_m);
    for(const auto& b:in.traffic) {
        if(traffic_box(in,b) || !(b.length_m>0) || !(b.width_m>0) || !std::isfinite(b.speed_mps) || std::hypot(b.x-in.x_m,b.y-in.y_m)>s_.traffic_radius_m) continue;
        for(double t=0;t<=s_.crossing_s;t+=.5) {
            const double d=b.speed_mps*t;
            const auto c=sweep_->box({b.x+d*std::cos(b.yaw),b.y+d*std::sin(b.yaw),b.yaw,b.length_m/2+s_.traffic_margin_m,b.length_m/2+s_.traffic_margin_m,b.width_m/2+s_.traffic_margin_m},now,soon);
            if(c && (!crossing || c->point<crossing->point)) crossing=c;
        }
    }

    if(contact && !path_blocked_) {
        path_blocked_=true;
        log_.push_back("Yard "+std::string(to_string(task_))+": a "+what+" on the way "+fmt(pts[contact->point].s_m-pts[now].s_m)+" m on");
    } else if(!contact && path_blocked_) {
        path_blocked_=false;stuck_since_=-1;detour_.reset();
        log_.push_back("Yard "+std::string(to_string(task_))+": the way is clear again");
        reason_="driving the "+std::string(to_string(plan_kind_))+" plan "+std::to_string(driven_.plan_id);
    }
    if(contact) {
        const std::size_t stop=back_from(contact->point,s_.stop_gap_m);
        out.stop_point=stop;
        if(detour_) out.stop_point=std::min(stop,detour_->hold);
        else if(t_-detour_t_>=s_.replan_every_s) {
            // The segment's end is as far as a plan can start: the direction is chosen there.
            std::size_t end=now;while(end+1<pts.size() && pts[end+1].direction==pts[now].direction) ++end;
            const double v=std::abs(in.speed_mps),reach=pts[std::min(stop,end)].s_m-pts[now].s_m;
            const double need=braking_distance_m(v,s_.planner.a_stop_mps2)+control::YardFollowSettings{}.stop_lead_s*v+.2;
            if(stop>now && reach>=need) plan_around(in,out,std::min({stop,end,on_from(now,v*s_.plan_ahead_s+s_.stop_gap_m)}));
            else if(standing(in)) plan_around(in,out,std::nullopt);
            else out.stop_point=now;
            if(detour_) out.stop_point=std::min(stop,detour_->hold);
        }
        const bool stuck=standing(in) && *out.stop_point<=on_from(now,.2);
        if(!stuck) stuck_since_=-1;
        else if(stuck_since_<0) stuck_since_=t_;
        reason_="a "+what+" on the way "+fmt(pts[contact->point].s_m-pts[now].s_m)+" m on: "+(detour_?"planning around it":detour_why_.empty()?"stopping":"no way around it yet ("+detour_why_+")");
        if(stuck && !detour_ && t_-stuck_since_>s_.blocked_wait_s) {
            cancel(in,out,YardSessionState::Failed,"blocked by a "+what+", no way around it: "+detour_why_);
            return;
        }
    }
    if(crossing) {
        const auto stop=back_from(crossing->point,s_.stop_gap_m);
        out.stop_point=out.stop_point?std::min(*out.stop_point,stop):stop;
        if(!contact) reason_="waiting for a vehicle to pass "+fmt(pts[crossing->point].s_m-pts[now].s_m)+" m on";
    } else if(!contact && reason_.rfind("waiting for a vehicle",0)==0) reason_="driving the "+std::string(to_string(plan_kind_))+" plan "+std::to_string(driven_.plan_id);
    using json=nlohmann::json;
    const auto at=[&](const std::optional<YardContact>& c) {return c?json{{"x",c->x},{"y",c->y},{"distance_m",pts[c->point].s_m-pts[now].s_m}}:json(nullptr);};
    path_info_={{"blocked",at(contact)},{"by",contact?json(what):json(nullptr)},{"crossing",at(crossing)},{"planning",detour_.has_value()},
                {"stop_m",out.stop_point?json(std::max(0.,pts[*out.stop_point].s_m-pts[now].s_m)):json(nullptr)}};
}

void YardSession::plan_around(const YardSessionInput& in,YardSessionOutput& out,std::optional<std::size_t> at) {
    const bool trailer=with_trailer(in,plan_kind_);
    if(trailer && !in.chain_ready) {detour_why_="waiting for the connected trailers' geometry and poses";return;}
    YardPlanRequest r=last_request_;
    r.plan_id=++plan_id_;r.kind=plan_kind_;r.replan=true;r.preplan=false;r.first_ok=false;r.map=yard_;r.model=m_;
    r.candidates={driven_goal_};r.candidates.front().prepared.reset();
    if(plan_kind_==YardPlanKind::FreePark) {   // the other free spots, when this one turns out taken
        const auto target=target_;
        YardPlanRequest others=r;others.candidates.clear();
        if(free_park_candidates(in,others).empty())
            for(const auto& c:others.candidates) if(c.world_target.index!=driven_goal_.world_target.index) r.candidates.push_back(c);
        target_=target;r.first_ok=true;
    }
    r.extras={};
    if(at) {
        const auto& p=driven_.points[*at];
        r.start={p.x_m,p.y_m,p.yaw_rad,trailer?p.hitch_rad:0.0,p.steer_wheel_rad,trailer?p.following_hitches:control::FollowingHitches{},p.direction};
        rig_keep_free(control::state_from_base(p.x_m,p.y_m,p.yaw_rad,r.start.hitch_rad,m_,r.start.following_hitches),trailer,r.extras);
    } else {
        r.start=start_of(in);
        if(!trailer) {r.start.hitch_rad=0;r.start.following_hitches={};}
    }
    obstacles(in,trailer,r.extras);
    detour_=Detour{r.plan_id,at,at?*at:std::min(in.maneuver.point,driven_.points.size()-1)};
    detour_t_=t_;last_request_=r;last_chosen_=0;
    plan_info_={{"id",r.plan_id},{"kind",to_string(plan_kind_)},{"replan",true},{"ok",nullptr},{"ms",nullptr},{"why",""},{"candidates",1}};
    out.plan=std::move(r);
}

void YardSession::take_detour(const YardPlanResult& r,const YardSessionInput& in,YardSessionOutput& out) {
    const auto d=*detour_;detour_.reset();detour_t_=t_;
    if(state_!=YardSessionState::Executing || in.maneuver.plan_id!=driven_.plan_id || m_!=last_request_.model) return;
    plan_info_["ok"]=r.ok;plan_info_["ms"]=r.ms;plan_info_["why"]=r.why;plan_info_["label"]=r.label;plan_info_["notes"]=r.notes;
    plan_info_["stage"]=r.plan.stage;plan_info_["cusps"]=r.plan.cusps;plan_info_["length_m"]=r.plan.length_m;plan_info_["search_ms"]=r.plan.ms;
    if(!r.ok) {
        if(detour_why_!=r.why) log_.push_back("Yard "+std::string(to_string(task_))+": no plan around it: "+r.why);
        detour_why_=r.why;return;
    }
    if(r.chosen>0 && std::size_t(r.chosen)<last_request_.candidates.size()) {driven_goal_=last_request_.candidates[std::size_t(r.chosen)];take_free_spot(r);}
    auto t=r.plan.trajectory;t.stamp_s=t_;
    if(d.at) {
        const auto& pts=driven_.points;
        std::size_t from=std::min(in.maneuver.point,*d.at);
        for(int k=0;k<5 && from>0 && pts[from-1].direction==pts[*d.at].direction;++k) --from;
        t=control::join(driven_,from,*d.at,std::move(t));
    }
    t.plan_id=r.plan_id;
    log_.push_back("Yard "+std::string(to_string(task_))+": plan "+std::to_string(r.plan_id)+(d.at?" goes on from the driven one":" from where the truck stands")+", "+
                   fmt(t.points.back().s_m)+" m, "+std::to_string(r.plan.cusps)+" change(s) of direction, "+fmt(r.ms/1000)+" s");
    drive(t,in.lidar_cell_m);
    out.take_over=d.at.has_value();out.trajectory=std::move(t);
    reason_="driving the "+std::string(to_string(plan_kind_))+" plan "+std::to_string(r.plan_id)+" (around an obstacle)";
}

void YardSession::track_maneuver(const YardSessionInput& in,YardSessionOutput& out) {
    if(state_!=YardSessionState::Executing && state_!=YardSessionState::Uncoupling) return;
    const auto& rep=in.maneuver;
    if(rep.plan_id!=active_plan_id_ || active_plan_id_==0) return;
    exec_=control::to_json(rep);
    if(state_==YardSessionState::Uncoupling) {
        if(rep.state==control::ManeuverState::Done && rep.uncoupled)
            enter(YardSessionState::WaitDelivery,std::string("dropped in the spot: waiting for job.delivered (the drop's end by ")+
                  (in.job.coupling_read?"the coupling state":"trailer.0.connected")+")");
        // The delivery decides: the maneuver not seeing the trailer come off still waits for it.
        else if(rep.state==control::ManeuverState::Failed) enter(YardSessionState::WaitDelivery,"the drop not seen ("+rep.reason+"): waiting for job.delivered");
        else if(rep.state==control::ManeuverState::Aborted) enter(YardSessionState::Aborted,rep.reason);
        return;
    }
    const bool marker=plan_kind_==YardPlanKind::Marker;
    switch(rep.state) {
    case control::ManeuverState::ReplanWait:
        if(rep.replan) request(in,out,plan_kind_,true);
        break;
    case control::ManeuverState::Done:
        maneuver_done(in,out);
        break;
    case control::ManeuverState::Failed:
        if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker failed ("+rep.reason+"): drive over it yourself, Enter, choose a difficulty");
        else enter(YardSessionState::Failed,"the maneuver failed: "+rep.reason);
        break;
    case control::ManeuverState::Aborted:
        if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker stopped ("+rep.reason+")");
        else enter(YardSessionState::Aborted,rep.reason);
        break;
    case control::ManeuverState::Cancelled:
        if(marker) enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+rep.reason+")");
        else enter(YardSessionState::Cancelled,rep.reason);
        break;
    default:
        break;
    }
}

void YardSession::maneuver_done(const YardSessionInput& in,YardSessionOutput& out) {
    switch(plan_kind_) {
    case YardPlanKind::Couple:
        if(!coupled(in)) {enter(YardSessionState::Failed,"the maneuver ended but the trailer is not coupled");return;}
        judged_["couple"]={{"by",in.job.coupling_read?"coupling state "+std::string(coupling_name(in.job.coupling_state))+" and trailer.0.connected":"trailer.0.connected (coupling unread)"},{"t",t_}};
        if(s_.exit_after_couple) {
            log_.push_back("Yard couple: coupled; leaving the yard");
            const auto here=lib_->find_by_position(in.x_m,in.y_m);
            task_=YardTask::Exit;
            if(here.found() && here.yard!=yard_find_.yard) {yard_find_=here;yard_=lib_->map(here.yard);yard_file_=lib_->yards()[std::size_t(here.yard)].file;}
            request(in,out,YardPlanKind::Exit,false);
        } else enter(YardSessionState::Done,"coupled");
        return;
    case YardPlanKind::Exit:
        if(in.on_lane) {autopilot_ready_=true;enter(YardSessionState::Done,"on the lane: the autopilot may start");}
        else enter(YardSessionState::WaitLane,"waiting for LCC to take the lane");
        return;
    case YardPlanKind::Marker: {
        if(marker_inside(in,s_.marker_inside_m/2)) {enter(YardSessionState::AtMarker,"stopped at the company's marker");return;}
        const auto p=marker_local(in);
        const std::string where=p?fmt((*p)[0])+" m ahead of base_link, "+fmt((*p)[1])+" m left":"unknown";
        if(marker_tries_<2) {log_.push_back("Yard park: the drive ended with the marker "+where+", not inside the tractor's box: driving to it again");request(in,out,YardPlanKind::Marker,false);return;}
        enter(YardSessionState::WaitChoice,"the drive ended with the marker "+where+", not inside the tractor's box after "+std::to_string(marker_tries_)+
              " drives: drive over it yourself, Enter, choose a difficulty");
        return;
    }
    case YardPlanKind::FreePark: {
        const auto e=free_spot_error(in);
        const std::string what=yard_->kind!="company"?"tractor":coupled(in)?"the check point":"the rear end";
        const std::string at=e?what+" "+fmt((*e)[0])+" m, "+fmt((*e)[1]*180/std::numbers::pi)+" deg from the spot":"no spot";
        const std::string label=target_.is_object()?target_.value("label",std::string("the spot")):std::string("the spot");
        if(e && (*e)[0]<=s_.park_accept_m && std::abs((*e)[1])<=s_.park_accept_rad) {enter(YardSessionState::Done,"parked in "+label+" ("+at+")");return;}
        if(e && reparks_<s_.park_retries) {++reparks_;log_.push_back("Yard free park: "+at+": parking again");request(in,out,YardPlanKind::FreePark,true);return;}
        enter(YardSessionState::Failed,"free park in "+label+" ended "+at+" after "+std::to_string(reparks_+1)+" tries");
        return;
    }
    case YardPlanKind::Park: {
        if(!in.job.company_trailer) {enter(YardSessionState::Done,"the player's own trailer: standing in the spot, the driver ends the job");return;}
        const auto e=spot_error(in);
        const std::string at=e?fmt((*e)[0])+" m, "+fmt((*e)[1]*180/std::numbers::pi)+" deg from the spot":"the check point unknown";
        bool drop=false;std::string by;
        if(in.job.marker_read) {
            // The game's own check: the marker green. Its colour may follow the stop: settle first.
            if(done_since_<0 || done_plan_!=active_plan_id_) {done_since_=t_;done_plan_=active_plan_id_;}
            if(in.job.parking_marker!=kMarkerGreen && t_-done_since_<s_.marker_settle_s) return;   // Executing still: again next frame
            drop=in.job.parking_marker==kMarkerGreen;
            by=std::string("parking marker ")+marker_name(in.job.parking_marker);
            if(drop && e && (*e)[0]>s_.in_spot_m) log_.push_back("Yard park: the marker is green but the check point is "+at+" (the computed check: "+fmt(s_.in_spot_m)+" m)");
        } else {
            drop=e && (*e)[0]<=s_.park_accept_m && std::abs((*e)[1])<=s_.park_accept_rad;
            by="the check point within "+fmt(s_.park_accept_m)+" m, "+fmt(s_.park_accept_rad*180/std::numbers::pi)+" deg (marker unread)";
        }
        done_since_=-1;
        judged_["drop"]={{"drop",drop},{"by",by},{"where",at},{"t",t_}};
        if(drop) {
            drop_where_=", "+at;
            out.uncouple=true;enter(YardSessionState::Uncoupling,"dropping the trailer ("+by+"; "+at+")");return;
        }
        if(reparks_<s_.park_retries) {++reparks_;log_.push_back("Yard park: "+by+", "+at+": parking again");request(in,out,YardPlanKind::Park,false);return;}
        enter(YardSessionState::Failed,"parked "+at+" ("+by+") after "+std::to_string(reparks_+1)+" tries: the trailer stays coupled");
        return;
    }
    }
}

void YardSession::cancel(const YardSessionInput& in,YardSessionOutput& out,YardSessionState to,const std::string& why) {
    const bool marker=task_==YardTask::Park && plan_kind_==YardPlanKind::Marker;
    switch(state_) {
    case YardSessionState::Executing:case YardSessionState::Replanning:case YardSessionState::Uncoupling:
        out.trajectory=control::Trajectory{};pending_id_=0;
        if(marker && state_!=YardSessionState::Uncoupling) {enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+why+")");break;}
        enter(to,why);
        break;
    case YardSessionState::Planning:
        pending_id_=0;
        if(marker) {enter(YardSessionState::WaitChoice,"the drive to the marker was cancelled ("+why+")");break;}
        enter(to,why);
        break;
    case YardSessionState::AtMarker:
        enter(YardSessionState::WaitChoice,"at the marker: "+why);
        break;
    case YardSessionState::Ready:case YardSessionState::WaitChoice:case YardSessionState::SkipCheck:case YardSessionState::WaitDelivery:case YardSessionState::WaitLane:
        enter(to,why);
        break;
    default:
        break;
    }
    (void)in;
}

std::optional<std::array<double,2>> YardSession::spot_error(const YardSessionInput& in) const {
    const auto sel=in.job.selected;
    if(sel>3 || !in.job.spots[sel].valid) return std::nullopt;
    const auto& sp=in.job.spots[sel];
    double px=in.job.park_ref_x,py=in.job.park_ref_y,pyaw=in.job.park_ref_yaw;
    if(!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pyaw)) {
        if(!coupled(in) || !in.chain_ready) return std::nullopt;
        const auto p=in.park_point?*in.park_point:control::park_point_pose(rig_state(in),m_);
        px=p.x;py=p.y;pyaw=p.yaw;
    }
    double yaw=control::wrap_angle(pyaw-sp.yaw);
    for(const double y:in.trailer_yaws) if(std::isfinite(y) && std::abs(control::wrap_angle(y-sp.yaw))>std::abs(yaw)) yaw=control::wrap_angle(y-sp.yaw);
    return std::array<double,2>{std::hypot(px-sp.x,py-sp.y),yaw};
}

nlohmann::json YardSession::status(const YardSessionInput& in) const {
    using json=nlohmann::json;
    json s={{"v",1},{"t",t_},{"task",to_string(task_)},{"state",to_string(state_)},{"reason",reason_},{"autopilot_ready",autopilot_ready_}};
    if(yard_) s["yard"]={{"file",yard_file_},{"company",yard_->company},{"city",yard_->city},{"by",yard_find_.why},
                         {"game_version",lib_?lib_->game_version():""}};
    else s["yard"]=nullptr;
    s["target"]=target_.is_null()?json(nullptr):target_;
    s["plan"]=plan_info_.is_null()?json(nullptr):plan_info_;
    s["exec"]=exec_.is_null()?json(nullptr):exec_;
    s["path"]=path_info_.is_null()?json(nullptr):path_info_;
    // The runtime values as read (null when the group is unread) and what each judgment went by.
    const auto& j=in.job;
    s["runtime"]={{"hud_read",j.hud_read},{"activation",j.hud_read?json(j.hud_activation):json(nullptr)},{"activation_name",j.hud_read?activation_name(j.hud_activation):"unread"},
                  {"marker_read",j.marker_read},{"parking_marker",j.marker_read?marker_name(j.parking_marker):"unread"},
                  {"coupling_read",j.coupling_read},{"coupling_state",j.coupling_read?coupling_name(j.coupling_state):"unread"},
                  {"legs_fraction",j.coupling_read && std::isfinite(j.legs_fraction)?json(j.legs_fraction):json(nullptr)},
                  {"attach_disabled",j.coupling_read?json(j.attach_disabled):json(nullptr)},{"detach_disabled",j.coupling_read?json(j.detach_disabled):json(nullptr)},
                  {"job_flags_read",j.job_flags_read},{"auto_park_used",j.job_flags_read?json(j.auto_park_used):json(nullptr)},
                  {"delivered_spot",j.job_flags_read?json(j.delivered_spot):json(nullptr)}};
    s["judged"]=judged_.is_null()?json::object():judged_;
    if(task_==YardTask::Park) {
        json c={{"selected",selected_name(in.job.selected)},{"since_s",choice_t_>=0?json(t_-choice_t_):json(nullptr)},
                {"activation_14",j.hud_read?json(j.hud_activation==kActivationJobDelivery):json(nullptr)}};
        json cues=json::array();
        if(choice_t_>=0) {
            const double from=choice_t_-s_.skip_before_s;
            if((j.job_flags_read && j.auto_park_used) || auto_park_t_>=from) cues.push_back("auto_park_used");
            if(job_gone_t_>=from) cues.push_back("job_gone");
            if(trailer_jump_t_>=from) cues.push_back("trailer_jump");
            if(delivered_t_>=from && delivered_auto_) cues.push_back("auto_park_used_event");
        }
        c["skip_cues"]=cues;
        s["choice"]=c;
        const auto e=spot_error(in);
        s["parking"]={{"in_spot",in_spot_},{"distance_m",e?json((*e)[0]):json(nullptr)},{"yaw_deg",e?json((*e)[1]*180/std::numbers::pi):json(nullptr)},
                      {"in_spot_s",in_spot_since_>=0?json(t_-in_spot_since_):json(nullptr)},{"reparks",reparks_}};
        if(yard_ && yard_->marker.valid) {
            const auto p=marker_local(in);
            s["marker"]={{"x",yard_->marker.x},{"y",yard_->marker.y},{"source",yard_->marker.source},{"ahead_m",p?json((*p)[0]):json(nullptr)},
                         {"left_m",p?json((*p)[1]):json(nullptr)},{"inside",marker_inside(in)},{"drive",can_drive_to_marker(in)},{"tries",marker_tries_},
                         {"stopped",at_marker_info_.is_null()?json(nullptr):at_marker_info_}};
        } else s["marker"]=nullptr;
        json pre=json::array();
        for(std::uint32_t k=0;k<4;++k) {
            const auto& p=preplans_[k];
            if(!p.have) continue;
            pre.push_back({{"selected",selected_name(k)},{"ok",p.ok},{"why",p.why},{"label",p.label},{"ms",p.ms},{"age_s",t_-p.t},
                           {"length_m",p.ok?json(p.plan.length_m):json(nullptr)},{"cusps",p.ok?json(p.plan.cusps):json(nullptr)}});
        }
        s["preplan"]={{"running",preplan_id_!=0?json(selected_name(preplan_sel_)):json(nullptr)},{"queued",preplan_queue_.size()},{"spots",pre},{"text",spots_text(in)}};
    } else {s["choice"]=nullptr;s["parking"]=nullptr;s["marker"]=nullptr;s["preplan"]=nullptr;}
    if(task_==YardTask::FreePark) {
        const auto e=free_spot_error(in);
        s["parking"]={{"spot",free_spot_?json(free_spot_->index):json(nullptr)},{"distance_m",e?json((*e)[0]):json(nullptr)},
                      {"yaw_deg",e?json((*e)[1]*180/std::numbers::pi):json(nullptr)},{"reparks",reparks_}};
    }
    s["lidar_cells"]=in.lidar_cells.size();
    return s;
}

}  // namespace planning
