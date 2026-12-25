#include "control/junction_turn.hpp"
#include "control/stop_point.hpp"
#include "planning/junction_flow.hpp"

namespace junction_turn {

std::vector<Span> span_events(const nlohmann::json& events) {
    std::vector<Span> out;
    if(events.is_array()) for(const auto& e:events) if(auto span=span_event(e)) out.push_back(*span);
    if(events.is_array()) for(const auto& e:events) {
        if(!e.is_object() || !e.contains("type") || e["type"]!="toll_gate" ||
           !e.contains("semaphore_type") || (e["semaphore_type"]!="BarrierManualTimed" && e["semaphore_type"]!="BarrierAutomatic") ||
           !e.contains("prefab") || !e.contains("s") || !e["s"].is_number()) continue;
        const double at=e["s"].get<double>();
        for(auto& span:out) if(!span.prefab.empty() && e["prefab"]==span.prefab && at>=span.s && at<=span.s_end)
            span.toll=true;
    }
    std::vector<planning::Conflict> conflicts;
    if(events.is_array()) for(const auto& e:events) if(auto c=planning::conflict_event(e)) conflicts.push_back(std::move(*c));
    for(auto& span:out) {
        std::vector<planning::Conflict> of;
        for(const auto& c:conflicts) if(planning::prefab_uid_from_hex(span.prefab)==c.prefab_uid && c.s>=span.s-1 && c.s<=span.s_end+1) of.push_back(c);
        if(!of.empty()) span.conflicts=std::make_shared<const std::vector<planning::Conflict>>(std::move(of));
    }
    std::stable_sort(out.begin(),out.end(),[](const Span& a,const Span& b) {return a.s<b.s;});
    return out;
}

namespace detail {

FileVersion file_version(const std::string& file) {
    FileVersion v;std::error_code error;
    try {
        v.time=std::filesystem::last_write_time(file,error);
        if(!error) v.size=std::filesystem::file_size(file,error);
        v.known=!error;
    } catch(const std::exception&) {v.known=false;}
    return v;
}

}  // namespace detail

const std::vector<Span>& SpanSource::spans(const std::string& file,long long path_id) {
    const auto version=detail::file_version(file);
    if(!(file==file_ && version.same(version_))) {
        file_.clear();version_={};
        try {
            std::ifstream input(file);
            if(input) {
                const auto data=nlohmann::json::parse(input);
                ++parses_;
                read_path_=data.value("path_id",0LL);read_=span_events(data.value("events",nlohmann::json::array()));
                if(version.known) {file_=file;version_=version;}
            }
        } catch(const std::exception&) {}   // a file being replaced: the last spans stay
    }
    if(read_path_==path_id && !file_.empty()) {kept_path_=path_id;kept_=read_;kept_valid_=true;}
    return kept_valid_ && kept_path_==path_id?kept_:none_;
}

Scene SceneSource::scene() {
    const auto version=detail::file_version(file_);
    if(!version.known) {data_.reset();version_={};return {};}
    if(!version.same(version_)) {
        try {
            std::ifstream input(file_);
            if(input) {data_=nlohmann::json::parse(input);version_=version;++parses_;}
        } catch(const std::exception&) {}
    }
    return data_?Scene{&*data_,(long long)parses_}:Scene{};
}

Frame Turns::update(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in) {
    Frame out;
    if(lane.points.size()<2) return out;
    if(lane.path_id!=path_id_) {path_id_=lane.path_id;turns_.clear();radius_.clear();}
    const bool look=!(in.t-last_check_<s_.check_every_s && in.t>=last_check_);
    if(look) {last_check_=in.t;if(in.conflicts && in.actors) standing_.update(in.t,*in.actors,s_.predict.stopped_mps);}
    if(!in.paths) turns_.clear();
    else if(look) plan_turns(lane,spans,in,out);
    if(in.cap) speed_cap(lane,spans,in,out);
    if(in.conflicts) turn_conflicts(lane,spans,in,look,out);
    else if(!conflicts_.empty()) {conflicts_.clear();standing_.clear();}
    for(const auto& [key,t]:turns_) if(t.space && t.wide)
        out.wide+=(out.wide.empty()?"":", ")+t.span.prefab+" +"+number(t.outer_m)+" m "+(t.space->outer_side()>0?"left":"right");
    return out;
}

std::optional<control::TurnSpace::Edges> Turns::edges(const LanePath& lane,double s) const {
    std::optional<control::TurnSpace::Edges> out;
    if(lane.path_id!=path_id_) return out;
    const double p=lane.start_s+s;
    for(const auto& [key,t]:turns_) {
        if(!t.space) continue;
        // The truck waits at a stop line inside its own lane.
        const auto e=t.space->edges(p,t.wide && !(p<=t.stop_s));
        if(!e) continue;
        out=out?out->widest(*e):*e;
    }
    return out;
}

auto Turns::state(const std::string& prefab) const -> State {
    for(const auto& [key,t]:turns_) {
        if(t.span.prefab!=prefab) continue;
        State out;
        out.known=true;out.turn=t.space.has_value();out.wide=t.wide;out.fixed=t.fixed;out.plans=t.plans;
        if(t.space) {out.from=t.space->from();out.to=t.space->to();out.offset_m=t.outer_m;out.over_m=t.over_m;}
        return out;
    }
    return {};
}

std::vector<control::StandingVehicle> Turns::standing_beside(const LanePath& lane,const Span& span,const Inputs& in) const {
    std::vector<control::StandingVehicle> out;
    if(!in.conflicts || !in.actors) return out;
    const double a=span.s-lane.start_s,b=span.s_end-lane.start_s;
    for(const auto& o:*in.actors) {
        if(!o.parked && standing_.stopped_s(o.id,in.t)<s_.predict.standing_s) continue;
        const auto p=lane.project(o.x,o.y,std::max(0.0,a-s_.near_m),b+s_.near_m);
        if(!std::isfinite(p.d) || p.d>s_.near_m/2) continue;
        if(other_level(o,in.ego_z,in.grade,p.s-lane.progress)) continue;
        if(std::abs(p.offset)<=lane.width/2 && std::cos(o.yaw-lane.segment_heading(p.s))>std::cos(s_.lead_heading_deg*junction_geometry::detail::pi/180)) continue;
        out.push_back({o.id,o.x,o.y,o.yaw,o.length,o.width});
    }
    std::sort(out.begin(),out.end(),[](const auto& x,const auto& y){return x.id<y.id;});
    return out;
}

void Turns::plan(const LanePath& lane,Turn& t,const Inputs& in,Frame& out) {
    control::RigPath::Input path;
    path.lane=&lane;path.rig=rig_;path.trailer=in.trailer;
    path.s=std::max(0.0,t.space->from()-lane.start_s-s_.approach_m);
    path.curvature=lane.curvature(path.s,1);path.speed=std::max(s_.cap.floor_mps,std::min(in.speed,8.0));
    path.length_m=t.space->to()-lane.start_s+s_.rear_m+s_.sweep_after_m-path.s;
    const auto& weights=t.path.settings();
    path.wanted=[&](double s) {
        const auto e=edges(lane,s);
        const double half=lane.width/2;
        return e?control::RigPath::Wanted{{},weights.pull_m,e->left,e->right,e->tractor_left,e->tractor_right,half,-half}
                :control::RigPath::Wanted{{},weights.pull_m,half,-half};
    };
    ++t.plans;
    const auto solve=[&](bool wide,control::RigPath& to) {t.wide=wide;return to.update(path);};
    const auto over=[&](const control::RigPath& of) {return of.over_m(t.space->from()-lane.start_s,t.space->to()-lane.start_s);};
    bool solved=true;
    if(t.fixed || !in.conflicts) solved=solve(t.wide && in.conflicts,t.path);
    else {
        auto own=t.path,outside=t.path;
        const bool a=solve(false,own),b=solve(true,outside);
        t.wide=b && (!a || over(outside)<over(own)-s_.outside_gain_m);
        solved=a || b;
        if(solved) t.path=t.wide?std::move(outside):std::move(own);
    }
    t.outer_m=0;
    for(double p=t.space->from();p<=t.space->to();p+=1)
        if(const auto o=t.path.offset_at(p-lane.start_s,lane.path_id,lane.start_s)) t.outer_m=std::max(t.outer_m,*o*t.space->outer_side());
    t.over_m=over(t.path);
    const std::string said=!solved?"none":t.wide?"wide":"own";
    if(said==t.said) return;
    t.said=said;
    const std::string head="junction "+t.span.prefab+": ";
    if(!solved) out.log.push_back(head+"no path through the turn");
    else out.log.push_back(head+(t.wide?"wide turn +"+number(t.outer_m)+" m "+(t.space->outer_side()>0?"left":"right"):std::string("turn within the lane's outer edge"))+
                           ", bodies "+number(std::max(0.0,t.over_m))+" m over the junction's lanes"+(t.scene<0?" (no scene file: the lane's own band only)":""));
}

void Turns::plan_turns(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out) {
    const double x=lane.progress,front=x+in.front_m;
    std::erase_if(turns_,[&](const auto& item) {return x>end_of(lane,item.second.span)+s_.rear_m;});
    std::vector<Turn*> changed;
    std::optional<Scene> scene;
    const auto mark=Mark::of(lane);
    for(const auto& span:spans) {
        const double a=span.s-lane.start_s,b=span.s_end-lane.start_s;
        if(x>end_of(lane,span)+s_.rear_m || a-front>s_.plan_ahead_m) continue;
        if(!scene) scene=in.scene?in.scene():Scene{};
        auto& t=turns_[key(span)];
        t.span=span;
        const bool road=!t.looked || !(t.lane==mark) || t.scene!=scene->version;
        if(road) {
            t.looked=true;t.lane=mark;t.scene=scene->version;
            std::vector<Xy> around;
            for(double s=a;s<=b;s+=2) {const auto q=lane.at(s);around.push_back({q.x,q.y});}
            around.push_back({lane.at(b).x,lane.at(b).y});
            std::vector<junction_geometry::Band> bands;
            if(scene->json) try {bands=junction_geometry::bands_from_scene(*scene->json,lane.width,around,s_.near_m);} catch(const std::exception&) {t.scene=-1;}
            t.space=control::TurnSpace::of(lane,a,b,std::move(bands),s_.space);
        }
        if(!t.space) continue;
        if(x>=t.space->from()-lane.start_s-s_.fixed_m && t.plans) t.fixed=true;
        const auto standing=standing_beside(lane,span,in);
        const bool moved=standing.size()!=t.standing.size() || !std::equal(standing.begin(),standing.end(),t.standing.begin(),[](const auto& p,const auto& q) {
            return p.id==q.id && std::hypot(p.x-q.x,p.y-q.y)<=.5;
        });
        const bool line=std::isfinite(in.stop_s)!=std::isfinite(t.stop_s) || std::abs(in.stop_s-t.stop_s)>=1;
        if(road || moved) {t.standing=standing;t.space->stand(lane,standing);}
        if(line) t.stop_s=in.stop_s;
        if(road || moved || line || t.conflicts!=in.conflicts) {t.conflicts=in.conflicts;changed.push_back(&t);}
    }
    for(auto* t:changed) plan(lane,*t,in,out);
}

double Turns::radius(const LanePath& lane,const Span& span) {
    const auto* t=turn_of(span);
    auto& known=radius_[key(span)];
    const auto mark=Mark::of(lane);
    const size_t plans=t?t->plans:0;
    if(known.lane==mark && known.plans==plans) return known.m;
    known={mark,plans,INFINITY};
    const double a=span.s-lane.start_s,b=span.s_end-lane.start_s;
    if(!t) return known.m=junction_radius(lane,a,b);
    constexpr double margin=8,step=.5;
    std::vector<Xy> xy;
    const double from=std::max(0.0,a-margin);
    double sa=0,sb=0,arc=0;
    for(double s=from;s<=b+margin;s+=step) {
        const auto q=lane.local(s);
        const double o=t->path.offset_at(s,lane.path_id,lane.start_s).value_or(0);
        const Xy at{q.x-std::sin(q.heading)*o,q.y+std::cos(q.heading)*o};
        if(!xy.empty()) arc+=std::hypot(at[0]-xy.back()[0],at[1]-xy.back()[1]);
        xy.push_back(at);
        if(s<=a) sa=arc;
        if(s<=b) sb=arc;
    }
    try {known.m=junction_geometry::min_radius(xy,sa,sb);} catch(const std::exception&) {}
    return known.m;
}

// The conflict zones the map has on the path through the junction, and where the truck stops for them.
void Turns::map_zones(const LanePath& lane,Conflict& c) const {
    const auto mark=Mark::of(lane);
    if(c.zone_lane==mark) return;
    c.zone_lane=mark;c.zones.clear();c.stop_s=NAN;
    if(!c.span.junction || !c.span.conflicts) return;
    static const planning::FlowSettings match;
    std::vector<planning::Conflict> crossing;
    for(const auto& k:*c.span.conflicts) {
        if(planning::junction_flow::on_ramp_merge(lane,*c.span.junction,k,match)) continue;
        crossing.push_back(k);
        const bool waits=std::any_of(k.others.begin(),k.others.end(),[&](const auto& f) {return f.priority>=k.own_priority;});
        c.zones.push_back({k.s-k.radius_m/2-lane.start_s,k.s+k.radius_m/2-lane.start_s,waits});
    }
    if(crossing.empty()) return;
    std::vector<planning::Junction> at{*c.span.junction};
    planning::junction_conflict_stops(at,crossing,lane);
    c.stop_s=at.front().stop_s();
}

void Turns::update_rights(const LanePath& lane,Conflict& c,const Inputs& in) const {
    if(!in.actors || !c.span.conflicts) {c.rights.clear();return;}
    static const planning::FlowSettings match;
    const double rear=lane.start_s+lane.progress-s_.rear_m;
    const auto red=[&](const planning::ConflictFlow& f) {
        return f.signal && in.signals && std::any_of(in.signals->begin(),in.signals->end(),[&](const auto& e) {
            return e.prefab_uid==f.signal_prefab_uid && e.number==f.signal_number && (e.state==planning::signal_state::red || e.state==planning::signal_state::amber_to_green);
        });
    };
    prediction::PointRights current;
    for(const auto& k:*c.span.conflicts) {
        if(rear>k.s+k.radius_m/2 || (c.span.junction && planning::junction_flow::on_ramp_merge(lane,*c.span.junction,k,match))) continue;
        const double from=k.s-lane.start_s-k.radius_m/2,to=k.s-lane.start_s+k.radius_m/2;
        auto& point=current.try_emplace(k.s,prediction::PointRight{from,to,prediction::Right::Ours,{}}).first->second;
        point.from=std::min(point.from,from);
        point.to=std::max(point.to,to);
        if(k.others.empty()) point.unmatched=prediction::Right::Theirs;
        auto& now=point.actors;
        for(const auto& f:k.others) {
            const auto line=planning::junction_flow::flow_line(&lane,match,k,f);
            const bool gives_way=c.span.junction && c.span.junction->give_way_sign;
            const auto right=f.priority<k.own_priority || red(f)?prediction::Right::Ours:f.priority==k.own_priority && !gives_way?prediction::Right::Equal:prediction::Right::Theirs;
            point.unmatched=prediction::stronger(point.unmatched,right);
            if(line.points.empty()) continue;
            const auto& end=line.points.back();
            const double reach=planning::junction_flow::polyline_length(line.points)+line.extend_m+match.lateral_m;
            for(const auto& o:*in.actors) {
                if(o.towed_by || std::hypot(o.x-end[0],o.y-end[1])>reach) continue;
                const auto on=planning::junction_flow::flow_match(line,match,o.x,o.y,o.yaw);
                if(!on || on->left+o.length/2<0) continue;
                const auto [it,first]=now.try_emplace(o.id,right);
                if(!first) it->second=prediction::stronger(it->second,right);
            }
        }
    }
    // A missed flow match keeps the last right only at this crossing.
    for(auto& [s,point]:current) {
        const auto old=c.rights.find(s);
        if(old==c.rights.end()) continue;
        for(const auto& a:*in.actors) {
            const auto it=old->second.actors.find(a.id);
            if(it!=old->second.actors.end()) point.actors.try_emplace(a.id,it->second);
        }
    }
    c.rights=std::move(current);
}

double Turns::last_follower_s(const LanePath& lane,const Inputs& in) const {
    double out=INFINITY;
    if(!in.actors) return out;
    const double x=lane.progress;const auto here=lane.at(x);
    for(const auto& o:*in.actors) {
        const double speed=std::isfinite(o.speed)?std::abs(o.speed):0.0;
        const double reach=std::max(speed*s_.predict.horizon_s,s_.predict.waiting_m)+s_.rear_m+o.length;
        if(o.parked || std::hypot(o.x-here.x,o.y-here.y)>reach) continue;
        const auto p=lane.project(o.x,o.y,std::max(0.0,x-reach),x);
        if(p.d<=lane.width/2) out=std::min(out,p.s-o.length);
    }
    return out;
}

void Turns::turn_conflicts(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,bool look,Frame& out) {
    const double x=lane.progress;
    std::erase_if(conflicts_,[&](const auto& item){return x>end_of(lane,item.second.span)+s_.rear_m+s_.sweep_after_m;});
    if(look && (in.scene || scene_space_version_!=-1)) {
        const Scene scene=in.scene?in.scene():Scene{};
        if(scene.version!=scene_space_version_) {
            scene_space_={};
            if(scene.json) try {scene_space_=prediction::scene_space(*scene.json);} catch(const std::exception&) {scene_space_={};}
            scene_space_version_=scene.version;
        }
    }
    if(look) follower_s_=last_follower_s(lane,in);
    Conflict* deciding=nullptr;Conflict* nearest=nullptr;
    for(const auto& span:spans) {
        const double la=span.s-lane.start_s,end=end_of(lane,span);
        if(x>end+s_.rear_m || la-(x+in.front_m)>s_.plan_ahead_m) continue;
        auto& c=conflicts_[key(span)];
        c.span=span;
        if(look) decide_conflict(lane,c,la,end,in,out);
        if(!c.decided) continue;
        if(!nearest) nearest=&c;
        const auto plan=c.d.plan;
        // Slow's and Creep's cap, and Go's approach cap.
        if(plan==prediction::Plan::Slow || plan==prediction::Plan::Creep || plan==prediction::Plan::Go) out.conflict_cap=std::min(out.conflict_cap,c.d.cap_mps);
        if((plan==prediction::Plan::Wait || plan==prediction::Plan::Creep || plan==prediction::Plan::Blocked) && std::isfinite(c.d.wait_line_s)
           && (!deciding || !std::isfinite(deciding->d.wait_line_s) || c.d.wait_line_s<deciding->d.wait_line_s)) deciding=&c;
        else if(plan==prediction::Plan::Slow && !deciding) deciding=&c;
    }
    Conflict* c=deciding?deciding:nearest;
    if(!c) return;
    const auto& d=c->d;
    out.plan=prediction::plan_name(d.plan);out.turn=c->span.prefab;out.prefab_uid=c->span.junction?c->span.junction->prefab_uid:0;out.inside=d.inside;
    if(d.plan==prediction::Plan::Wait || d.plan==prediction::Plan::Creep || d.plan==prediction::Plan::Blocked) {
        out.wait_line_s=d.wait_line_s;out.creep=d.plan==prediction::Plan::Creep;
    }
    // The last crawl_m to a Wait's or a Blocked's line, reached at crawl_mps or slower: CrawlSpeed's pedals to it
    // and its brake there, until the plan changes.
    const bool stop=(d.plan==prediction::Plan::Wait || d.plan==prediction::Plan::Blocked) && std::isfinite(d.wait_line_s) && std::isfinite(d.wait_s);
    const double to=stop?d.wait_s-x:NAN;
    for(auto& [k,other]:conflicts_) if(&other!=c) {other.crawl=false;other.crawl_s=INFINITY;}
    if(!(to<=s_.crawl_m)) c->crawl=false;
    else if(!c->crawl && std::isfinite(in.speed) && in.speed<=s_.crawl_mps) c->crawl=true;
    if(!c->crawl) c->crawl_s=INFINITY;
    else {
        const double v=std::isfinite(in.speed)?std::max(0.0,in.speed):0.0;
        out.creep=true;
        out.conflict_cap=std::min(out.conflict_cap,std::max(s_.speed.interaction.creep_mps,std::min(v,s_.crawl_mps)));
        const bool fast=v>std::max(s_.speed.interaction.creep_mps,std::sqrt(2*s_.crawl_profile_mps2*std::max(0.0,to)));
        if(v<s_.crawl_still_mps) c->crawl_s=INFINITY;
        else if(fast) c->crawl_s=std::min(c->crawl_s,std::max(x,d.wait_s-(braking_distance_m(v,s_.crawl_hold_mps2)+v*s_.crawl_lag_s)));
        if(std::isfinite(c->crawl_s)) out.wait_line_s=c->sweep.path_s_at(std::min(d.wait_s,c->crawl_s)+c->sweep.front_m+s_.stop_margin_m);
    }
    if(d.deciding>=0 && size_t(d.deciding)<d.conflicts.size()) out.deciding=d.conflicts[size_t(d.deciding)].front;
    out.waited_s=c->ia.waited(in.t);out.phase=prediction::Interaction::phase_name(c->ia.phase);
    out.prediction=c->record;
}

void Turns::sweep_turn(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out) {
    const double x=lane.progress;
    const auto* t=turn_of(c.span);
    const bool hitch_known=std::isfinite(in.hitch) || !in.trailer;
    const bool from_truck=x>la-s_.approach_m && hitch_known;
    const double from=from_truck?x:la-s_.approach_m,to=end+s_.rear_m+s_.sweep_after_m;
    const double roll_from=hitch_known?std::min(x,from):from;
    const bool moved=from_truck?!(std::abs(c.sweep_from-from)<s_.sweep_every_m):c.sweep_from!=from;
    const bool rolled=hitch_known && !(std::abs(c.sweep_roll-roll_from)<s_.sweep_every_m);
    const auto mark=Mark::of(lane);
    const size_t plans=t?t->plans:0;
    if(c.swept && c.sweep_lane==mark && c.sweep_plans==plans && !moved && !rolled && c.sweep_own_from<=follower_s_) return;
    auto o=s_.sweep;
    o.offset=[&](double s) {
        const double planned=t?t->path.offset_at(s,lane.path_id,lane.start_s).value_or(0):0.;
        const auto driven=from_truck && in.path?in.path(s):std::nullopt;
        if(!driven) return planned;
        const double u=std::clamp((in.path_end_s-s)/s_.path_join_m,0.,1.);
        return planned+(*driven-planned)*u*u*(3-2*u);
    };
    o.front_m=in.front_m;o.stop_margin_m=s_.stop_margin_m;o.trailer=in.trailer;
    o.roll_from_s=std::max(0.0,roll_from);
    o.own_from_s=follower_s_;
    o.zones=c.zones;
    c.sweep=prediction::ego_sweep(lane,s_.vehicle,std::isfinite(in.hitch)?in.hitch:0.0,&scene_space_,std::max(0.0,from),to,.5,o);
    c.swept=true;c.sweep_from=from;c.sweep_roll=roll_from;c.sweep_own_from=follower_s_;c.sweep_lane=mark;c.sweep_plans=plans;
    c.touched=0;c.touched_s=NAN;
    if(t) if(const auto touch=prediction::first_touch(c.sweep,t->standing,s_.space.standing_margin_m)) {c.touched=touch->id;c.touched_s=touch->s;}
    // The space the path needs (a line when it changes).
    const std::string what="turn "+c.span.prefab,path=t && t->wide?"wide path":"path";
    std::string need_key=path+" "+(std::isfinite(c.sweep.leave_s)?prediction::space_name(c.sweep.leave_space):"none");
    if(need_key==c.need_said) return;
    char b[200];
    if(std::isfinite(c.sweep.leave_s)) {
        std::snprintf(b,sizeof b,"%s: %s needs %s from s %.0f to %s (body %.1f m out of its lane)",what.c_str(),path.c_str(),prediction::space_words(c.sweep.leave_space),
                      c.sweep.path_s_at(c.sweep.leave_s),std::isfinite(c.sweep.back_s)?std::to_string(std::llround(c.sweep.path_s_at(c.sweep.back_s))).c_str():"its end",
                      double(c.sweep.max_out_m));
    } else std::snprintf(b,sizeof b,"%s: %s stays in its lane",what.c_str(),path.c_str());
    out.log.push_back(b);c.need_said=need_key;
}

void Turns::decide_conflict(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out) {
    const auto started=std::chrono::steady_clock::now();
    const double x=lane.progress;
    const std::string what="turn "+c.span.prefab;
    map_zones(lane,c);
    sweep_turn(lane,c,la,end,in,out);
    // At the junction's stop position, unless the truck is past it or the body needs the space before it.
    if(std::isfinite(c.sweep.leave_s)) {
        const double at=c.stop_s-lane.start_s-in.front_m-s_.stop_margin_m;
        c.sweep.wait_s=c.sweep.leave_s-s_.sweep.wait_back_m;
        if(at<c.sweep.wait_s && x<=at+s_.stop_margin_m) c.sweep.wait_s=at;
        c.sweep.wait_line_s=c.sweep.path_s_at(c.sweep.wait_s+c.sweep.front_m+s_.stop_margin_m);
    }
    std::vector<prediction::Actor> actors;
    if(in.actors) actors=prediction::actors_from(*in.actors,&standing_,in.t);
    const prediction::PredictSettings* ps=&s_.predict;
    prediction::PredictSettings chosen;
    if(!in.predictor.empty() && in.predictor!=s_.predict.predictor) {chosen=s_.predict;chosen.predictor=in.predictor;ps=&chosen;}
    prediction::PredictContext ctx;
    ctx.lines=ps->predictor=="line" || ps->predictor=="intent"?&scene_space_.junction:nullptr;
    if(ps->predictor=="intent") {ctx.line_tags=&scene_space_.junction_tags;ctx.planned=in.planned;}
    ctx.ego_z=in.ego_z;ctx.grade=in.grade;ctx.stamp_s=in.t;
    {const auto here=lane.at(x);ctx.ego_x=here.x;ctx.ego_y=here.y;ctx.ego_yaw=lane.heading(x);}
    std::vector<Xy> zone;
    for(size_t i=0;i<c.sweep.stations.size();i+=4) {
        const auto& st=c.sweep.stations[i];
        if(!prediction::others(st.space)) continue;
        for(const auto& q:st.tractor) zone.push_back(q);
        if(std::isfinite(st.trailer[0][0])) for(const auto& q:st.trailer) zone.push_back(q);
    }
    c.ia.forget_moved([&](uint64_t id) {
        for(const auto& a:actors) if(a.id==id) return c.ia.moves(a.speed,a.accel,s_.speed.interaction);
        return true;
    });
    ctx.zone=&zone;ctx.yielding=c.ia.yielded;
    const auto pred=prediction::predict(actors,ctx,*ps);
    prediction::SpeedInputs si;
    si.t=in.t;si.speed=in.speed;si.accel=std::isfinite(in.accel)?in.accel:0.0;si.s_now=x;si.stop_line_s=in.stop_s;
    si.what=what;si.waited_s=c.ia.waited(in.t);si.stop_margin_m=s_.stop_margin_m;si.must_stop=in.must_stop;
    update_rights(lane,c,in);
    si.rights=&c.rights;
    si.previous=c.decided?&c.d:nullptr;
    si.last=c.decided?c.d.plan:prediction::Plan::Go;
    const double vset=std::isfinite(in.set_speed)?in.set_speed:std::max(std::isfinite(in.speed)?in.speed:0.0,30/3.6);
    double vj=INFINITY;
    {
        const double lb=c.span.s_end-lane.start_s;
        vj=junction_cap(radius(lane,c.span),s_.cap);
        if(x<la) si.caps={{float(x),float(vset)},{float(la),float(std::min(vset,vj))},{float(lb),float(vset)}};
        else si.caps={{float(x),float(std::min(vset,vj))},{float(lb),float(vset)}};
    }
    // Blocked while that vehicle still stands there and the truck has not passed the place.
    if(c.touched && in.actors && !(c.touched_s<x))
        for(const auto& o:*in.actors) if(o.id==c.touched && (o.parked || standing_.stopped_s(o.id,in.t)>=s_.predict.standing_s)) {si.blocked_by=c.touched;si.blocked_s=c.touched_s;}
    c.d=prediction::plan_speed(c.sweep,pred,si,c.ia,s_.speed);c.decided=true;
    if(c.d.key!=c.said) {if(!c.d.text.empty()) out.log.push_back(c.d.text);c.said=c.d.key;}
    const double cost=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    out.cost_ms+=cost;
    c.record=record(c,pred,what,cost);
}

nlohmann::json Turns::record(const Conflict& c,const prediction::Prediction& p,const std::string& what,double cost_ms) const {
    const auto& d=c.d;const auto& w=c.sweep;
    const auto r1=[](double v){return std::isfinite(v)?nlohmann::json(std::round(v*10)/10):nlohmann::json();};
    nlohmann::json j={{"c9",prediction::c9_version},{"predictor",p.predictor},{"plan",prediction::plan_name(d.plan)},{"what",what},
        {"leave_s",r1(std::isfinite(d.entry_s)?w.path_s_at(d.entry_s):NAN)},{"back_s",r1(std::isfinite(w.back_s)?w.path_s_at(w.back_s):NAN)},
        {"wait_line_s",r1(d.wait_line_s)},{"cap_mps",r1(d.cap_mps)},{"go_in_s",r1(d.go_in_s)},
        {"conflicts",d.conflicts.size()},{"hypotheses",p.hypotheses.size()},{"cost_ms",std::round(cost_ms*100)/100},
        {"inside",d.inside},{"approach",d.approach},{"crawl",c.crawl}};
    if(d.deciding>=0 && size_t(d.deciding)<d.conflicts.size()) {
        const auto& k=d.conflicts[size_t(d.deciding)];
        const std::string why=k.hypothesis>=0 && size_t(k.hypothesis)<p.hypotheses.size()?p.hypotheses[size_t(k.hypothesis)].why:std::string();
        j["deciding"]={{"actor",k.front},{"source",prediction::source_name(k.source)},{"right",prediction::right_name(k.right)},
                       {"space",prediction::space_name(k.space)},{"s",{r1(w.path_s_at(k.s_lo)),r1(w.path_s_at(k.s_hi))}},
                       {"t",{r1(k.t_in),r1(k.t_out)}},{"margin_s",r1(k.margin_s)},{"ego",{r1(d.ego_in),r1(d.ego_out)}},{"why",why}};
    } else j["deciding"]=nullptr;
    const auto& ia=c.ia;
    j["interaction"]={{"phase",prediction::Interaction::phase_name(ia.phase)},{"other",ia.other},{"waited_s",r1(ia.waited(p.stamp_s))},
                      {"other_standing_s",r1(ia.other_standing(p.stamp_s))},{"creeps",ia.creeps}};
    return j;
}

void Turns::speed_cap(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,Frame& out) {
    const double x=lane.progress;
    for(const auto& span:spans) {
        const double la=span.s-lane.start_s,lb=span.s_end-lane.start_s;
        if(lb<x || la-x>s_.cap_horizon_m) continue;
        const double r=radius(lane,span),v=junction_cap(r,s_.cap);
        if(!std::isfinite(v)) continue;
        const double cap=x>=la?v:std::sqrt(v*v+2*in.deceleration*(la-x));
        if(cap<out.cap) {out.cap=cap;out.cap_prefab=span.prefab;out.cap_radius_m=r;out.cap_distance_m=la-x;out.cap_span_mps=v;}
    }
}

}  // namespace junction_turn
