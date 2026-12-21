#include "control/junction_turn.hpp"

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
    std::stable_sort(out.begin(),out.end(),[](const Span& a,const Span& b) {return a.s<b.s;});
    return out;
}

}  // namespace junction_turn

namespace junction_turn {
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
}  // namespace junction_turn

namespace junction_turn {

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

std::optional<Occupant> occupant(const LanePath& lane,const std::vector<Area>& areas,const std::vector<TrafficObject>& actors,double window_s,double reference_s,double ego_z,double grade,const FreeSpaceSettings& s) {
    if(lane.points.size()<2 || areas.empty()) return std::nullopt;
    const double half=lane.width/2;
    std::optional<Occupant> best;
    for(const auto& area:areas) {
        const double from=area.s-s.along_m,to=area.s_end+s.along_m;
        const auto mid=lane.at((from+to)/2);
        const double area_radius=(to-from)/2+area.reach_m+2;
        for(const auto& a:actors) {
            uint64_t front=combination_of(actors,a.id);double speed=a.speed;
            if(front!=a.id) for(const auto& f:actors) if(f.id==front) {speed=f.speed;break;}
            speed=std::isfinite(speed)?std::max(0.0,speed):0.0;
            const double box=std::hypot(a.length,a.width)/2;
            if(std::hypot(a.x-mid.x,a.y-mid.y)>area_radius+box+speed*window_s) continue;
            if(other_level(a,ego_z,grade,(from+to)/2-reference_s)) continue;
            const double c=std::cos(a.yaw),sn=std::sin(a.yaw);
            for(double t=0;t<=window_s+1e-9;t+=s.step_s) {
                if(best && t>=best->t) break;
                const double x=a.x+c*speed*t,y=a.y+sn*speed*t;
                const auto p=lane.project(x,y,from-s.search_m,to+s.search_m);
                if(!std::isfinite(p.d) || p.segment+1>=lane.points.size()) continue;
                const auto& A=lane.points[p.segment];const auto& B=lane.points[p.segment+1];
                const double phi=a.yaw-std::atan2(B.y-A.y,B.x-A.x);
                const double ext_s=std::abs(std::cos(phi))*a.length/2+std::abs(std::sin(phi))*a.width/2;
                const double ext_d=std::abs(std::sin(phi))*a.length/2+std::abs(std::cos(phi))*a.width/2;
                // A projection at the searched stretch's ends is a box beyond it.
                if(p.s<=from-s.search_m+1e-6 || p.s>=to+s.search_m-1e-6) continue;
                if(p.s+ext_s<from || p.s-ext_s>to) continue;
                const double out=p.offset*area.side;   // toward the area's side
                if(out+ext_d<half || out-ext_d>area.reach_m) continue;
                best=Occupant{a.id,t};
                break;
            }
        }
    }
    return best;
}

size_t Turns::extend(LanePath& lane,const std::string& file) {
    return extend_with(lane,[&](LanePath& path){return path.extend(file);});
}

size_t Turns::extend_data(LanePath& lane,const nlohmann::json& data) {
    return extend_with(lane,[&](LanePath& path){return path.extend_data(data);});
}

template<class Append> size_t Turns::extend_with(LanePath& lane,Append append) {
    if(!holds(lane) || splices_.empty()) return append(lane);
    const auto before=base_->points.size();
    const auto added=append(*base_);
    lane.revision=base_->revision;lane.end_reason=base_->end_reason;
    if(added) {
        std::vector<std::array<double,2>> tail;
        for(auto i=before;i<base_->points.size();++i) tail.push_back({base_->points[i].x,base_->points[i].y});
        lane.extend(tail);
        remember(lane);++geometry_;
    }
    return added;
}

Frame Turns::update(LanePath& lane,const std::vector<Span>& spans,const Inputs& in) {
    Frame out;
    sync(lane,out);
    const double progress_base=to_base(lane.progress);
    const bool look_c9=in.conflicts && !(in.t-last_conflict_check_<s_.check_every_s && in.t>=last_conflict_check_);
    if(look_c9) {last_conflict_check_=in.t;if(in.actors) standing_.update(in.t,*in.actors,s_.predict.stopped_mps);}
    if(in.paths) wide_turns(lane,spans,in,progress_base,out);
    else drop_uncommitted(lane);
    if(in.cap) speed_cap(lane,spans,in,out);
    if(in.conflicts) turn_conflicts(lane,spans,in,look_c9,out);
    else if(!conflicts_.empty()) {conflicts_.clear();standing_.clear();}
    for(const auto& [key,turn]:turns_) if(turn.wide) out.wide+=(out.wide.empty()?"":", ")+turn.span.prefab+" "+shift_text(turn);
    held_progress_=lane.progress;
    return out;
}

auto Turns::state(const std::string& prefab) const -> State {
    for(const auto& [key,t]:turns_) {
        if(t.span.prefab!=prefab) continue;
        State out{true,t.planned,t.wide,t.committed,t.plan.turn,t.plan.clear};
        out.candidates=t.plan.candidates.size();
        if(t.plan.turn) {
            const auto& b=t.plan.best();
            out.shift_m=b.shift_m;out.s_from=b.s_from+t.offset;out.s_to=b.s_to+t.offset;out.length_delta_m=t.plan.length_delta_m;
            out.trailer_out_m=b.trailer_out_m;out.lane_trailer_out_m=t.plan.candidates.front().trailer_out_m;
        }
        return out;
    }
    return {};
}

void Turns::remember(const LanePath& lane) {
    held_.valid=lane.points.size()>=2;
    if(!held_.valid) return;
    held_.path_id=lane.path_id;held_.start_s=lane.start_s;held_.n=lane.points.size();
    const auto& a=lane.points.front();const auto& m=lane.points[held_.n/2];const auto& b=lane.points.back();
    held_.xy={a.x,a.y,m.x,m.y,b.x,b.y};
}

bool Turns::holds(const LanePath& lane) const {
    if(!held_.valid || !base_ || lane.path_id!=held_.path_id || lane.start_s!=held_.start_s || lane.points.size()!=held_.n) return false;
    const auto& a=lane.points.front();const auto& m=lane.points[held_.n/2];const auto& b=lane.points.back();
    return std::array<double,6>{a.x,a.y,m.x,m.y,b.x,b.y}==held_.xy;
}

void Turns::sync(LanePath& lane,Frame& out) {
    if(holds(lane)) return;
    ++geometry_;
    bool same=false;
    if(base_ && lane.points.size()>=2 && lane.path_id==base_->path_id && lane.start_s>=base_->start_s-1e-9) {
        const auto q=base_->at(lane.start_s-base_->start_s);
        same=std::hypot(q.x-lane.points.front().x,q.y-lane.points.front().y)<.01;
    }
    const double progress=lane.progress;const bool tracked=lane.tracked;
    if(!same) {
        for(const auto& [k,t]:turns_)
            if(t.wide && t.committed && base_ && to_base(held_progress_)<t.plan.best().s_to+t.offset-base_->start_s)
                out.log.push_back("junction "+t.span.prefab+": the lane was replaced during the wide turn; following the new lane as is");
        splices_.clear();turns_.clear();radius_.clear();
        base_=lane;remember(lane);
        return;
    }
    base_=lane;
    const double end=base_->start_s+base_->points.back().s;
    std::erase_if(splices_,[&](const Splice& sp){return sp.from<base_->start_s || sp.to>end;});
    rebuild(lane,progress,tracked);
}

void Turns::rebuild(LanePath& lane,double progress_base,bool tracked) {
    const auto& base=*base_;
    std::vector<std::array<double,2>> xy;std::vector<double> arc;
    const auto push=[&](double x,double y) {
        if(!xy.empty() && xy.back()[0]==x && xy.back()[1]==y) return;
        arc.push_back(xy.empty()?0:arc.back()+std::hypot(x-xy.back()[0],y-xy.back()[1]));
        xy.push_back({x,y});
    };
    size_t i=0;
    for(auto& sp:splices_) {
        const double from=sp.from-base.start_s,to=sp.to-base.start_s;
        for(;i<base.points.size() && base.points[i].s<from;++i) push(base.points[i].x,base.points[i].y);
        sp.knots.clear();
        double last_base=from;
        for(const auto& q:sp.path) {
            push(q[0],q[1]);
            const auto p=base.project(q[0],q[1],std::max(0.0,from-1),to+1);
            last_base=std::clamp(std::max(last_base,p.s),from,to);
            if(sp.knots.empty() || arc.back()>sp.knots.back().first) sp.knots.emplace_back(arc.back(),last_base);
        }
        for(;i<base.points.size() && base.points[i].s<=to;++i) {}
    }
    for(;i<base.points.size();++i) push(base.points[i].x,base.points[i].y);
    LanePath out(xy,base.width);
    // The file's fields with the points (end_reason: the route end's arrival matches only with it).
    out.start_s=base.start_s;out.path_id=base.path_id;out.revision=base.revision;out.end_reason=base.end_reason;out.fit_half_m=lane.fit_half_m;
    out.progress=std::max(0.0,to_lane(progress_base));out.tracked=tracked;
    lane=std::move(out);
    remember(lane);++geometry_;
}

double Turns::to_base(double l) const {
    double shift=0;
    for(const auto& sp:splices_) {
        if(sp.knots.empty()) continue;
        if(l<sp.knots.front().first) return l-shift;
        if(l<=sp.knots.back().first) {
            const auto it=std::lower_bound(sp.knots.begin(),sp.knots.end(),l,[](const auto& k,double v){return k.first<v;});
            if(it==sp.knots.begin()) return it->second;
            const auto& a=*(it-1);const auto& b=*it;
            return a.second+(b.second-a.second)*(l-a.first)/(b.first-a.first);
        }
        shift=sp.knots.back().first-sp.knots.back().second;
    }
    return l-shift;
}

double Turns::to_lane(double b) const {
    double shift=0;
    for(const auto& sp:splices_) {
        if(sp.knots.empty()) continue;
        if(b<sp.knots.front().second) return b+shift;
        if(b<=sp.knots.back().second) {
            const auto it=std::lower_bound(sp.knots.begin(),sp.knots.end(),b,[](const auto& k,double v){return k.second<v;});
            if(it==sp.knots.begin()) return it->first;
            const auto& p=*(it-1);const auto& q=*it;
            return q.second>p.second?p.first+(q.first-p.first)*(b-p.second)/(q.second-p.second):q.first;
        }
        shift=sp.knots.back().first-sp.knots.back().second;
    }
    return b+shift;
}

void Turns::set_splice(const Turn& t,bool on) {
    std::erase_if(splices_,[&](const Splice& sp){return sp.key==key(t.span);});
    if(!on) return;
    const auto& best=t.plan.best();
    splices_.push_back({key(t.span),best.s_from+t.offset,best.s_to+t.offset,t.plan.path,{}});
    std::sort(splices_.begin(),splices_.end(),[](const Splice& a,const Splice& b){return a.from<b.from;});
}

void Turns::drop_uncommitted(LanePath& lane) {
    bool changed=false;
    for(auto& [k,t]:turns_) if(t.wide && !t.committed) {t.wide=false;set_splice(t,false);changed=true;}
    if(changed) rebuild(lane,to_base(lane.progress),lane.tracked);
}

junction_path::Constraints Turns::constraints(const Span& span,const Inputs& in) const {
    junction_path::Constraints c;
    const auto& base=*base_;
    const double a=span.s-base.start_s,b=span.s_end-base.start_s;
    if(std::isfinite(in.stop_s)) c.wait_s=in.stop_s-base.start_s-s_.stop_margin_m-in.front_m;
    if(!in.actors) return c;
    const double progress=to_base(held_progress_);
    for(const auto& o:*in.actors) {
        if(!o.parked && standing_.stopped_s(o.id,in.t)<s_.predict.standing_s) continue;
        const auto p=base.project(o.x,o.y,std::max(0.0,a-s_.plan_before_m),b+s_.plan_after_m);
        if(!std::isfinite(p.d) || p.d>s_.near_m/2) continue;
        if(other_level(o,in.ego_z,in.grade,p.s-progress)) continue;
        const double lane_heading=base.segment_heading(p.s);
        if(std::abs(p.offset)<=base.width/2 && std::cos(o.yaw-lane_heading)>std::cos(s_.lead_heading_deg*junction_path::detail::pi/180)) continue;
        c.obstacles.push_back({o.id,o.x,o.y,o.yaw,o.length+2*s_.standing_margin_m,o.width+2*s_.standing_margin_m});
    }
    std::sort(c.obstacles.begin(),c.obstacles.end(),[](const auto& x,const auto& y){return x.id<y.id;});
    return c;
}

bool Turns::same(const std::optional<junction_path::Constraints>& a,const std::optional<junction_path::Constraints>& b) {
    if(!a || !b) return !a && !b;
    if(std::isfinite(a->wait_s)!=std::isfinite(b->wait_s) || (std::isfinite(a->wait_s) && std::abs(a->wait_s-b->wait_s)>=1)) return false;
    if(a->obstacles.size()!=b->obstacles.size()) return false;
    for(size_t i=0;i<a->obstacles.size();++i) {
        const auto& p=a->obstacles[i];const auto& q=b->obstacles[i];
        if(p.id!=q.id || std::hypot(p.x-q.x,p.y-q.y)>.5) return false;
    }
    return true;
}

void Turns::plan_turn(Turn& t,const Scene& scene,const junction_path::Constraints* constraints) {
    const auto& base=*base_;
    const double a=t.span.s-base.start_s,b=t.span.s_end-base.start_s;
    std::vector<Xy> xy,around;double first=NAN;
    for(const auto& p:base.points) {
        if(p.s<a-s_.plan_before_m) continue;
        if(p.s>b+s_.plan_after_m) break;
        if(xy.empty()) first=p.s;
        xy.push_back({p.x,p.y});
        if(p.s>=a && p.s<=b) around.push_back({p.x,p.y});
    }
    for(const double s:{a,(a+b)/2,b}) {const auto q=base.at(s);around.push_back({q.x,q.y});}
    ++plans_;t.planned=true;t.error.clear();t.plan={};
    t.lane_revision=base.revision;t.scene_version=scene.version;t.scene=scene.json!=nullptr;
    if(xy.size()<2) {t.error="no lane around it";return;}
    std::vector<junction_path::Band> bands;
    if(scene.json) try {bands=junction_path::bands_from_scene(*scene.json,base.width,around,s_.near_m);} catch(const std::exception&) {t.scene=false;}
    auto set=s_.path;
    set.delays.clear();
    const double limit=s_.reset_fraction*base.width-s_.reset_allowance_m;
    std::vector<double> shifts{0};
    for(const double h:s_.path.shifts) if(h>0 && h<=limit+1e-9) shifts.push_back(h);
    set.shifts=shifts;
    junction_path::Constraints c;
    if(constraints) {
        set.min_radius_m=s_.min_radius_m;
        c=*constraints;
        if(std::isfinite(c.wait_s)) c.wait_s-=first;
    }
    try {t.plan=junction_path::plan(xy,base.width,a-first,b-first,bands,s_.vehicle,set,c);}
    catch(const std::exception& e) {t.plan={};t.error=e.what();}
    t.offset=first+base.start_s;
}

Widths widths(const junction_path::Plan& p,double max_outer_m,double own_lane_tolerance_m,double tie_m) {
    const auto& cs=p.candidates;
    const size_t lane=p.lane_as_is(),none=cs.size();
    if(cs.empty()) return {};
    const int outer=-p.side;
    const double lane_out=cs[lane].excess(outer);
    // The tractor inside if any allowed one is (else the least tractor excursion), the least trailer
    // excursion, the smallest shift, the least steering.
    const auto pick=[&](auto&& allowed) {
        bool inside=false;double t_min=INFINITY;
        for(size_t i=0;i<cs.size();++i) if(allowed(i)) {inside=inside || cs[i].tractor_inside;t_min=std::min(t_min,cs[i].tractor_out_m);}
        const auto in_set=[&](size_t i){return allowed(i) && (inside?cs[i].tractor_inside:cs[i].tractor_out_m<=t_min+tie_m);};
        double best=INFINITY;
        for(size_t i=0;i<cs.size();++i) if(in_set(i)) best=std::min(best,cs[i].trailer_out_m);
        size_t chosen=none;
        for(size_t i=0;i<cs.size();++i) {
            if(!in_set(i) || cs[i].trailer_out_m>best+tie_m) continue;
            if(chosen==none || cs[i].shift_m<cs[chosen].shift_m-1e-9 || (cs[i].shift_m<=cs[chosen].shift_m+1e-9 && cs[i].steering_rad<cs[chosen].steering_rad-1e-12)) chosen=i;
        }
        return chosen;
    };
    // A delayed turn-in's own-lane excess is measured only when the plan chose it.
    const auto within=[&](double limit){return [&,limit](size_t i){
        return cs[i].eligible && (cs[i].delay_m<=0 || i==p.chosen) && (i==lane || cs[i].excess(outer)<=std::max(limit,lane_out+tie_m));};};
    Widths w;
    w.wide=pick(within(max_outer_m));
    if(w.wide==none) w.wide=p.chosen;
    w.own=pick(within(own_lane_tolerance_m));
    if(w.own==none) w.own=w.wide;
    return w;
}

auto Turns::decide(Turn& t,const Inputs& in,double progress_base) -> Choice {
    const std::string head="junction "+t.span.prefab+": ";
    const auto& p=t.plan;
    const size_t lane=p.turn?p.lane_as_is():0;
    if(!t.error.empty()) return {false,lane,lane,"error",head+"no plan ("+t.error+"); lane as is"};
    if(!p.turn) return {false,0,0,"",""};
    const auto w=widths(p,s_.max_outer_m,s_.own_lane_tolerance_m,s_.path.tie_m);
    const size_t n=w.wide;
    const auto& wide=p.candidates[n];
    const std::string scene=t.scene?"":" (no scene file: the lane's own band only)";
    const std::string radius=in.conflicts && !wide.radius_ok && p.turn?"; the truck cannot follow this path (radius "+number(wide.min_radius_m)+" m, under "+number(s_.min_radius_m)+" m)":std::string();
    const std::string radius_key=radius.empty()?"":" radius";
    const auto lane_as_is=[&](std::string key,std::string text){return Choice{false,lane,n,std::move(key),std::move(text)};};
    if(wide.shift_m<=0 && wide.delay_m<=0) {
        if(!wide.tractor_inside) return lane_as_is("blocked0"+radius_key,head+"no path keeps the tractor inside the junction's lanes ("+number(wide.tractor_out_m)+" m out with its margin); lane as is, "+lane_text(t)+radius+scene);
        return lane_as_is("zero"+radius_key,head+"lane as is (the plan's best: no wider path keeps the tractor in and the trailer further in), "+lane_text(t)+radius+scene);
    }
    const auto clear_enough=[&](size_t i){return p.candidates[i].tractor_inside || p.candidates[i].tractor_body_out_m<=0;};
    if(!clear_enough(n))
        return lane_as_is("blocked",head+"no path keeps the tractor inside the junction's lanes (least-bad "+shift_text(t,n)+": body "+number(wide.tractor_body_out_m)+" m out); lane as is, "+lane_text(t)+scene);
    const auto what=[&](size_t i) {
        const auto& c=p.candidates[i];
        if(!c.tractor_inside)
            return head+"no path keeps the tractor "+number(s_.path.tractor_margin_m)+" m inside the junction's lanes; least-bad wide turn "+shift_text(t,i)+
                   " (its body inside), "+outer_text(t,i)+", trailer "+number(c.trailer_out_m)+" m outside the junction's lanes";
        return head+"wide turn "+shift_text(t,i)+", "+outer_text(t,i)+", trailer "+number(c.trailer_out_m)+" m outside the junction's lanes (lane as is: "+lane_text(t)+")";
    };
    const auto& base=*base_;
    const auto from_of=[&](size_t i){return p.candidates[i].s_from+t.offset-base.start_s;};
    const auto to_of=[&](size_t i){return p.candidates[i].s_to+t.offset-base.start_s;};
    for(const auto& sp:splices_) {
        if(sp.key==key(t.span) || sp.to<=wide.s_from+t.offset || sp.from>=wide.s_to+t.offset) continue;
        return lane_as_is("overlap",head+"the wide turn overlaps the one before; lane as is");
    }
    // Without turn conflicts a stop line where the wide path is off the lane keeps the lane (with them
    // the plan kept the stop line's condition and the timing is the C9 decision's).
    if(!in.conflicts && std::isfinite(in.stop_s)) {
        const double wait=in.stop_s-base.start_s-s_.stop_margin_m;   // the front bumper waits there
        if(wait>from_of(n) && wait<to_of(n)) {
            const auto q=base.at(wait);double off=INFINITY;
            for(const auto& r:wide.path) off=std::min(off,std::hypot(r[0]-q.x,r[1]-q.y));
            if(off>s_.stop_offset_m) return lane_as_is("stop",head+"a stop line holds the truck where the wide turn is "+number(off)+" m off the lane; lane as is while it holds");
        }
    }
    // The own-lane candidate while the wide one's space is taken.
    const size_t own=w.own;
    const auto& narrow=p.candidates[own];
    const auto own_choice=[&](const std::string& key,const std::string& why) {
        if(in.conflicts && narrow.trailer_out_m>wide.trailer_out_m+s_.kerb_wait_m)
            return Choice{true,n,n,"wide "+number(wide.shift_m)+" kerb"+radius_key,
                          what(n)+"; its space is taken ("+why+") but the own lane leaves the trailer "+number(narrow.trailer_out_m)+" m outside the junction's lanes: the turn waits for the space"+radius+scene};
        if(narrow.shift_m<=0 && narrow.delay_m<=0) return lane_as_is(key,head+"lane as is, "+lane_text(t)+" ("+why+")");
        if(!clear_enough(own)) return lane_as_is(key+" blocked",head+"lane as is, "+lane_text(t)+" ("+why+"; the own lane's path "+shift_text(t,own)+" puts the tractor out)");
        return Choice{true,own,n,key+" own "+number(narrow.shift_m),head+"own lane "+shift_text(t,own)+", "+outer_text(t,own)+", trailer "+number(narrow.trailer_out_m)+
                      " m outside the junction's lanes ("+why+")"+scene};
    };
    std::vector<Area> areas;
    double last=from_of(n);
    for(const auto& o:wide.outside) {
        if(o.side!=-p.side && !o.tractor) continue;
        areas.push_back({o.s+t.offset-base.start_s,o.s_end+t.offset-base.start_s,o.side,base.width/2+o.excess_m+s_.free.lateral_m});
        last=std::max(last,areas.back().s_end);
    }
    if(own!=n && !areas.empty() && in.actors) {
        const double v_turn=junction_path::junction_speed_cap(wide.min_radius_m);
        const double window=std::min(s_.max_window_s,passing_time(last+s_.rear_m-progress_base,in.speed,std::isfinite(v_turn)?v_turn:in.speed,
                                                                  t.span.s-base.start_s-progress_base,in.deceleration));
        if(const auto o=occupant(base,areas,*in.actors,window,progress_base,in.ego_z,in.grade,s_.free)) {
            t.occupied_t=in.t;
            char b[96];std::snprintf(b,sizeof b,"vehicle %llu in %.1f s",(unsigned long long)o->id,o->t);
            return own_choice("occupied "+std::to_string(o->id),"the wide turn's space "+side_word(-p.side)+" of the lane is occupied: "+b);
        }
    }
    if(own!=n && in.t-t.occupied_t<s_.free_hold_s) return own_choice("hold","the wide turn's space was occupied; waiting for it to stay free");
    return {true,n,n,"wide "+number(wide.shift_m)+radius_key,what(n)+radius+scene};
}

void Turns::wide_turns(LanePath& lane,const std::vector<Span>& spans,const Inputs& in,double progress_base,Frame& out) {
    const auto& base=*base_;
    const double front=progress_base+in.front_m;
    // Passed junctions go (their splices stay behind the truck).
    std::erase_if(turns_,[&](const auto& item) {
        const auto& t=item.second;
        double end=t.span.s_end;
        if(t.plan.turn) end=std::max(end,t.plan.best().s_to+t.offset);
        return progress_base>end-base.start_s+s_.rear_m;
    });
    std::optional<Scene> scene;
    bool changed=false;
    const bool look=!(in.t-last_check_<s_.check_every_s && in.t>=last_check_);
    if(look) last_check_=in.t;
    for(const auto& span:spans) {
        if(!look) break;
        const double a=span.s-base.start_s,b=span.s_end-base.start_s;
        if(progress_base>b+s_.rear_m || a-front>s_.plan_ahead_m) continue;
        auto& t=turns_[key(span)];
        if(!t.planned) t.span=span;
        if(t.committed) continue;
        if(!scene) scene=in.scene?in.scene():Scene{};
        std::optional<junction_path::Constraints> cons;
        if(in.conflicts) cons=constraints(span,in);
        if(!t.planned || t.lane_revision!=base.revision || t.scene_version!=scene->version || !same(t.constraints,cons)) {
            const auto before=t.plan.turn?t.plan.path:std::vector<Xy>{};
            const double shift=t.plan.turn?t.plan.best().shift_m:0,delay=t.plan.turn?t.plan.best().delay_m:0;
            plan_turn(t,*scene,cons?&*cons:nullptr);t.constraints=cons;
            // A turn already spliced keeps its candidate when the new plan's has the same path, else it is taken out.
            if(t.wide) {
                size_t kept=t.plan.candidates.size();
                for(size_t i=0;i<t.plan.candidates.size();++i)
                    if(t.plan.candidates[i].shift_m==shift && t.plan.candidates[i].delay_m==delay && t.plan.candidates[i].path==before) kept=i;
                if(t.plan.turn && kept<t.plan.candidates.size()) junction_path::choose(t.plan,kept);
                else {t.wide=false;set_splice(t,false);changed=true;}
            }
        }
        auto choice=decide(t,in,progress_base);
        if(t.plan.turn) {
            const size_t lane_index=t.plan.lane_as_is();
            const size_t now=t.wide?t.plan.chosen:lane_index,want=choice.wide?choice.index:lane_index;
            // A switch only moves path the truck has not begun to steer for: the new path's start more than commit_m ahead.
            if(want!=now && want!=lane_index && progress_base>=t.plan.candidates[want].s_from+t.offset-base.start_s-s_.commit_m) {
                if(!t.wide) choice={false,lane_index,choice.nominal,"late","junction "+t.span.prefab+": planned too late (the truck is at the wide turn's start); lane as is"};
                else choice={true,now,choice.nominal,t.said,""};
            }
            const size_t use=choice.wide?choice.index:lane_index;
            if(use!=now) {
                t.wide=choice.wide;
                junction_path::choose(t.plan,choice.wide?use:choice.nominal);
                set_splice(t,choice.wide);changed=true;
            } else if(!t.wide && t.plan.chosen!=choice.nominal) junction_path::choose(t.plan,choice.nominal);
        }
        if(choice.key!=t.said) {if(!choice.text.empty()) out.log.push_back(choice.text);t.said=choice.key;}
    }
    if(changed) rebuild(lane,progress_base,lane.tracked);
    // Commit: the reference point within commit_m of the shift start.
    for(auto& [k,t]:turns_) {
        if(t.committed || !t.plan.turn) continue;
        const double from=t.plan.best().s_from+t.offset-base_->start_s;
        if(progress_base<from-s_.commit_m) continue;
        t.committed=true;
        if(t.plan.best().shift_m>0) out.log.push_back("junction "+t.span.prefab+": committed to "+(t.wide?"the wide turn "+shift_text(t):std::string("the lane as is")));
    }
}

void Turns::turn_conflicts(const LanePath& lane,const std::vector<Span>& spans,const Inputs& in,bool look,Frame& out) {
    if(!base_) return;
    const auto& base=*base_;
    const double x=lane.progress;
    // The end of each span's path on the followed lane: the span, or the wide path's rejoin.
    const auto end_of=[&](const Span& span) {
        double end=to_lane(span.s_end-base.start_s);
        if(const auto it=turns_.find(key(span));it!=turns_.end() && it->second.wide && it->second.plan.turn)
            end=std::max(end,to_lane(it->second.plan.best().s_to+it->second.offset-base.start_s));
        return end;
    };
    std::erase_if(conflicts_,[&](const auto& item){return x>end_of(item.second.span)+s_.rear_m+s_.sweep_after_m;});
    if(look && (in.scene || scene_space_version_!=-1)) {
        const Scene scene=in.scene?in.scene():Scene{};
        if(scene.version!=scene_space_version_) {
            scene_space_={};
            if(scene.json) try {scene_space_=prediction::scene_space(*scene.json);} catch(const std::exception&) {scene_space_={};}
            scene_space_version_=scene.version;
        }
    }
    Conflict* deciding=nullptr;Conflict* nearest=nullptr;
    for(const auto& span:spans) {
        const double la=to_lane(span.s-base.start_s),end=end_of(span);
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
    out.plan=prediction::plan_name(d.plan);out.turn=c->span.prefab;out.inside=d.inside;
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
        else if(fast) c->crawl_s=std::min(c->crawl_s,std::max(x,d.wait_s-(v*v/(2*s_.crawl_hold_mps2)+v*s_.crawl_lag_s)));
        if(std::isfinite(c->crawl_s)) out.wait_line_s=c->sweep.path_s_at(std::min(d.wait_s,c->crawl_s)+c->sweep.front_m+s_.stop_margin_m);
    }
    if(d.deciding>=0 && size_t(d.deciding)<d.conflicts.size()) out.deciding=d.conflicts[size_t(d.deciding)].front;
    out.waited_s=c->ia.waited(in.t);out.phase=prediction::Interaction::phase_name(c->ia.phase);
    out.prediction=c->record;
}

void Turns::decide_conflict(const LanePath& lane,Conflict& c,double la,double end,const Inputs& in,Frame& out) {
    const auto started=std::chrono::steady_clock::now();
    const auto& base=*base_;
    const double x=lane.progress;
    const std::string what="turn "+c.span.prefab;
    // Stage 2: the sweep of the path followed (the header's rule).
    const bool hitch_known=std::isfinite(in.hitch) || !in.trailer;
    const bool from_truck=x>la-s_.sweep_before_m && hitch_known;
    const double from=from_truck?x:la-s_.sweep_before_m,to=end+s_.rear_m+s_.sweep_after_m;
    const double roll_from=hitch_known?std::min(x,from):from;
    const bool moved=from_truck?!(std::abs(c.sweep_from-from)<s_.sweep_every_m):c.sweep_from!=from;
    const bool rolled=hitch_known && !(std::abs(c.sweep_roll-roll_from)<s_.sweep_every_m);
    if(!c.swept || c.sweep_geometry!=geometry_ || moved || rolled) {
        auto o=s_.sweep;
        const bool spliced=!splices_.empty() && holds(lane);
        o.own=spliced?&base:nullptr;
        o.provider_s=[&](double s){return provider_s(lane,s);};
        if(spliced) o.own_s=[&](double s){return to_base(s);};
        o.front_m=in.front_m;o.stop_margin_m=s_.stop_margin_m;o.trailer=in.trailer;o.path=s_.path;o.tractor_margin_m=s_.path.tractor_margin_m;
        o.roll_from_s=std::max(0.0,roll_from);
        c.sweep=prediction::ego_sweep(lane,s_.vehicle,std::isfinite(in.hitch)?in.hitch:0.0,base.width,&scene_space_,std::max(0.0,from),to,.5,o);
        c.swept=true;c.sweep_from=from;c.sweep_roll=roll_from;c.sweep_geometry=geometry_;
        // The space the path needs (a line when it changes).
        const auto it=turns_.find(key(c.span));
        const bool wide=it!=turns_.end() && it->second.wide;
        const std::string path=wide?"path "+shift_text(it->second):std::string("lane as is");
        std::string need_key=path+" "+(std::isfinite(c.sweep.leave_s)?prediction::space_name(c.sweep.leave_space):"none");
        if(need_key!=c.need_said) {
            char b[200];
            if(std::isfinite(c.sweep.leave_s)) {
                std::snprintf(b,sizeof b,"%s: %s needs %s from s %.0f to %s (body %.1f m out of its lane)",what.c_str(),path.c_str(),prediction::space_words(c.sweep.leave_space),
                              c.sweep.path_s_at(c.sweep.leave_s),std::isfinite(c.sweep.back_s)?std::to_string(std::llround(c.sweep.path_s_at(c.sweep.back_s))).c_str():"its end",
                              double(c.sweep.max_out_m));
            } else std::snprintf(b,sizeof b,"%s: %s stays in its lane",what.c_str(),path.c_str());
            out.log.push_back(b);c.need_said=need_key;
        }
    }
    // Stage 3: predictions.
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
    ctx.zone=&zone;ctx.yielding=c.ia.yielding();
    const auto pred=prediction::predict(actors,ctx,*ps);
    // Stage 4 with the interaction.
    prediction::SpeedInputs si;
    si.t=in.t;si.speed=in.speed;si.accel=std::isfinite(in.accel)?in.accel:0.0;si.s_now=x;si.stop_line_s=in.stop_s;
    si.what=what;si.right=prediction::Right::Theirs;si.stop_margin_m=s_.stop_margin_m;si.must_stop=in.must_stop;
    si.last=c.decided?c.d.plan:prediction::Plan::Go;
    const double vset=std::isfinite(in.set_speed)?in.set_speed:std::max(std::isfinite(in.speed)?in.speed:0.0,30/3.6);
    double vj=INFINITY;
    {
        auto& cached=radius_[key(c.span)];
        const double lb=to_lane(c.span.s_end-base.start_s);
        if(cached.first!=geometry_) cached={geometry_,junction_radius(lane,la,lb)};
        vj=junction_cap(cached.second,s_.cap);
        if(x<la) si.caps={{float(x),float(vset)},{float(la),float(std::min(vset,vj))},{float(lb),float(vset)}};
        else si.caps={{float(x),float(std::min(vset,vj))},{float(lb),float(vset)}};
    }
    // Stage 1's Blocked while that vehicle still stands there (a committed plan is not made again) and the
    // truck has not passed the place.
    if(const auto it=turns_.find(key(c.span));it!=turns_.end() && it->second.planned && it->second.plan.blocked && in.actors) {
        const auto& t=it->second;
        const double at=std::isfinite(t.plan.blocked_s)?to_lane(t.plan.blocked_s+t.offset-base.start_s):NAN;
        bool standing=false;
        for(const auto& o:*in.actors) if(o.id==t.plan.blocked_by) standing=o.parked || standing_.stopped_s(o.id,in.t)>=s_.predict.standing_s;
        if(standing && !(at<x)) {si.blocked_by=t.plan.blocked_by;si.blocked_s=at;}
    }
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
        {"leave_s",r1(std::isfinite(w.leave_s)?w.path_s_at(w.leave_s):NAN)},{"back_s",r1(std::isfinite(w.back_s)?w.path_s_at(w.back_s):NAN)},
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
    const auto& base=*base_;
    const double x=lane.progress;
    for(const auto& span:spans) {
        const double la=to_lane(span.s-base.start_s),lb=to_lane(span.s_end-base.start_s);
        if(lb<x || la-x>s_.cap_horizon_m) continue;
        auto& cached=radius_[key(span)];
        if(cached.first!=geometry_) cached={geometry_,junction_radius(lane,la,lb)};
        const double v=junction_cap(cached.second,s_.cap);
        if(!std::isfinite(v)) continue;
        const double cap=x>=la?v:std::sqrt(v*v+2*in.deceleration*(la-x));
        if(cap<out.cap) {out.cap=cap;out.cap_prefab=span.prefab;out.cap_radius_m=cached.second;out.cap_distance_m=la-x;out.cap_span_mps=v;}
    }
}

}  // namespace junction_turn
