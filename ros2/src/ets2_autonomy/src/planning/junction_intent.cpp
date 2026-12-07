#include "planning/junction_intent.hpp"

namespace planning::intent_detail {

ExitIntent from_part(const AiIntent& a,size_t k,const std::vector<int>& curves,bool by_uid,uint64_t prefab,std::string& why) {
    const auto& seg=a.segments;
    size_t last=k;
    while(last+1<seg.size() && seg[last+1].kind==AiIntent::prefab_part &&
          (by_uid?seg[last+1].item_uid==prefab:(seg[last].node_out<0 && seg[last+1].node_in<0))) ++last;
    const auto in_part=[&](int s) {return s>=int(k) && s<=int(last);};
    for(const auto& slot:a.slots)
        if(in_part(slot.segment) && std::find(curves.begin(),curves.end(),slot.curve)!=curves.end()) {
            why="slot of curve "+std::to_string(slot.curve)+" on segment "+std::to_string(slot.segment);
            return ExitIntent::Passes;
        }
    const auto& end=seg[last];
    if(end.node_out<0) {
        why=last+1==seg.size()?"its published path ends inside the prefab":"no exit node on its part in the prefab";
        return ExitIntent::Unknown;
    }
    const bool next_ok=last+1==seg.size() || seg[last+1].kind==AiIntent::road_lane ||
                       (by_uid && seg[last+1].item_uid!=0 && seg[last+1].item_uid!=prefab);
    if(!next_ok) {why="leaves into a prefab part of an unknown map item";return ExitIntent::Unknown;}
    const bool reached=std::any_of(a.slots.begin(),a.slots.end(),[&](const AiIntent::Slot& s) {return s.segment>=int(k);});
    if(!reached) {why="no slot on its part in the prefab or after it (rule list not read that far)";return ExitIntent::Unknown;}
    const bool complete=a.slots.size()<AiIntent::max_slots || a.slots.back().segment>int(last);
    if(!complete) {why="slot list full before its exit";return ExitIntent::Unknown;}
    why="leaves at node "+std::to_string(end.node_out)+" on segment "+std::to_string(last)+", no slot of curve "+curves_text(curves);
    return ExitIntent::Leaves;
}

std::optional<size_t> locate_by_position(const AiIntent& a,const IntentQuery& q,double tol_m,std::string& why) {
    if(!std::isfinite(q.to_entry_m)) {why="its place against the prefab's entry is not known";return std::nullopt;}
    const double half=std::max(0.0,q.length_m)/2+1;
    if(q.to_entry_m<=-half) {
        if(a.segments[0].kind!=AiIntent::prefab_part) {why="inside the prefab by the flow line, on a road lane by its path";return std::nullopt;}
        return size_t{0};
    }
    if(q.to_entry_m<half) {why="at the prefab's entry";return std::nullopt;}
    const double len0=a.segments[0].length;
    if(!std::isfinite(len0)) {why="segment 0 without a length";return std::nullopt;}
    std::vector<size_t> fits;
    double start=0;   // the start of segment k from the start of segment 0
    for(size_t k=0;k<a.segments.size();++k) {
        if(k>0 && a.segments[k].kind==AiIntent::prefab_part) {
            const bool known=std::isfinite(a.progress_m);
            const double lo=start-(known?a.progress_m:len0),hi=start-(known?a.progress_m:0);
            if(q.to_entry_m>=lo-half-tol_m && q.to_entry_m<=hi+half+tol_m) fits.push_back(k);
        }
        if(!std::isfinite(a.segments[k].length)) break;
        start+=a.segments[k].length;
    }
    if(fits.size()!=1) {why=fits.empty()?"no prefab part that far ahead on its path":"several prefab parts that far ahead on its path";return std::nullopt;}
    return fits[0];
}

} // namespace planning::intent_detail

namespace planning {

IntentVerdict exit_intent(const AiIntent* a,const IntentQuery& q,IntentMatch match,double tol_m) {
    IntentVerdict v;
    if(!a || a->segments.empty()) {v.why=v.uid_why=v.position_why="no intent for it";return v;}
    if(q.curves.empty()) {v.why=v.uid_why=v.position_why="the lane file names no curve for this flow";return v;}
    std::optional<size_t> by_uid;
    if(q.prefab)
        for(size_t k=0;k<a->segments.size();++k)
            if(a->segments[k].kind==AiIntent::prefab_part && a->segments[k].item_uid==q.prefab) {by_uid=k;break;}
    if(by_uid) v.uid=intent_detail::from_part(*a,*by_uid,q.curves,true,q.prefab,v.uid_why);
    else v.uid_why="the prefab is not on its path by uid";
    const auto by_position=intent_detail::locate_by_position(*a,q,tol_m,v.position_why);
    if(by_position) v.position=intent_detail::from_part(*a,*by_position,q.curves,false,q.prefab,v.position_why);
    const auto take=[&v](ExitIntent e,const char* by,const std::string& why,const std::optional<size_t>& k) {
        v.exit=e;v.why=why;
        if(e!=ExitIntent::Unknown) {v.by=by;v.segment=k?int(*k):-1;}
    };
    switch(match) {
    case IntentMatch::Uid: take(v.uid,"uid",v.uid_why,by_uid);break;
    case IntentMatch::Position: take(v.position,"position",v.position_why,by_position);break;
    case IntentMatch::Auto:
        if(v.uid!=ExitIntent::Unknown) {
            if(v.position!=ExitIntent::Unknown && v.position!=v.uid) {v.why="uid and position disagree";break;}
            take(v.uid,"uid",v.uid_why,by_uid);
        } else if(v.position!=ExitIntent::Unknown) {
            if(a->segments[*by_position].item_uid!=0) {v.why="by position on segment "+std::to_string(*by_position)+", whose uid is another prefab's";break;}
            take(v.position,"position",v.position_why,by_position);
        } else v.why=by_uid?v.uid_why:v.position_why;
        break;
    }
    return v;
}

} // namespace planning
