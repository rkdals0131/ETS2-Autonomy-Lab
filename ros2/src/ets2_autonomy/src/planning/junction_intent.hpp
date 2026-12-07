#pragma once
// Whether an AI vehicle passes a junction conflict point or leaves the prefab before it (P1-17, docs/39
// "exit intent"): from the game's own plan for the vehicle (world.hpp's AiIntent: TrafficState 0.8.0 from
// core 0.69.0) and the provider's conflict event (the prefab, the record curves of its other flows, a
// flow's length inside the prefab). The junction yield (junction_yield.hpp) asks it for every vehicle it
// times. No ROS here.
//
// What the game keeps (docs/34, docs/41 E4 and E5): for each AI vehicle the lanes and prefab parts ahead
// and, as rules on them, an intersection slot for every intersection record on its curves (the slot's
// curve is the record's curve; its span on that curve is the record's radius before the record's
// position). The 2026-12-02 probe dump (research/live/2026-12-02-world-probe, 97 prefab parts matched to
// the map) had a slot for every record on the curve chain of every part the vehicle had not entered yet:
// cross 49/49, merge 46/46, split 49/49, cross_same_flow 2/2. So a part ahead without a slot on the
// conflict's curves does not pass that conflict. On the part the vehicle is on (segment 0) the slots it
// has passed are gone; one split slot was still held 9.8 m into its 17.7 m span (not dropped at the span's
// start), but when exactly a slot is dropped was not measured: the yield keeps a vehicle near the zone
// whatever its intent (YieldSettings::intent_keep_m).
//
// The verdict for one vehicle and one conflict (prefab P, the record curves C of the conflict's other
// flows), from the vehicle's first part in P (and the prefab parts after it that go on inside P):
//   passes   a slot of a curve in C on those parts;
//   leaves   none, and the last of them leaves P at a map node (node_out >= 0) followed by a road lane
//            or by the end of the published segments (by uid also: by a part of another prefab), the
//            slot list reaches P (a slot on those parts or after them: the rule list was read that far)
//            and it is complete through them (fewer than 8 slots, or the last one on a later segment);
//   unknown  otherwise: no intent for the vehicle, the flow's curve not in the lane file, P not found on
//            its path, the path ends inside P, the slot list cut or empty there, the two ways disagree.
// Which of the vehicle's segments is P's first part, two ways:
//   uid       the first prefab part whose path_item_uid is P (core 0.69.0 reads the map uid through the
//             traffic prefab's map item list: checked on 1.62.3.3 by static analysis only, docs/41 E4);
//   position  from the flow line alone, no uid: the vehicle's centre to P's entry along the flow line (the
//             provider's in_prefab_m back from the record point, to_entry_m). Inside P by more than half
//             its length + 1 m: segment 0 (it must be a prefab part). Before P by as much: the one prefab
//             part k >= 1 whose start can be that far ahead (the segments' lengths; segment 0's progress
//             unknown in core 0.69.0, so anywhere along it; +- half the length + 1 m + tol_m), none when
//             several fit. Within half its length + 1 m of P's entry: none (segment 0 may be either side).
// IntentMatch: uid alone, position alone, or auto (the default): the uid's verdict when it decided,
// unless the position's decided the other way (then unknown); without one by uid, the position's, but
// only for a part whose uid is 0 (not read: a part with another uid is another prefab's).
#include "planning/world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace planning {

enum class IntentMatch {Auto,Uid,Position};
inline const char* intent_match_name(IntentMatch m) {return m==IntentMatch::Uid?"uid":m==IntentMatch::Position?"position":"auto";}
inline std::optional<IntentMatch> intent_match_from(const std::string& s) {
    if(s=="auto") return IntentMatch::Auto;
    if(s=="uid") return IntentMatch::Uid;
    if(s=="position") return IntentMatch::Position;
    return std::nullopt;
}

enum class ExitIntent {Unknown,Passes,Leaves};
inline const char* exit_intent_name(ExitIntent e) {return e==ExitIntent::Passes?"passes":e==ExitIntent::Leaves?"leaves":"unknown";}

// One question: the conflict's prefab, the record curves of its other flows (the asking flow's among
// them), the vehicle's centre to the prefab's entry along that flow's line (positive: before it; NaN
// unknown) and its length (the front box's).
struct IntentQuery {
    uint64_t prefab=0;
    std::vector<int> curves;
    double to_entry_m=NAN,length_m=0;
};
// The answer: the verdict and which way gave it ("uid", "position", "" none; junction_yield.hpp's hold
// sets "held"), why (short), each way's own verdict and why, and the deciding way's first segment in the
// prefab (-1 none).
struct IntentVerdict {
    ExitIntent exit=ExitIntent::Unknown;
    std::string by,why;
    ExitIntent uid=ExitIntent::Unknown,position=ExitIntent::Unknown;
    std::string uid_why,position_why;
    int segment=-1;
};

// The intent of vehicle id among the world's (nullptr: none).
inline const AiIntent* intent_of(const World& w,uint64_t id) {
    for(const auto& a:w.intents) if(a.id==id) return &a;
    return nullptr;
}

namespace intent_detail {
inline std::string curves_text(const std::vector<int>& curves) {
    std::string out;
    for(const int c:curves) out+=(out.empty()?"":", ")+std::to_string(c);
    return out;
}
// The verdict from segment k on, taken as the prefab's first part. by_uid: the prefab's parts are the
// ones with its uid; else the prefab parts after k that go on inside it (node_out -1, then node_in -1).
ExitIntent from_part(const AiIntent& a,size_t k,const std::vector<int>& curves,bool by_uid,uint64_t prefab,std::string& why);
// The position way's segment (the module text), none with why.
std::optional<size_t> locate_by_position(const AiIntent& a,const IntentQuery& q,double tol_m,std::string& why);
} // namespace intent_detail

// The verdict for vehicle intent a (nullptr: none) and question q (the module text).
IntentVerdict exit_intent(const AiIntent* a,const IntentQuery& q,IntentMatch match=IntentMatch::Auto,double tol_m=3);

// The intent arrays of a TrafficState (ets2_msgs 0.8.0; any type with its field names) as one AiIntent per
// vehicle with a path (count > 0). None when the message has no intent arrays (an older core or relay:
// path_first empty while id is not) or they do not line up (sizes, or a vehicle's span past its array):
// then no intent is used for that message at all.
template<class M> std::optional<std::vector<AiIntent>> intents_from_message(const M& m) {
    const size_t n=m.id.size();
    if(m.path_first.size()!=n || m.path_count.size()!=n || m.blinker_first.size()!=n || m.blinker_count.size()!=n ||
       m.slot_first.size()!=n || m.slot_count.size()!=n) return std::nullopt;
    const size_t P=m.path_kind.size(),B=m.blinker_side.size(),S=m.slot_segment.size();
    if(m.path_length_m.size()!=P || m.path_item_uid.size()!=P || m.path_node_in.size()!=P || m.path_node_out.size()!=P ||
       m.path_curve_first.size()!=P || m.path_curve_last.size()!=P || m.blinker_start_m.size()!=B || m.blinker_end_m.size()!=B ||
       m.slot_curve.size()!=S) return std::nullopt;
    std::vector<AiIntent> out;
    for(size_t i=0;i<n;++i) {
        if(!m.path_count[i]) continue;
        if(size_t(m.path_first[i])+m.path_count[i]>P || size_t(m.blinker_first[i])+m.blinker_count[i]>B ||
           size_t(m.slot_first[i])+m.slot_count[i]>S) return std::nullopt;
        AiIntent a;a.id=m.id[i];
        if(i<m.path_progress_m.size() && std::isfinite(m.path_progress_m[i])) a.progress_m=m.path_progress_m[i];
        for(size_t j=m.path_first[i];j<size_t(m.path_first[i])+m.path_count[i];++j)
            a.segments.push_back({uint8_t(m.path_kind[j]),double(m.path_length_m[j]),uint64_t(m.path_item_uid[j]),int(m.path_node_in[j]),int(m.path_node_out[j]),
                                  int(m.path_curve_first[j]),int(m.path_curve_last[j])});
        for(size_t j=m.slot_first[i];j<size_t(m.slot_first[i])+m.slot_count[i];++j) a.slots.push_back({int(m.slot_segment[j]),int(m.slot_curve[j])});
        for(size_t j=m.blinker_first[i];j<size_t(m.blinker_first[i])+m.blinker_count[i];++j)
            a.blinkers.push_back({m.blinker_side[j]==1?-1:m.blinker_side[j]==2?1:0,double(m.blinker_start_m[j]),double(m.blinker_end_m[j])});
        out.push_back(std::move(a));
    }
    return out;
}

// Short text of a verdict for the log: "leaves (uid: leaves at node 2 on segment 0, no slot of curve 12)".
inline std::string intent_text(const IntentVerdict& v) {
    return std::string(exit_intent_name(v.exit))+" ("+(v.by.empty()?"":v.by+": ")+v.why+")";
}

} // namespace planning
