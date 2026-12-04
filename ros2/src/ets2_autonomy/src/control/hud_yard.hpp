#pragma once
// The yard path on the HUD (S43; hud_node.cpp, docs/24 part 0's rule: one element per thing the driver needs
// to know). While drive_speed's yard mode drives a plan (/ets2/planning/yard_status state "executing", the
// status at most status_max_age_s 1 s old) hud_node paints the plan (/ets2/planning/yard_path, C5 base_link
// points) as road/yard_path strokes. Why it is needed: in a yard the truck reverses along a path nobody sees
// otherwise, and the driver watching must tell early whether it goes where it should (into the chosen spot,
// under the trailer, out onto the lane) to brake in time.
//   - the segment being driven (the maneuver's segment, status exec.segment; else the one with the point
//     nearest base_link), from its point nearest base_link to its end: 0.2 m wide, 3 px, neutral at 0.5
//     (as LCC's ribbon: the path the truck follows now);
//   - the segments after it (each after a stop and a change of direction): 0.12 m, 2 px, neutral at 0.25.
// No text on the road (the decal paints lines only); the launcher's window shows drive_speed's "Yard ..."
// lines (the state, a failure's reason). Points every spacing_m (0.5 m; C5 has one every 0.1 m), at most
// max_strokes (4): the decal has 8, LCC's and ACC's marks use up to 3 and are off while the yard mode
// drives (its AssistState is the off one).
#include "hud_marks.hpp"
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace hud {

struct YardPathPoint {double x=0,y=0;int direction=1;};
struct YardPathSettings {
    double spacing_m=.5,status_max_age_s=1;
    std::size_t max_strokes=4;
    double width_now_m=.2,px_now=3,width_next_m=.12,px_next=2;
    float alpha_now=.5f,alpha_next=.25f;
};

inline bool yard_path_shown(const std::string& state,double status_age_s,const YardPathSettings& s={}) {
    return state=="executing" && status_age_s>=0 && status_age_s<=s.status_max_age_s;
}

// segment: the maneuver's segment index (none or out of range: the segment of the point nearest the truck).
inline std::vector<Stroke> yard_path_strokes(const std::vector<YardPathPoint>& path,std::optional<std::size_t> segment,double ego_x,double ego_y,
                                             const YardPathSettings& s={}) {
    std::vector<Stroke> out;
    // Segments [begin, end): runs of one direction (C5 repeats the point of a change of direction).
    std::vector<std::pair<std::size_t,std::size_t>> segs;
    for(std::size_t i=1,begin=0;i<=path.size();++i)
        if(i==path.size() || path[i].direction!=path[i-1].direction) {if(i>begin) segs.emplace_back(begin,i);begin=i;}
    if(segs.empty()) return out;
    const auto nearest=[&](std::size_t a,std::size_t b) {
        std::size_t best=a;double d=std::numeric_limits<double>::infinity();
        for(std::size_t i=a;i<b;++i) if(const double e=std::hypot(path[i].x-ego_x,path[i].y-ego_y);e<d) {d=e;best=i;}
        return best;
    };
    std::size_t cur=0;
    if(segment && *segment<segs.size()) cur=*segment;
    else {
        const auto i=nearest(0,path.size());
        while(cur+1<segs.size() && segs[cur].second<=i) ++cur;
    }
    // Points spacing_m apart from a to b (the last one kept).
    const auto thin=[&](std::size_t a,std::size_t b) {
        Points p;
        for(std::size_t i=a;i<b;++i) {
            const bool last=i+1==b;
            if(p.empty() || last || std::hypot(path[i].x-p.back()[0],path[i].y-p.back()[1])>=s.spacing_m) p.push_back({path[i].x,path[i].y});
        }
        return p;
    };
    for(std::size_t k=cur;k<segs.size() && out.size()<s.max_strokes;++k) {
        const bool now=k==cur;
        std::size_t a=segs[k].first;const std::size_t b=segs[k].second;
        if(now) {a=nearest(a,b);if(b-a<2) a=b>=2 && b-2>=segs[k].first?b-2:segs[k].first;}
        auto pts=thin(a,b);
        if(pts.size()<2) continue;
        out.push_back({"yard_path",std::move(pts),now?s.width_now_m:s.width_next_m,now?s.px_now:s.px_next,
                       {neutral[0],neutral[1],neutral[2],now?s.alpha_now:s.alpha_next}});
    }
    return out;
}

} // namespace hud
