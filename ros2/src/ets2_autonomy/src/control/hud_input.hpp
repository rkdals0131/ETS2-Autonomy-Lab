#pragma once
// What hud_node takes from its inputs: points with finite coordinates, the traffic entries that
// every per-entry array covers, and the lead's distance for the status text.
#include "hud_path.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <string>

namespace hud {

inline bool finite(std::initializer_list<double> values) {
    return std::all_of(values.begin(),values.end(),[](double v) {return std::isfinite(v);});
}

// xy(element) gives the element's {x, y}; elements with a non-finite coordinate are left out.
template<class Range,class XY> Points finite_points(const Range& elements,XY xy) {
    Points out;
    for(const auto& e:elements) {
        const std::array<double,2> p=xy(e);
        if(finite({p[0],p[1]})) out.push_back(p);
    }
    return out;
}

// The number of entries every one of the parallel arrays holds.
inline std::size_t common_size(std::initializer_list<std::size_t> sizes) {
    return sizes.size()==0?0:std::min(sizes);
}

// "  lead 37 m" (whole metres, truncated) for a valid lead at a finite distance; "" otherwise.
inline std::string lead_text(bool valid,double gap_m) {
    if(!valid || !std::isfinite(gap_m) || std::abs(gap_m)>=1e6) return "";
    return "  lead "+std::to_string(static_cast<long>(gap_m))+" m";
}

} // namespace hud
