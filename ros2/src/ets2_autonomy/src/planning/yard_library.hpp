#pragma once
// The yard library (C8, docs/42): every company yard of the map as C6 files in one folder
// (bridge/recordings/yards/<game_version>/, map_lane_provider --export-yard-library) with an
// index.json; finds the yard of the current job's spots or of the truck's position and reads its C6
// file into a YardMap (planning/yard_map.hpp). No ROS (S38, P2-11f; the node is S43's).
//
// Reading (C6 -> YardMap, yard_map_from_json): format "ets2-yard" (another format is an error; another
// version only a warning: readers ignore unknown fields, docs/42); spots, outlines, obstacles,
// yard_roads, entrances with their lanes_in / lanes_out (C8; absent or empty: no lanes), triggers and the
// marker (S45: {x, y, z, source}; absent: marker.valid false).
// A spot's difficulty null is "", trailer_length_m null NaN.
//
// The index (index.json, format "ets2-yard-index"): one entry per yard file. A folder without a
// readable index.json is read anyway: a warning, then every *.json of format ets2-yard in it is read
// and its entry made by C8's rule (bbox: the outlines', spots' and entrances' points, no margin; without
// outlines the spots, entrances and the company point). index.json's game_version that differs from the
// game's is a warning only (no version gate, docs/01 S4): check_game_version().
//
// Finding (C8's rules):
//   1. find_by_spots: the yards having a spot within 0.05 m and 0.5 deg (docs/42 pairing) of any of the
//      given job spots (JobTarget.spots[i] or source_spot). One: found. More: those whose company (and,
//      when given, city) match; one left: found, else not found ("ambiguous").
//   2. find_by_position: among the yards whose bbox grown by margin_m (20 m) holds (x, y), the one with
//      the nearest company point.
// map(): reads the yard's C6 file once and keeps it (thread safe).
#include "planning/yard_map.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace planning {

namespace yard_library_detail {
using json=nlohmann::json;
inline double number_or(const json& j,const char* key,double fallback) {
    const auto it=j.find(key);
    return it!=j.end() && it->is_number()?it->get<double>():fallback;
}
inline std::string string_of(const json& j,const char* key) {
    const auto it=j.find(key);
    if(it==j.end() || it->is_null()) return {};
    return it->is_string()?it->get<std::string>():it->dump();
}
inline YardXy xy(const json& p) {
    if(!p.is_array() || p.size()<2 || !p[0].is_number() || !p[1].is_number()) throw std::runtime_error("a point is not [x, y]");
    return {p[0].get<double>(),p[1].get<double>()};
}
inline std::vector<YardXy> line(const json& a) {
    std::vector<YardXy> out;
    if(a.is_array()) for(const auto& p:a) out.push_back(xy(p));
    return out;
}
inline std::vector<YardLane> lanes(const json& e,const char* key) {
    std::vector<YardLane> out;
    const auto it=e.find(key);
    if(it==e.end() || !it->is_array()) return out;
    for(const auto& l:*it) {
        if(!l.is_object()) continue;
        YardLane lane;lane.lane=string_of(l,"lane");lane.width_m=number_or(l,"width_m",3.5);
        if(!(lane.width_m>0)) lane.width_m=3.5;
        if(l.contains("pts")) lane.pts=line(l["pts"]);
        out.push_back(std::move(lane));
    }
    return out;
}
} // namespace yard_library_detail

// C6 JSON -> YardMap (the header's rule). Throws on another format or a malformed required field.
YardMap yard_map_from_json(const nlohmann::json& j);

YardMap read_yard_file(const std::filesystem::path& file);

struct YardIndexSpot {
    int index=0;
    YardDepot depot=YardDepot::Unload;
    std::string difficulty;
    double x=0,y=0,yaw=0;
};
struct YardIndexEntry {
    std::string file,company,city,company_item_uid,prefab_uid;
    YardXy company_point{0,0};
    std::array<double,4> bbox{0,0,0,0};     // x_min, y_min, x_max, y_max
    std::vector<YardIndexSpot> spots;
    int entrances=0,outlines=0;
};

// C8's index entry of a yard (bbox by C8's rule).
YardIndexEntry yard_index_entry(const YardMap& m,const std::string& file);

struct YardPose {double x=0,y=0,yaw=0;};

struct YardFind {
    int yard=-1;                 // index into YardLibrary::yards(); -1 not found
    int spot=-1;                 // the matching spot's C6 index (find_by_spots)
    std::string why;             // not found: why; found: how ("spot", "spot and company", "position")
    bool found() const {return yard>=0;}
};

struct YardLibrarySettings {
    double same_spot_m=.05,same_spot_rad=.5*std::numbers::pi/180;   // C6 pairing
    double position_margin_m=20;                                     // C8 rule 2
};

class YardLibrary {
public:
    explicit YardLibrary(const YardLibrarySettings& s={}):s_(s) {}
    YardLibrary(const YardLibrary&)=delete;
    YardLibrary& operator=(const YardLibrary&)=delete;

    // Reads dir/index.json, or every yard file of dir without it (a warning). False when no yard was found.
    bool load(const std::filesystem::path& dir);

    const std::filesystem::path& dir() const {return dir_;}
    const std::vector<YardIndexEntry>& yards() const {return yards_;}
    const std::vector<std::string>& warnings() const {return warnings_;}
    const std::string& game_version() const {return game_version_;}
    // A warning when the game's version differs from the library's (nothing is refused).
    std::string check_game_version(const std::string& game) const {
        if(game.empty() || game_version_.empty() || game==game_version_) return {};
        return "yard library made for game "+game_version_+", the game is "+game+": used anyway";
    }

    bool same_spot(const YardIndexSpot& s,const YardPose& p) const {
        return std::hypot(s.x-p.x,s.y-p.y)<=s_.same_spot_m && std::abs(std::remainder(s.yaw-p.yaw,2*std::numbers::pi))<=s_.same_spot_rad;
    }

    // C8 rule 1. company / city: the JobTarget's company id and (optional) the city id.
    YardFind find_by_spots(std::span<const YardPose> spots,const std::string& company="",const std::string& city="") const;
    YardFind find_by_spot(const YardPose& spot,const std::string& company="",const std::string& city="") const {
        return find_by_spots(std::span<const YardPose>(&spot,1),company,city);
    }
    // C8 rule 2.
    YardFind find_by_position(double x,double y) const;

    // The yard's C6 file (read once). nullptr when unreadable (the error in *error).
    std::shared_ptr<const YardMap> map(int yard,std::string* error=nullptr) const;

private:
    static YardIndexEntry entry_from_json(const nlohmann::json& y);

    YardLibrarySettings s_;
    std::filesystem::path dir_;
    std::vector<YardIndexEntry> yards_;
    std::vector<std::string> warnings_;
    std::string game_version_;
    mutable std::mutex mutex_;
    mutable std::map<std::string,std::shared_ptr<const YardMap>> cache_;
};

} // namespace planning
