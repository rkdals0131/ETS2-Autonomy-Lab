#pragma once
// The map provider's three lane files as the planner reads them (planner_node.cpp, sim_city): the followed lane
// (path_file), the same-direction lanes beside it (<file>.left.json, <file>.right.json), and which of them holds
// drive_speed's lane in use (AssistState's lane_path_id, lane_source and lateral_offset_m). The world's lane is
// that one, so the tree, the stop point and the neural policy's scene follow the lane drive_speed steers on, also from a lane
// change's start (drive_speed takes its target then) and while the provider's followed file is another lane. No
// ROS here.
#include "control/path_following.hpp"
#include "control/speed_limit_preview.hpp"
#include "planning/world.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <fstream>
#include <optional>
#include <string>

namespace planning {

// One file as read: its parsed contents (null: no file, or one that does not parse) and its lane (none: no lane in
// it, a no-lane file, or contents LanePath refuses). Both come from the same read.
struct LaneFile {nlohmann::json data;std::optional<LanePath> lane;};
// side 0: path_file; -1/1: <file>.left.json / <file>.right.json.
inline std::string lane_file_name(const std::string& path_file,int side) {
    if(!side) return path_file;
    const auto dot=path_file.rfind('.');
    return path_file.substr(0,dot)+(side<0?".left":".right")+(dot==std::string::npos?"":path_file.substr(dot));
}
// The planner polls the provider's files together. On Windows parsing the
// stream a character at a time can consume a large part of one 10 Hz tick.
// Read each file through a single handle, including when a provider replaces
// it during the read. Missing or partial input still clears the old data.
inline nlohmann::json read_map_json(const std::string& file) {
    try {
        std::ifstream input(file,std::ios::binary|std::ios::ate);
        const std::streamoff length=input.tellg();
        if(length<=0) return nullptr;
        std::string text(static_cast<size_t>(length),'\0');
        if(!input.seekg(0).read(text.data(),length)) return nullptr;
        return nlohmann::json::parse(text);
    } catch(const std::exception&) {return nullptr;}
}
inline LaneFile read_lane_file(const std::string& file) {
    LaneFile out;
    out.data=read_map_json(file);
    if(out.data.is_null()) return out;
    try {out.lane=LanePath::of_data(out.data);} catch(const std::exception&) {}
    return out;
}
// [0] left, [1] the followed file, [2] right.
using LaneFiles=std::array<LaneFile,3>;
inline const LaneFile& lane_file(const LaneFiles& files,int side) {return files[size_t(side+1)];}
inline LaneFiles read_lane_files(const std::string& path_file) {
    return {read_lane_file(lane_file_name(path_file,-1)),read_lane_file(path_file),read_lane_file(lane_file_name(path_file,1))};
}

// drive_speed's lane in use: its path id, the file it came from (0 followed, -1/1 left/right) and the offset of
// the truck from it (left positive).
struct LaneInUse {long long path_id=0;int side=0;double offset=NAN;};

// The file (-1, 0, 1) whose lane is drive_speed's lane in use, for the truck at (x, y), in this order: the file with
// its path id (a wide turn drive_speed spliced into its lane moves its offset away from the file's lane); a file
// whose lane has the truck at drive_speed's offset (the two differ by at most half its width), the one it named
// first, else the nearest offset (a replay's provider numbers its paths anew); the file it named; the followed file.
inline int lane_in_use_file(const LaneFiles& files,const std::optional<LaneInUse>& in_use,double x,double y) {
    if(!in_use || !in_use->path_id) return 0;
    int best=0,best_rank=0;double best_miss=INFINITY;
    for(const int side:{-1,0,1}) {
        const auto& lane=lane_file(files,side).lane;
        if(!lane || lane->points.size()<2) continue;
        if(lane->path_id==in_use->path_id) return side;
        const auto p=lane->project(x,y);
        const double miss=std::abs(lane->offset(x,y,p.s)-in_use->offset);
        const bool at=miss<=lane->width/2,named=side==in_use->side;
        const int rank=at && named?3:at?2:named?1:0;
        if(rank>best_rank || (rank==2 && best_rank==2 && miss<best_miss)) {best=side;best_rank=rank;best_miss=miss;}
    }
    return best;
}

// The world's lanes from the files with the followed lane from file followed (lane_in_use_file): that lane and its
// file's events (route, traffic lights, barriers, junctions with their conflicts' stops, speed limits, end_reason),
// and the lanes beside it with their lights, barriers and junctions: for the followed file the left and right files,
// for a side file the followed file on the other side and none beyond.
inline void load_world_lanes(World& w,const LaneFiles& files,int followed,const JunctionStopSettings& stops) {
    w.route.clear();w.lights.clear();w.left_lights.clear();w.right_lights.clear();
    w.barriers.clear();w.left_barriers.clear();w.right_barriers.clear();w.lane_end_reason.clear();
    w.junctions.clear();w.left_junctions.clear();w.right_junctions.clear();w.conflicts.clear();w.speed_limits.clear();
    const auto& own=lane_file(files,followed);
    w.lane=own.lane;
    const auto events=[](const LaneFile& f) {
        return f.data.is_object() && f.data.contains("events") && f.data.at("events").is_array()?f.data.at("events"):nlohmann::json::array();
    };
    if(own.data.is_object() && own.data.contains("end_reason") && own.data.at("end_reason").is_string()) w.lane_end_reason=own.data.at("end_reason").get<std::string>();
    // An event with a field of another type ends the file's events there.
    try {
        for(const auto& e:events(own)) {
            if(!e.is_object()) continue;
            if(e.value("type","")=="route_lane_mismatch")
                w.route.push_back({e.value("s",0.0),e.value("lanes_ok",std::vector<int>{}),e.value("lane",0),e.value("leave_s",e.value("s",0.0))});
            else if(auto light=traffic_light_event(e)) w.lights.push_back(std::move(*light));
            else if(auto barrier=barrier_event(e)) w.barriers.push_back(std::move(*barrier));
            else if(auto junction=junction_event(e)) w.junctions.push_back(std::move(*junction));
            else if(auto conflict=conflict_event(e)) w.conflicts.push_back(std::move(*conflict));
            else if(auto limit=speed_limit_event(e)) w.speed_limits.push_back(*limit);
        }
    } catch(const std::exception&) {}
    std::stable_sort(w.speed_limits.begin(),w.speed_limits.end(),[](const SpeedLimitEvent& a,const SpeedLimitEvent& b) {return a.s<b.s;});
    if(w.lane) junction_conflict_stops(w.junctions,w.conflicts,*w.lane,stops);
    for(const int side:{-1,1}) {
        auto& lane=side<0?w.left:w.right;
        lane.reset();
        const int from=followed+side;
        if(from<-1 || from>1) continue;
        const auto& file=lane_file(files,from);
        lane=file.lane;
        if(!lane) continue;
        auto& lights=side<0?w.left_lights:w.right_lights;
        auto& barriers=side<0?w.left_barriers:w.right_barriers;
        auto& junctions=side<0?w.left_junctions:w.right_junctions;
        std::vector<Conflict> conflicts;
        try {
            for(const auto& e:events(file)) {
                if(!e.is_object()) continue;
                if(auto light=traffic_light_event(e)) lights.push_back(std::move(*light));
                else if(auto barrier=barrier_event(e)) barriers.push_back(std::move(*barrier));
                else if(auto junction=junction_event(e)) junctions.push_back(std::move(*junction));
                else if(auto conflict=conflict_event(e)) conflicts.push_back(std::move(*conflict));
            }
        } catch(const std::exception&) {}
        junction_conflict_stops(junctions,conflicts,*lane,stops);
    }
}

} // namespace planning
