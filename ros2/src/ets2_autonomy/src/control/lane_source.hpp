#pragma once
// The map provider's lane files as drive_speed reads them: the followed lane (path_file: in cruise
// mode the provider's follow output, map_lane_provider --follow) and the same-direction lanes
// beside it (<file>.left/.right.json, only where such a lane exists).
// A file is parsed once per version: reading a file whose modification time and size are the same
// as at its last successful parse gives a copy of that parse, i.e. what parsing it again gives (a
// LanePath fresh from the file: progress 0, untracked). drive_speed reads the side lane every frame
// while a lane change waits for a gap, and all three files every 0.25 s while the truck is off its
// lane; the provider rewrites them at most twice a second (--period-s 0.5). The provider replaces a file whole (written to a
// temporary file, then moved over it), so a new version has a new modification time; only a new
// version with the same time and size as the cached one would be missed. A failed parse is not
// kept (the next read tries again: no lane on that side, or a file being replaced), nor is a file
// whose time or size cannot be read. Splicing a newer revision into the lane in use
// (LanePath::extend) reads the file each time, as before (4 Hz). No ROS here.
#include "path_following.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <system_error>

class LaneSource {
public:
    explicit LaneSource(std::string path_file):path_(std::move(path_file)) {}
    const std::string& path_file() const {return path_;}
    // side 0: path_file; -1/1: its left/right lane, <file>.left.json / <file>.right.json.
    std::string file(int side) const {
        if(!side) return path_;
        const auto dot=path_.rfind('.');
        return path_.substr(0,dot)+(side<0?".left":".right")+(dot==std::string::npos?"":path_.substr(dot));
    }
    // The lane in that file, a new object the caller tracks; throws as LanePath(file) does.
    std::unique_ptr<LanePath> load(int side) {
        const auto name=file(side);
        // Unknown time or size (no file, or a name the filesystem library cannot convert): parse.
        std::error_code error;std::filesystem::file_time_type time{};std::uintmax_t size=0;
        try {
            time=std::filesystem::last_write_time(name,error);
            if(!error) size=std::filesystem::file_size(name,error);
        } catch(const std::exception&) {error=std::make_error_code(std::errc::invalid_argument);}
        auto& cached=cache_[side+1];
        if(!error && cached && cached->time==time && cached->size==size) return std::make_unique<LanePath>(*cached->lane);
        cached.reset();
        ++parses_;
        auto lane=std::make_shared<const LanePath>(name);
        if(!error) cached=Version{time,size,lane};
        return std::make_unique<LanePath>(*lane);
    }
    // As load(), nullptr when the file cannot be used.
    std::unique_ptr<LanePath> read(int side) {
        try {return load(side);} catch(const std::exception&) {return nullptr;}
    }
    // A newer revision of that file spliced into lane (LanePath::extend); throws as it does.
    size_t extend(LanePath& lane,int side) const {return lane.extend(file(side));}
    // Parses attempted so far (tests).
    size_t parses() const {return parses_;}
private:
    struct Version {std::filesystem::file_time_type time;std::uintmax_t size;std::shared_ptr<const LanePath> lane;};
    std::string path_;
    std::optional<Version> cache_[3];  // left, followed, right
    size_t parses_=0;
};

// The lane in use no longer continues in its file (a side lane file gone, the followed file reset to
// another path): the same lane from whichever of the three files has it now, in the order followed,
// left, right. The same lane: at the truck's point (x, y) its offset from the file's lane is within
// 0.3 m of its offset from the lane in use and the two headings within 0.05 rad. ds: the file's lane
// distance at the truck less the lane in use's there (a merge in progress moves its start by it);
// a truck short of the file's first point (the provider starts a reset file at the truck) has a
// negative lane distance along the first point's tangent.
// seen: the path ids of the files read up to the one taken (0: none, or not read).
struct TakenLane {std::unique_ptr<LanePath> lane;int side=0;double ds=0;std::array<long long,3> seen{0,0,0};};
template<class Source>
inline TakenLane take_over_lane(Source& source,const LanePath& lane,double x,double y) {
    const auto here=lane.project(x,y,lane.progress,lane.progress+LanePath::track_window_m).s;
    const auto offset=lane.offset(x,y,here),heading=lane.heading(here);
    TakenLane out;
    for(const int side:{0,-1,1}) {
        auto fresh=source.read(side);
        if(!fresh) continue;
        out.seen[size_t(side+1)]=fresh->path_id;
        const auto p=fresh->track(x,y,heading);
        if(std::abs(fresh->offset(x,y,p.s)-offset)>.3 || std::abs(std::remainder(fresh->heading(p.s)-heading,2*std::numbers::pi))>.05) continue;
        const auto first=fresh->local(0);
        const double along=p.s>0?p.s:std::min(0.0,(x-first.x)*std::cos(first.heading)+(y-first.y)*std::sin(first.heading));
        out.ds=along-here;out.side=side;out.lane=std::move(fresh);
        break;
    }
    return out;
}
