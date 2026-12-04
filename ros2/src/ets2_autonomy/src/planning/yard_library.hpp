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
inline YardMap yard_map_from_json(const nlohmann::json& j) {
    using namespace yard_library_detail;
    if(!j.is_object() || j.value("format","")!="ets2-yard") throw std::runtime_error("not an ets2-yard file");
    YardMap m;
    m.company=string_of(j,"company");m.city=string_of(j,"city");m.company_item_uid=string_of(j,"company_item_uid");
    m.prefab_uid=string_of(j,"prefab_uid");m.descriptor=string_of(j,"descriptor");m.game_version=string_of(j,"game_version");
    if(j.contains("company_point") && !j["company_point"].is_null()) m.company_point=xy(j["company_point"]);
    for(const auto& s:j.value("spots",json::array())) {
        YardSpot p;
        p.index=s.value("index",0);p.uid=string_of(s,"uid");
        p.depot=s.value("depot","unload")=="load"?YardDepot::Load:YardDepot::Unload;
        p.difficulty=string_of(s,"difficulty");
        p.trailer_length_m=number_or(s,"trailer_length_m",std::numeric_limits<double>::quiet_NaN());
        p.trailer_type=string_of(s,"trailer_type");
        p.x=s.at("x").get<double>();p.y=s.at("y").get<double>();p.z=number_or(s,"z",0.0);p.yaw=s.at("yaw").get<double>();
        m.spots.push_back(std::move(p));
    }
    for(const auto& p:j.value("outlines",json::array())) m.outlines.push_back(line(p));
    for(const auto& p:j.value("obstacles",json::array())) m.obstacles.push_back(line(p));
    for(const auto& p:j.value("yard_roads",json::array())) m.yard_roads.push_back(line(p));
    for(const auto& e:j.value("entrances",json::array())) {
        YardEntrance en;
        en.x=e.at("x").get<double>();en.y=e.at("y").get<double>();en.yaw_in=e.at("yaw_in").get<double>();en.how=string_of(e,"how");
        en.lanes_in=lanes(e,"lanes_in");en.lanes_out=lanes(e,"lanes_out");
        m.entrances.push_back(std::move(en));
    }
    for(const auto& t:j.value("triggers",json::array())) {
        if(!t.is_object() || !t.contains("x") || !t.contains("y")) continue;
        YardTrigger tr;
        tr.action=string_of(t,"action");tr.id=string_of(t,"id");
        tr.x=t["x"].get<double>();tr.y=t["y"].get<double>();tr.range_m=number_or(t,"range_m",0.0);
        tr.manual=t.value("manual",false);
        m.triggers.push_back(std::move(tr));
    }
    if(const auto mk=j.find("marker");mk!=j.end() && mk->is_object() && mk->contains("x") && mk->contains("y") && (*mk)["x"].is_number() && (*mk)["y"].is_number()) {
        m.marker.valid=true;m.marker.x=(*mk)["x"].get<double>();m.marker.y=(*mk)["y"].get<double>();m.marker.z=number_or(*mk,"z",0.0);
        m.marker.source=string_of(*mk,"source");
    }
    return m;
}

inline YardMap read_yard_file(const std::filesystem::path& file) {
    std::ifstream in(file,std::ios::binary);
    if(!in) throw std::runtime_error("cannot open "+file.string());
    auto m=yard_map_from_json(nlohmann::json::parse(in));
    m.file=file.filename().string();
    return m;
}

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
inline YardIndexEntry yard_index_entry(const YardMap& m,const std::string& file) {
    YardIndexEntry e;
    e.file=file;e.company=m.company;e.city=m.city;e.company_item_uid=m.company_item_uid;e.prefab_uid=m.prefab_uid;
    e.company_point=m.company_point;e.entrances=int(m.entrances.size());e.outlines=int(m.outlines.size());
    double lo_x=1e300,lo_y=1e300,hi_x=-1e300,hi_y=-1e300;
    const auto grow=[&](double x,double y) {lo_x=std::min(lo_x,x);lo_y=std::min(lo_y,y);hi_x=std::max(hi_x,x);hi_y=std::max(hi_y,y);};
    for(const auto& poly:m.outlines) for(const auto& p:poly) grow(p[0],p[1]);
    for(const auto& s:m.spots) grow(s.x,s.y);
    for(const auto& en:m.entrances) grow(en.x,en.y);
    if(m.outlines.empty()) grow(m.company_point[0],m.company_point[1]);
    if(lo_x<=hi_x) e.bbox={lo_x,lo_y,hi_x,hi_y};
    else e.bbox={m.company_point[0],m.company_point[1],m.company_point[0],m.company_point[1]};
    for(const auto& s:m.spots) e.spots.push_back({s.index,s.depot,s.difficulty,s.x,s.y,s.yaw});
    return e;
}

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
    bool load(const std::filesystem::path& dir) {
        namespace fs=std::filesystem;
        using json=nlohmann::json;
        dir_=dir;yards_.clear();warnings_.clear();game_version_.clear();
        {std::scoped_lock lock(mutex_);cache_.clear();}
        const auto index=dir/"index.json";
        bool indexed=false;
        if(fs::is_regular_file(index)) {
            try {
                std::ifstream in(index,std::ios::binary);
                const auto j=json::parse(in);
                if(j.value("format","")!="ets2-yard-index") warnings_.push_back("index.json: format is not ets2-yard-index; read anyway");
                if(j.value("version",0)!=1) warnings_.push_back("index.json: version "+j.value("version",json(nullptr)).dump()+" (this reader knows 1); read anyway");
                game_version_=j.value("game_version","");
                for(const auto& y:j.at("yards")) yards_.push_back(entry_from_json(y));
                indexed=true;
            } catch(const std::exception& e) {
                warnings_.push_back(std::string("index.json unreadable (")+e.what()+"): reading every yard file");
                yards_.clear();
            }
        } else warnings_.push_back("no index.json in "+dir.string()+": reading every yard file");
        if(!indexed && fs::is_directory(dir)) {
            std::vector<fs::path> files;
            for(const auto& f:fs::directory_iterator(dir)) if(f.is_regular_file() && f.path().extension()==".json" && f.path().filename()!="index.json") files.push_back(f.path());
            std::sort(files.begin(),files.end());
            for(const auto& f:files) {
                try {
                    auto m=std::make_shared<YardMap>(read_yard_file(f));
                    if(game_version_.empty()) game_version_=m->game_version;
                    yards_.push_back(yard_index_entry(*m,f.filename().string()));
                    std::scoped_lock lock(mutex_);
                    cache_[f.filename().string()]=std::move(m);
                } catch(const std::exception& e) {
                    // Not a yard file (another format) or broken: left out.
                    warnings_.push_back(f.filename().string()+": "+e.what());
                }
            }
        }
        if(yards_.empty()) warnings_.push_back("no yards in "+dir.string());
        return !yards_.empty();
    }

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
    YardFind find_by_spots(std::span<const YardPose> spots,const std::string& company="",const std::string& city="") const {
        YardFind out;
        std::vector<std::pair<int,int>> hits;   // yard, spot index
        for(std::size_t y=0;y<yards_.size();++y) {
            for(const auto& s:yards_[y].spots) {
                bool hit=false;
                for(const auto& p:spots) if(std::isfinite(p.x) && same_spot(s,p)) {hit=true;break;}
                if(hit) {hits.emplace_back(int(y),s.index);break;}
            }
        }
        if(hits.empty()) {out.why="no yard has the job's spot";return out;}
        if(hits.size()==1) {out.yard=hits[0].first;out.spot=hits[0].second;out.why="spot";return out;}
        std::vector<std::pair<int,int>> named;
        for(const auto& h:hits) {
            const auto& e=yards_[std::size_t(h.first)];
            if(!company.empty() && e.company==company && (city.empty() || e.city==city)) named.push_back(h);
        }
        if(named.size()==1) {out.yard=named[0].first;out.spot=named[0].second;out.why="spot and company";return out;}
        out.why="ambiguous: "+std::to_string(hits.size())+" yards have the job's spot"+(company.empty()?std::string(" and no company id"):", "+std::to_string(named.size())+" of them "+company);
        return out;
    }
    YardFind find_by_spot(const YardPose& spot,const std::string& company="",const std::string& city="") const {
        return find_by_spots(std::span<const YardPose>(&spot,1),company,city);
    }
    // C8 rule 2.
    YardFind find_by_position(double x,double y) const {
        YardFind out;
        double best=std::numeric_limits<double>::infinity();
        const double g=s_.position_margin_m;
        for(std::size_t k=0;k<yards_.size();++k) {
            const auto& b=yards_[k].bbox;
            if(x<b[0]-g || x>b[2]+g || y<b[1]-g || y>b[3]+g) continue;
            const double d=std::hypot(x-yards_[k].company_point[0],y-yards_[k].company_point[1]);
            if(d<best) {best=d;out.yard=int(k);}
        }
        out.why=out.found()?"position":"no yard within "+std::to_string(int(g))+" m of the truck";
        return out;
    }

    // The yard's C6 file (read once). nullptr when unreadable (the error in *error).
    std::shared_ptr<const YardMap> map(int yard,std::string* error=nullptr) const {
        if(yard<0 || std::size_t(yard)>=yards_.size()) {if(error) *error="no such yard";return nullptr;}
        const auto& file=yards_[std::size_t(yard)].file;
        {
            std::scoped_lock lock(mutex_);
            if(const auto it=cache_.find(file);it!=cache_.end()) return it->second;
        }
        try {
            auto m=std::make_shared<const YardMap>(read_yard_file(dir_/file));
            std::scoped_lock lock(mutex_);
            cache_[file]=m;
            return m;
        } catch(const std::exception& e) {
            if(error) *error=file+": "+e.what();
            return nullptr;
        }
    }

private:
    static YardIndexEntry entry_from_json(const nlohmann::json& y) {
        using namespace yard_library_detail;
        YardIndexEntry e;
        e.file=y.at("file").get<std::string>();
        e.company=string_of(y,"company");e.city=string_of(y,"city");e.company_item_uid=string_of(y,"company_item_uid");e.prefab_uid=string_of(y,"prefab_uid");
        if(y.contains("company_point") && !y["company_point"].is_null()) e.company_point=xy(y["company_point"]);
        const auto& b=y.at("bbox");
        if(!b.is_array() || b.size()!=4) throw std::runtime_error(e.file+": bbox is not [x_min, y_min, x_max, y_max]");
        for(std::size_t k=0;k<4;++k) e.bbox[k]=b[k].get<double>();
        for(const auto& s:y.value("spots",json::array())) {
            YardIndexSpot p;
            p.index=s.value("index",0);p.depot=s.value("depot","unload")=="load"?YardDepot::Load:YardDepot::Unload;
            p.difficulty=string_of(s,"difficulty");p.x=s.at("x").get<double>();p.y=s.at("y").get<double>();p.yaw=s.at("yaw").get<double>();
            e.spots.push_back(std::move(p));
        }
        e.entrances=y.value("entrances",0);e.outlines=y.value("outlines",0);
        return e;
    }

    YardLibrarySettings s_;
    std::filesystem::path dir_;
    std::vector<YardIndexEntry> yards_;
    std::vector<std::string> warnings_;
    std::string game_version_;
    mutable std::mutex mutex_;
    mutable std::map<std::string,std::shared_ptr<const YardMap>> cache_;
};

} // namespace planning
