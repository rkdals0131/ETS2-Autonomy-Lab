#include "planning/yard_library.hpp"

namespace planning {

static YardDepot depot_of(const nlohmann::json& spot) {
    const auto name=spot.value("depot","unload");
    return name=="load"?YardDepot::Load:name=="service"?YardDepot::Service:YardDepot::Unload;
}

YardMap yard_map_from_json(const nlohmann::json& j) {
    using namespace yard_library_detail;
    if(!j.is_object() || j.value("format","")!="ets2-yard") throw std::runtime_error("not an ets2-yard file");
    YardMap m;
    m.kind=j.value("kind","company");
    m.company=string_of(j,"company");m.city=string_of(j,"city");m.company_item_uid=string_of(j,"company_item_uid");
    m.prefab_uid=string_of(j,"prefab_uid");m.game_version=string_of(j,"game_version");
    if(j.contains("company_point") && !j["company_point"].is_null()) m.company_point=xy(j["company_point"]);
    for(const auto& s:j.value("spots",json::array())) {
        YardSpot p;
        p.index=s.value("index",0);
        p.depot=depot_of(s);
        p.difficulty=string_of(s,"difficulty");
        p.trailer_length_m=number_or(s,"trailer_length_m",std::numeric_limits<double>::quiet_NaN());
        p.x=s.at("x").get<double>();p.y=s.at("y").get<double>();p.z=number_or(s,"z",0.0);p.yaw=s.at("yaw").get<double>();
        m.spots.push_back(std::move(p));
    }
    for(const auto& p:j.value("outlines",json::array())) m.outlines.push_back(line(p));
    if(!j.contains("solids")) throw std::runtime_error("yard file without solids: export the yard library again");
    for(const char* key:{"solids","solids_movable","floor_boxes"}) {
        if(std::string_view(key)=="solids_movable") m.fixed_count=m.obstacles.size();
        for(const auto& b:j.value(key,json::array())) {
            const double x0=b.at(0).get<double>(),y0=b.at(1).get<double>(),x1=b.at(2).get<double>(),y1=b.at(3).get<double>();
            (std::string_view(key)=="floor_boxes"?m.floor:m.obstacles).push_back({{x0,y0},{x1,y0},{x1,y1},{x0,y1}});
        }
    }
    // Some islands sit on road or terrain quads with no triangle under the pumps.
    // Keep holes in each ground polygon by traversing the bridge to its ring both ways.
    if(j.contains("floor_boxes") && j.contains("surfaces")) for(const auto& surface:j.at("surfaces")) {
        const auto kind=surface.value("kind","");
        const bool excluded=kind=="structure" || kind=="water" || kind=="vegetation";
        if(kind=="none") continue;
        auto poly=line(surface.at("outer"));
        if(poly.empty()) continue;
        poly.push_back(poly.front());
        for(const auto& h:surface.value("holes",json::array())) {
            const auto hole=line(h);
            if(hole.empty()) continue;
            poly.insert(poly.end(),hole.begin(),hole.end());
            poly.push_back(hole.front());poly.push_back(poly.front());
        }
        (excluded?m.non_floor:m.terrain).push_back(std::move(poly));
    }
    for(const auto& p:j.value("yard_roads",json::array())) m.yard_roads.push_back(line(p));
    for(const auto& e:j.value("entrances",json::array())) {
        YardEntrance en;
        en.x=e.at("x").get<double>();en.y=e.at("y").get<double>();en.yaw_in=e.at("yaw_in").get<double>();
        en.lanes_in=lanes(e,"lanes_in");en.lanes_out=lanes(e,"lanes_out");
        m.entrances.push_back(std::move(en));
    }
    if(const auto mk=j.find("marker");mk!=j.end() && mk->is_object() && mk->contains("x") && mk->contains("y") && (*mk)["x"].is_number() && (*mk)["y"].is_number()) {
        m.marker.valid=true;m.marker.x=(*mk)["x"].get<double>();m.marker.y=(*mk)["y"].get<double>();
        m.marker.source=string_of(*mk,"source");
    }
    return m;
}

YardMap read_yard_file(const std::filesystem::path& file) {
    std::ifstream in(file,std::ios::binary);
    if(!in) throw std::runtime_error("cannot open "+file.string());
    auto m=yard_map_from_json(nlohmann::json::parse(in));
    m.file=file.filename().string();
    return m;
}

YardIndexEntry yard_index_entry(const YardMap& m,const std::string& file) {
    YardIndexEntry e;
    e.kind=m.kind;e.file=file;e.company=m.company;e.city=m.city;e.company_item_uid=m.company_item_uid;e.prefab_uid=m.prefab_uid;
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

bool YardLibrary::load(const std::filesystem::path& dir) {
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
            if(j.value("version",0)<2 || j.value("version",0)>5) warnings_.push_back("index.json: version "+j.value("version",json(nullptr)).dump()+" (this reader knows 2 through 5); read anyway");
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

YardFind YardLibrary::find_by_spots(std::span<const YardPose> spots,const std::string& company,const std::string& city) const {
    YardFind out;
    std::vector<std::pair<int,int>> hits;   // yard, spot index
    for(std::size_t y=0;y<yards_.size();++y) {
        if(!company.empty() && yards_[y].kind!="company") continue;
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

YardFind YardLibrary::find_by_position(double x,double y,const std::string& prefab) const {
    YardFind out;
    double best=std::numeric_limits<double>::infinity();
    const double g=s_.position_margin_m;
    for(std::size_t k=0;k<yards_.size();++k) {
        if(!prefab.empty() && prefab!=yards_[k].prefab_uid) continue;
        const auto& b=yards_[k].bbox;
        if(x<b[0]-g || x>b[2]+g || y<b[1]-g || y>b[3]+g) continue;
        const double d=std::hypot(x-yards_[k].company_point[0],y-yards_[k].company_point[1]);
        if(d<best) {best=d;out.yard=int(k);}
    }
    out.why=out.found()?"position":"no yard within "+std::to_string(int(g))+" m of the truck";
    return out;
}

std::shared_ptr<const YardMap> YardLibrary::map(int yard,std::string* error) const {
    if(yard<0 || std::size_t(yard)>=yards_.size()) {if(error) *error="no such yard";return nullptr;}
    const auto& file=yards_[std::size_t(yard)].file;
    {
        std::scoped_lock lock(mutex_);
        if(const auto it=cache_.find(file);it!=cache_.end()) return it->second;
    }
    try {
        auto m=std::make_shared<const YardMap>(read_yard_file(dir_/file));
        const auto& index=yards_[std::size_t(yard)];
        if(index.kind!=m->kind || (!index.prefab_uid.empty() && index.prefab_uid!=m->prefab_uid))
            throw std::runtime_error("site does not match the library index");
        std::scoped_lock lock(mutex_);
        cache_[file]=m;
        return m;
    } catch(const std::exception& e) {
        if(error) *error=file+": "+e.what();
        return nullptr;
    }
}

YardIndexEntry YardLibrary::entry_from_json(const nlohmann::json& y) {
    using namespace yard_library_detail;
    YardIndexEntry e;
    e.kind=y.value("kind","company");
    e.file=y.at("file").get<std::string>();
    e.company=string_of(y,"company");e.city=string_of(y,"city");e.company_item_uid=string_of(y,"company_item_uid");e.prefab_uid=string_of(y,"prefab_uid");
    if(y.contains("company_point") && !y["company_point"].is_null()) e.company_point=xy(y["company_point"]);
    const auto& b=y.at("bbox");
    if(!b.is_array() || b.size()!=4) throw std::runtime_error(e.file+": bbox is not [x_min, y_min, x_max, y_max]");
    for(std::size_t k=0;k<4;++k) e.bbox[k]=b[k].get<double>();
    for(const auto& s:y.value("spots",json::array())) {
        YardIndexSpot p;
        p.index=s.value("index",0);p.depot=depot_of(s);
        p.difficulty=string_of(s,"difficulty");p.x=s.at("x").get<double>();p.y=s.at("y").get<double>();p.yaw=s.at("yaw").get<double>();
        e.spots.push_back(std::move(p));
    }
    e.entrances=y.value("entrances",0);e.outlines=y.value("outlines",0);
    return e;
}

}  // namespace planning
