#pragma once
// Traffic, AI trailers, parked vehicles and trailers, and semaphores (traffic lights, barriers) read from the game's memory at
// the SDK frame end (docs/34 "메시지 설계"). Header-only and templated on the memory reader so
// the parsing runs game-free against a synthetic memory image (tests/world_read_test.cpp);
// the core reads its own process through copy_memory (vehicle.cpp).
//
// Offsets are hints from ot/schema/<version>/fields.json (docs/01 S4): every value read is
// checked (type getter, quaternion norm, AABB extents, state in its set, finite bounded times,
// bounded array sizes, bounded chains, printable bounded strings). A failed check drops only
// that item or that field and names the reason in the capture's notes, which go to the
// message's error string; nothing here turns off the rest of the capture, and no loop runs
// longer than a schema limit.
#include "../include/geometry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ot {
// The executable's mapped range: vtables and type getters must lie in it.
struct ImageRange {
    uintptr_t begin=0,end=0;
    bool contains(uintptr_t address) const {return address>=begin && address<end;}
};
namespace world {
using json=nlohmann::json;
inline constexpr float nan_f=std::numeric_limits<float>::quiet_NaN();
inline constexpr double nan_d=std::numeric_limits<double>::quiet_NaN();
// A heap object address of the 64-bit user space, 8-aligned.
inline bool object_pointer(uintptr_t p) {return p>=0x10000 && p<0x7FFFFFFF0000ull && p%8==0;}
inline bool user_pointer(uintptr_t p) {return p>=0x10000 && p<0x7FFFFFFF0000ull;}
template<class M,class T> bool get(const M& memory,uintptr_t address,T& value) {
    return address && memory.read(address,&value,sizeof(T));
}
// Item-level reasons (string literals), each with its count; bounded.
struct Notes {
    std::vector<std::pair<const char*,uint32_t>> items;
    void add(const char* reason) {
        for(auto& [r,n]:items) if(r==reason || std::strcmp(r,reason)==0) {++n;return;}
        if(items.size()<16) items.push_back({reason,1});
    }
    void merge(const Notes& other) {for(const auto& [r,n]:other.items) for(uint32_t i=0;i<n;++i) add(r);}
    bool empty() const {return items.empty();}
    void clear() {items.clear();}
    std::string text() const {
        std::string out;
        for(const auto& [r,n]:items) {if(!out.empty()) out+="; ";out+=r;if(n>1) out+=" ("+std::to_string(n)+")";}
        return out;
    }
};
// Bounded copy of a game string (string_dyn).
struct Name {
    uint8_t size=0;char text[64]{};
    std::string_view view() const {return {text,size};}
};
inline double round_to(double v,double scale) {return std::isfinite(v)?std::round(v*scale)/scale:v;}
inline json number_or_null(double v,double scale) {return std::isfinite(v)?json(round_to(v,scale)):json(nullptr);}

// get_type() of a traffic object: the vtable's getter slot holds `mov eax,imm32; ret` (B8 xx xx
// xx xx C3, 1.62.3.3 static analysis, docs/34). The body is read, never called. Cached by vtable.
class TypeCache {
public:
    template<class M> std::optional<uint32_t> type_of(const M& memory,const ImageRange& image,uintptr_t object,uintptr_t slot_offset,uintptr_t* vtable_out=nullptr) {
        uintptr_t vtable{};
        if(!object_pointer(object) || !get(memory,object,vtable) || !image.contains(vtable)) return std::nullopt;
        if(vtable_out) *vtable_out=vtable;
        return type_of_vtable(memory,image,vtable,slot_offset);
    }
    // The same for a vtable already read with the object (no read for the vtable pointer).
    template<class M> std::optional<uint32_t> type_of_vtable(const M& memory,const ImageRange& image,uintptr_t vtable,uintptr_t slot_offset) {
        if(!image.contains(vtable)) return std::nullopt;
        for(const auto& e:entries_) if(e.first==vtable) return e.second<0?std::nullopt:std::optional<uint32_t>(uint32_t(e.second));
        uintptr_t getter{};std::array<uint8_t,6> code{};int64_t type=-1;
        if(get(memory,vtable+slot_offset,getter) && image.contains(getter) && get(memory,getter,code) && code[0]==0xB8 && code[5]==0xC3) {
            uint32_t value;std::memcpy(&value,code.data()+1,4);type=value;
        }
        if(entries_.size()<256) entries_.push_back({vtable,type});
        return type<0?std::nullopt:std::optional<uint32_t>(uint32_t(type));
    }
private:
    std::vector<std::pair<uintptr_t,int64_t>> entries_;
};

// Placement and box checks (the probe's: research/world_probe.py).
inline const char* check_placement(const Placement& p) {
    for(float v:{p.x,p.y,p.z,p.w,p.qx,p.qy,p.qz}) if(!std::isfinite(v)) return "placement not finite";
    const double norm=std::sqrt(double(p.w)*p.w+double(p.qx)*p.qx+double(p.qy)*p.qy+double(p.qz)*p.qz);
    if(std::abs(norm-1)>.01) return "placement quaternion norm not 1";
    if(std::abs(p.x)>4096 || std::abs(p.y)>4096 || std::abs(p.z)>4096 || std::abs(p.cx)>1024 || std::abs(p.cz)>1024) return "placement out of map range";
    return nullptr;
}
inline const char* check_bounds(const float (&b)[6]) {
    for(float v:b) if(!std::isfinite(v)) return "box not finite";
    for(int i=0;i<3;++i) {const float e=b[i+3]-b[i];if(!(e>=.2f && e<=40.f)) return "box extents outside 0.2-40 m";}
    return nullptr;
}
// ROS world (x east = SCS X, y = -SCS Z, z up = SCS Y) and yaw of the SCS -Z forward axis.
struct RosPose {double x,y,z,yaw;};
inline std::optional<RosPose> ros_pose(const Placement& p,const Vec3& local_offset={0,0,0}) {
    Quaternion q{p.w,p.qx,p.qy,p.qz};double norm=0;
    for(auto v:q) {if(!std::isfinite(v)) return std::nullopt;norm+=v*v;}
    if(!norm || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return std::nullopt;
    for(auto& v:q) v/=std::sqrt(norm);
    const auto position=world_position(p);
    const auto offset=rotate(q,local_offset);const auto forward=rotate(q,{0,0,-1});
    return RosPose{position[0]+offset[0],-(position[2]+offset[2]),position[1]+offset[1],std::atan2(-forward[2],forward[0])};
}

template<class M> const char* read_name(const M& memory,const ImageRange& image,uintptr_t address,uint32_t limit,Name& out) {
    struct {uintptr_t vtable,text;uint32_t size,capacity;} s{};
    out=Name{};
    if(!get(memory,address,s)) return "name unreadable";
    if(!image.contains(s.vtable)) return "name string vtable outside the image";
    if(s.size>s.capacity || (s.size && !user_pointer(s.text))) return "name string inconsistent";
    if(s.size>std::min(limit,uint32_t(sizeof(out.text)-1))) return "name longer than its limit";
    if(s.size && !memory.read(s.text,out.text,s.size)) return "name text unreadable";
    for(uint32_t i=0;i<s.size;++i) if(uint8_t(out.text[i])<0x20 || uint8_t(out.text[i])>0x7E) {out=Name{};return "name not printable";}
    out.size=uint8_t(s.size);return nullptr;
}

// ---- Traffic ---------------------------------------------------------------------------------
struct TrafficLayout {
    uintptr_t traffic_rva=0,spawned[2]{},placement=0,aabb=0,physics=0,speed=0;
    // traffic_actors (docs/34): absent or invalid -> vehicles only, actors_error says why.
    bool actors=false;std::string actors_error;
    uintptr_t type_slot=8,accel=0,vehicle_trailer=0,owner=0,trailer_physics=0,trailer_slave=0,id_name=0,type_name=0;
    uint32_t vehicle_type=1,trailer_type=3,chain_limit=4,name_limit=63,spawned_limit=4096;
    // Parked vehicles and trailers (core 0.66.0): the traffic object array (also walked for the
    // semaphore actors). Absent or invalid keys -> no parked entries, parked_error says why.
    bool parked=false;std::string parked_error;
    uintptr_t objects=0;uint32_t parked_vehicle_type=5,parked_trailer_type=6,objects_limit=512;
    static TrafficLayout from_schema(const json& schema) {
        TrafficLayout l;
        const auto& r=schema.at("render_vehicle");const auto& p=schema.at("traffic_physics");
        l.traffic_rva=r.at("traffic_pointer_rva");l.spawned[0]=r.at("spawned_array_1_offset");l.spawned[1]=r.at("spawned_array_2_offset");
        l.placement=r.at("actor_placement_offset");l.aabb=r.at("actor_aabb_offset");
        l.physics=p.at("actor_physics_offset");l.speed=p.at("speed_offset");
        if(!schema.contains("traffic_actors")) {l.actors_error="traffic_actors not in schema";l.parked_error=l.actors_error;return l;}
        try {
            const auto& a=schema.at("traffic_actors");
            l.type_slot=a.at("type_getter_slot_offset");l.vehicle_type=a.at("ai_vehicle_type");l.trailer_type=a.at("ai_trailer_type");
            l.accel=a.at("acceleration_offset");l.vehicle_trailer=a.at("vehicle_trailer_offset");l.owner=a.at("actor_owner_offset");
            l.trailer_physics=a.at("trailer_physics_offset");l.trailer_slave=a.at("trailer_slave_offset");
            l.id_name=a.at("vehicle_id_name_offset");l.type_name=a.at("vehicle_type_name_offset");
            l.chain_limit=std::min<uint32_t>(a.at("trailer_chain_limit").get<uint32_t>(),8);l.name_limit=std::min<uint32_t>(a.at("name_limit").get<uint32_t>(),63);
            l.actors=true;
        } catch(const std::exception& e) {l.actors_error=std::string("traffic_actors: ")+e.what();l.parked_error=l.actors_error;return l;}
        try {
            const auto& a=schema.at("traffic_actors");
            l.objects=r.at("traffic_objects_offset");
            l.parked_vehicle_type=a.at("parked_vehicle_type");l.parked_trailer_type=a.at("parked_trailer_type");
            l.objects_limit=std::min<uint32_t>(a.at("parked_objects_limit").get<uint32_t>(),4096);
            if(l.parked_vehicle_type==l.vehicle_type || l.parked_vehicle_type==l.trailer_type || l.parked_trailer_type==l.vehicle_type ||
               l.parked_trailer_type==l.trailer_type || l.parked_vehicle_type==l.parked_trailer_type) throw std::runtime_error("parked types collide with the AI types");
            l.parked=true;
        } catch(const std::exception& e) {l.parked_error=std::string("traffic_actors parked: ")+e.what();}
        return l;
    }
};
// What the game has planned for one AI vehicle (core 0.69.0, docs/34, AI intent): the lanes and
// prefab parts ahead (path_items), the turn signal spans and junction conflict slots on them (path
// rules). Values only, no game pointers: it is built and published from one frame-end read.
inline constexpr size_t intent_max_segments=8,intent_max_blinkers=4,intent_max_slots=8;
struct Intent {
    static constexpr uint8_t road_lane=1,prefab_part=2,left=1,right=2;
    struct Segment {
        uint8_t kind=0;float length=nan_f;
        uint64_t item_uid=0;                    // map prefab of a part; smallest map road uid of a lane's traffic road; 0 unknown
        int8_t node_in=-1,node_out=-1;          // map node index in that prefab item; -1 inside the prefab or on a road lane
        int16_t curve_first=-1,curve_last=-1;   // descriptor navigation curves of a part; -1 on a road lane
        uint64_t node_in_uid=0,node_out_uid=0;  // not read by 0.69.0 (0)
    };
    struct Blinker {uint8_t side=0;float start=nan_f,end=nan_f;};  // metres along the path from the start of segment 0; end NaN: open
    struct Slot {uint8_t segment=0;uint16_t curve=0;};
    std::array<Segment,intent_max_segments> segments{};uint8_t segment_count=0;
    std::array<Blinker,intent_max_blinkers> blinkers{};uint8_t blinker_count=0;
    std::array<Slot,intent_max_slots> slots{};uint8_t slot_count=0;
    float progress=nan_f;  // metres along segment 0; NaN: the offset is not known
};
struct TrafficCapture {
    struct Vehicle {
        uintptr_t id=0;Placement p{};float bounds[6]{};float speed=0,accel=nan_f;
        uintptr_t towed_by=0;bool trailer=false,ai=false;Name model,kind;
        int16_t intent=-1;  // index into intents, -1 without
    };
    std::vector<Vehicle> vehicles;  // each AI vehicle followed by its trailers, then the parked ones
    std::vector<Intent> intents;    // the nearest AI vehicles' (IntentReader)
    std::optional<Vec3> ego;        // the truck (SCS world): the publish cap keeps the nearest
    std::string error;  // the capture failed (available false)
    Notes notes;        // items or fields dropped (available stays true)
    bool captured=false;
    uint32_t intent_reads=0;  // guarded reads of the intent walk this frame
};

template<class M> void capture_parked(const M& memory,const ImageRange& image,const TrafficLayout& L,TypeCache& types,uintptr_t manager,
                                      const std::vector<uintptr_t>& spawned,TrafficCapture& capture);
// AI vehicles with their trailer chains, then the parked vehicles and trailers.
template<class M> void capture_traffic(const M& memory,const ImageRange& image,const TrafficLayout& L,TypeCache& types,TrafficCapture& capture) {
    struct Array {uintptr_t vtable,data;uint64_t size,capacity;};
    capture.vehicles.clear();capture.intents.clear();capture.error.clear();capture.notes.clear();capture.captured=true;capture.intent_reads=0;
    uintptr_t manager{};
    if(!get(memory,image.begin+L.traffic_rva,manager) || !manager) {capture.error="Traffic manager unavailable";return;}
    std::vector<uintptr_t> actors;
    // A header that cannot be an array (1.62.3.3 moved the second one from +0x118 to +0x120,
    // live 2026-11-30) drops that array only; with none readable the capture is unavailable.
    int readable=0;
    static constexpr const char* bad_header[2]{"spawned array 1 header implausible (dropped)","spawned array 2 header implausible (dropped)"};
    std::vector<uint8_t> raw;
    for(int a=0;a<2;++a) {
        Array list{};
        if(!get(memory,manager+L.spawned[a],list) || list.size>list.capacity || list.capacity>(1u<<20) || list.size>L.spawned_limit ||
           (list.size && !object_pointer(list.data))) {capture.notes.add(bad_header[a]);continue;}
        raw.resize(size_t(list.size)*16);
        if(list.size && !memory.read(list.data,raw.data(),raw.size())) {capture.notes.add(bad_header[a]);continue;}
        ++readable;
        for(size_t i=0;i<raw.size();i+=16) {
            uintptr_t actor;std::memcpy(&actor,raw.data()+i,8);
            if(!actor) continue;
            if(object_pointer(actor)) actors.push_back(actor);else capture.notes.add("spawned actor pointer implausible (dropped)");
        }
    }
    if(!readable) {capture.error="Traffic actor arrays unavailable";return;}
    std::sort(actors.begin(),actors.end());
    actors.erase(std::unique(actors.begin(),actors.end()),actors.end());
    capture.vehicles.reserve(actors.size()+actors.size()/4);
    if(!L.actors) capture.notes.add("AI trailers and names not read (traffic_actors missing from the schema)");
    std::vector<uintptr_t> trailers_seen;
    const auto physics_values=[&](uintptr_t body,float& speed,float& accel) {
        float s{},a{};
        if(!get(memory,body+L.speed,s) || !std::isfinite(s) || std::abs(s)>80) return false;
        speed=s;
        if(L.actors && get(memory,body+L.accel,a) && std::isfinite(a) && std::abs(a)<=30) accel=a;
        else if(L.actors) capture.notes.add("acceleration implausible");
        return true;
    };
    for(const auto actor:actors) {
        TrafficCapture::Vehicle v;v.id=actor;uintptr_t body{};
        // Spawned vehicles: a failed read is a changed array (as before 0.65.0): unavailable.
        if(!get(memory,actor+L.placement,v.p) || !get(memory,actor+L.aabb,v.bounds) ||
           !get(memory,actor+L.physics,body) || !body || !get(memory,body+L.speed,v.speed)) {
            capture.error="Traffic actor changed during observation";return;
        }
        if(!L.actors) {capture.vehicles.push_back(v);continue;}
        if(float a{};get(memory,body+L.accel,a) && std::isfinite(a) && std::abs(a)<=30) v.accel=a;
        else capture.notes.add("acceleration implausible");
        const auto type=types.type_of(memory,image,actor,L.type_slot);
        if(!type) {capture.notes.add("vehicle type getter not decoded (no name, no trailers)");capture.vehicles.push_back(v);continue;}
        if(*type!=L.vehicle_type) {capture.vehicles.push_back(v);continue;}
        v.ai=true;
        if(const auto reason=read_name(memory,image,actor+L.id_name,L.name_limit,v.model)) capture.notes.add(reason);
        if(const auto reason=read_name(memory,image,actor+L.type_name,L.name_limit,v.kind)) capture.notes.add(reason);
        capture.vehicles.push_back(v);
        // The trailer chain: vehicle -> trailer -> its slave trailer ..., bounded.
        uintptr_t previous=actor,current{};
        if(!get(memory,actor+L.vehicle_trailer,current)) {capture.notes.add("trailer pointer unreadable");continue;}
        uint32_t count=0;
        for(;current && count<L.chain_limit;++count) {
            if(!object_pointer(current)) {capture.notes.add("trailer pointer implausible");current=0;break;}
            if(current==actor || std::find(trailers_seen.begin(),trailers_seen.end(),current)!=trailers_seen.end() ||
               std::binary_search(actors.begin(),actors.end(),current)) {capture.notes.add("trailer chain loops or repeats an actor");current=0;break;}
            const auto kind=types.type_of(memory,image,current,L.type_slot);
            if(!kind || *kind!=L.trailer_type) {capture.notes.add("trailer type is not traffic_ai_trailer");current=0;break;}
            uintptr_t owner{};
            if(!get(memory,current+L.owner,owner) || owner!=previous) {capture.notes.add("trailer owner is not the towing actor");current=0;break;}
            TrafficCapture::Vehicle t;t.id=current;t.towed_by=previous;t.trailer=true;
            std::memcpy(t.kind.text,"trailer",7);t.kind.size=7;
            uintptr_t physics{};const char* reason=nullptr;
            if(!get(memory,current+L.placement,t.p)) reason="trailer placement unreadable";
            else if(!get(memory,current+L.aabb,t.bounds)) reason="trailer box unreadable";
            else if(!get(memory,current+L.trailer_physics,physics) || !object_pointer(physics)) reason="trailer physics implausible";
            else if(!physics_values(physics,t.speed,t.accel)) reason="trailer speed implausible";
            if(!reason) reason=check_placement(t.p);
            if(!reason) reason=check_bounds(t.bounds);
            if(reason) {capture.notes.add(reason);current=0;break;}
            capture.vehicles.push_back(t);trailers_seen.push_back(current);
            previous=current;
            if(!get(memory,current+L.trailer_slave,current)) {capture.notes.add("trailer slave pointer unreadable");current=0;break;}
        }
        if(current && count>=L.chain_limit) capture.notes.add("trailer chain longer than its limit (cut)");
    }
    capture_parked(memory,image,L,types,manager,actors,capture);
}

// Parked vehicles (type 5) and parked trailers (type 6) from the traffic object array (manager
// +0x1E8 on 1.62.3.3; the semaphore actors are in it too). They have no physics object, owner
// or name (live read 2026-12-01): pose from the placement, box from the AABB, speed and
// acceleration 0, no trailer link, no model. Ids are the object addresses, as for the AI
// vehicles. Each item is checked (type by vtable getter, placement finite, in map range, unit
// quaternion, box extents) and a failure drops that item with a note; a bad array header drops
// the parked entries only. Reads: 1 header, 1 bulk read of the pointers, 1 per object (vtable;
// 2 more once per new vtable), 2 per parked object (placement, box).
template<class M> void capture_parked(const M& memory,const ImageRange& image,const TrafficLayout& L,TypeCache& types,uintptr_t manager,
                                      const std::vector<uintptr_t>& spawned,TrafficCapture& capture) {
    if(!L.parked) {if(L.actors) capture.notes.add("parked vehicles not read (parked keys missing or invalid in traffic_actors)");return;}
    struct {uintptr_t first,data;uint64_t size,capacity;} head{};
    if(!get(memory,manager+L.objects,head) || head.size>head.capacity || head.capacity>(1u<<20) || (head.size && !object_pointer(head.data))) {
        capture.notes.add("traffic object array header implausible (parked dropped)");return;
    }
    if(!head.size) return;
    const auto count=std::min<uint64_t>(head.size,L.objects_limit);
    if(head.size>L.objects_limit) capture.notes.add("traffic object array cut at its limit");
    std::vector<uintptr_t> objects(size_t(count),0);
    if(!memory.read(head.data,objects.data(),objects.size()*sizeof(uintptr_t))) {capture.notes.add("traffic object array unreadable (parked dropped)");return;}
    std::sort(objects.begin(),objects.end());
    objects.erase(std::unique(objects.begin(),objects.end()),objects.end());
    for(const auto object:objects) {
        if(!object) continue;
        if(!object_pointer(object)) {capture.notes.add("traffic object pointer implausible (dropped)");continue;}
        if(std::binary_search(spawned.begin(),spawned.end(),object)) continue;  // already an AI entry
        const auto type=types.type_of(memory,image,object,L.type_slot);
        if(!type) {capture.notes.add("traffic object type getter not decoded (dropped)");continue;}
        const bool trailer=*type==L.parked_trailer_type;
        if(*type!=L.parked_vehicle_type && !trailer) continue;  // semaphores and other objects
        TrafficCapture::Vehicle v;v.id=object;v.speed=0;v.accel=0;
        const char* reason=nullptr;
        if(!get(memory,object+L.placement,v.p)) reason="parked placement unreadable";
        else if(!get(memory,object+L.aabb,v.bounds)) reason="parked box unreadable";
        if(!reason) reason=check_placement(v.p);
        if(!reason) reason=check_bounds(v.bounds);
        if(reason) {capture.notes.add("parked object failed its check (dropped)");capture.notes.add(reason);continue;}
        const std::string_view kind=trailer?"parked_trailer":"parked_vehicle";
        std::memcpy(v.kind.text,kind.data(),kind.size());v.kind.size=uint8_t(kind.size());
        capture.vehicles.push_back(v);
    }
}

// ---- AI intent -------------------------------------------------------------------------------
// Layout (docs/34, AI intent; schema traffic_intent). The AI vehicle keeps two list_dyn: path
// items (the game's lane objects ahead: traffic_road_lane / traffic_prefab_part, shared by every
// vehicle on that lane; item 0 is the one it is on) and path rules (rule objects on those items,
// in path order, passed ones removed). A prefab part names its map prefab through the traffic
// prefab's sorted item list (+0x258, index in the part's +0x77) and its descriptor curves and map
// node indices directly; a road lane names its traffic road, whose +0x250 is the smallest uid of
// the map roads it joins. Absent or invalid keys -> no intent, error says why.
inline constexpr size_t intent_publish_limit=48;
struct IntentLayout {
    uintptr_t type_slot=8,path_items=0,path_rules=0;
    uint32_t vehicle_type=1,road_lane_type=0x500000,prefab_part_type=0x600000,traffic_road_type=0x100000,traffic_prefab_type=0x200000;
    uintptr_t item_length=0x70,item_flags=0x74,item_traffic=0x78,part_curves=0x80;
    uintptr_t traffic_uid=0x250,traffic_items=0x258;uint32_t road_entry_stride=16,prefab_entry_stride=24,traffic_items_limit=64;
    uintptr_t map_item_type=0xA,map_item_uid=0x40;uint8_t road_item_type=3,prefab_item_type=4;
    uintptr_t rule_item=0x18,rule_start=0x20,rule_length=0x28;
    uint32_t lights_type=0x6000,slot_type=0x10000;uintptr_t lights_side=0x38,slot_curve=0x48;uint32_t side_left=2,side_right=3;
    std::optional<uintptr_t> progress;  // the distance along path item 0 in the vehicle (no key: not known)
    uint32_t vehicle_limit=intent_publish_limit,segment_limit=intent_max_segments,rule_limit=64,read_limit=4096,list_limit=4096;
    static constexpr size_t block_limit=0x100;  // per item / rule / traffic item read
    bool usable=false;std::string error;
    static IntentLayout from_schema(const json& schema) {
        IntentLayout l;
        if(!schema.contains("traffic_intent")) {l.error="traffic_intent not in schema";return l;}
        try {
            const auto& s=schema.at("traffic_intent");
            l.type_slot=schema.at("traffic_actors").at("type_getter_slot_offset");l.vehicle_type=schema.at("traffic_actors").at("ai_vehicle_type");
            l.path_items=s.at("path_items_offset");l.path_rules=s.at("path_rules_offset");
            l.road_lane_type=s.at("road_lane_type");l.prefab_part_type=s.at("prefab_part_type");
            l.traffic_road_type=s.at("traffic_road_type");l.traffic_prefab_type=s.at("traffic_prefab_type");
            l.item_length=s.at("item_length_offset");l.item_flags=s.at("item_flags_offset");l.item_traffic=s.at("item_traffic_item_offset");
            l.part_curves=s.at("part_curves_offset");
            l.traffic_uid=s.at("traffic_item_uid_offset");l.traffic_items=s.at("traffic_item_map_items_offset");
            l.road_entry_stride=s.at("road_map_item_stride");l.prefab_entry_stride=s.at("prefab_map_item_stride");
            l.map_item_type=s.at("map_item_type_offset");l.map_item_uid=s.at("map_item_uid_offset");
            l.road_item_type=s.at("road_item_type");l.prefab_item_type=s.at("prefab_item_type");
            l.rule_item=s.at("rule_item_offset");l.rule_start=s.at("rule_start_offset");l.rule_length=s.at("rule_length_offset");
            l.lights_type=s.at("lights_rule_type");l.lights_side=s.at("lights_side_offset");
            l.side_left=s.at("lights_side_left");l.side_right=s.at("lights_side_right");
            l.slot_type=s.at("slot_rule_type");l.slot_curve=s.at("slot_curve_offset");
            if(s.contains("progress_offset") && !s.at("progress_offset").is_null()) l.progress=s.at("progress_offset").get<uintptr_t>();
            l.vehicle_limit=std::min<uint32_t>(s.at("vehicle_limit").get<uint32_t>(),uint32_t(intent_publish_limit));
            l.segment_limit=std::min<uint32_t>(s.at("segment_limit").get<uint32_t>(),uint32_t(intent_max_segments));
            l.rule_limit=std::min<uint32_t>(s.at("rule_limit").get<uint32_t>(),256);
            l.read_limit=std::min<uint32_t>(s.at("read_limit").get<uint32_t>(),65536);
            l.traffic_items_limit=std::min<uint32_t>(s.at("traffic_item_map_items_limit").get<uint32_t>(),256);
            for(const auto end:{l.item_length+4,l.item_flags+4,l.item_traffic+8,l.rule_item+8,l.rule_start+4,l.rule_length+4,
                                l.lights_side+4,l.slot_curve+4,l.map_item_type+1,l.map_item_uid+8})
                if(end>block_limit) throw std::runtime_error("offsets beyond the block read");
            if(l.traffic_items!=l.traffic_uid+8) throw std::runtime_error("the map item array must follow the traffic item uid");
            if(l.road_entry_stride<8 || l.road_entry_stride>64 || l.prefab_entry_stride<8 || l.prefab_entry_stride>64) throw std::runtime_error("map item entry stride");
            if(l.road_lane_type==l.prefab_part_type || l.traffic_road_type==l.traffic_prefab_type) throw std::runtime_error("item types collide");
            l.usable=true;
        } catch(const std::exception& e) {l.error=std::string("traffic_intent: ")+e.what();}
        return l;
    }
};
template<class M> struct CountingMemory {
    const M& memory;uint32_t& reads;
    bool read(uintptr_t a,void* o,size_t n) const {++reads;return memory.read(a,o,n);}
};
// The list_dyn the AI vehicle keeps (ETS2LA list_dyn_t, Windows): vtable, size, begin, end, two
// allocators, the empty item; nodes {next, prev, item}.
struct ListHead {uintptr_t vtable=0;uint64_t size=0;uintptr_t begin=0,end=0,allocator[2]{},empty=0;};
static_assert(sizeof(ListHead)==0x38);
struct ListNode {uintptr_t next=0,prev=0,item=0;};

// Reads the intent of the nearest AI vehicles at the frame end (the game's main thread, like
// the rest of the traffic capture). Items, rules and traffic items are shared by the vehicles on
// a lane, so each is read once a frame and kept in per-frame tables that are cleared at the
// next frame (no game pointer survives a frame). Reads per frame: per vehicle 1 list head + 1
// per path item (node) + 1 list head + 1 per path rule (node); per distinct item 2 (its block,
// its traffic item's vtable), +1 for a prefab part's curves, +3 for the map uid once per traffic
// item and map item index; per distinct rule 1, +1 for a turn signal or slot rule; a vtable not
// yet in the TypeCache 2 more, once. read_limit stops the walk for the farther vehicles.
class IntentReader {
public:
    template<class M> void capture(const M& memory,const ImageRange& image,const IntentLayout& L,TypeCache& types,TrafficCapture& capture) {
        capture.intents.clear();capture.intent_reads=0;
        for(auto& v:capture.vehicles) v.intent=-1;
        if(!L.usable) {capture.notes.add("AI intent not read (traffic_intent missing or invalid in the schema)");return;}
        const CountingMemory<M> m{memory,capture.intent_reads};
        items_.clear();rules_.clear();uids_.clear();order_.clear();
        for(size_t i=0;i<capture.vehicles.size();++i) {
            const auto& v=capture.vehicles[i];
            if(!v.ai) continue;
            double d=double(i);  // capture order without the truck's position
            if(capture.ego) {const auto w=world_position(v.p);d=std::hypot(w[0]-(*capture.ego)[0],w[1]-(*capture.ego)[1],w[2]-(*capture.ego)[2]);if(!std::isfinite(d)) d=1e12;}
            order_.push_back({d,i});
        }
        const auto count=std::min<size_t>(order_.size(),L.vehicle_limit);
        std::partial_sort(order_.begin(),order_.begin()+ptrdiff_t(count),order_.end());
        capture.intents.reserve(count);
        size_t skipped=0;
        for(size_t k=0;k<count;++k) {
            if(capture.intent_reads>=L.read_limit) {skipped=count-k;break;}
            auto& v=capture.vehicles[order_[k].second];
            Intent intent;
            if(!read_vehicle(m,image,L,types,v.id,intent,capture.notes)) continue;
            v.intent=int16_t(capture.intents.size());
            capture.intents.push_back(intent);
        }
        if(skipped) capture.notes.add("AI intent read budget reached (farther vehicles without intent)");
    }
private:
    struct Item {bool ok=false;const char* reason=nullptr;Intent::Segment segment;};
    struct Rule {bool ok=false;uint32_t type=0;uintptr_t item=0;float start=nan_f,length=nan_f;uint32_t value=0;};
    std::unordered_map<uintptr_t,Item> items_;
    std::unordered_map<uintptr_t,Rule> rules_;
    std::unordered_map<uintptr_t,uint64_t> uids_;  // (traffic item address + map item index) -> map uid (0: failed)
    std::vector<std::pair<double,size_t>> order_;
    std::array<uint8_t,IntentLayout::block_limit> block_{};

    template<class M> bool list_head(const M& m,const ImageRange& image,const IntentLayout& L,uintptr_t at,ListHead& head) {
        if(!get(m,at,head) || !image.contains(head.vtable) || head.size>L.list_limit || (head.size && !object_pointer(head.begin))) return false;
        return true;
    }
    // The map uid of entry `index` of a traffic item's map item list: the map item's type byte must
    // be `want`; for a road the entry is the first one and the traffic road's +0x250 (the smallest
    // uid) is published, checked against it; for a prefab entry 0's uid must equal +0x250.
    template<class M> uint64_t map_uid(const M& m,const IntentLayout& L,uintptr_t traffic,uint32_t index,bool prefab,Notes& notes) {
        const auto key=traffic+index;  // traffic items are 8-aligned objects far larger than 256 bytes
        if(const auto found=uids_.find(key);found!=uids_.end()) return found->second;
        uint64_t result=0;
        struct {uint64_t uid;uintptr_t vtable,data;uint64_t size,capacity;} t{};
        uintptr_t item{};
        const auto stride=prefab?L.prefab_entry_stride:L.road_entry_stride;
        if(!get(m,traffic+L.traffic_uid,t)) notes.add("traffic item unreadable (no map uid)");
        else if(!t.uid || t.size>t.capacity || t.size>L.traffic_items_limit || !t.size || !object_pointer(t.data)) notes.add("traffic item map item list implausible (no map uid)");
        else if(index>=t.size) notes.add("prefab part map item index outside the list (no map uid)");
        else if(!get(m,t.data+uintptr_t(index)*stride,item) || !object_pointer(item)) notes.add("map item pointer implausible (no map uid)");
        else {
            uint8_t type{};uint64_t uid{};
            const bool readable=m.read(item,block_.data(),std::max(L.map_item_type+1,L.map_item_uid+8));  // type byte and uid in one read
            if(readable) {std::memcpy(&type,block_.data()+L.map_item_type,1);std::memcpy(&uid,block_.data()+L.map_item_uid,8);}
            if(!readable) notes.add("map item unreadable (no map uid)");
            else if(type!=(prefab?L.prefab_item_type:L.road_item_type)) notes.add("map item type is not the item kind (no map uid)");
            else if(!uid) notes.add("map item uid 0");
            else if(prefab && index==0 && uid!=t.uid) notes.add("traffic prefab uid disagrees with its first map item (no map uid)");
            else if(!prefab && uid<t.uid) notes.add("traffic road uid above its first map road (no map uid)");
            else result=prefab?uid:t.uid;
        }
        uids_.emplace(key,result);
        return result;
    }
    template<class M> const Item& item(const M& m,const ImageRange& image,const IntentLayout& L,TypeCache& types,uintptr_t address,Notes& notes) {
        if(const auto found=items_.find(address);found!=items_.end()) return found->second;
        Item it;auto& s=it.segment;
        // A road lane object is 0x80 bytes (live: lanes 0x80 apart): the curves of a prefab part
        // (+0x80) are a second read, so a lane at the end of its pool is never read past.
        const size_t span=std::max({size_t{8},L.item_length+4,L.item_flags+4,L.item_traffic+8});
        uintptr_t vtable{},traffic{};float length{};uint32_t flags{},curves[2]{};
        if(!m.read(address,block_.data(),span)) it.reason="path item unreadable";
        else {
            std::memcpy(&vtable,block_.data(),8);std::memcpy(&length,block_.data()+L.item_length,4);std::memcpy(&flags,block_.data()+L.item_flags,4);
            std::memcpy(&traffic,block_.data()+L.item_traffic,8);
            const auto type=types.type_of_vtable(m,image,vtable,L.type_slot);
            if(!type) it.reason="path item type getter not decoded";
            else if(*type!=L.road_lane_type && *type!=L.prefab_part_type) it.reason="path item is not a road lane or prefab part";
            else if(!std::isfinite(length) || length<=0 || length>100000) it.reason="path item length implausible";
            else {
                const bool prefab=*type==L.prefab_part_type;
                s.kind=prefab?Intent::prefab_part:Intent::road_lane;s.length=length;
                if(prefab) {
                    s.node_in=int8_t(int((flags>>16)&15)-1);s.node_out=int8_t(int((flags>>20)&15)-1);
                    if(!get(m,address+L.part_curves,curves)) notes.add("prefab part curves unreadable");
                    else if(curves[0]<=4095 && curves[1]<=4095) {s.curve_first=int16_t(curves[0]);s.curve_last=int16_t(curves[1]);}
                    else notes.add("prefab part curve index implausible");
                }
                const auto traffic_type=object_pointer(traffic)?types.type_of(m,image,traffic,L.type_slot):std::nullopt;
                if(!traffic_type || *traffic_type!=(prefab?L.traffic_prefab_type:L.traffic_road_type)) notes.add("path item traffic item is not its traffic road or prefab (no map uid)");
                else s.item_uid=map_uid(m,L,traffic,prefab?(flags>>24)&0xFF:0,prefab,notes);
                it.ok=true;
            }
        }
        return items_.emplace(address,it).first->second;
    }
    template<class M> const Rule& rule(const M& m,const ImageRange& image,const IntentLayout& L,TypeCache& types,uintptr_t address) {
        if(const auto found=rules_.find(address);found!=rules_.end()) return found->second;
        Rule r;
        // The fields every rule has, then the one value of the two kinds read (rule objects are
        // 0x40-0x78 bytes in pools: no read past the smaller ones).
        const size_t span=std::max({size_t{8},L.rule_item+8,L.rule_start+4,L.rule_length+4});
        if(m.read(address,block_.data(),span)) {
            uintptr_t vtable{};std::memcpy(&vtable,block_.data(),8);
            if(const auto type=types.type_of_vtable(m,image,vtable,L.type_slot)) {
                r.type=*type;r.ok=true;
                std::memcpy(&r.item,block_.data()+L.rule_item,8);std::memcpy(&r.start,block_.data()+L.rule_start,4);std::memcpy(&r.length,block_.data()+L.rule_length,4);
                if(r.type==L.lights_type) r.ok=get(m,address+L.lights_side,r.value);
                else if(r.type==L.slot_type) r.ok=get(m,address+L.slot_curve,r.value);
            }
        }
        return rules_.emplace(address,r).first->second;
    }
    template<class M> bool read_vehicle(const M& m,const ImageRange& image,const IntentLayout& L,TypeCache& types,uintptr_t vehicle,Intent& out,Notes& notes) {
        ListHead head{};
        if(!list_head(m,image,L,vehicle+L.path_items,head)) {notes.add("AI path item list implausible (no intent)");return false;}
        std::array<uintptr_t,intent_max_segments> addresses{};std::array<double,intent_max_segments> starts{};
        double start=0;uintptr_t node=head.begin;
        for(uint64_t i=0;i<head.size && out.segment_count<L.segment_limit;++i) {
            ListNode n{};
            if(!object_pointer(node) || !get(m,node,n)) {notes.add("AI path item list node unreadable (path cut)");break;}
            if(n.item==head.empty) break;
            if(!object_pointer(n.item)) {notes.add("AI path item pointer implausible (path cut)");break;}
            const auto& it=item(m,image,L,types,n.item,notes);
            if(!it.ok) {notes.add(it.reason);break;}
            addresses[out.segment_count]=n.item;starts[out.segment_count]=start;
            out.segments[out.segment_count++]=it.segment;start+=it.segment.length;
            node=n.next;
        }
        if(L.progress) {
            float p{};
            if(get(m,vehicle+*L.progress,p) && std::isfinite(p) && p>=0 && (!out.segment_count || p<=out.segments[0].length+1)) out.progress=p;
            else notes.add("AI path progress implausible");
        }
        if(!out.segment_count) return true;  // a vehicle without a path (parked in traffic, despawning): published without segments
        if(!list_head(m,image,L,vehicle+L.path_rules,head)) {notes.add("AI path rule list implausible (no blinkers or slots)");return true;}
        node=head.begin;
        for(uint64_t i=0;i<head.size && i<L.rule_limit;++i) {
            ListNode n{};
            if(!object_pointer(node) || !get(m,node,n)) {notes.add("AI path rule list node unreadable (rules cut)");break;}
            if(n.item==head.empty) break;
            node=n.next;
            if(!object_pointer(n.item)) {notes.add("AI path rule pointer implausible (skipped)");continue;}
            const auto& r=rule(m,image,L,types,n.item);
            if(!r.ok) {notes.add("AI path rule type getter not decoded (skipped)");continue;}
            // Rules come in path order: the first one past the published segments ends the walk.
            size_t segment=out.segment_count;
            for(size_t j=0;j<out.segment_count;++j) if(addresses[j]==r.item) {segment=j;break;}
            if(segment==out.segment_count) break;
            if(r.type==L.lights_type) {
                if(r.value!=L.side_left && r.value!=L.side_right) {notes.add("AI turn signal side unknown (skipped)");continue;}
                if(!std::isfinite(r.start) || r.start<0 || r.start>100000 || std::isnan(r.length) || r.length<0) {notes.add("AI turn signal span implausible (skipped)");continue;}
                if(out.blinker_count>=intent_max_blinkers) {notes.add("AI turn signal spans over the limit (cut)");continue;}
                auto& b=out.blinkers[out.blinker_count++];
                b.side=r.value==L.side_left?Intent::left:Intent::right;b.start=float(starts[segment]+r.start);
                b.end=r.length<=100000?float(starts[segment]+r.start+r.length):nan_f;  // FLT_MAX: open end
            } else if(r.type==L.slot_type) {
                if(out.segments[segment].kind!=Intent::prefab_part) continue;
                if(r.value>4095) {notes.add("AI intersection slot curve implausible (skipped)");continue;}
                if(out.slot_count>=intent_max_slots) {notes.add("AI intersection slots over the limit (cut)");continue;}
                out.slots[out.slot_count++]={uint8_t(segment),uint16_t(r.value)};
            }
        }
        return true;
    }
};

inline json intent_json(const Intent& in) {
    json segments=json::array(),blinkers=json::array(),slots=json::array();
    for(size_t i=0;i<in.segment_count;++i) {
        const auto& s=in.segments[i];
        json row={int(s.kind),round_to(s.length,1e3),s.item_uid,int(s.node_in),int(s.node_out),int(s.curve_first),int(s.curve_last)};
        if(s.node_in_uid || s.node_out_uid) {row.push_back(s.node_in_uid);row.push_back(s.node_out_uid);}
        segments.push_back(std::move(row));
    }
    for(size_t i=0;i<in.blinker_count;++i) {const auto& b=in.blinkers[i];blinkers.push_back({int(b.side),round_to(b.start,1e3),number_or_null(b.end,1e3)});}
    for(size_t i=0;i<in.slot_count;++i) slots.push_back({int(in.slots[i].segment),int(in.slots[i].curve)});
    return {{"progress_m",number_or_null(in.progress,1e3)},{"segments",std::move(segments)},{"blinkers",std::move(blinkers)},{"slots",std::move(slots)}};
}

// Traffic entries published per frame; the arithmetic is at the state slot budget below.
inline constexpr size_t traffic_publish_limit=256;
// limit: entries published, nearest combination first: a vehicle
// and the trailers behind it (consecutive in the capture) are kept or dropped together.
inline json traffic_json(const TrafficCapture& capture,size_t limit=traffic_publish_limit) {
    json result={{"available",false},{"phase","sdk_frame_end"},{"vehicles",json::array()}};
    auto& list=result["vehicles"];
    struct Group {size_t first,count;double distance;};
    std::vector<Group> groups;
    for(size_t i=0;i<capture.vehicles.size();++i) {
        const auto& v=capture.vehicles[i];
        if(v.trailer && !groups.empty()) {++groups.back().count;continue;}
        double d=0;
        if(capture.ego) {const auto w=world_position(v.p);d=std::hypot(w[0]-(*capture.ego)[0],w[1]-(*capture.ego)[1],w[2]-(*capture.ego)[2]);}
        groups.push_back({i,1,std::isfinite(d)?d:std::numeric_limits<double>::infinity()});
    }
    std::stable_sort(groups.begin(),groups.end(),[](const Group& a,const Group& b){return a.distance<b.distance;});
    size_t kept=0,dropped=0;
    for(const auto& g:groups) {
        if(kept+g.count>limit) {dropped+=g.count;continue;}
        kept+=g.count;
        for(size_t i=g.first;i<g.first+g.count;++i) {
            const auto& v=capture.vehicles[i];const auto& b=v.bounds;
            for(auto x:b) if(!std::isfinite(x)) {result["error"]="Invalid traffic bounds";list=json::array();return result;}
            const auto pose=ros_pose(v.p,{(b[0]+b[3])/2,(b[1]+b[4])/2,(b[2]+b[5])/2});
            if(!pose || !std::isfinite(v.speed)) {result["error"]="Invalid traffic pose";list=json::array();return result;}
            // Millimetres, 3 decimals for speeds and sizes, 4 for yaw: the state slot is bounded.
            list.push_back({{"id",v.id},{"x",round_to(pose->x,1e3)},{"y",round_to(pose->y,1e3)},{"yaw",round_to(pose->yaw,1e4)},
                {"speed_mps",round_to(v.speed,1e3)},{"length_m",round_to(b[5]-b[2],1e3)},{"width_m",round_to(b[3]-b[0],1e3)},
                {"z",round_to(pose->z,1e3)},{"height_m",round_to(b[4]-b[1],1e3)},{"accel_mps2",number_or_null(v.accel,1e3)},
                {"towed_by",v.towed_by},{"model",std::string(v.model.view())},{"kind",std::string(v.kind.view())}});
            // AI intent (0.69.0): only the nearest AI vehicles carry it (intent_publish_limit).
            if(v.intent>=0 && size_t(v.intent)<capture.intents.size()) list.back()["path"]=intent_json(capture.intents[size_t(v.intent)]);
        }
    }
    std::string error=capture.error;
    if(!capture.notes.empty()) error+=(error.empty()?"":"; ")+capture.notes.text();
    if(dropped) error+=(error.empty()?"":"; ")+std::to_string(dropped)+" farthest traffic entries over the publish limit of "+std::to_string(limit)+" dropped";
    if(!error.empty()) result["error"]=error;
    result["available"]=capture.error.empty();
    return result;
}

// ---- Semaphores ------------------------------------------------------------------------------
struct SemaphoreLayout {
    uintptr_t controller_rva=0,traffic_rva=0,nearby_items=0,item_type=0,item_uid=0,prefab_segment=0,segment_semaphores=0;
    uintptr_t instance_stride=16,instance_actor=8,traffic_objects=0,actor_rule=0,gate_state=0;
    uintptr_t light_state=0,light_plan=0,light_cycle=0,light_offset=0,sleep_from=0,sleep_to=0,light_remaining=0;
    uintptr_t placement=0,type_slot=8;
    uint32_t prefab_item_type=4,semaphore_type=7,light_type=0x2000,actor_types_below=0x1000;
    uint32_t nearby_limit=2048,per_prefab_limit=64,objects_limit=512,publish_limit=64;
    static constexpr size_t block_limit=512; // per-frame block read
    bool usable=false;std::string error;
    static SemaphoreLayout from_schema(const json& schema) {
        SemaphoreLayout l;
        if(!schema.contains("traffic_semaphores")) {l.error="traffic_semaphores not in schema";return l;}
        try {
            const auto& s=schema.at("traffic_semaphores");
            l.controller_rva=schema.at("controller_pointer_rva");l.traffic_rva=schema.at("render_vehicle").at("traffic_pointer_rva");
            l.placement=schema.at("render_vehicle").at("actor_placement_offset");
            l.type_slot=schema.at("traffic_actors").at("type_getter_slot_offset");
            l.nearby_items=s.at("nearby_items_offset");l.item_type=s.at("kdop_item_type_offset");l.item_uid=s.at("kdop_item_uid_offset");
            l.prefab_item_type=s.at("prefab_item_type");l.prefab_segment=s.at("prefab_segment_offset");
            l.segment_semaphores=s.at("segment_semaphores_offset");l.instance_stride=s.at("semaphore_instance_stride");
            l.instance_actor=s.at("semaphore_instance_actor_offset");l.traffic_objects=s.at("traffic_objects_offset");
            l.semaphore_type=s.at("semaphore_actor_type");l.light_type=s.at("traffic_light_rule_type");
            l.actor_rule=s.at("actor_rule_offset");l.gate_state=s.at("gate_state_offset");
            l.light_state=s.at("light_state_offset");l.light_plan=s.at("light_plan_offset");l.light_cycle=s.at("light_cycle_offset");
            l.light_offset=s.at("light_offset_offset");l.sleep_from=s.at("light_sleep_from_offset");l.sleep_to=s.at("light_sleep_to_offset");
            l.light_remaining=s.at("light_time_remaining_offset");
            l.nearby_limit=std::min<uint32_t>(s.at("nearby_items_limit").get<uint32_t>(),8192);l.per_prefab_limit=std::min<uint32_t>(s.at("semaphores_per_prefab_limit").get<uint32_t>(),256);
            l.objects_limit=std::min<uint32_t>(s.at("traffic_objects_limit").get<uint32_t>(),4096);l.publish_limit=std::min<uint32_t>(s.at("publish_limit").get<uint32_t>(),64); // max_semaphores (state slot budget)
            if(l.instance_stride<16 || l.instance_actor+8>l.instance_stride || l.instance_stride>64) throw std::runtime_error("semaphore instance layout");
            for(const auto end:{l.light_state+4,l.light_remaining+4,l.light_plan+32,l.light_cycle+8,l.light_offset+8,l.sleep_from+4,l.sleep_to+4,
                                l.gate_state+1,l.actor_rule+8,l.placement+32,l.item_type+1,l.item_uid+8,l.prefab_segment+8})
                if(end>block_limit) throw std::runtime_error("offsets beyond the block read");
            l.usable=true;
        } catch(const std::exception& e) {l.error=std::string("traffic_semaphores: ")+e.what();}
        return l;
    }
};
inline constexpr uint8_t semaphore_light=1,semaphore_gate=2;
inline bool light_state_known(uint32_t s) {return s==0 || s==1 || s==2 || s==4 || s==8 || s==32;}
struct SemaphoreCapture {
    struct Item {
        uintptr_t actor=0;uint64_t prefab_uid=0;uint32_t number=0,type_raw=0;uint8_t kind=0;Placement p{};
        double distance=nan_d;uint32_t state=0;float remaining=nan_f;
        double plan_s[4]{nan_d,nan_d,nan_d,nan_d},cycle_s=nan_d,offset_s=nan_d;int32_t sleep_from=-1,sleep_to=-1;
    };
    std::vector<Item> items;
    std::string error;Notes notes;bool captured=false;
    uint32_t reads=0;  // guarded reads this frame
};

// Each frame walks the controller's nearby map items fresh: prefab -> segment -> semaphore
// entries -> actor -> rule, plus the traffic manager's object array, like the spawned arrays
// above. No game pointer is kept between frames (a sector unload or an element replaced in
// place would leave it dangling); only the TypeCache's vtable -> type of in-image vtables is.
// Reads per frame: 2 roots, 2 array headers, 1 bulk read of each array, 1 per nearby item
// (its type, uid and segment in one block), 2 per prefab with a segment (semaphore array
// header, entries), 1 per traffic object (its vtable), 1 per semaphore actor (vtable,
// placement, rule pointer, barrier state in one block) and 1 per traffic light rule (vtable,
// state, plan, sleep window, time remaining in one block); a vtable not yet in the TypeCache
// costs 2 more, once.
struct ArrayHead {uintptr_t first=0,data=0;uint64_t size=0,capacity=0;};
// Array entries in one read. A header that cannot be an array (size over capacity, capacity
// beyond any real array, no data) drops that array only, with its reason.
template<class M> bool array_entries(const M& m,uintptr_t address,size_t stride,uint32_t limit,const char* what,Notes& notes,std::vector<uint8_t>& raw) {
    raw.clear();ArrayHead h{};
    if(!get(m,address,h)) {notes.add(what);return false;}
    if(h.size>h.capacity || h.capacity>(1u<<20) || (h.size && !object_pointer(h.data))) {notes.add(what);return false;}
    if(!h.size) return true;
    const auto count=std::min<uint64_t>(h.size,limit);
    if(h.size>limit) notes.add("semaphore source array cut at its limit");
    raw.resize(size_t(count)*stride);
    if(!m.read(h.data,raw.data(),raw.size())) {raw.clear();notes.add(what);return false;}
    return true;
}
class SemaphoreReader {
public:
    template<class M> void capture(const M& memory,const ImageRange& image,const SemaphoreLayout& L,TypeCache& types,
                                   const std::optional<Vec3>& ego,SemaphoreCapture& out) {
        out.items.clear();out.error.clear();out.notes.clear();out.captured=true;out.reads=0;
        if(!L.usable) {out.error=L.error;return;}
        const Counting<M> m{memory,out.reads};
        uintptr_t controller{},manager{};
        get(m,image.begin+L.controller_rva,controller);get(m,image.begin+L.traffic_rva,manager);
        if(!object_pointer(controller) && !object_pointer(manager)) {out.error="Controller and traffic manager unavailable";return;}
        auto& candidates=candidates_;candidates.clear();
        const auto known=[&](uintptr_t a){return std::any_of(candidates.begin(),candidates.end(),[&](const Candidate& c){return c.actor==a;});};
        auto& notes=out.notes;
        if(!object_pointer(controller)) notes.add("controller unavailable: no prefab semaphores");
        else if(array_entries(m,controller+L.nearby_items,8,L.nearby_limit,"nearby map item array header implausible",notes,raw_)) {
            const size_t span=std::max({L.item_type+1,L.item_uid+8,L.prefab_segment+8});
            for(size_t i=0;i<raw_.size();i+=8) {
                uintptr_t item;std::memcpy(&item,raw_.data()+i,8);
                if(!item) continue;
                if(!object_pointer(item)) {notes.add("nearby map item pointer implausible");continue;}
                if(!m.read(item,block_.data(),span)) {notes.add("nearby map item unreadable");continue;}
                if(block_[L.item_type]!=L.prefab_item_type) continue;
                uint64_t uid;uintptr_t segment;
                std::memcpy(&uid,block_.data()+L.item_uid,8);std::memcpy(&segment,block_.data()+L.prefab_segment,8);
                if(!segment) continue;
                if(!object_pointer(segment)) {notes.add("prefab segment pointer implausible");continue;}
                if(!array_entries(m,segment+L.segment_semaphores,L.instance_stride,L.per_prefab_limit,"prefab semaphore array header implausible",notes,entry_)) continue;
                if(entry_.empty()) continue;
                if(!uid) {notes.add("prefab uid 0");continue;}
                for(size_t j=0;j<entry_.size();j+=L.instance_stride) {
                    // The number is the entry's first word, not its index (live: 1, 0, 3, 2).
                    uint32_t number,type_raw;uintptr_t actor;
                    std::memcpy(&number,entry_.data()+j,4);std::memcpy(&type_raw,entry_.data()+j+4,4);std::memcpy(&actor,entry_.data()+j+L.instance_actor,8);
                    if(!actor) continue;
                    if(!object_pointer(actor)) {notes.add("semaphore actor pointer implausible");continue;}
                    if(!known(actor)) candidates.push_back({actor,uid,number,type_raw});
                }
            }
        }
        if(object_pointer(manager) && array_entries(m,manager+L.traffic_objects,8,L.objects_limit,"traffic object array header implausible",notes,raw_)) {
            for(size_t i=0;i<raw_.size();i+=8) {
                uintptr_t object;std::memcpy(&object,raw_.data()+i,8);
                if(!object || !object_pointer(object) || known(object)) continue;
                const auto type=types.type_of(m,image,object,L.type_slot);
                if(type && *type==L.semaphore_type) candidates.push_back({object,0,0,0});
            }
        }
        const size_t actor_span=std::max({size_t{8},L.placement+sizeof(Placement),L.actor_rule+8,L.gate_state+1});
        const size_t rule_span=std::max({size_t{8},L.light_state+4,L.light_plan+32,L.light_cycle+8,L.light_offset+8,L.sleep_from+4,L.sleep_to+4,L.light_remaining+4});
        for(const auto& c:candidates) {
            SemaphoreCapture::Item item;item.actor=c.actor;item.prefab_uid=c.uid;item.number=c.number;item.type_raw=c.type_raw;
            const auto type=types.type_of(m,image,c.actor,L.type_slot);
            if(!type || *type!=L.semaphore_type) {notes.add("semaphore entry is not a semaphore actor");continue;}
            if(!m.read(c.actor,block_.data(),actor_span)) {notes.add("semaphore actor unreadable");continue;}
            std::memcpy(&item.p,block_.data()+L.placement,sizeof(Placement));
            if(const auto reason=check_placement(item.p)) {notes.add(reason);continue;}
            uintptr_t rule;std::memcpy(&rule,block_.data()+L.actor_rule,8);
            const uint8_t gate=block_[L.gate_state];
            const auto rule_type=rule?types.type_of(m,image,rule,L.type_slot):std::nullopt;
            if(rule && !rule_type) {notes.add("semaphore rule type getter not decoded");continue;}
            if(rule_type && *rule_type<L.actor_types_below) {notes.add("semaphore rule type is an actor type");continue;}
            if(rule_type && *rule_type==L.light_type) {
                item.kind=semaphore_light;
                if(!m.read(rule,block_.data(),rule_span)) {notes.add("traffic light rule unreadable");continue;}
                uint32_t state,from,to;float remaining;uint64_t plan[4],cycle,offset;
                std::memcpy(&state,block_.data()+L.light_state,4);std::memcpy(&remaining,block_.data()+L.light_remaining,4);
                std::memcpy(plan,block_.data()+L.light_plan,32);std::memcpy(&cycle,block_.data()+L.light_cycle,8);std::memcpy(&offset,block_.data()+L.light_offset,8);
                std::memcpy(&from,block_.data()+L.sleep_from,4);std::memcpy(&to,block_.data()+L.sleep_to,4);
                if(!light_state_known(state)) {notes.add("traffic light state outside 0/1/2/4/8/32");continue;}
                item.state=state;
                if(std::isfinite(remaining) && remaining>=0 && remaining<=3600) item.remaining=remaining;
                else notes.add("traffic light time remaining implausible");
                const auto seconds=[&](uint64_t us,double& v){
                    if(us<=3600ull*1000000) v=double(us)/1e6;else notes.add("traffic light plan time implausible");
                };
                for(int i=0;i<4;++i) seconds(plan[i],item.plan_s[i]);
                seconds(cycle,item.cycle_s);seconds(offset,item.offset_s);
                if(from<=1440 && to<=1440) {item.sleep_from=int32_t(from);item.sleep_to=int32_t(to);}
                else notes.add("traffic light sleep window outside the day");
            } else {
                item.kind=semaphore_gate;
                if(gate>4) {notes.add("barrier state outside 0..4");continue;}
                item.state=gate;
            }
            if(ego) {const auto w=world_position(item.p);item.distance=std::hypot(w[0]-(*ego)[0],w[1]-(*ego)[1],w[2]-(*ego)[2]);}
            out.items.push_back(item);
        }
        if(ego) std::stable_sort(out.items.begin(),out.items.end(),[](const auto& a,const auto& b){return a.distance<b.distance;});
        else if(out.items.size()>L.publish_limit) notes.add("ego position unavailable: the first semaphores found are kept");
        if(out.items.size()>L.publish_limit) out.items.resize(L.publish_limit);
    }
private:
    template<class M> struct Counting {
        const M& memory;uint32_t& reads;
        bool read(uintptr_t a,void* o,size_t n) const {++reads;return memory.read(a,o,n);}
    };
    struct Candidate {uintptr_t actor;uint64_t uid;uint32_t number,type_raw;};
    // Scratch storage reused between frames; no game data in it outlives a frame.
    std::vector<uint8_t> raw_,entry_;
    std::array<uint8_t,SemaphoreLayout::block_limit> block_{};
    std::vector<Candidate> candidates_;
};

inline json semaphores_json(const SemaphoreCapture& capture) {
    json result={{"available",capture.error.empty()},{"phase","sdk_frame_end"},{"items",json::array()}};
    auto& list=result["items"];
    for(const auto& s:capture.items) {
        const auto pose=ros_pose(s.p);
        if(!pose) continue; // checked at the walk
        const bool light=s.kind==semaphore_light;
        const auto t=[&](double v){return light?number_or_null(v,1e3):json(nullptr);};
        list.push_back({{"prefab_uid",s.prefab_uid},{"number",s.number},{"type_raw",s.type_raw},{"kind",s.kind},
            {"x",round_to(pose->x,1e3)},{"y",round_to(pose->y,1e3)},{"z",round_to(pose->z,1e3)},{"yaw",round_to(pose->yaw,1e4)},
            {"state",s.state},{"time_remaining_s",t(s.remaining)},
            {"green_s",t(s.plan_s[0])},{"amber_s",t(s.plan_s[1])},{"red_s",t(s.plan_s[2])},{"red_amber_s",t(s.plan_s[3])},
            {"cycle_s",t(s.cycle_s)},{"offset_s",t(s.offset_s)},
            {"sleep_from_min",light?s.sleep_from:-1},{"sleep_to_min",light?s.sleep_to:-1}});
    }
    std::string error=capture.error;
    if(!capture.notes.empty()) error+=(error.empty()?"":"; ")+capture.notes.text();
    if(!error.empty()) result["error"]=error;
    return result;
}

// ---- State slot budget -----------------------------------------------------------------------
// The state JSON must fit one OT_State slot (slot_bytes, 262,144). The lists are capped where they
// are built, nearest to the truck first, so a crowded scene stays inside by construction:
//   traffic     traffic_publish_limit 256 x max_traffic_entry_bytes 512  = 131,072
//   semaphores  max_semaphores 64         x max_semaphore_bytes 384      =  24,576
//   intent      intent_publish_limit 48   x max_intent_bytes 1,024       =  49,152 (0.69.0: the
//               "path" of the nearest AI vehicles, 8 segments with room for both node uids,
//               4 turn signal spans, 8 slots)
//   base        SDK, wheels, drive, ego, drivetrain, mirrors: measured 21,100 (10 truck and
//               8 trailer wheels, 7 mirrors), plus the gameplay event window (0.67.0, at most
//               game_events.hpp kWindowBytes 16,384); 0.68.0's wear, lamp, job and map channels
//               and nine more trailers all present: 29,452 in world_read_test (21,215 with the
//               0.67.0 schema); allowed max_base_state_bytes = 57,344 (106,496 before 0.69.0)
//   total                                                                  262,144
// tests/world_read_test.cpp builds the widest entries the caps allow (20-digit ids, every number
// at its widest, 63-character names of characters JSON escapes) - 496 and 338 bytes, a widest
// path of 980 bytes - and checks the maxima and the whole worst case (178,268 bytes without
// paths, 225,308 with 48 widest paths, 0.69.0) against the slot. A realistic rounded entry is
// about 220 bytes, a live-like path about 300. Parked entries (0.66.0) share the 256 cap and have the same keys
// with an empty model and a 14-character kind, so they are narrower than the widest AI entry
// (the test prints both). fit_state is the one-shot fallback should the arithmetic be wrong.
inline constexpr size_t max_traffic_entry_bytes=512,max_semaphores=64,max_semaphore_bytes=384,max_intent_bytes=1024,max_base_state_bytes=57344;
static_assert(traffic_publish_limit*max_traffic_entry_bytes+max_semaphores*max_semaphore_bytes+intent_publish_limit*max_intent_bytes+max_base_state_bytes<=262144);
struct FitResult {std::string text;bool fallback=false;};
inline void append_error(json& section,const std::string& text) {
    const auto old=section.value("error",std::string{});
    section["error"]=old.empty()?text:old+"; "+text;
}
// One dump; if it is over the limit, empty the optional lists (the SDK and ego part stays),
// say so in their errors and dump once more. No loop.
inline FitResult fit_state(json& state,size_t limit) {
    FitResult r{state.dump()};
    if(r.text.size()<=limit || !state.contains("engine")) return r;
    auto& engine=state["engine"];
    if(engine.contains("semaphores")) {engine["semaphores"]["items"]=json::array();append_error(engine["semaphores"],"state slot full: all semaphores dropped");}
    if(engine.contains("traffic")) {engine["traffic"]["vehicles"]=json::array();append_error(engine["traffic"],"state slot full: all traffic dropped");}
    r.text=state.dump();r.fallback=true;
    return r;
}
} // namespace world
using world::TrafficCapture;
using world::SemaphoreCapture;
} // namespace ot
