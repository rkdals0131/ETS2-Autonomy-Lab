#include "ros_cdr.hpp"
#include "telemetry.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <map>
#include <numbers>

namespace bridge {
namespace {
constexpr double kNan=std::numeric_limits<double>::quiet_NaN();
// A JSON integer that is not negative (the core writes SDK u32/u64 values as unsigned).
bool whole_number(const json& v) {return v.is_number_unsigned() || (v.is_number_integer() && v.get<int64_t>()>=0);}
// An SDK channel's value in this state, when the frame carries one (available and not null).
const json* sdk_value(const json& sdk,const std::string& key) {
    const auto found=sdk.find(key);
    if(found==sdk.end() || !found->is_object() || !found->value("available",false)) return nullptr;
    const auto value=found->find("value");
    return value==found->end() || value->is_null()?nullptr:&*value;
}
double sdk_number(const json& sdk,const std::string& key) {const auto* v=sdk_value(sdk,key);return v && v->is_number()?v->get<double>():kNan;}
bool sdk_flag(const json& sdk,const std::string& key) {const auto* v=sdk_value(sdk,key);return v && v->is_boolean() && v->get<bool>();}
// An SDK vector in a vehicle's model space turned to ROS axes (x forward, y left, z up); scale 2*pi
// for SDK rotations per second.
V sdk_vector(const json& sdk,const std::string& key,double factor=1) {
    const auto* v=sdk_value(sdk,key);
    if(!v || !v->is_array() || v->size()!=3) return {kNan,kNan,kNan};
    return scale(mul(transpose(base_to_model),v->get<V>()),factor);
}
// World (east, north, up) rotation of a frame with ROS axes from an SDK placement's euler angles in
// turns: heading about the SCS up axis, then pitch, then roll (scssdk_value.h).
M placement_rotation(const json& euler) {
    const double turn=2*std::numbers::pi;
    const auto h=euler.at(0).get<double>()*turn,p=euler.at(1).get<double>()*turn,r=euler.at(2).get<double>()*turn;
    const M ry{std::cos(h),0,std::sin(h),0,1,0,-std::sin(h),0,std::cos(h)};
    const M rx{1,0,0,0,std::cos(p),-std::sin(p),0,std::sin(p),std::cos(p)};
    const M rz{std::cos(r),-std::sin(r),0,std::sin(r),std::cos(r),0,0,0,1};
    return mul(mul(enu,mul(mul(ry,rx),rz)),base_to_model);
}
// An SDK configuration's attribute list ([{"name","index","value"}], as the core keeps it) as
// {"name": value}, "name[i]" when indexed.
json attribute_map(const json& configuration) {
    json result=json::object();
    if(!configuration.is_object()) return result;
    const auto list=configuration.find("attributes");
    if(list==configuration.end() || !list->is_array()) return result;
    for(const auto& a:*list) {
        if(!a.is_object() || !a.contains("name") || !a.at("name").is_string()) continue;
        auto name=a.at("name").get<std::string>();
        if(a.contains("index") && whole_number(a.at("index"))) name+="["+std::to_string(a.at("index").get<uint64_t>())+"]";
        result[name]=a.value("value",json(nullptr));
    }
    return result;
}
std::string text(const json& map,const std::string& key) {const auto f=map.find(key);return f!=map.end() && f->is_string()?f->get<std::string>():std::string{};}
double number(const json& map,const std::string& key) {const auto f=map.find(key);return f!=map.end() && f->is_number()?f->get<double>():kNan;}
bool truth(const json& map,const std::string& key) {const auto f=map.find(key);return f!=map.end() && f->is_boolean() && f->get<bool>();}
V position(const json& map,const std::string& key) {
    const auto f=map.find(key);
    return f!=map.end() && f->is_array() && f->size()==3?f->get<V>():V{kNan,kNan,kNan};
}
bool finite_vector(const V& v) {return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);}
// The configuration's wheels by SDK index ("wheels.count", "wheel.position[i]", ...).
struct Wheels {std::vector<double> x,y,z,radius;std::vector<bool> steerable,simulated,powered,liftable;};
Wheels wheels(const json& map,const std::function<V(V)>& to_ros) {
    Wheels w;const auto count=map.contains("wheels.count") && whole_number(map.at("wheels.count"))?map.at("wheels.count").get<uint32_t>():0u;
    for(uint32_t i=0;i<count && i<64;++i) {
        const auto suffix="["+std::to_string(i)+"]";
        const auto p=position(map,"wheel.position"+suffix);
        const auto ros=finite_vector(p)?to_ros(p):V{kNan,kNan,kNan};
        w.x.push_back(ros[0]);w.y.push_back(ros[1]);w.z.push_back(ros[2]);w.radius.push_back(number(map,"wheel.radius"+suffix));
        w.steerable.push_back(truth(map,"wheel.steerable"+suffix));w.simulated.push_back(truth(map,"wheel.simulated"+suffix));
        w.powered.push_back(truth(map,"wheel.powered"+suffix));w.liftable.push_back(truth(map,"wheel.liftable"+suffix));
    }
    return w;
}
// The AI intent of the core's traffic entries (core 0.69.0, "path"), flattened as TrafficState
// 0.8.0 keeps it: per entry the first index and the count into the segment, turn signal and slot
// arrays. An entry without a path, or with one this relay cannot read, gets counts 0; a row of
// the wrong shape is left out, the rest of the entry stays.
struct Intent {
    static constexpr float nan_f=std::numeric_limits<float>::quiet_NaN();
    std::vector<uint32_t> path_first,blinker_first,slot_first;
    std::vector<uint8_t> path_count,blinker_count,slot_count;
    std::vector<float> progress,length,start,end;
    std::vector<uint8_t> kind,side,slot_segment;
    std::vector<uint64_t> item_uid,node_in_uid,node_out_uid;
    std::vector<int8_t> node_in,node_out;
    std::vector<int16_t> curve_first,curve_last;
    std::vector<uint16_t> slot_curve;
    static float number(const json& v) {return v.is_number()?v.get<float>():nan_f;}
    static bool unsigned_value(const json& v) {return v.is_number_unsigned() || (v.is_number_integer() && v.get<int64_t>()>=0);}
    static bool small(const json& v,int64_t low,int64_t high) {return v.is_number_integer() && v.get<int64_t>()>=low && v.get<int64_t>()<=high;}
    static const json* list(const json& path,const char* key) {const auto f=path.find(key);return f!=path.end() && f->is_array()?&*f:nullptr;}
    void add(const json& actor) {
        path_first.push_back(uint32_t(kind.size()));blinker_first.push_back(uint32_t(side.size()));slot_first.push_back(uint32_t(slot_segment.size()));
        uint8_t segments=0,blinkers=0,slots=0;float travelled=nan_f;
        const auto found=actor.find("path");
        if(found!=actor.end() && found->is_object()) {
            const auto& path=*found;
            if(const auto p=path.find("progress_m");p!=path.end()) travelled=number(*p);
            if(const auto* rows=list(path,"segments")) for(const auto& r:*rows) {
                // kind, length, item uid, node in, node out, first curve, last curve[, node in uid, node out uid]
                if(segments==255 || !r.is_array() || (r.size()!=7 && r.size()!=9) || !small(r[0],0,255) || !unsigned_value(r[2]) ||
                   !small(r[3],-128,127) || !small(r[4],-128,127) || !small(r[5],-32768,32767) || !small(r[6],-32768,32767) ||
                   (r.size()==9 && (!unsigned_value(r[7]) || !unsigned_value(r[8])))) continue;
                kind.push_back(r[0].get<uint8_t>());length.push_back(number(r[1]));item_uid.push_back(r[2].get<uint64_t>());
                node_in.push_back(r[3].get<int8_t>());node_out.push_back(r[4].get<int8_t>());
                curve_first.push_back(r[5].get<int16_t>());curve_last.push_back(r[6].get<int16_t>());
                node_in_uid.push_back(r.size()==9?r[7].get<uint64_t>():0);node_out_uid.push_back(r.size()==9?r[8].get<uint64_t>():0);
                ++segments;
            }
            if(const auto* rows=list(path,"blinkers")) for(const auto& r:*rows) {
                if(blinkers==255 || !r.is_array() || r.size()!=3 || !small(r[0],0,255)) continue;
                side.push_back(r[0].get<uint8_t>());start.push_back(number(r[1]));end.push_back(number(r[2]));++blinkers;
            }
            if(const auto* rows=list(path,"slots")) for(const auto& r:*rows) {
                if(slots==255 || !r.is_array() || r.size()!=2 || !small(r[0],0,255) || !small(r[1],0,65535)) continue;
                slot_segment.push_back(r[0].get<uint8_t>());slot_curve.push_back(r[1].get<uint16_t>());++slots;
            }
        }
        path_count.push_back(segments);blinker_count.push_back(blinkers);slot_count.push_back(slots);progress.push_back(travelled);
    }
    // CDR bytes beyond the entries' other fields: 21 sequence lengths with alignment, then per
    // entry 3 x 4 + 3 + 4, per segment 1 + 4 + 8 + 2 + 16 + 4, per span 1 + 8, per slot 3 (rounded up).
    size_t bytes() const {return 21*12+path_first.size()*24+kind.size()*40+side.size()*12+slot_segment.size()*4;}
    void write(Cdr& c) const {
        c<<path_first<<path_count<<progress<<kind<<length<<item_uid<<node_in<<node_out<<node_in_uid<<node_out_uid<<curve_first<<curve_last;
        c<<blinker_first<<blinker_count<<side<<start<<end<<slot_first<<slot_count<<slot_segment<<slot_curve;
    }
};
// Turn signals and junction conflict slots (core 0.72.0, TrafficState 0.11.0): an entry's
// "blinker" (absent: unknown), the "junctions" and "slot_entries" rows flattened as the message
// keeps them. A row of the wrong shape is left out; so is an entry row of a junction left out,
// and a waits-for row index then points to the row's new place or becomes -1.
struct JunctionSlots {
    static constexpr uint8_t blinker_unknown=128;
    bool available=false;
    std::vector<uint64_t> prefab_uid,actor,waits_actor;std::vector<int8_t> kind;std::vector<uint16_t> slot_count,junction,priority_value;
    std::vector<int16_t> slot,curve,waits_for;std::vector<uint8_t> list,actor_kind,waits_kind,waits_state,priority_class;
    std::vector<float> distance,arrival,pass,wait;std::vector<uint32_t> priority,priority_base,flags;
    static uint8_t blinker(const json& actor) {
        const auto f=actor.find("blinker");
        return f!=actor.end() && Intent::small(*f,0,3)?f->get<uint8_t>():blinker_unknown;
    }
    static bool u32(const json& v) {return Intent::unsigned_value(v) && v.get<uint64_t>()<=0xFFFFFFFFull;}
    static bool number_or_null(const json& v) {return v.is_null() || v.is_number();}
    void read(const json& traffic) {
        const auto f=traffic.find("slots_available");
        available=f!=traffic.end() && f->is_boolean() && f->get<bool>();
        if(!available) return;
        std::vector<int> junction_index,row_index;
        if(const auto* rows=Intent::list(traffic,"junctions")) for(const auto& r:*rows) {
            // prefab uid, kind, slot count
            if(prefab_uid.size()>=65535 || !r.is_array() || r.size()!=3 || !Intent::unsigned_value(r[0]) || !Intent::small(r[1],-128,127) || !Intent::small(r[2],0,65535)) {
                junction_index.push_back(-1);continue;
            }
            junction_index.push_back(int(prefab_uid.size()));
            prefab_uid.push_back(r[0].get<uint64_t>());kind.push_back(r[1].get<int8_t>());slot_count.push_back(r[2].get<uint16_t>());
        }
        if(const auto* rows=Intent::list(traffic,"slot_entries")) for(const auto& r:*rows) {
            // junction, slot, curve, list, actor, actor kind, waits-for row, its actor, its kind, waits state,
            // distance, arrival, pass, priority, base priority, wait, flags
            const bool ok=actor.size()<32767 && r.is_array() && r.size()==17 && Intent::small(r[0],0,65535) && size_t(r[0].get<int64_t>())<junction_index.size() &&
                junction_index[size_t(r[0].get<int64_t>())]>=0 && Intent::small(r[1],-32768,32767) && Intent::small(r[2],-32768,32767) &&
                Intent::small(r[3],0,255) && Intent::unsigned_value(r[4]) && Intent::small(r[5],0,255) && Intent::small(r[6],-32768,32767) &&
                Intent::unsigned_value(r[7]) && Intent::small(r[8],0,255) && Intent::small(r[9],0,255) && number_or_null(r[10]) && number_or_null(r[11]) &&
                number_or_null(r[12]) && u32(r[13]) && u32(r[14]) && number_or_null(r[15]) && u32(r[16]);
            if(!ok) {row_index.push_back(-1);continue;}
            row_index.push_back(int(actor.size()));
            junction.push_back(uint16_t(junction_index[size_t(r[0].get<int64_t>())]));slot.push_back(r[1].get<int16_t>());curve.push_back(r[2].get<int16_t>());
            list.push_back(r[3].get<uint8_t>());actor.push_back(r[4].get<uint64_t>());actor_kind.push_back(r[5].get<uint8_t>());
            waits_for.push_back(r[6].get<int16_t>());waits_actor.push_back(r[7].get<uint64_t>());waits_kind.push_back(r[8].get<uint8_t>());
            waits_state.push_back(r[9].get<uint8_t>());
            distance.push_back(Intent::number(r[10]));arrival.push_back(Intent::number(r[11]));pass.push_back(Intent::number(r[12]));
            const auto p=r[13].get<uint32_t>();
            priority.push_back(p);priority_base.push_back(r[14].get<uint32_t>());priority_class.push_back(uint8_t((p>>16)&15));priority_value.push_back(uint16_t(p&0xFFFF));
            wait.push_back(Intent::number(r[15]));flags.push_back(r[16].get<uint32_t>());
        }
        for(auto& w:waits_for) w=w>=0 && size_t(w)<row_index.size()?int16_t(row_index[size_t(w)]):int16_t(-1);
    }
    // CDR bytes: 22 sequence lengths with alignment and the flag, per junction 8 + 1 + 2, per entry
    // 2 + 2 + 2 + 1 + 8 + 1 + 2 + 8 + 1 + 1 + 4 x 4 + 1 + 2 + 3 x 4 (rounded up).
    size_t bytes() const {return 22*12+8+prefab_uid.size()*12+actor.size()*64;}
    void write(Cdr& c) const {
        c<<available<<prefab_uid<<kind<<slot_count<<junction<<slot<<curve<<list<<actor<<actor_kind<<waits_for<<waits_actor<<waits_kind<<waits_state;
        c<<distance<<arrival<<pass<<wait<<priority_class<<priority_value<<priority<<priority_base<<flags;
    }
};
}
void add_sensor_configuration(Packet& packet,const json& configuration) {
    const auto text=configuration.dump();
    append_cdr(packet,"/ets2/sensors/config",text.size()+32,[&](Cdr& c){c<<text;});
}
void append_motion_messages(Packet& packet,const MotionSample& sample,const Demand& demand,uint64_t& last_gnss_us) {
    const auto us=sample.stamp_us;
    const auto& w=sample.wheels;
    if(!w.indices.empty() && demand.contains("/ets2/wheels/state"))
        append_cdr(packet,"/ets2/wheels/state",256+w.indices.size()*56,[&](Cdr& c){header(c,us,"base_link");
            c<<w.indices<<w.angular<<w.steering<<w.radius<<w.ground<<w.deflection<<w.substance<<w.lift;});
    if(sample.odometry && demand.contains("/ets2/wheels/odometry")) {
        const auto& o=*sample.odometry;
        append_cdr(packet,"/ets2/wheels/odometry",1024,[&](Cdr& c){
            header(c,us,"wheel_odom");c<<std::string("base_link");pose(c,{o.x,o.y,0},{0,0,std::sin(o.yaw/2),std::cos(o.yaw/2)});
            for(int i=0;i<36;++i) c<<double{0};const V v{o.speed,0,0},angular{0,0,o.yaw_rate};
            c.serialize_array(v.data(),3);c.serialize_array(angular.data(),3);for(int i=0;i<36;++i) c<<double{0};});
    }
    if(sample.imu && demand.contains("/ets2/imu/data_raw")) {
        const auto& imu=*sample.imu;
        append_cdr(packet,"/ets2/imu/data_raw",512,[&](Cdr& c){header(c,us,"imu_link");
            const Q q{0,0,0,1};c.serialize_array(q.data(),4);for(int i=0;i<9;++i) c<<double(i==0?-1:0);
            c.serialize_array(imu.gyro.data(),3);for(int i=0;i<9;++i) c<<double{0};
            c.serialize_array(imu.force.data(),3);for(int i=0;i<9;++i) c<<double{0};});
    }
    if(sample.gnss && sample.gnss->stamp_us!=last_gnss_us && demand.contains("/ets2/gnss/fix")) {
        const auto& fix=*sample.gnss;
        append_cdr(packet,"/ets2/gnss/fix",256,[&](Cdr& c){header(c,fix.stamp_us,"gnss_link");c<<int8_t{0}<<uint16_t{1};
            c.serialize_array(fix.lla.data(),3);for(int i=0;i<9;++i) c<<double{0};c<<uint8_t{2};});
        last_gnss_us=fix.stamp_us;
    }
}
Packet static_messages(const json& rig,const json& patterns,const std::string& session,const json& sensors) {
    struct Mount {std::string name;V p;Q q;std::string parent="cabin";};std::vector<Mount> mounts;
    for(const auto& view:rig.at("views")) {
        const int slot=view.at("slot");
        if(view.at("basis")!="cabin") throw std::runtime_error("ROS mounting tree requires cabin mounts");
        const auto p=mul(transpose(base_to_model),view.at("position").get<V>());
        const auto r=mul(transpose(base_to_model),from_quat(view.at("quaternion_wxyz").get<Q>()));
        mounts.push_back({view.at("camera_id").get<std::string>()+"_optical",p,quaternion(mul(r,optical))});
        const auto source="mirror"+std::to_string(slot);
        if(patterns.contains(source) && patterns.at(source).at("axis_camera")==source)
            mounts.push_back({patterns.at(source).at("name"),p,quaternion(mul(r,base_to_model))});
    }
    mounts.push_back({"imu_link",sensors.at("imu_mount_base_m").get<V>(),{0,0,0,1},"base_link"});
    mounts.push_back({"gnss_link",sensors.at("gnss_mount_base_m").get<V>(),{0,0,0,1},"base_link"});
    Packet packet{{{"session",session}}, {}};
    append_cdr(packet,"/tf_static",512+mounts.size()*256,[&](Cdr& c){
        c<<uint32_t(mounts.size());for(const auto& m:mounts) {header(c,0,m.parent);c<<m.name;pose(c,m.p,m.q);}
    });return packet;
}
void add_diagnostics(Packet& packet,const json& values) {
    // The 1 Hz command trace grows with the number of drive callbacks.
    // Allow for the fixed header/status and, per CDR string, a uint32 length,
    // terminating NUL and up to three alignment bytes. Encode each value once.
    size_t capacity=128;
    std::vector<std::pair<std::string,std::string>> fields;
    fields.reserve(values.size());
    for(const auto& item:values.items()) {
        const auto& [key,value]=fields.emplace_back(item.key(),item.value().dump());
        capacity+=key.size()+value.size()+2*8;
    }
    append_cdr(packet,"/diagnostics",capacity,[&](Cdr& c){
        header(c,values.value("stamp_us",uint64_t{0}),"base_link");c<<uint32_t{1}<<uint8_t{0}
            <<std::string("ets2_relay")<<std::string("Streaming")<<std::string("Windows relay")<<uint32_t(values.size());
        for(const auto& [key,value]:fields) c<<key<<value;
    });
}
void GameEventPublisher::append(Packet& packet,const json& state) {
    const auto found=state.find("game_events");
    if(found==state.end() || !found->is_object()) {core_={{"available",false},{"reason","core before 0.67.0"}};return;}
    const auto& section=*found;
    const auto received=section.value("received",uint64_t{0});
    core_={{"available",section.value("available",false)},{"reason",section.value("reason",std::string{})},
        {"received",received},{"dropped",section.value("dropped",uint64_t{0})}};
    // A reloaded core counts from 1 again.
    if(last_ && received<*last_) last_.reset();
    const auto events=section.find("events");
    const bool any=events!=section.end() && events->is_array() && !events->empty();
    // Nothing in flight at the first state: every later seq is one this relay should see.
    if(!any) {if(!last_) last_=received;return;}
    for(const auto& event:*events) {
        if(!event.is_object() || !event.contains("seq") || !event.at("seq").is_number_unsigned()) {++invalid_;continue;}
        const auto seq=event.at("seq").get<uint64_t>();
        if(last_ && seq<=*last_) continue; // published from an earlier state's window
        if(last_ && seq>*last_+1) lost_+=seq-*last_-1;
        last_=seq;
        const auto stamp=event.find("steady_ns");
        if(stamp==event.end() || !stamp->is_number_unsigned() || stamp->get<uint64_t>()<start_) {++before_start_;continue;}
        const auto text=event.dump(-1,' ',false,json::error_handler_t::replace);
        append_cdr(packet,"/ets2/game/events",text.size()+32,[&](Cdr& c){c<<text;});
        ++published_;
    }
}
json GameEventPublisher::status() const {
    auto result=core_;
    result["published"]=published_;result["lost"]=lost_;result["before_start"]=before_start_;result["invalid"]=invalid_;
    return result;
}
ConfigPublisher::Fetched ConfigPublisher::run_fetch(const Fetch& fetch) {
    Fetched result;
    try {
        result.configs=fetch("configs");if(!result.configs.is_object()) result.configs=json::object();
        result.truck=fetch("truck_config");if(!result.truck.is_object()) result.truck=json::object();
        result.ok=true;
    } catch(const std::exception& e) {result.error=e.what();}
    return result;
}
void ConfigPublisher::append(Packet& packet,const json& state,uint64_t now_ms) {
    if(pending_.valid()) {
        if(pending_.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        auto fetched=pending_.get();
        publish(packet,state,now_ms,std::move(fetched));
        return;
    }
    const auto found=state.find("configs_revision");
    const bool tracked=found!=state.end() && whole_number(*found);
    const std::pair<uint64_t,uint64_t> key{state.value("truck_generation",uint64_t{0}),tracked?found->get<uint64_t>():0};
    // Core 0.68.0: only when the truck generation or the configuration revision moved (or to retry).
    // Older cores: every kPollMs; only a changed content is published.
    if(now_ms<next_ms_ || (tracked && seen_ && *seen_==key)) return;
    ++fetches_;pending_key_=key;pending_tracked_=tracked;
    // The pipe has one instance shared with the drive commands: fetch off the state thread.
    if(asynchronous_) pending_=std::async(std::launch::async,[fetch=fetch_]{return run_fetch(fetch);});
    else publish(packet,state,now_ms,run_fetch(fetch_));
}
void ConfigPublisher::publish(Packet& packet,const json& state,uint64_t now_ms,Fetched fetched) {
    // A partial fetch publishes nothing (an empty trailer list would replace the latched one).
    if(!fetched.ok) {++failures_;error_=fetched.error;next_ms_=now_ms+kRetryMs;return;}
    seen_=pending_key_;next_ms_=pending_tracked_?0:now_ms+kPollMs;
    const auto& configs=fetched.configs;const auto& truck=fetched.truck;const auto& key=pending_key_;
    const auto us=state.value("paused_simulation_time_us",uint64_t{0});
    {
        const auto job_entry=configs.value("job",json::object());
        const auto job=attribute_map(job_entry);
        if(job_!=job) {
            job_=job;++job_published_;
            const auto attributes=job.dump(-1,' ',false,json::error_handler_t::replace);
            const auto whole=[&](const char* name,int64_t missing) {
                const auto f=job.find(name);return f!=job.end() && f->is_number_integer()?f->get<int64_t>():missing;
            };
            append_cdr(packet,"/ets2/game/job",1024+attributes.size()*2,[&](Cdr& c){
                header(c,us,"");c<<!job.empty()<<text(job,"cargo.id")<<text(job,"cargo")<<number(job,"cargo.mass")<<number(job,"cargo.unit.mass");
                c<<static_cast<uint32_t>(std::max<int64_t>(0,whole("cargo.unit.count",0)))<<truth(job,"cargo.loaded");
                for(const auto* name:{"source.city.id","source.city","source.company.id","source.company",
                                      "destination.city.id","destination.city","destination.company.id","destination.company"}) c<<text(job,name);
                const auto income=job.find("income");
                c<<(income!=job.end() && whole_number(*income)?income->get<uint64_t>():uint64_t{0});
                c<<whole("delivery.time",-1)<<whole("planned_distance.km",-1)<<text(job,"job.market")<<truth(job,"is.special.job");
                c<<attributes<<job_entry.value("revision",uint64_t{0});
            });
        }
    }
    {
        // What the message carries, to publish only a change.
        json content={{"truck",attribute_map(truck)},{"controls",attribute_map(configs.value("controls",json::object()))},
            {"substances",attribute_map(configs.value("substances",json::object()))},{"trailers",json::object()}};
        for(int n=0;n<10;++n) {
            const auto id="trailer."+std::to_string(n);
            auto map=attribute_map(configs.value(id,json::object()));
            if(!map.empty()) content["trailers"][id]=std::move(map);
        }
        if(configuration_!=content) {
            configuration_=content;++configuration_published_;
            const auto& t=content.at("truck");
            const auto base=base_;
            const auto to_base=[&](V p) {return mul(transpose(base_to_model),sub(p,V{base[0],base[1],base[2]}));};
            const auto hook=position(t,"hook.position"),cabin=position(t,"cabin.position");
            const auto nan3=V{kNan,kNan,kNan};
            const auto hook_base=finite_vector(hook)?to_base(hook):nan3,cabin_base=finite_vector(cabin)?to_base(cabin):nan3;
            std::map<uint64_t,std::string> by_index;
            for(const auto& [name,value]:content.at("substances").items()) {
                if(!name.starts_with("id[") || name.back()!=']' || name.size()<5 || !value.is_string()) continue;
                const auto digits=name.substr(3,name.size()-4);
                if(digits.size()>3 || digits.find_first_not_of("0123456789")!=std::string::npos) continue;
                by_index[std::stoull(digits)]=value.get<std::string>();
            }
            std::vector<std::string> substances;
            for(const auto& [index,name]:by_index) {if(index>=256) break;substances.resize(index+1);substances[index]=name;}
            const auto truck_generation=truck.value("truck_generation",state.value("truck_generation",uint64_t{0}));
            append_cdr(packet,"/ets2/vehicle/configuration",8192+content.dump().size(),[&](Cdr& c){
                header(c,us,"base_link");c<<truck_generation<<key.second;
                c<<text(t,"id")<<text(t,"brand")<<text(t,"name")<<text(content.at("controls"),"shifter.type");
                c<<finite_vector(hook);c.serialize_array(hook_base.data(),3);c.serialize_array(cabin_base.data(),3);
                c<<substances<<uint32_t(content.at("trailers").size());
                for(const auto& [id,map]:content.at("trailers").items()) {
                    c<<static_cast<uint8_t>(std::stoi(id.substr(8)));
                    for(const auto* name:{"id","brand_id","brand","name","cargo.accessory.id","body.type","chain.type","license.plate","license.plate.country.id"}) c<<text(map,name);
                    const auto kingpin=position(map,"hook.position");
                    const auto ros=finite_vector(kingpin)?mul(transpose(base_to_model),kingpin):nan3;
                    c<<finite_vector(kingpin);c.serialize_array(ros.data(),3);
                    const auto w=wheels(map,[](V p){return mul(transpose(base_to_model),p);});
                    c<<w.x<<w.y<<w.z<<w.radius<<w.steerable<<w.simulated<<w.powered<<w.liftable;
                }
            });
        }
    }
}
json ConfigPublisher::status() const {
    return {{"fetches",fetches_},{"failures",failures_},{"last_error",error_},{"job_published",job_published_},
        {"configuration_published",configuration_published_},{"truck_generation",seen_?json(seen_->first):json(nullptr)},
        {"configs_revision",seen_?json(seen_->second):json(nullptr)}};
}
void JobTargetPublisher::append(Packet& packet,const json& state) {
    const auto found=state.find("job_target");
    json target=found!=state.end() && found->is_object()?*found:
        json{{"available",false},{"error","no job_target in the state (core before 0.70.0, or Tier 0)"}};
    json boxes={{"truck",target.value("truck_box",json(nullptr))},{"trailers",json::array()}};
    if(const auto t=target.find("trailer");t!=target.end() && t->is_object()) boxes["trailers"]=t->value("boxes",json::array());
    if(boxes!=boxes_) {
        boxes_=boxes;
        const auto line=boxes.dump();
        append_cdr(packet,"/ets2/vehicle/boxes",line.size()+32,[&](Cdr& c){c<<line;});
    }
    json content=target;
    for(const auto* key:{"frame","paused_simulation_time_us","reads"}) content.erase(key);
    if(content==content_) return;
    content_=content;++published_;
    const auto stamp=target.find("paused_simulation_time_us"),frame=target.find("frame");
    const auto us=stamp!=target.end() && whole_number(*stamp)?stamp->get<uint64_t>():state.value("paused_simulation_time_us",uint64_t{0});
    const auto sdk_frame=frame!=target.end() && whole_number(*frame)?frame->get<uint64_t>():state.value("frame_id",uint64_t{0});
    const auto whole=[](const json& map,const char* key)->int64_t {
        const auto f=map.find(key);return f!=map.end() && f->is_number_integer() && f->get<int64_t>()>=0?f->get<int64_t>():-1;
    };
    const auto object=[](const json& map,const char* key)->const json& {
        static const json empty=json::object();
        const auto f=map.find(key);return f!=map.end() && f->is_object()?*f:empty;
    };
    // JobSpot: valid, x, y, z, yaw (NaN where the core wrote null or the spot is not valid).
    const auto spot=[&](Cdr& c,const json& s) {
        const bool valid=truth(s,"valid");
        c<<valid;
        for(const auto* key:{"x","y","z","yaw"}) c<<(valid?number(s,key):kNan);
    };
    const auto error=text(target,"error");
    const auto selected=target.find("selected_target");
    const uint32_t selected_target=selected!=target.end() && selected->is_number_unsigned() && selected->get<uint64_t>()<=0xFFFFFFFFull?
        selected->get<uint32_t>():0xFFFFFFFFu;
    const auto name=text(target,"selected_target_name");
    const auto flag=target.find("choice_flag");
    const auto choice=static_cast<uint8_t>(flag!=target.end() && flag->is_number_unsigned()?std::min<uint64_t>(flag->get<uint64_t>(),255):0);
    const auto& trailer=object(target,"trailer");
    const bool present=truth(trailer,"present");
    const auto chain_value=trailer.find("chain");
    const auto chain=static_cast<uint8_t>(present && chain_value!=trailer.end() && chain_value->is_number_unsigned()?
        std::min<uint64_t>(chain_value->get<uint64_t>(),255):0);
    const auto reference=trailer.find("reference");
    const bool reference_known=present && reference!=trailer.end() && reference->is_array() && reference->size()==3 &&
        std::all_of(reference->begin(),reference->end(),[](const json& v){return v.is_number();});
    const auto spots=target.find("spots");
    // Runtime state (core 0.71.0; older cores have none of these keys): a group without its read flag
    // gives VALUE_UNKNOWN, -1, NaN, 0 or false.
    const auto u32_or=[](const json& map,const char* key,uint32_t unknown)->uint32_t {
        const auto f=map.find(key);return f!=map.end() && f->is_number_unsigned() && f->get<uint64_t>()<=0xFFFFFFFFull?f->get<uint32_t>():unknown;
    };
    const auto& hud=object(target,"hud");const auto& marker=object(target,"marker");const auto& coupling=object(target,"coupling");
    const bool hud_read=truth(hud,"read"),marker_read=truth(marker,"read"),coupling_read=truth(coupling,"read"),flags_read=truth(target,"job_flags_read");
    const auto parked=hud.find("parked_spot");
    const int64_t parked_spot=hud_read && parked!=hud.end() && parked->is_number_integer()?parked->get<int64_t>():-1;
    std::array<double,4> rgba{kNan,kNan,kNan,kNan};
    const auto rgba_value=marker.find("rgba");
    if(marker_read && rgba_value!=marker.end() && rgba_value->is_array() && rgba_value->size()==4)
        for(size_t i=0;i<4;++i) if(rgba_value->at(i).is_number()) rgba[i]=rgba_value->at(i).get<double>();
    const auto color=text(marker,"color");
    const uint8_t marker_kind=!marker_read?0:color=="white"?1:color=="green"?2:3;
    append_cdr(packet,"/ets2/game/job_target",1280+error.size()+name.size()+text(target,"source_company").size()+text(target,"target_company").size(),[&](Cdr& c){
        header(c,us,"world");
        c<<sdk_frame<<truth(target,"available")<<error<<truth(target,"economy")<<whole(target,"game_time_min")<<truth(target,"job");
        c<<text(target,"source_company")<<text(target,"target_company");
        for(const auto* key:{"start_time_min","planned_distance_km","time_lower_limit_min","time_upper_limit_min"}) c<<whole(target,key);
        c<<truth(target,"trailer_loaded")<<truth(target,"company_trailer");
        for(size_t i=0;i<4;++i) spot(c,spots!=target.end() && spots->is_array() && i<spots->size() && spots->at(i).is_object()?spots->at(i):json::object());
        spot(c,object(target,"source_spot"));
        c<<selected_target<<(name.empty()?std::string("none"):name)<<choice;
        c<<present<<(present && truth(trailer,"coupled"))<<chain;
        for(const auto* key:{"x","y","z","yaw"}) c<<(present?number(trailer,key):kNan);
        c<<(present?number(trailer,"reference_local_z_m"):kNan);
        for(size_t i=0;i<3;++i) c<<(reference_known?reference->at(i).get<double>():kNan);
        c<<(reference_known?number(trailer,"reference_yaw"):kNan);
        constexpr uint32_t unknown=0xFFFFFFFFu;
        c<<hud_read<<(hud_read?u32_or(hud,"activation",unknown):unknown)<<(hud_read?u32_or(hud,"job_state",unknown):unknown)<<parked_spot;
        c<<marker_read<<marker_kind;c.serialize_array(rgba.data(),4);
        c<<coupling_read<<(coupling_read?u32_or(coupling,"state",unknown):unknown)<<(coupling_read?number(coupling,"legs_fraction"):kNan);
        c<<(coupling_read && truth(coupling,"attach_disabled"))<<(coupling_read && truth(coupling,"detach_disabled"));
        c<<(present && truth(trailer,"attached"));
        c<<flags_read<<(flags_read && truth(target,"auto_load_used"))<<(flags_read && truth(target,"auto_park_used"))<<(flags_read && truth(target,"auto_park_not_placed"));
        c<<(flags_read?u32_or(target,"delivered_spot",0):0u);
    });
}
json JobTargetPublisher::status() const {
    const auto known=content_.is_object();
    const auto group=[&](const char* name,const char* key)->json {
        if(!known) return nullptr;
        const auto g=content_.find(name);
        if(g==content_.end() || !g->is_object() || !truth(*g,"read")) return nullptr;
        const auto v=g->find(key);return v!=g->end()?*v:json(nullptr);
    };
    return {{"published",published_},{"available",known && truth(content_,"available")},{"error",known?text(content_,"error"):std::string{}},
        {"job",known && truth(content_,"job")},{"selected_target_name",known?text(content_,"selected_target_name"):std::string{}},
        {"hud_activation",group("hud","activation")},{"coupling_state",group("coupling","state")},{"marker",group("marker","color")}};
}
void StatusPublisher::append(Packet& packet,const json& state,uint64_t now_ms) {
    const auto found=state.find("sdk");
    if(found==state.end() || !found->is_object()) return;
    const auto& sdk=*found;
    const auto lamp=[&](const char* key)->uint8_t {
        const auto* v=sdk_value(sdk,key);return v && whole_number(*v)?static_cast<uint8_t>(std::min<uint64_t>(v->get<uint64_t>(),254)):uint8_t{255};
    };
    static constexpr const char* flag_keys[]={"truck.engine.enabled","truck.electric.enabled",
        "truck.light.parking","truck.light.beam.low","truck.light.beam.high","truck.light.brake","truck.light.reverse","truck.light.beacon",
        "truck.light.lblinker","truck.light.rblinker"};
    static constexpr const char* other_flags[]={"truck.hazard.warning","truck.wipers","truck.differential_lock","truck.lift_axle.indicator",
        "truck.trailer.lift_axle","truck.trailer.lift_axle.indicator","truck.brake.air.pressure.warning","truck.brake.air.pressure.emergency"};
    std::vector<uint8_t> flags;
    for(const auto* key:flag_keys) flags.push_back(sdk_flag(sdk,key));
    const auto aux_front=lamp("truck.light.aux.front"),aux_roof=lamp("truck.light.aux.roof");
    flags.push_back(aux_front);flags.push_back(aux_roof);
    for(const auto* key:other_flags) flags.push_back(sdk_flag(sdk,key));
    const bool fuel_warning=sdk_flag(sdk,"truck.fuel.warning"),adblue_warning=sdk_flag(sdk,"truck.adblue.warning");
    flags.push_back(fuel_warning);flags.push_back(adblue_warning);
    if(last_ms_ && now_ms-*last_ms_<kPeriodMs && flags==flags_) return;
    last_ms_=now_ms;flags_=flags;++published_;
    const auto us=state.value("paused_simulation_time_us",uint64_t{0});
    const auto whole=[&](const char* key,int64_t missing) {const auto* v=sdk_value(sdk,key);return v && v->is_number_integer()?v->get<int64_t>():missing;};
    append_cdr(packet,"/ets2/vehicle/status",512,[&](Cdr& c){
        header(c,us,"base_link");c<<state.value("frame_id",uint64_t{0});
        c<<whole("game.time",-1)<<sdk_number(sdk,"local.scale");
        c<<static_cast<int32_t>(whole("rest.stop",INT32_MIN))<<static_cast<int32_t>(whole("mandatory.break",INT32_MIN));
        for(const auto* key:{"truck.wear.engine","truck.wear.transmission","truck.wear.cabin","truck.wear.chassis","truck.wear.wheels","job.cargo.damage"}) c<<sdk_number(sdk,key);
        for(size_t i=0;i<std::size(flag_keys);++i) c<<(flags[i]!=0);
        c<<aux_front<<aux_roof;
        for(const auto* key:other_flags) c<<sdk_flag(sdk,key);
        c<<sdk_number(sdk,"truck.fuel.range")<<fuel_warning<<adblue_warning<<sdk_number(sdk,"truck.adblue.consumption.average");
        c<<sdk_number(sdk,"truck.navigation.distance")<<sdk_number(sdk,"truck.navigation.time")<<sdk_number(sdk,"truck.odometer");
    });
}
Packet state_messages(const json& state,const std::string& session,const V& base,bool gt_localization_tf) {
    const auto us=state.at("paused_simulation_time_us").get<uint64_t>();
    Packet packet{{{"session",session}}, {}};
    append_cdr(packet,"/clock",32,[&](Cdr& c){stamp(c,us);});
    append_cdr(packet,"/ets2/vehicle/state",512,[&](Cdr& c){
        header(c,us,"base_link");c<<state.at("frame_id").get<uint64_t>()<<state.at("paused").get<bool>();
        for(const auto* key:{"render_time_us","simulation_time_us","paused_simulation_time_us"}) c<<state.at(key).get<uint64_t>();
        for(const auto* key:{"truck.speed","truck.engine.rpm","truck.input.steering","truck.input.throttle","truck.input.brake"}) c<<channel(state,key);
        for(const auto* key:{"truck.local.velocity.linear","truck.local.velocity.angular","truck.local.acceleration.linear"}) {
            const auto value=std::string_view(key)=="truck.local.velocity.angular"?angular_vector_channel(state,key):vector_channel(state,key);
            c.serialize_array(value.data(),3);
        }
    });
    append_cdr(packet,"/ets2/vehicle/actuation",256,[&](Cdr& c){
        header(c,us,"base_link");c<<state.at("frame_id").get<uint64_t>();
        for(const auto* key:{"truck.input.steering","truck.input.throttle","truck.input.brake",
                            "truck.effective.steering","truck.effective.throttle","truck.effective.brake"}) c<<channel(state,key);
        for(const auto* key:{"truck.engine.gear","truck.displayed.gear"}) {
            const auto& sdk=state.at("sdk");const bool available=sdk.contains(key) && sdk.at(key).value("available",false);
            c<<available<<(available?sdk.at(key).at("value").get<int32_t>():int32_t{0});
        }
    });
    append_cdr(packet,"/ets2/vehicle/powertrain",1024,[&](Cdr& c){
        header(c,us,"base_link");c<<state.at("frame_id").get<uint64_t>();
        for(const auto* key:{"truck.engine.rpm","truck.effective.clutch","truck.cruise_control","truck.oil.temperature",
                            "truck.oil.pressure","truck.water.temperature","truck.battery.voltage","truck.fuel.amount",
                            "truck.fuel.consumption.average","truck.adblue","truck.brake.air.pressure","truck.brake.temperature"}) c<<channel(state,key);
        const auto& sdk=state.at("sdk");
        const auto flag=[&](const char* key) {return sdk.contains(key) && sdk.at(key).value("available",false) && sdk.at(key).at("value").get<bool>();};
        const bool retarder=sdk.contains("truck.brake.retarder") && sdk.at("truck.brake.retarder").value("available",false);
        c<<(retarder?sdk.at("truck.brake.retarder").at("value").get<uint32_t>():uint32_t{0});
        c<<flag("truck.brake.motor")<<flag("truck.brake.parking")<<flag("truck.lift_axle")<<flag("truck.lblinker")<<flag("truck.rblinker");
        const auto nan=std::numeric_limits<double>::quiet_NaN();
        const json* drivetrain=state.contains("engine") && state.at("engine").contains("drivetrain") ? &state.at("engine").at("drivetrain") : nullptr;
        const bool available=drivetrain && drivetrain->value("available",false);
        c<<available;
        for(const auto* key:{"engine_speed_radps","engine_torque_nm","output_shaft_speed_radps","output_torque_nm","gear_ratio","retarder_level","engine_brake"})
            c<<(available?drivetrain->at(key).get<double>():nan);
        c<<(available?drivetrain->at("wheel_brake_torque_nm").get<std::vector<double>>():std::vector<double>{});
        c<<(available?drivetrain->value("trailer_wheel_brake_torque_nm",std::vector<double>{}):std::vector<double>{});
        c<<channel(state,"truck.navigation.speed.limit");
    });
    if(state.contains("drive")) {
        const auto& drive=state.at("drive");
        append_cdr(packet,"/ets2/drive/state",2048,[&](Cdr& c){
            header(c,us,"base_link");c<<state.at("frame_id").get<uint64_t>();
            for(const auto* key:{"available","permitted","profile_supported","armed","active"}) c<<drive.at(key).get<bool>();
            c<<drive.at("reason").get<std::string>()<<drive.at("owner").get<std::string>();
            for(const auto* key:{"epoch","sequence","deadline_ms","command_window_ms"}) c<<drive.at(key).get<uint64_t>();
            for(const auto* key:{"steering","throttle","brake","manual_steering","manual_throttle","manual_brake"}) c<<drive.at(key).get<float>();
            for(const auto* key:{"truck.effective.steering","truck.effective.throttle","truck.effective.brake"}) c<<channel(state,key);
            c<<drive.at("error").get<std::string>();
            c<<static_cast<uint8_t>(drive.value("axes",drive.at("armed").get<bool>()?3u:0u))<<drive.value("independent_axes",false);
            c<<drive.value("auxiliary_brakes",false)<<static_cast<int8_t>(drive.value("retarder",-1))<<drive.value("engine_brake",false);
        });
    }
    if(state.contains("sdk")) {
        // Connected trailer's SDK placement (its origin, yaw only) for the LCC's hitch angle.
        // SDK heading is turns counterclockwise from SCS -Z; ROS world yaw = 2*pi*h + pi/2.
        const auto& sdk=state.at("sdk");
        const auto value=[&](const char* key)->const json* {
            return sdk.contains(key) && sdk.at(key).value("available",false) && !sdk.at(key).at("value").is_null()?&sdk.at(key).at("value"):nullptr;
        };
        const auto* connected=value("trailer.0.connected");const auto* placement=value("trailer.0.world.placement");
        if(connected && connected->is_boolean() && connected->get<bool>() && placement) {
            const auto position=placement->at("position_m").get<V>();
            const auto yaw=placement->at("euler_rotations").at(0).get<double>()*2*std::numbers::pi+std::numbers::pi/2;
            const V world{position[0],-position[2],position[1]};const Q q{0,0,std::sin(yaw/2),std::cos(yaw/2)};
            append_cdr(packet,"/ets2/ground_truth/trailer/pose",256,[&](Cdr& c){header(c,us,"world");pose(c,world,q);});
        }
        // Every trailer whose channels the state carries (trailer.0 always; 1-9 from core 0.68.0 once
        // reported), connected or not.
        std::vector<int> present;
        for(int n=0;n<10;++n) {
            const auto prefix="trailer."+std::to_string(n)+".";
            if(sdk.contains(prefix+"connected") || sdk.contains(prefix+"world.placement")) present.push_back(n);
        }
        if(!present.empty()) append_cdr(packet,"/ets2/vehicle/trailers",256+present.size()*320,[&](Cdr& c){
            header(c,us,"world");c<<state.at("frame_id").get<uint64_t>()<<uint32_t(present.size());
            for(const int n:present) {
                const auto prefix="trailer."+std::to_string(n)+".";
                const auto* linked=sdk_value(sdk,prefix+"connected");
                const bool linked_known=linked && linked->is_boolean();
                c<<static_cast<uint8_t>(n)<<linked_known<<(linked_known && linked->get<bool>());
                const auto* where=sdk_value(sdk,prefix+"world.placement");
                V position_m{kNan,kNan,kNan};Q q{kNan,kNan,kNan,kNan};double yaw=kNan;
                const auto triple=[&](const char* key) {
                    const auto f=where->find(key);
                    return f!=where->end() && f->is_array() && f->size()==3 && std::all_of(f->begin(),f->end(),[](const json& x){return x.is_number();});
                };
                const bool valid=where && where->is_object() && triple("position_m") && triple("euler_rotations");
                if(valid) {
                    position_m=mul(enu,where->at("position_m").get<V>());
                    const auto& euler=where->at("euler_rotations");
                    q=quaternion(placement_rotation(euler));
                    yaw=euler.at(0).get<double>()*2*std::numbers::pi+std::numbers::pi/2;
                }
                c<<valid;c.serialize_array(position_m.data(),3);c.serialize_array(q.data(),4);c<<yaw;
                const auto turn=2*std::numbers::pi;
                for(const auto& [name,factor]:std::initializer_list<std::pair<const char*,double>>{{"velocity.linear",1.0},{"velocity.angular",turn},
                                                                                                  {"acceleration.linear",1.0},{"acceleration.angular",turn}}) {
                    const auto v=sdk_vector(sdk,prefix+name,factor);c.serialize_array(v.data(),3);
                }
                for(const auto* name:{"cargo.damage","wear.body","wear.chassis","wear.wheels"}) c<<sdk_number(sdk,prefix+name);
            }
        });
    }
    if(state.contains("engine") && state["engine"].contains("vehicle") && state["engine"]["vehicle"].value("available",false)) {
        const auto& p=state["engine"]["vehicle"]["pose_physics"];
        const M rotation=from_quat(p.at("quaternion_wxyz").get<Q>());
        const auto ego=world_base_pose(p.at("position_m").get<V>(),rotation,base);const auto q=quaternion(ego.rotation);
        append_cdr(packet,"/ets2/ground_truth/ego/pose",256,[&](Cdr& c){header(c,us,"world");pose(c,ego.position,q);});
        // Ground truth stays visible for evaluation; base_link gets this parent only
        // when no stack localization publishes odom->base_link.
        append_cdr(packet,"/tf",512,[&](Cdr& c){
            c<<uint32_t(gt_localization_tf?2:1);header(c,us,"world");c<<std::string("gt/base_link");pose(c,ego.position,q);
            if(gt_localization_tf) {header(c,us,"world");c<<std::string("base_link");pose(c,ego.position,q);}
        });
    }
    const auto nan=std::numeric_limits<double>::quiet_NaN();
    // A JSON null (the core's unknown) or a missing key: NaN.
    const auto number=[&](const json& item,const char* key) {
        const auto found=item.find(key);
        return found==item.end() || found->is_null()?nan:found->get<double>();
    };
    if(state.contains("engine") && state["engine"].contains("traffic")) {
        const auto& traffic=state["engine"]["traffic"];
        std::vector<uint64_t> ids,towed_by;std::array<std::vector<double>,9> values;std::vector<std::string> model,kind;
        // AI intent (core 0.69.0, ets2_msgs 0.8.0): per entry the first index and count into the
        // flat segment, turn signal and slot arrays; entries without a "path" get count 0.
        Intent intent;
        // Turn signals per entry and the junction conflict slots (core 0.72.0, ets2_msgs 0.11.0).
        std::vector<uint8_t> blinker;JunctionSlots slots;
        size_t text=0;
        if(traffic.at("available").get<bool>()) for(const auto& actor:traffic.at("vehicles")) {
            ids.push_back(actor.at("id").get<uint64_t>());int i=0;
            for(const auto* key:{"x","y","yaw","speed_mps","length_m","width_m"}) values[i++].push_back(actor.at(key).get<double>());
            // Heights from core 0.47.1 on; acceleration, trailers and names from 0.65.0.
            for(const auto* key:{"z","height_m","accel_mps2"}) values[i++].push_back(number(actor,key));
            towed_by.push_back(actor.value("towed_by",uint64_t{0}));
            model.push_back(actor.value("model",std::string{}));kind.push_back(actor.value("kind",std::string{}));
            text+=model.back().size()+kind.back().size();
            intent.add(actor);blinker.push_back(JunctionSlots::blinker(actor));
        }
        if(traffic.at("available").get<bool>()) slots.read(traffic);
        const auto error=traffic.value("error",std::string{});
        append_cdr(packet,"/ets2/ground_truth/traffic",640+error.size()+text+ids.size()*137+intent.bytes()+slots.bytes(),[&](Cdr& c){
            header(c,us,"world");c<<state.at("frame_id").get<uint64_t>()<<traffic.at("available").get<bool>()<<error;
            c<<ids;for(size_t i=0;i<8;++i) c<<values[i];
            c<<values[8]<<towed_by<<model<<kind;
            intent.write(c);
            c<<blinker;slots.write(c);
        });
    }
    if(state.contains("engine") && state["engine"].contains("semaphores")) {
        // Traffic lights and barriers (core 0.65.0, docs/34).
        const auto& semaphores=state["engine"]["semaphores"];
        const bool available=semaphores.value("available",false);
        std::vector<uint64_t> uid;std::vector<uint32_t> numbers,type_raw,states;std::vector<uint8_t> kind;
        std::array<std::vector<double>,11> values;std::vector<int32_t> sleep_from,sleep_to;
        if(available) for(const auto& s:semaphores.at("items")) {
            uid.push_back(s.at("prefab_uid").get<uint64_t>());numbers.push_back(s.at("number").get<uint32_t>());
            type_raw.push_back(s.value("type_raw",uint32_t{0}));kind.push_back(s.at("kind").get<uint8_t>());
            int i=0;
            for(const auto* key:{"x","y","z","yaw"}) values[i++].push_back(s.at(key).get<double>());
            states.push_back(s.at("state").get<uint32_t>());
            for(const auto* key:{"time_remaining_s","green_s","amber_s","red_s","red_amber_s","cycle_s","offset_s"}) values[i++].push_back(number(s,key));
            sleep_from.push_back(s.value("sleep_from_min",-1));sleep_to.push_back(s.value("sleep_to_min",-1));
        }
        const auto error=semaphores.value("error",std::string{});
        append_cdr(packet,"/ets2/ground_truth/semaphores",512+error.size()+uid.size()*160,[&](Cdr& c){
            header(c,us,"world");c<<state.at("frame_id").get<uint64_t>()<<available<<error;
            c<<uid<<numbers<<type_raw<<kind;
            for(size_t i=0;i<4;++i) c<<values[i];
            c<<states;
            for(size_t i=4;i<11;++i) c<<values[i];
            c<<sleep_from<<sleep_to;
        });
    }
    return packet;
}
}
