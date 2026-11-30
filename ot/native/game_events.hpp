#pragma once
// SDK gameplay events (telemetry 1.01; ETS2 telemetry game version 1.14 and newer): player.fined,
// player.tollgate.paid, player.use.ferry, player.use.train, job.delivered, job.cancelled,
// car_job.delivered, car_job.cancelled (research/sdk/include/common/
// scssdk_telemetry_common_gameplay_events.h) and any id a later game adds. Loader 0.49.0 registers
// SCS_TELEMETRY_EVENT_gameplay at its SDK init and hands each event to the core's bridge
// subscription unchanged; the core copies it here on the SDK thread, before the callback returns
// (the SDK's strings live only that long), and the state carries it to the relay, which publishes
// /ets2/game/events.
#include <scssdk_telemetry.h>
#include <nlohmann/json.hpp>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <utility>

namespace ot::game_events {
using json=nlohmann::json;
// Each event rides in this many SDK state frames (several seconds), then leaves the state. A
// reader that misses fewer frames than this in a row sees every event; the relay counts the rest.
inline constexpr uint32_t kRetainFrames=600;
// The window's share of the state slot (inside world_read.hpp's base state budget) and its count;
// an event pushed out before kRetainFrames counts as dropped.
inline constexpr size_t kWindowBytes=16384,kWindowEvents=64;
// Strings longer than kStringBytes are cut; an event whose text is still over kEventBytes keeps
// its id and context but not its attributes (and says so in "error").
inline constexpr size_t kStringBytes=256,kEventBytes=4096;

// UTF-8 text: invalid bytes become U+FFFD (the state text must dump), cut to kStringBytes.
inline std::string text(const char* value) {
    if(!value) return {};
    std::string s(value);
    if(s.size()>kStringBytes) s.resize(kStringBytes); // a split last character becomes U+FFFD below
    return json::parse(json(std::move(s)).dump(-1,' ',false,json::error_handler_t::replace)).get<std::string>();
}
// An SDK value as JSON with its SDK type as is (s64 money stays an integer). Vectors are [x,y,z],
// euler [heading,pitch,roll] in turns, placements {"position_m","euler_rotations"} as the core's
// channels. false for a type this core does not know.
inline bool decode(const scs_value_t& value,json& out) {
    const auto euler=[](const scs_value_euler_t& e) {return json{e.heading,e.pitch,e.roll};};
    switch(value.type) {
        case SCS_VALUE_TYPE_bool:out=value.value_bool.value!=0;return true;
        case SCS_VALUE_TYPE_s32:out=value.value_s32.value;return true;
        case SCS_VALUE_TYPE_u32:out=value.value_u32.value;return true;
        case SCS_VALUE_TYPE_u64:out=value.value_u64.value;return true;
        case SCS_VALUE_TYPE_s64:out=value.value_s64.value;return true;
        case SCS_VALUE_TYPE_float:out=value.value_float.value;return true;
        case SCS_VALUE_TYPE_double:out=value.value_double.value;return true;
        case SCS_VALUE_TYPE_string:out=text(value.value_string.value);return true;
        case SCS_VALUE_TYPE_fvector: {const auto& v=value.value_fvector;out={v.x,v.y,v.z};return true;}
        case SCS_VALUE_TYPE_dvector: {const auto& v=value.value_dvector;out={v.x,v.y,v.z};return true;}
        case SCS_VALUE_TYPE_euler:out=euler(value.value_euler);return true;
        case SCS_VALUE_TYPE_fplacement: {
            const auto& p=value.value_fplacement;
            out={{"position_m",{p.position.x,p.position.y,p.position.z}},{"euler_rotations",euler(p.orientation)}};return true;
        }
        case SCS_VALUE_TYPE_dplacement: {
            const auto& p=value.value_dplacement;
            out={{"position_m",{p.position.x,p.position.y,p.position.z}},{"euler_rotations",euler(p.orientation)}};return true;
        }
        default:return false;
    }
}
// The attributes by their SDK names ("name[i]" when indexed, as the core's channel keys). A value
// of an unknown type is null and its name goes to undecoded.
inline json attributes(const scs_named_value_t* list,json& undecoded) {
    json result=json::object();
    for(const auto* item=list;item && item->name;++item) {
        auto name=text(item->name);
        if(item->index!=SCS_U32_NIL) name+="["+std::to_string(item->index)+"]";
        json value;
        if(!decode(item->value,value)) {value=nullptr;undecoded.push_back(name);}
        result[name]=std::move(value);
    }
    return result;
}
// Where and when the core received the event: the SDK frame (gameplay events come between its
// frame start and channels), the last game.time channel value (in-game minutes, null before the
// first), the frame's paused simulation time and std::chrono::steady_clock (QPC) in ns.
struct Context {
    uint64_t frame_id=0;
    json game_time_min=nullptr;
    uint64_t paused_simulation_time_us=0;
    uint64_t steady_ns=0;
};
// {"seq","id","frame_id","game_time_min","paused_simulation_time_us","steady_ns","attributes"}
// plus "undecoded" when a value had an unknown type.
inline json event(const scs_telemetry_gameplay_event_t& sdk,uint64_t seq,const Context& context) {
    json undecoded=json::array();
    json result={{"seq",seq},{"id",text(sdk.id)},{"frame_id",context.frame_id},{"game_time_min",context.game_time_min},
        {"paused_simulation_time_us",context.paused_simulation_time_us},{"steady_ns",context.steady_ns},
        {"attributes",attributes(sdk.attributes,undecoded)}};
    if(!undecoded.empty()) result["undecoded"]=std::move(undecoded);
    return result;
}

// The events the state carries as "game_events": {"available", "reason" (when not), "received"
// (the last seq), "dropped" (pushed out of the window early), "invalid" (no id), "events"}. Each
// event stays for kRetainFrames frames, oldest first. SDK thread only.
class Log {
public:
    void configure(bool available,std::string reason) {available_=available;reason_=std::move(reason);}
    bool available() const {return available_;}
    const std::string& reason() const {return reason_;}
    // Inside the gameplay callback.
    void push(const scs_telemetry_gameplay_event_t* sdk,const Context& context) {
        if(!sdk || !sdk->id) {++invalid_;return;}
        auto item=event(*sdk,++received_,context);
        auto bytes=item.dump().size();
        if(bytes>kEventBytes) {
            item["attributes"]=json::object();item.erase("undecoded");
            item["error"]="attributes over "+std::to_string(kEventBytes)+" bytes left out";
            bytes=item.dump().size();
        }
        while(!entries_.empty() && (entries_.size()>=kWindowEvents || bytes_+bytes>kWindowBytes)) {
            bytes_-=entries_.front().bytes;entries_.pop_front();++dropped_;
        }
        entries_.push_back({std::move(item),bytes,0});bytes_+=bytes;
    }
    // This frame's section; every event in it has ridden one more frame.
    json frame() {
        json events=json::array();
        for(auto& entry:entries_) {events.push_back(entry.event);++entry.frames;}
        while(!entries_.empty() && entries_.front().frames>=kRetainFrames) {bytes_-=entries_.front().bytes;entries_.pop_front();}
        json section={{"available",available_},{"received",received_},{"dropped",dropped_},{"invalid",invalid_},{"events",std::move(events)}};
        if(!available_) section["reason"]=reason_;
        return section;
    }
    size_t size() const {return entries_.size();}
    size_t bytes() const {return bytes_;}
private:
    struct Entry {json event;size_t bytes;uint32_t frames;};
    std::deque<Entry> entries_;
    size_t bytes_=0;
    uint64_t received_=0,dropped_=0,invalid_=0;
    bool available_=false;
    std::string reason_="not initialized";
};
}
