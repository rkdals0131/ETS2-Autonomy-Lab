/// 검증 수준: 구성요소 시험
/// @covers game_events.hpp
/// @covers module_api.hpp
// SDK gameplay events without the game (P2-7): what loader 0.49.0 hands the core is the SDK's own
// scs_telemetry_gameplay_event_t, unchanged; the core copies it into JSON (game_events.hpp) and the
// state's window carries it to the relay. Every event id and attribute of the SDK header, with
// the header's types, and the module API tails that keep loader 0.48.0 and core 0.66.0 working.
#include "game_events.hpp"
#include "module_api.hpp"
#include <common/scssdk_telemetry_common_gameplay_events.h>
#include <iostream>
#include <source_location>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ot::game_events;
static void check(bool value,const char* what,std::source_location at=std::source_location::current()) {
    if(!value) throw std::runtime_error(std::string("Gameplay event contract failed at line ")+std::to_string(at.line())+": "+what);
}
namespace {
// An SDK attribute list as the game builds it: name, SCS_U32_NIL index, typed value, null end.
struct Attributes {
    std::vector<scs_named_value_t> items;
    Attributes& add(const char* name,scs_value_t value,scs_u32_t index=SCS_U32_NIL) {
        scs_named_value_t item{};item.name=name;item.index=index;item.value=value;items.push_back(item);return *this;
    }
    const scs_named_value_t* list() {items.push_back({});return items.data();}
};
scs_value_t s64(scs_s64_t v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_s64;r.value_s64.value=v;return r;}
scs_value_t s32(scs_s32_t v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_s32;r.value_s32.value=v;return r;}
scs_value_t u32(scs_u32_t v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_u32;r.value_u32.value=v;return r;}
scs_value_t f32(scs_float_t v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_float;r.value_float.value=v;return r;}
scs_value_t boolean(bool v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_bool;r.value_bool.value=v?1:0;return r;}
scs_value_t string(const char* v) {scs_value_t r{};r.type=SCS_VALUE_TYPE_string;r.value_string.value=v;return r;}
const Context received_at{1234,1440*3+605,5250123,987654321012345};
json marshal(const char* id,Attributes& attributes,uint64_t seq=1) {
    const scs_telemetry_gameplay_event_t sdk{id,attributes.list()};
    return event(sdk,seq,received_at);
}
}

int main() try {
    // Each id of scssdk_telemetry_common_gameplay_events.h with the attributes it lists.
    {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_fine_offence,string("red_signal")).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_fine_amount,s64(300));
        const auto e=marshal(SCS_TELEMETRY_GAMEPLAY_EVENT_player_fined,a,7);
        check(e.at("id")=="player.fined" && e.at("seq")==7,"id and seq");
        check(e.at("frame_id")==1234 && e.at("game_time_min")==1440*3+605 && e.at("paused_simulation_time_us")==5250123 && e.at("steady_ns")==987654321012345ull,"context");
        const auto& at=e.at("attributes");
        check(at.size()==2 && at.at("fine.offence")=="red_signal" && at.at("fine.amount")==300 && at.at("fine.amount").is_number_integer(),"player.fined attributes");
        check(!e.contains("undecoded"),"all decoded");
        // The relay publishes the core's object as one line.
        check(e.dump().find('\n')==std::string::npos,"one JSON line");
        check(json::parse(e.dump())==e,"round trip");
    }
    {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_pay_amount,s64(12));
        const auto e=marshal(SCS_TELEMETRY_GAMEPLAY_EVENT_player_tollgate_paid,a);
        check(e.at("id")=="player.tollgate.paid" && e.at("attributes")==json{{"pay.amount",12}},"player.tollgate.paid");
    }
    for(const char* id:{SCS_TELEMETRY_GAMEPLAY_EVENT_player_use_ferry,SCS_TELEMETRY_GAMEPLAY_EVENT_player_use_train}) {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_pay_amount,s64(650)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_name,string("Calais"))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_target_name,string("Dover")).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_id,string("calais"))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_target_id,string("dover"));
        const auto e=marshal(id,a);
        check(e.at("attributes")==json{{"pay.amount",650},{"source.name","Calais"},{"target.name","Dover"},{"source.id","calais"},{"target.id","dover"}},"ferry and train");
    }
    {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_revenue,s64(9'000'000'123)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_earned_xp,s32(412))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_cargo_damage,f32(.25f)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_distance_km,f32(512.5f))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_delivery_time,u32(845)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_auto_park_used,boolean(false))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_auto_load_used,boolean(true));
        const auto e=marshal(SCS_TELEMETRY_GAMEPLAY_EVENT_job_delivered,a);
        const auto& at=e.at("attributes");
        check(at.at("revenue").get<int64_t>()==9'000'000'123 && at.at("earned.xp")==412 && at.at("cargo.damage")==.25 && at.at("distance.km")==512.5,"job.delivered numbers");
        check(at.at("delivery.time")==845 && at.at("auto.park.used")==false && at.at("auto.load.used")==true && at.size()==7,"job.delivered rest");
    }
    {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_revenue,s64(3000)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_earned_xp,s32(80))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_cargo_damage,f32(0)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_vehicle_damage,f32(.5f))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_distance_km,f32(40)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_delivery_time,u32(60));
        const auto e=marshal(SCS_TELEMETRY_GAMEPLAY_EVENT_car_job_delivered,a);
        check(e.at("id")=="car_job.delivered" && e.at("attributes").at("vehicle.damage")==.5 && e.at("attributes").size()==6,"car_job.delivered");
    }
    for(const char* id:{SCS_TELEMETRY_GAMEPLAY_EVENT_job_cancelled,SCS_TELEMETRY_GAMEPLAY_EVENT_car_job_cancelled}) {
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_cancel_penalty,s64(-250));
        const auto e=marshal(id,a);
        check(e.at("attributes").at("cancel.penalty")==-250 && e.at("attributes").at("cancel.penalty").is_number_integer(),"cancelled with a penalty");
    }
    { // No attributes, an id the header does not know (ETS2 1.20 bus events), indexes, unknown types.
        Attributes none;check(marshal("bus.job.done",none).at("attributes")==json::object(),"an unknown id passes with no attributes");
        scs_value_t odd{};odd.type=99;
        scs_value_t placement{};placement.type=SCS_VALUE_TYPE_dplacement;placement.value_dplacement.position={1,2,3};placement.value_dplacement.orientation={.25f,0,0};
        Attributes a;a.add("stop.id",u32(4),2).add("future",odd).add("where",placement);
        const auto e=marshal("bus.stop",a);
        check(e.at("attributes").at("stop.id[2]")==4,"indexed name");
        check(e.at("attributes").at("future").is_null() && e.at("undecoded")==json{"future"},"unknown type is null and listed");
        check(e.at("attributes").at("where")==json{{"position_m",{1.0,2.0,3.0}},{"euler_rotations",{.25,0.0,0.0}}},"placement as the core's channels");
    }
    { // Strings: invalid UTF-8 replaced (the state must dump), long ones cut.
        Attributes a;const std::string bad="Krak\xF3w",longer(1000,'x');
        a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_name,string(bad.c_str())).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_target_name,string(longer.c_str()))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_id,string("\xC5\x81\xC3\xB3" "d" "\xC5\xBA")); // Lodz in Polish letters
        const auto e=marshal(SCS_TELEMETRY_GAMEPLAY_EVENT_player_use_ferry,a);
        check(e.at("attributes").at("source.name")=="Krak\xEF\xBF\xBDw","invalid byte becomes U+FFFD");
        check(e.at("attributes").at("target.name").get<std::string>().size()==kStringBytes,"long string cut");
        check(e.at("attributes").at("source.id")=="\xC5\x81\xC3\xB3" "d" "\xC5\xBA","valid UTF-8 kept");
        (void)e.dump();
    }
    { // The window: each event for kRetainFrames frames, in order; count and bytes bounded.
        Log log;
        check(log.frame().at("reason")=="not initialized","unconfigured");
        log.configure(false,"loader_before_0.49.0");
        auto section=log.frame();
        check(section.at("available")==false && section.at("reason")=="loader_before_0.49.0" && section.at("events").empty(),"old loader: unavailable with the reason");
        log.configure(true,"");
        Attributes a;a.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_pay_amount,s64(5));
        const scs_telemetry_gameplay_event_t toll{SCS_TELEMETRY_GAMEPLAY_EVENT_player_tollgate_paid,a.list()};
        log.push(&toll,received_at);
        log.push(nullptr,received_at);
        const scs_telemetry_gameplay_event_t no_id{nullptr,a.items.data()};log.push(&no_id,received_at);
        for(uint32_t i=1;i<=kRetainFrames;++i) {
            section=log.frame();
            check(section.at("events").size()==1 && section.at("events")[0].at("seq")==1,"the event rides kRetainFrames frames");
        }
        section=log.frame();
        check(section.at("events").empty() && section.at("received")==1 && section.at("dropped")==0 && section.at("invalid")==2,"then leaves; nulls counted");
        check(section.at("available")==true && !section.contains("reason"),"available");
        // More than kWindowEvents at once: the oldest go early and count as dropped.
        for(size_t i=0;i<kWindowEvents+6;++i) log.push(&toll,received_at);
        section=log.frame();
        check(section.at("events").size()==kWindowEvents && section.at("dropped")==6,"count bound");
        check(section.at("events")[0].at("seq")==1+6+1 && section.at("events").back().at("seq")==1+kWindowEvents+6,"newest kept, in seq order");
        // Large events: the byte bound holds before the count bound; a full window fits its share.
        Log wide;wide.configure(true,"");
        const std::string name(kStringBytes,'n');
        Attributes ferry;ferry.add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_pay_amount,s64(INT64_MIN)).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_name,string(name.c_str()))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_target_name,string(name.c_str())).add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_source_id,string(name.c_str()))
            .add(SCS_TELEMETRY_GAMEPLAY_EVENT_ATTRIBUTE_target_id,string(name.c_str()));
        const scs_telemetry_gameplay_event_t big{SCS_TELEMETRY_GAMEPLAY_EVENT_player_use_ferry,ferry.list()};
        for(int i=0;i<40;++i) wide.push(&big,received_at);
        check(wide.bytes()<=kWindowBytes && wide.size()<40,"byte bound");
        const auto text=wide.frame().dump();
        std::cout<<"full window of "<<wide.size()<<" widest ferry events: "<<text.size()<<" bytes (share "<<kWindowBytes<<")\n";
        check(text.size()<=kWindowBytes+256,"a full window dumps within its share of the state slot");
        // One event over kEventBytes keeps its id without the attributes.
        Attributes many;std::vector<std::string> names;
        for(int i=0;i<64;++i) names.push_back("attribute."+std::to_string(i));
        for(const auto& n:names) many.add(n.c_str(),string(name.c_str()));
        const scs_telemetry_gameplay_event_t huge{"player.fined",many.list()};
        Log one;one.configure(true,"");one.push(&huge,received_at);
        const auto kept=one.frame().at("events").at(0);
        check(kept.at("id")=="player.fined" && kept.at("attributes").empty() && kept.contains("error"),"oversized event keeps its id");
    }
    { // Module API tails: loader 0.49.0 attaches the drive host of cores up to 0.66.0 (40-byte API)
      // and announces itself only to a core whose API reaches attach_loader; core 0.67.0 finds the
      // activate tail only in a 0.49.0 host (0.48.0's ends after signal).
        constexpr size_t core_066_size=40,core_067_size=sizeof(OtModuleApi);
        check(core_066_size>=ot_module_attach_drive_end && core_066_size<ot_module_attach_loader_end,"0.66.0 core: drive yes, loader info no");
        check(core_067_size>=ot_module_attach_loader_end,"0.67.0 core: both");
        // Loader 0.48.0 checked size>=its sizeof(OtModuleApi), 40: core 0.67.0 still gets the drive host.
        check(core_067_size>=40,"0.48.0 loader attaches the 0.67.0 core's drive host");
        constexpr size_t host_048_size=offsetof(OtDriveHost,signal)+sizeof(OtDriveHost::signal);
        check(host_048_size<offsetof(OtDriveHost,activate)+sizeof(OtDriveHost::activate) && sizeof(OtDriveHost)>host_048_size,"activate is a tail past 0.48.0's host");
        check(offsetof(OtLoaderInfo,features)+sizeof(OtLoaderInfo::features)<=sizeof(OtLoaderInfo),"features inside the info");
        // Loader 0.50.0's press tail (game controls): a 0.49.0 host ends after activate, so core
        // 0.68.0 sees no controls there; core 0.67.0 reads a 0.50.0 host only up to activate.
        constexpr size_t host_049_size=offsetof(OtDriveHost,activate)+sizeof(OtDriveHost::activate);
        constexpr size_t controls_end=offsetof(OtDriveHost,controls)+sizeof(OtDriveHost::controls);
        check(host_049_size<offsetof(OtDriveHost,press)+sizeof(OtDriveHost::press) && controls_end==sizeof(OtDriveHost),"press and controls are tails past 0.49.0's host");
        check(sizeof(OtDriveHost)>=host_049_size,"core 0.67.0 finds activate in a 0.50.0 host");
        check(ot_drive_all_controls==(uint64_t{1}<<static_cast<uint32_t>(OtDriveControl::count))-1,"every control has a bit");
    }
    std::cout<<"Gameplay event marshalling, window and module API tail contracts passed\n";
} catch(const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}
