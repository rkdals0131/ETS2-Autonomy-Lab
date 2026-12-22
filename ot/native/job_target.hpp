#pragma once
// The current job's parking spots and the trailer the player actor holds, read from the game's memory
// (core 0.70.0, P5-2; research/job_target/README.md; schema job_target), and the runtime state of the
// delivery: HUD activation and state, marker colour, coupling, the job's flags (core 0.71.0). Header-only and templated on
// the memory reader as world_read.hpp, so it runs game-free against a synthetic memory image
// (job_target_test.cpp, which also checks it against research/job_target/job_probe.py on the same
// memory: ot/test/job_target_fixture.json); the core reads its own process through copy_memory.
//
//   [exe + economy global] economy -> +0x18 player -> +0x28 current_job (player_job):
//     target_placement +0x68 (easy), _medium +0x88, _hard +0xA8, _rigid +0xC8, selected_target +0xEC,
//     source_placement +0xF0, the companies' sort names, the job's times
//   [exe + base_ctrl] + 0x31B0 player actor -> +0xC8 trailer actor: pose by the vehicle_physics path,
//     coupled when the truck vehicle's +0x1580 points at it, the parking check point of the last
//     trailer of its chain (+0x1058) at local (0, 0, [trailer + 0x2C])
//
// Runtime state (core 0.71.0, schema job_target.runtime; README 9, static analysis S41, the same
// offsets as job_probe.py's delivery_state): values the game keeps only in memory, so the 1.62.4.2
// offsets are not found by name. Each group has its own read flag:
//   hud       [base_ctrl + 0x2B30] the local gameplay mode (its vtable checked): +0x14 HUD activation,
//             +0x198 delivery HUD state, +0x1A0 the 0-based spot the check accepts (own trailer path)
//   marker    player + 0xC4: the parking marker colour (4 floats)
//   coupling  truck vehicle + 0x14B8 coupling state, + 0x4C4 legs fraction; player actor + 0x52 / + 0x53
//             the coupling / uncoupling disabled flags
//   trailer   + 0xFB0 the truck it is attached to (non-zero: attached)
//   job       + 0x130 autoload_used, + 0x131 auto park used, + 0x132 auto park not placed, + 0x134
//             the 1-based delivered spot
//
// The economy global comes from two code sites of the executable (resolve_static, as job_probe.py);
// the schema's 1.62.4.2 value is a hint, used only when the sites do not name one value. The field
// offsets are the schema's (the core reads memory only on the executable it was built for: SHA gate).
// Read only: unit class names are decoded from the descriptor getter's code, never called; nothing is
// written. Every read is guarded; a failed read or check drops only that value and says why in error.
#include "world_read.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace ot::job {
using json=nlohmann::json;
inline constexpr float nan_f=std::numeric_limits<float>::quiet_NaN();
inline constexpr double nan_d=std::numeric_limits<double>::quiet_NaN();
inline constexpr uint32_t selected_none=0xFFFFFFFFu;
inline constexpr size_t spot_count=4;  // easy, medium, hard, rigid (selected_target 0..3)
inline constexpr std::array<const char*,spot_count> spot_names{"easy","medium","hard","rigid"};
inline constexpr double invalid_y=1e20;  // a spot the job lacks holds y = 1e20 (0x787470); the game tests y < 1e20

// Reasons with their counts, bounded (world::Notes keeps string literals only; class names vary).
struct Notes {
    std::vector<std::pair<std::string,uint32_t>> items;
    void add(std::string reason) {
        for(auto& [r,n]:items) if(r==reason) {++n;return;}
        if(items.size()<16) items.push_back({std::move(reason),1});
    }
    std::string text() const {
        std::string out;
        for(const auto& [r,n]:items) {if(!out.empty()) out+="; ";out+=r;if(n>1) out+=" ("+std::to_string(n)+")";}
        return out;
    }
};

// ---- Layout (schema job_target, vehicle_physics, vehicle_drivetrain) ---------------------------
struct VehiclePhysics {
    uintptr_t actor_vehicle=0,vehicle_body=0,origin_shift=0,body_backend=0,body_member=0,member_origin=0,backend_vtable_rva=0,
              backend_flags=0,backend_buffer=0,buffer_mass_pose=0,backend_mass_pose=0,backend_world_pose=0;
    uint32_t buffered_flag=0;
};
// The runtime state's offsets (schema job_target.runtime, core 0.71.0). Without the section, or with a
// broken one, the rest of the job target is read and these values are not (the reason in error).
struct RuntimeLayout {
    bool usable=false;std::string error;
    uintptr_t mode=0,mode_vtable_rva=0,mode_activation=0,mode_job_state=0,mode_parked_spot=0;
    uintptr_t player_marker=0,truck_coupling=0,truck_legs=0,actor_attach_disabled=0,actor_detach_disabled=0,trailer_attached=0;
    uintptr_t job_autoload=0,job_autopark=0,job_autopark_not_placed=0,job_delivered_spot=0;
    static RuntimeLayout from_schema(const json& job_target) {
        RuntimeLayout r;
        if(!job_target.contains("runtime")) {r.error="job_target.runtime not in schema (HUD, coupling, marker and job flags not read)";return r;}
        try {
            const auto& s=job_target.at("runtime");
            const auto u=[&](const char* key){return s.at(key).get<uintptr_t>();};
            r.mode=u("game_mode_offset");r.mode_vtable_rva=u("game_mode_vtable_rva");r.mode_activation=u("mode_activation_offset");
            r.mode_job_state=u("mode_job_state_offset");r.mode_parked_spot=u("mode_parked_spot_offset");
            r.player_marker=u("player_marker_rgba_offset");r.truck_coupling=u("truck_coupling_state_offset");r.truck_legs=u("truck_legs_fraction_offset");
            r.actor_attach_disabled=u("actor_attach_disabled_offset");r.actor_detach_disabled=u("actor_detach_disabled_offset");
            r.trailer_attached=u("trailer_attached_truck_offset");
            r.job_autoload=u("job_autoload_used_offset");r.job_autopark=u("job_auto_park_used_offset");
            r.job_autopark_not_placed=u("job_auto_park_not_placed_offset");r.job_delivered_spot=u("job_delivered_spot_offset");
            r.usable=true;
        } catch(const std::exception& e) {r.error=std::string("job_target.runtime: ")+e.what()+" (HUD, coupling, marker and job flags not read)";}
        return r;
    }
};
struct Layout {
    uintptr_t economy_hint=0,controller_rva=0,player_actor=0;
    uintptr_t coupled_trailer=0;  // truck vehicle -> its coupled trailer (vehicle_drivetrain.trailer_vehicle_offset); 0: not known
    uintptr_t economy_player=0,economy_time=0,player_job=0;
    uintptr_t source_company=0,target_company=0,start_time=0,planned_distance=0,company_trailer=0;
    std::array<uintptr_t,spot_count> targets{};
    uintptr_t choice_flag=0,selected=0,source_placement=0,time_lower=0,time_upper=0,trailer_loaded=0;
    uintptr_t company_permanent=0,sort_name=0;
    uintptr_t actor_trailer=0,trailer_reference=0,trailer_slave=0;uint32_t chain_limit=4;
    uintptr_t class_getter=0x28;
    std::string class_economy,class_player,class_job,class_company,class_trailer;
    // read_period_ms: how often the core reads (0.71.0: 100 ms, so a change of the selection, the HUD,
    // the coupling or the job's flags reaches the state within about 0.1 s). publish_period_ms: the
    // longest a reading of only continuous values (poses, the check point, the legs, the game time)
    // waits before it replaces the published one (state_part).
    uint32_t period_ms=500,publish_period_ms=500;
    RuntimeLayout runtime;
    VehiclePhysics vehicle;
    size_t job_span=0;  // bytes of player_job read at once (every field the reader uses)
    static constexpr size_t job_block_limit=0x200;
    bool usable=false;std::string error;
    static Layout from_schema(const json& schema) {
        Layout l;
        if(!schema.contains("job_target")) {l.error="job_target not in schema";return l;}
        try {
            const auto& s=schema.at("job_target");const auto& v=schema.at("vehicle_physics");
            const auto u=[](const json& o,const char* key){return o.at(key).get<uintptr_t>();};
            l.economy_hint=u(s,"economy_global_rva_hint");l.controller_rva=u(schema,"controller_pointer_rva");l.player_actor=u(schema,"player_offset");
            if(schema.contains("vehicle_drivetrain")) {
                const auto& d=schema.at("vehicle_drivetrain");
                if(d.contains("trailer_vehicle_offset") && d.at("trailer_vehicle_offset").is_number_unsigned()) l.coupled_trailer=u(d,"trailer_vehicle_offset");
            }
            l.economy_player=u(s,"economy_player_offset");l.economy_time=u(s,"economy_game_time_offset");l.player_job=u(s,"player_current_job_offset");
            l.source_company=u(s,"job_source_company_offset");l.target_company=u(s,"job_target_company_offset");
            l.start_time=u(s,"job_start_time_offset");l.planned_distance=u(s,"job_planned_distance_offset");l.company_trailer=u(s,"job_company_trailer_offset");
            const auto& targets=s.at("job_target_placement_offsets");
            if(!targets.is_array() || targets.size()!=spot_count) throw std::runtime_error("job_target_placement_offsets must list easy, medium, hard, rigid");
            for(size_t i=0;i<spot_count;++i) l.targets[i]=targets.at(i).get<uintptr_t>();
            l.choice_flag=u(s,"job_choice_flag_offset");l.selected=u(s,"job_selected_target_offset");l.source_placement=u(s,"job_source_placement_offset");
            l.time_lower=u(s,"job_time_lower_limit_offset");l.time_upper=u(s,"job_time_upper_limit_offset");l.trailer_loaded=u(s,"job_trailer_loaded_offset");
            l.company_permanent=u(s,"company_permanent_offset");l.sort_name=u(s,"company_sort_name_offset");
            l.actor_trailer=u(s,"actor_trailer_offset");l.trailer_reference=u(s,"trailer_reference_offset");l.trailer_slave=u(s,"trailer_slave_offset");
            l.chain_limit=std::min<uint32_t>(s.at("trailer_chain_limit").get<uint32_t>(),8);
            l.class_getter=u(s,"unit_class_getter_offset");
            const auto& c=s.at("classes");
            l.class_economy=c.at("economy").get<std::string>();l.class_player=c.at("player").get<std::string>();l.class_job=c.at("job").get<std::string>();
            l.class_company=c.at("company").get<std::string>();l.class_trailer=c.at("trailer").get<std::string>();
            l.period_ms=std::clamp<uint32_t>(s.at("read_period_ms").get<uint32_t>(),50,60000);
            l.publish_period_ms=std::max(l.period_ms,std::clamp<uint32_t>(s.value("publish_period_ms",l.period_ms),50,60000));
            auto& p=l.vehicle;
            p.actor_vehicle=u(v,"actor_vehicle_offset");p.vehicle_body=u(v,"vehicle_body_offset");p.origin_shift=u(v,"vehicle_origin_shift_offset");
            p.body_backend=u(v,"body_backend_offset");p.body_member=u(v,"body_member_offset");p.member_origin=u(v,"member_origin_offset");
            p.backend_vtable_rva=u(v,"backend_vtable_rva");p.backend_flags=u(v,"backend_flags_offset");p.buffered_flag=v.at("buffered_mass_flag").get<uint32_t>();
            p.backend_buffer=u(v,"backend_buffer_offset");p.buffer_mass_pose=u(v,"buffer_mass_pose_offset");
            p.backend_mass_pose=u(v,"backend_mass_pose_offset");p.backend_world_pose=u(v,"backend_world_pose_offset");
            l.job_span=std::max({l.source_company+8,l.target_company+8,l.start_time+4,l.planned_distance+2,l.company_trailer+8,
                                 l.choice_flag+1,l.selected+4,l.source_placement+sizeof(Placement),l.time_lower+4,l.time_upper+4,l.trailer_loaded+1});
            for(const auto t:l.targets) l.job_span=std::max(l.job_span,t+sizeof(Placement));
            if(l.job_span>job_block_limit) throw std::runtime_error("player_job offsets beyond the block read");
            if(l.class_getter%8 || l.class_getter>0x400) throw std::runtime_error("unit_class_getter_offset");
            l.usable=true;
        } catch(const std::exception& e) {l.error=std::string("job_target: ")+e.what();}
        if(l.usable) {
            l.runtime=RuntimeLayout::from_schema(schema.at("job_target"));
            const auto& r=l.runtime;
            const size_t job_end=std::max({r.job_autoload+1,r.job_autopark+1,r.job_autopark_not_placed+1,r.job_delivered_spot+4});
            if(r.usable && job_end>job_block_limit) {
                l.runtime=RuntimeLayout{};l.runtime.error="job_target.runtime: player_job offsets beyond the block read (HUD, coupling, marker and job flags not read)";
            } else if(r.usable) l.job_span=std::max(l.job_span,job_end);
        }
        return l;
    }
};

// ---- The economy global from the executable (job_probe.py resolve_economy) ---------------------
struct Section {std::string name;uint32_t rva=0,size=0;};
// Sections of the mapped image (in-memory layout: RVA = offset from base); size as job_probe's Image:
// max(virtual size, raw size).
template<class M> bool image_sections(const M& m,uintptr_t base,uint32_t& image_size,std::vector<Section>& out) {
    out.clear();image_size=0;
    uint32_t lfanew{},signature{};uint16_t count{},optional_size{};
    if(!world::get(m,base+0x3C,lfanew) || lfanew>0x1000 || !world::get(m,base+lfanew,signature) || signature!=0x00004550 ||
       !world::get(m,base+lfanew+6,count) || !world::get(m,base+lfanew+20,optional_size) || count>96 ||
       !world::get(m,base+lfanew+24+56,image_size)) return false;
    const uintptr_t table=base+lfanew+24+optional_size;
    for(uint16_t i=0;i<count;++i) {
        std::array<uint8_t,40> entry{};
        if(!world::get(m,table+40u*i,entry)) return false;
        Section s;
        const auto end=std::find(entry.begin(),entry.begin()+8,uint8_t{0});
        s.name.assign(entry.begin(),end);
        uint32_t vsize,va,rawsize;std::memcpy(&vsize,entry.data()+8,4);std::memcpy(&va,entry.data()+12,4);std::memcpy(&rawsize,entry.data()+16,4);
        s.rva=va;s.size=std::max(vsize,rawsize);
        out.push_back(std::move(s));
    }
    return true;
}
struct Static {
    uintptr_t economy_rva=0;  // the one the reader uses: the code sites' value, else the hint
    bool resolved=false;      // the code sites name exactly one value (job_probe: union of both patterns)
    std::vector<uintptr_t> not_present_sites,game_time_sites;  // the value each pattern names, ascending
    std::vector<uintptr_t> strings[2];                          // "Economy not present." and "game.time" RVAs
    std::vector<std::string> notes;                             // job_probe's warnings, plus unreadable bytes
    uint32_t scanned_bytes=0;
    json to_json() const {
        const auto hex=[](uintptr_t v){char b[24];std::snprintf(b,sizeof b,"0x%llx",static_cast<unsigned long long>(v));return std::string(b);};
        json a=json::array(),b=json::array();
        for(auto v:not_present_sites) a.push_back(hex(v));
        for(auto v:game_time_sites) b.push_back(hex(v));
        return {{"economy_global_rva",hex(economy_rva)},{"resolved",resolved},
            {"economy_sites",{{"economy_not_present_check",a},{"game_time_registration",b}}},{"notes",notes},{"scanned_bytes",scanned_bytes}};
    }
};
// Reads [begin, end) of the image in chunks (chunk + overlap bytes, so a pattern of up to overlap + 1
// bytes is never cut); f(data, size, rva of data[0], bytes that start in this chunk). An unreadable
// chunk is noted and skipped.
template<class M,class F> void scan_chunks(const M& m,uintptr_t base,uint32_t begin,uint32_t end,size_t overlap,std::vector<uint8_t>& buffer,
                                           Static& s,F f) {
    constexpr size_t chunk=size_t{1}<<20;
    buffer.resize(chunk+overlap);
    for(uint64_t at=begin;at<end;at+=chunk) {
        const size_t n=size_t(std::min<uint64_t>(chunk+overlap,end-at)),fresh=size_t(std::min<uint64_t>(chunk,end-at));
        if(!m.read(base+uintptr_t(at),buffer.data(),n)) {
            char text[80];std::snprintf(text,sizeof text,"image bytes unreadable at 0x%llx (skipped)",static_cast<unsigned long long>(at));
            if(s.notes.size()<16) s.notes.push_back(text);
            continue;
        }
        s.scanned_bytes+=uint32_t(fresh);
        f(buffer.data(),n,uint32_t(at),fresh);
    }
}
// Both code sites of job_probe.py (README 1): A `cmp qword [rip+X],0` within the 32 bytes before a
// `lea r64,[rip+"Economy not present."]` (0x3FE055 on 1.62.4.2); B `mov [rip+X],rcx` right before
// a `lea r64,[rip+"game.time"]` in the economy method that registers the SDK channels (0x4A303C).
template<class M> Static resolve_static(const M& m,uintptr_t base,uintptr_t hint) {
    Static s;
    uint32_t image_size=0;std::vector<Section> sections;
    const auto use_hint=[&](const std::string& why) {
        char text[64];std::snprintf(text,sizeof text,"; hint 0x%llx used",static_cast<unsigned long long>(hint));
        s.notes.push_back(why+text);s.economy_rva=hint;s.resolved=false;
        return s;
    };
    if(!image_sections(m,base,image_size,sections) || !image_size) return use_hint("executable headers unreadable");
    const auto text_section=std::find_if(sections.begin(),sections.end(),[](const Section& x){return x.name==".text";});
    if(text_section==sections.end()) return use_hint("no .text section");
    // 1. The two C strings (a NUL before and after, as job_probe's find_cstr) anywhere in the image.
    const std::string needles[2]{std::string("\0Economy not present.\0",22),std::string("\0game.time\0",11)};
    std::vector<uint8_t> buffer;
    scan_chunks(m,base,0,image_size,32,buffer,s,[&](const uint8_t* data,size_t n,uint32_t rva,size_t fresh) {
        for(int k=0;k<2;++k) {
            const auto& needle=needles[k];
            const auto* end=data+n;
            for(const auto* at=data;;++at) {
                at=std::search(at,end,needle.begin(),needle.end(),[](uint8_t a,char b){return a==uint8_t(b);});
                if(at==end || size_t(at-data)>=fresh) break;
                s.strings[k].push_back(rva+uint32_t(at-data)+1);
            }
        }
    });
    for(auto& list:s.strings) {std::sort(list.begin(),list.end());list.erase(std::unique(list.begin(),list.end()),list.end());}
    // 2. lea r64,[rip+disp32] (REX.W 48/4C, 8D, modrm mod 00 rm 101) in .text naming either string;
    //    matched left to right without overlap, as job_probe's re.finditer.
    std::vector<std::pair<uint32_t,int>> refs;
    const uint64_t text_end=std::min<uint64_t>(uint64_t(text_section->rva)+text_section->size,image_size);
    uint64_t next_match=0;
    scan_chunks(m,base,text_section->rva,uint32_t(text_end),8,buffer,s,[&](const uint8_t* data,size_t n,uint32_t rva,size_t fresh) {
        for(size_t i=0;i<fresh && i+7<=n;++i) {
            if(uint64_t(rva)+i<next_match || (data[i]!=0x48 && data[i]!=0x4C) || data[i+1]!=0x8D || (data[i+2]&0xC7)!=0x05) continue;
            next_match=uint64_t(rva)+i+3;
            int32_t disp;std::memcpy(&disp,data+i+3,4);
            const int64_t target=int64_t(rva)+int64_t(i)+7+disp;
            for(int k=0;k<2;++k) if(std::binary_search(s.strings[k].begin(),s.strings[k].end(),uint64_t(target))) refs.push_back({uint32_t(rva+i),k});
        }
    });
    // 3. The patterns before each reference.
    for(const auto& [at,k]:refs) {
        if(k==0 && at>=32) {
            std::array<uint8_t,32> window{};
            if(!m.read(base+at-32,window.data(),window.size())) continue;
            for(size_t i=0;i+8<=window.size();) {  // non-overlapping, left to right (re.finditer)
                if(window[i]==0x48 && window[i+1]==0x83 && window[i+2]==0x3D && window[i+7]==0x00) {
                    int32_t disp;std::memcpy(&disp,window.data()+i+3,4);
                    s.not_present_sites.push_back(uintptr_t(int64_t(at)-32+int64_t(i)+8+disp));
                    i+=8;
                } else ++i;
            }
        } else if(k==1 && at>=7) {
            std::array<uint8_t,7> before{};
            if(!m.read(base+at-7,before.data(),before.size())) continue;
            if(before[0]==0x48 && before[1]==0x89 && before[2]==0x0D) {
                int32_t disp;std::memcpy(&disp,before.data()+3,4);
                s.game_time_sites.push_back(uintptr_t(int64_t(at)+disp));
            }
        }
    }
    for(auto* list:{&s.not_present_sites,&s.game_time_sites}) {std::sort(list->begin(),list->end());list->erase(std::unique(list->begin(),list->end()),list->end());}
    std::vector<uintptr_t> all=s.not_present_sites;
    all.insert(all.end(),s.game_time_sites.begin(),s.game_time_sites.end());
    std::sort(all.begin(),all.end());all.erase(std::unique(all.begin(),all.end()),all.end());
    if(all.size()!=1) {
        std::string why="economy global not resolved (sites:";
        for(auto v:all) {char b[24];std::snprintf(b,sizeof b," 0x%llx",static_cast<unsigned long long>(v));why+=b;}
        return use_hint(why+(all.empty()?" none)":")"));
    }
    s.economy_rva=all.front();s.resolved=true;
    if(s.economy_rva!=hint) {
        char text[120];std::snprintf(text,sizeof text,"economy global 0x%llx differs from the 1.62.4.2 hint 0x%llx",
                                     static_cast<unsigned long long>(s.economy_rva),static_cast<unsigned long long>(hint));
        s.notes.push_back(text);
    }
    return s;
}

// ---- Unit class names --------------------------------------------------------------------------
// A unit's vtable slot (schema unit_class_getter_offset, slot 5) is `lea rax,[descriptor]; ret`
// (48 8D 05 disp32 C3); the descriptor's first field points at the name slot, which points at the
// C string (job_probe.py Process.unit). Decoded, never called; cached by vtable (in-image vtables).
class ClassNames {
public:
    template<class M> std::optional<std::string> name(const M& m,const ImageRange& image,uintptr_t unit,uintptr_t slot,std::string& reason) {
        uintptr_t vtable{};
        if(!world::get(m,unit,vtable)) {reason="unit unreadable";return std::nullopt;}
        if(!image.contains(vtable)) {reason="unit vtable outside the image";return std::nullopt;}
        for(const auto& e:entries_) if(e.vtable==vtable) {reason=e.reason;return e.ok?std::optional<std::string>(e.name):std::nullopt;}
        Entry e{vtable};
        uintptr_t getter{},name_slot{},text{};std::array<uint8_t,8> code{};char raw[64]{};
        if(!world::get(m,vtable+slot,getter) || !image.contains(getter) || !world::get(m,getter,code)) e.reason="unit class getter unreadable";
        else if(code[0]!=0x48 || code[1]!=0x8D || code[2]!=0x05 || code[7]!=0xC3) e.reason="unit class getter not `lea rax,[descriptor]; ret`";
        else {
            int32_t disp;std::memcpy(&disp,code.data()+3,4);
            const uintptr_t descriptor=uintptr_t(int64_t(getter)+7+disp);
            if(!world::get(m,descriptor,name_slot) || !world::get(m,name_slot,text) || !text || !m.read(text,raw,sizeof raw)) e.reason="unit class name unreadable";
            else {
                const auto length=std::find(raw,raw+sizeof raw,'\0')-raw;
                const bool printable=length>0 && std::all_of(raw,raw+length,[](char c){return uint8_t(c)>=0x20 && uint8_t(c)<0x7F;});
                if(!printable) e.reason="unit class name not printable";
                else {e.ok=true;e.name.assign(raw,size_t(length));}
            }
        }
        if(entries_.size()<64) entries_.push_back(e);
        reason=e.reason;
        return e.ok?std::optional<std::string>(e.name):std::nullopt;
    }
private:
    struct Entry {uintptr_t vtable=0;bool ok=false;std::string name,reason;};
    std::vector<Entry> entries_;
};

// ---- Geometry ----------------------------------------------------------------------------------
// ROS world (x = SCS X, y = -SCS Z, z = SCS Y) and yaw of the SCS -Z forward axis, in (-pi, pi]:
// the same as research/yard_parking/extract Program.cs Flat and Yaw (docs/42 C6).
struct RosPose {double x=nan_d,y=nan_d,z=nan_d,yaw=nan_d;};
inline Quaternion normalized(Quaternion q) {
    double n=0;for(auto v:q) n+=v*v;
    n=std::sqrt(n);if(!(n>0) || !std::isfinite(n)) return q;
    for(auto& v:q) v/=n;
    return q;
}
inline double yaw_of(const Quaternion& q) {
    const auto f=rotate(normalized(q),{0,0,-1});
    double yaw=std::atan2(-f[2],f[0]);
    if(yaw<=-std::numbers::pi) yaw+=2*std::numbers::pi;
    return yaw;
}
inline RosPose ros_pose(const Vec3& scs,const Quaternion& q) {return {scs[0],-scs[2],scs[1],yaw_of(q)};}
inline Vec3 ros_point(const Vec3& scs) {return {scs[0],-scs[2],scs[1]};}

// One placement of player_job (placement_t, README 2): world = (x + 512 cell x, y, z + 512 cell z).
struct Spot {
    bool stored=false;  // not the empty placement (position 0 and w 1, 0x5A7550)
    bool valid=false;   // stored, finite, a unit quaternion, y < 1e20 (job_probe.py placement())
    Placement p{};Vec3 world{nan_d,nan_d,nan_d};Quaternion q{nan_d,nan_d,nan_d,nan_d};RosPose ros;
};
inline Spot spot_from(const Placement& p) {
    Spot s;s.p=p;
    s.world=world_position(p);s.q={p.w,p.qx,p.qy,p.qz};
    const bool finite=std::isfinite(s.world[0]) && std::isfinite(s.world[1]) && std::isfinite(s.world[2]) &&
        std::all_of(s.q.begin(),s.q.end(),[](double v){return std::isfinite(v);});
    s.stored=!(s.world[0]==0 && s.world[1]==0 && s.world[2]==0 && p.w==1.0f);
    const double norm=std::sqrt(double(p.w)*p.w+double(p.qx)*p.qx+double(p.qy)*p.qy+double(p.qz)*p.qz);
    s.valid=finite && s.stored && double(p.y)<invalid_y && std::abs(norm-1)<1e-3;
    if(s.valid) s.ros=ros_pose(s.world,s.q);
    return s;
}

// A vehicle object's world pose from its PhysX body (core vehicle.cpp read_vehicle_physics, job_probe.py
// vehicle_pose): actor_world = mass_world * inverse(mass_local); + the body member's cell origin;
// vehicle = actor * Translation(-origin_shift). vehicle: the truck vehicle or a trailer actor.
struct Pose {bool available=false;std::string reason;Vec3 position{nan_d,nan_d,nan_d};Quaternion q{nan_d,nan_d,nan_d,nan_d};};
template<class M> Pose vehicle_pose(const M& m,uintptr_t base,uintptr_t vehicle,const VehiclePhysics& v) {
    struct PxPose {float x,y,z,w,px,py,pz;};
    struct CellPosition {float x,y,z;int16_t cx,cz;};
    static_assert(sizeof(PxPose)==28 && sizeof(CellPosition)==16);
    Pose out;
    uintptr_t body{},backend{},vtable{},member{},buffer{};uint32_t flags{};
    if(!world::get(m,vehicle+v.vehicle_body,body) || !body || !world::get(m,body+v.body_backend,backend) || !backend ||
       !world::get(m,backend,vtable)) {out.reason="physics body unavailable";return out;}
    if(vtable!=base+v.backend_vtable_rva) {out.reason="physics backend type not supported";return out;}
    if(!world::get(m,backend+v.backend_flags,flags)) {out.reason="physics flags unavailable";return out;}
    uintptr_t local_at=backend+v.backend_mass_pose;
    if(flags&v.buffered_flag) {
        if(!world::get(m,backend+v.backend_buffer,buffer) || !buffer) {out.reason="physics buffer unavailable";return out;}
        local_at=buffer+v.buffer_mass_pose;
    }
    PxPose local{},world_pose{};std::array<float,3> shift{};CellPosition origin{};
    if(!world::get(m,local_at,local) || !world::get(m,backend+v.backend_world_pose,world_pose) ||
       !world::get(m,vehicle+v.origin_shift,shift) || !world::get(m,body+v.body_member,member)) {out.reason="physics pose unavailable";return out;}
    if(member && !world::get(m,member+v.member_origin,origin)) {out.reason="physics origin unavailable";return out;}
    const Quaternion ql{local.w,local.x,local.y,local.z},qw{world_pose.w,world_pose.x,world_pose.y,world_pose.z};
    const Vec3 pl{local.px,local.py,local.pz},pw{world_pose.px,world_pose.py,world_pose.pz};
    const auto finite=[](const auto& a){return std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);});};
    double nl=0,nw=0;for(int i=0;i<4;++i) {nl+=ql[i]*ql[i];nw+=qw[i]*qw[i];}
    if(!finite(ql) || !finite(qw) || !finite(pl) || !finite(pw) || nl==0 || nw==0) {out.reason="invalid physics transform";return out;}
    if(!std::isfinite(shift[0]) || !std::isfinite(shift[1]) || !std::isfinite(shift[2])) {out.reason="invalid vehicle origin shift";return out;}
    if(!std::isfinite(origin.x) || !std::isfinite(origin.y) || !std::isfinite(origin.z)) {out.reason="invalid physics origin";return out;}
    const auto q=normalized(multiply(normalized(qw),conjugate(normalized(ql))));
    const auto back=rotate(q,{-pl[0],-pl[1],-pl[2]}),unshift=rotate(q,{-double(shift[0]),-double(shift[1]),-double(shift[2])});
    out.position={pw[0]+back[0]+origin.x+512.0*origin.cx+unshift[0],pw[1]+back[1]+origin.y+unshift[1],pw[2]+back[2]+origin.z+512.0*origin.cz+unshift[2]};
    out.q=q;out.available=finite(out.position);
    if(!out.available) out.reason="invalid physics transform";
    return out;
}

// ---- One reading -------------------------------------------------------------------------------
// A vehicle's box about its own origin, SCS local axes (x right, y up, z back), m: least x, y, z, then
// most. ETS2 1.62: six floats ending at the parking reference (vehicle + 0x18 .. + 0x2C); the trailer's
// hold its chassis and body, not the cargo.
using LocalBox=std::array<float,6>;
template<class M> std::optional<LocalBox> local_box(const M& m,uintptr_t vehicle,uintptr_t rear_offset) {
    LocalBox b{};
    if(rear_offset<5*sizeof(float) || !m.read(vehicle+rear_offset-5*sizeof(float),b.data(),sizeof(b))) return std::nullopt;
    for(size_t i=0;i<3;++i) {
        const float size=b[i+3]-b[i];
        if(!std::isfinite(b[i]) || !std::isfinite(b[i+3]) || size<.5f || size>40 || std::abs(b[i])>40 || std::abs(b[i+3])>40) return std::nullopt;
    }
    return b;
}
struct Reading {
    bool available=false;  // read: the layout is usable and the economy global known
    std::string error;     // why not available
    Notes notes;           // values dropped by a read or a check, classes not decoded
    bool economy=false,player=false,job=false;
    int64_t game_time=-1;
    std::array<Spot,spot_count> targets{};Spot source;
    uint32_t selected=selected_none;uint8_t choice_flag=0;
    int64_t start_time=-1,planned_distance=-1,time_lower=-1,time_upper=-1;
    bool trailer_loaded=false,company_trailer=false;
    std::string source_company,target_company;  // sort names; empty unknown
    // The trailer at player actor + 0xC8 (read with a player, with or without a job, as the probe).
    bool trailer=false,coupled=false;uint32_t chain=0;  // trailers in its chain (1 single, 2 double)
    Pose trailer_pose,last_pose;                        // the first one's and the last one's (the same object for a single)
    std::optional<LocalBox> truck_box;std::vector<LocalBox> trailer_boxes;  // the second: front to rear, empty unless every trailer's is known
    float reference_z=nan_f;std::optional<Vec3> reference;  // [last + 0x2C], the check point (SCS world)
    struct {std::string economy,player,job,trailer;} classes;  // decoded names (empty: not decoded or not read)
    // Runtime state (0.71.0). A group's values mean something only with its read flag.
    struct {bool read=false;uint32_t activation=0,job_state=0;int64_t parked_spot=-1;} hud;  // the local gameplay mode
    uintptr_t mode_vtable_rva=0;bool mode_vtable_known=false;  // the mode's vtable (also when it is not the expected one)
    struct {bool read=false;std::array<float,4> rgba{nan_f,nan_f,nan_f,nan_f};} marker;
    struct {bool read=false;uint32_t state=0;float legs=nan_f;bool attach_disabled=false,detach_disabled=false;} coupling;
    bool trailer_attached=false;  // with trailer: + 0xFB0 holds a truck
    bool flags_read=false;        // with job and the runtime layout: the four job values below
    bool auto_load_used=false,auto_park_used=false,auto_park_not_placed=false;uint32_t delivered_spot=0;
    uint32_t reads=0;
};
// Names of the runtime values (README 9; static analysis, not yet seen in the game). "" or "unknown N"
// for a value the analysis did not name.
inline std::string activation_name(uint32_t v) {
    switch(v) {case 0xD: return "autopark_offer";case 0xE: return "job_delivery";case 0x13: return "load";case 0x14: return "unload";case 0x17: return "autoload_offer";}
    return "";
}
inline std::string job_state_name(uint32_t v) {
    static constexpr const char* names[]={"none","autopark_offer","stop_engine","engine_stopping","parking_brake","ready",
                                          "other_branch_moving","other_branch_stopped","near_spot"};
    return v<std::size(names)?names[v]:"unknown "+std::to_string(v);
}
inline std::string coupling_name(uint32_t v) {
    static constexpr const char* names[]={"none","uncoupling","uncouple_requested","coupled_legs_down","coupling","coupled"};
    return v<std::size(names)?names[v]:"unknown "+std::to_string(v);
}
// The parking marker colour: the two constants the HUD copies (0x2DCDE38 green, 0x2DCDE48 white).
inline std::string marker_color(const std::array<float,4>& c) {
    if(c==std::array<float,4>{0,1,0,1}) return "green";
    if(c==std::array<float,4>{1,1,1,1}) return "white";
    return "other";
}
inline std::string selected_name(uint32_t selected) {
    if(selected==selected_none) return "none";
    if(selected<spot_count) return spot_names[selected];
    return "unknown "+std::to_string(selected);
}

namespace detail {
inline std::string hex(uintptr_t v) {char b[24];std::snprintf(b,sizeof b,"0x%llx",static_cast<unsigned long long>(v));return b;}
// sort_name (company_permanent +0x30): {vtable, char*, u32 size, u32 capacity}; the text up to its NUL
// within 64 bytes (job_probe.py Process.string reads 96 and cuts at NUL), printable ASCII.
template<class M> std::string company_name(const M& m,uintptr_t at,Notes& notes) {
    struct {uintptr_t vtable,text;uint32_t size,capacity;} s{};
    if(!world::get(m,at,s)) {notes.add("company name unreadable");return {};}
    if(!world::user_pointer(s.text)) {notes.add("company name pointer implausible");return {};}
    char raw[64]{};size_t n=sizeof raw;
    if(!m.read(s.text,raw,n)) {
        n=s.size<sizeof raw?s.size+1:0;
        if(!n || !m.read(s.text,raw,n)) {notes.add("company name text unreadable");return {};}
    }
    const auto length=size_t(std::find(raw,raw+n,'\0')-raw);
    if(length==n) {notes.add("company name longer than 63 characters");return {};}
    if(!std::all_of(raw,raw+length,[](char c){return uint8_t(c)>=0x20 && uint8_t(c)<0x7F;})) {notes.add("company name not printable");return {};}
    return std::string(raw,length);
}
}

template<class M> Reading read(const M& memory,const ImageRange& image,const Layout& L,const Static* s,ClassNames& classes) {
    Reading r;
    if(!L.usable) {r.error=L.error;return r;}
    if(!s) {r.error="economy global not known yet (executable scan running)";return r;}
    const world::CountingMemory<M> m{memory,r.reads};
    using world::get;
    // A decoded class must be the expected one (else the value is not read); a class that does not
    // decode is noted and the value read on, as job_probe.py does (it only describes classes).
    const auto check=[&](uintptr_t unit,const std::string& want,const char* what,std::string& name)->bool {
        std::string reason;
        const auto found=classes.name(m,image,unit,L.class_getter,reason);
        if(!found) {r.notes.add(std::string(what)+" class not decoded: "+reason);return true;}
        name=*found;
        if(*found!=want) {r.notes.add(std::string(what)+" is a "+*found+", not "+want+" (not read)");return false;}
        return true;
    };
    uintptr_t economy{};
    if(!get(m,image.begin+s->economy_rva,economy)) {r.error="economy global unreadable";return r;}
    r.available=true;
    if(!economy) return r;  // main menu or loading
    if(!check(economy,L.class_economy,"economy",r.classes.economy)) return r;
    r.economy=true;
    if(uint32_t t{};get(m,economy+L.economy_time,t)) r.game_time=t;else r.notes.add("economy game time unreadable");
    uintptr_t player{};
    if(!get(m,economy+L.economy_player,player)) {r.notes.add("economy player unreadable");return r;}
    if(!player) {r.notes.add("economy without player");return r;}
    if(!check(player,L.class_player,"player",r.classes.player)) return r;
    r.player=true;
    const auto& R=L.runtime;
    if(!R.usable) r.notes.add(R.error);
    else if(std::array<float,4> rgba{};!get(m,player+R.player_marker,rgba)) r.notes.add("parking marker unreadable");
    else if(!std::all_of(rgba.begin(),rgba.end(),[](float v){return std::isfinite(v);})) r.notes.add("parking marker not finite");
    else {r.marker.read=true;r.marker.rgba=rgba;}
    uintptr_t job{};
    if(!get(m,player+L.player_job,job)) r.notes.add("player current job unreadable");
    else if(job && check(job,L.class_job,"current job",r.classes.job)) {
        std::array<uint8_t,Layout::job_block_limit> block{};
        if(!m.read(job,block.data(),L.job_span)) r.notes.add("current job unreadable");
        else {
            r.job=true;
            const auto at=[&](uintptr_t offset,auto& value){std::memcpy(&value,block.data()+offset,sizeof value);};
            for(size_t i=0;i<spot_count;++i) {Placement p;at(L.targets[i],p);r.targets[i]=spot_from(p);}
            {Placement p;at(L.source_placement,p);r.source=spot_from(p);}
            at(L.selected,r.selected);at(L.choice_flag,r.choice_flag);
            uint32_t start,lower,upper;uint16_t distance;uint8_t loaded;uintptr_t trailer_link,companies[2];
            at(L.start_time,start);at(L.planned_distance,distance);at(L.time_lower,lower);at(L.time_upper,upper);at(L.trailer_loaded,loaded);
            at(L.company_trailer,trailer_link);at(L.source_company,companies[0]);at(L.target_company,companies[1]);
            r.start_time=start;r.planned_distance=distance;r.time_lower=lower;r.time_upper=upper;r.trailer_loaded=loaded!=0;r.company_trailer=trailer_link!=0;
            if(R.usable) {
                uint8_t autoload,autopark,not_placed;
                at(R.job_autoload,autoload);at(R.job_autopark,autopark);at(R.job_autopark_not_placed,not_placed);at(R.job_delivered_spot,r.delivered_spot);
                r.auto_load_used=autoload!=0;r.auto_park_used=autopark!=0;r.auto_park_not_placed=not_placed!=0;r.flags_read=true;
            }
            // The sort name only of a unit that decodes as a company (job_probe.py reads it so).
            std::string* names[2]{&r.source_company,&r.target_company};
            for(int side=0;side<2;++side) {
                const auto company=companies[side];
                if(!company) continue;
                std::string reason;
                const auto kind=classes.name(m,image,company,L.class_getter,reason);
                if(!kind || *kind!=L.class_company) {r.notes.add(kind?"company link is a "+*kind:"company class not decoded: "+reason);continue;}
                uintptr_t permanent{};
                if(!get(m,company+L.company_permanent,permanent)) {r.notes.add("company permanent data unreadable");continue;}
                if(permanent) *names[side]=detail::company_name(m,permanent+L.sort_name,r.notes);
            }
        }
    }
    // The trailer the player actor holds (0x5F7B90 puts the job's trailer there when the job is taken).
    uintptr_t controller{},actor{},truck{},coupled{},trailer{};
    if(!get(m,image.begin+L.controller_rva,controller) || !controller) return r;
    // The local gameplay mode: its vtable must be the one whose methods the analysis read (0x2319F80 on
    // 1.62.4.2); another object there (another game mode) is not read.
    if(R.usable) {
        uintptr_t mode{},vtable{};
        if(!get(m,controller+R.mode,mode)) r.notes.add("game mode unreadable");
        else if(!mode) r.notes.add("no game mode (HUD not read)");
        else if(!get(m,mode,vtable)) r.notes.add("game mode unreadable");
        else {
            if(image.contains(vtable)) {r.mode_vtable_rva=vtable-image.begin;r.mode_vtable_known=true;}
            uint32_t activation{},state{};int64_t spot{};
            if(vtable!=image.begin+R.mode_vtable_rva) {
                r.notes.add("game mode vtable "+(r.mode_vtable_known?detail::hex(r.mode_vtable_rva):std::string("outside the image"))+
                            ", not "+detail::hex(R.mode_vtable_rva)+" (HUD not read)");
            } else if(!get(m,mode+R.mode_activation,activation) || !get(m,mode+R.mode_job_state,state) || !get(m,mode+R.mode_parked_spot,spot)) r.notes.add("game mode HUD values unreadable");
            else {r.hud.read=true;r.hud.activation=activation;r.hud.job_state=state;r.hud.parked_spot=spot;}
        }
    }
    if(!get(m,controller+L.player_actor,actor) || !actor) return r;
    if(get(m,actor+L.vehicle.actor_vehicle,truck) && truck && L.coupled_trailer && !get(m,truck+L.coupled_trailer,coupled)) r.notes.add("truck coupled trailer unreadable");
    // The truck's coupling state and legs, the actor's two disabled flags (0x968230).
    if(R.usable && truck) {
        uint32_t state{};float legs{};uint8_t attach_off{},detach_off{};
        if(!get(m,truck+R.truck_coupling,state) || !get(m,truck+R.truck_legs,legs) ||
           !get(m,actor+R.actor_attach_disabled,attach_off) || !get(m,actor+R.actor_detach_disabled,detach_off)) r.notes.add("coupling state unreadable");
        else {
            r.coupling.read=true;r.coupling.state=state;r.coupling.attach_disabled=attach_off!=0;r.coupling.detach_disabled=detach_off!=0;
            if(std::isfinite(legs)) r.coupling.legs=legs;else r.notes.add("legs fraction not finite");
        }
    }
    if(truck) r.truck_box=local_box(m,truck,L.trailer_reference);
    if(!get(m,actor+L.actor_trailer,trailer)) {r.notes.add("player actor trailer unreadable");return r;}
    if(!trailer || !check(trailer,L.class_trailer,"trailer",r.classes.trailer)) return r;
    r.trailer=true;r.coupled=trailer==coupled;
    std::vector<LocalBox> boxes;
    const auto add_box=[&](uintptr_t vehicle) {if(const auto box=local_box(m,vehicle,L.trailer_reference)) boxes.push_back(*box);};
    add_box(trailer);
    if(R.usable) {
        if(uintptr_t attached{};get(m,trailer+R.trailer_attached,attached)) r.trailer_attached=attached!=0;
        else r.notes.add("trailer attachment unreadable");
    }
    r.trailer_pose=vehicle_pose(m,image.begin,trailer,L.vehicle);
    if(!r.trailer_pose.available) r.notes.add("trailer pose: "+r.trailer_pose.reason);
    // The last trailer of the chain (a double's rear one) is the one the parking check measures.
    uintptr_t last=trailer,next{};r.chain=1;
    for(;;) {
        if(!get(m,last+L.trailer_slave,next)) {r.notes.add("trailer chain unreadable (cut)");return r;}
        if(!next) break;
        if(next==trailer || next==last) {r.notes.add("trailer chain loops (cut)");return r;}
        if(r.chain>=L.chain_limit) {r.notes.add("trailer chain longer than its limit (cut)");return r;}
        last=next;++r.chain;add_box(last);
    }
    if(boxes.size()==r.chain) r.trailer_boxes=std::move(boxes);
    r.last_pose=last==trailer?r.trailer_pose:vehicle_pose(m,image.begin,last,L.vehicle);
    if(float z{};!get(m,last+L.trailer_reference,z)) r.notes.add("trailer parking reference unreadable");
    else if(!std::isfinite(z) || std::abs(z)>40) r.notes.add("trailer parking reference implausible");
    else {
        r.reference_z=z;
        if(r.last_pose.available) {
            const auto offset=rotate(r.last_pose.q,{0,0,double(z)});
            r.reference=Vec3{r.last_pose.position[0]+offset[0],r.last_pose.position[1]+offset[1],r.last_pose.position[2]+offset[2]};
        } else if(last!=trailer) r.notes.add("last trailer pose: "+r.last_pose.reason);
    }
    return r;
}

// ---- State JSON (state["job_target"], core 0.70.0; hud, marker, coupling, job flags 0.71.0) ----------
// ROS world, metres to 0.1 mm, yaw to 1e-6 rad; null where not known. The relay turns it into
// ets2_msgs/JobTarget and publishes it when anything but frame, time and reads changes.
inline json spot_json(const Spot& s) {
    if(!s.valid) return {{"valid",false},{"x",nullptr},{"y",nullptr},{"z",nullptr},{"yaw",nullptr}};
    return {{"valid",true},{"x",world::round_to(s.ros.x,1e4)},{"y",world::round_to(s.ros.y,1e4)},{"z",world::round_to(s.ros.z,1e4)},
        {"yaw",world::round_to(s.ros.yaw,1e6)}};
}
inline json box_json(const LocalBox& b) {
    json out=json::array();
    for(const auto v:b) out.push_back(world::round_to(v,1e3));
    return out;
}
inline json reading_json(const Reading& r,uint64_t frame,uint64_t time_us) {
    std::string error=r.error;
    if(const auto notes=r.notes.text();!notes.empty()) error+=(error.empty()?"":"; ")+notes;
    const auto known=[](int64_t v){return v>=0?json(v):json(-1);};
    json spots=json::array();
    for(const auto& s:r.targets) spots.push_back(spot_json(s));
    json trailer={{"present",r.trailer},{"coupled",r.coupled},{"pose_available",r.trailer && r.trailer_pose.available},
        {"x",nullptr},{"y",nullptr},{"z",nullptr},{"yaw",nullptr},{"chain",r.chain},
        {"reference_local_z_m",world::number_or_null(r.reference_z,1e4)},{"reference",nullptr},{"reference_yaw",nullptr}};
    trailer["boxes"]=json::array();
    for(const auto& b:r.trailer_boxes) trailer["boxes"].push_back(box_json(b));
    if(r.trailer && r.trailer_pose.available) {
        const auto p=ros_pose(r.trailer_pose.position,r.trailer_pose.q);
        trailer["x"]=world::round_to(p.x,1e4);trailer["y"]=world::round_to(p.y,1e4);trailer["z"]=world::round_to(p.z,1e4);trailer["yaw"]=world::round_to(p.yaw,1e6);
    }
    if(r.trailer && r.reference) {
        const auto p=ros_point(*r.reference);
        trailer["reference"]={world::round_to(p[0],1e4),world::round_to(p[1],1e4),world::round_to(p[2],1e4)};
        trailer["reference_yaw"]=world::round_to(yaw_of(r.last_pose.q),1e6);
    }
    trailer["attached"]=r.trailer && r.trailer_attached;
    // Runtime state (0.71.0): null where a group was not read.
    const auto& h=r.hud;
    json hud={{"read",h.read},{"activation",h.read?json(h.activation):json(nullptr)},{"activation_name",h.read?activation_name(h.activation):std::string()},
        {"job_state",h.read?json(h.job_state):json(nullptr)},{"job_state_name",h.read?job_state_name(h.job_state):std::string()},
        {"parked_spot",h.read?json(h.parked_spot):json(nullptr)},{"mode_vtable_rva",r.mode_vtable_known?json(detail::hex(r.mode_vtable_rva)):json(nullptr)}};
    json marker={{"read",r.marker.read},{"rgba",nullptr},{"color",r.marker.read?marker_color(r.marker.rgba):std::string("unknown")}};
    if(r.marker.read) {marker["rgba"]=json::array();for(const auto v:r.marker.rgba) marker["rgba"].push_back(world::round_to(v,1e6));}
    const auto& c=r.coupling;
    json coupling={{"read",c.read},{"state",c.read?json(c.state):json(nullptr)},{"state_name",c.read?coupling_name(c.state):std::string()},
        {"legs_fraction",c.read?world::number_or_null(c.legs,1e4):json(nullptr)},{"attach_disabled",c.read && c.attach_disabled},{"detach_disabled",c.read && c.detach_disabled}};
    const bool flags=r.job && r.flags_read;
    return {{"available",r.available},{"frame",frame},{"paused_simulation_time_us",time_us},{"error",error},
        {"economy",r.economy},{"game_time_min",known(r.game_time)},{"job",r.job},
        {"spots",std::move(spots)},{"source_spot",spot_json(r.source)},
        {"selected_target",r.selected},{"selected_target_name",r.job?selected_name(r.selected):std::string("none")},{"choice_flag",r.choice_flag},
        {"source_company",r.source_company},{"target_company",r.target_company},
        {"start_time_min",known(r.start_time)},{"planned_distance_km",known(r.planned_distance)},
        {"time_lower_limit_min",known(r.time_lower)},{"time_upper_limit_min",known(r.time_upper)},
        {"trailer_loaded",r.trailer_loaded},{"company_trailer",r.company_trailer},
        {"job_flags_read",flags},{"auto_load_used",flags && r.auto_load_used},{"auto_park_used",flags && r.auto_park_used},
        {"auto_park_not_placed",flags && r.auto_park_not_placed},{"delivered_spot",flags?r.delivered_spot:0u},
        {"truck_box",r.truck_box?box_json(*r.truck_box):json(nullptr)},{"trailer",std::move(trailer)},{"hud",std::move(hud)},{"marker",std::move(marker)},{"coupling",std::move(coupling)},
        {"classes",{{"economy",r.classes.economy},{"player",r.classes.player},{"job",r.classes.job},{"trailer",r.classes.trailer}}},
        {"reads",r.reads}};
}

// The part of a reading_json whose change the core publishes at once (core 0.71.0): everything but the
// frame, the time, the read count, the game time, the trailer's pose and check point and the legs
// fraction, which change continuously and are refreshed every publish_period_ms.
inline json state_part(const json& reading) {
    json out=reading;
    for(const auto* key:{"frame","paused_simulation_time_us","reads","game_time_min"}) out.erase(key);
    if(const auto t=out.find("trailer");t!=out.end() && t->is_object()) for(const auto* key:{"x","y","z","yaw","reference","reference_yaw"}) t->erase(key);
    if(const auto c=out.find("coupling");c!=out.end() && c->is_object()) c->erase("legs_fraction");
    return out;
}
} // namespace ot::job
