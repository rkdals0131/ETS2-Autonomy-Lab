// ot/native/job_target.hpp without the game (core 0.70.0, P5-2):
//  - the reader on the memory images of ot/test/job_target_fixture.json against what
//    research/job_target/job_probe.py read from the same bytes (spots, selection, companies, times,
//    the trailer's coupling, pose, chain and parking check point), and the state JSON it gives;
//  - checks that drop a value: a class that does not decode, a looping trailer chain, no scan yet,
//    a schema without the section;
//  - the economy global's code sites on the fixture's synthetic executables and, when given and the
//    same build, the installed eurotrucks2.exe, against job_probe's resolve_economy();
//  - spot yaw against research/yard_parking/extract's Yaw() (System.Numerics) and the SDK heading.
//   ot_job_target_test <fields.json> <job_target_fixture.json> [eurotrucks2.exe]
#include "job_target.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <stdexcept>

using namespace ot;
using json=nlohmann::json;

namespace {
int failures=0,checks=0;
void check(bool ok,const std::string& what) {++checks;if(!ok) {++failures;std::cerr<<"FAILED: "<<what<<"\n";}}
void near(double a,double b,double tolerance,const std::string& what) {
    check(std::isfinite(a) && std::isfinite(b) && std::abs(a-b)<=tolerance,what+": "+std::to_string(a)+" vs "+std::to_string(b));
}
double angle_difference(double a,double b) {return std::abs(std::remainder(a-b,2*std::numbers::pi));}
void near_angle(double a,double b,double tolerance,const std::string& what) {
    check(std::isfinite(a) && std::isfinite(b) && angle_difference(a,b)<=tolerance,what+": "+std::to_string(a)+" vs "+std::to_string(b));
}
json load(const std::string& path) {
    std::ifstream in(path);
    if(!in) throw std::runtime_error("cannot open "+path);
    return json::parse(in);
}
double d(const json& v) {return v.is_number()?v.get<double>():std::numeric_limits<double>::quiet_NaN();}
uint64_t hex(const json& v) {return std::stoull(v.get<std::string>(),nullptr,16);}
std::vector<uint8_t> unhex(const std::string& text) {
    std::vector<uint8_t> out(text.size()/2);
    for(size_t i=0;i<out.size();++i) out[i]=uint8_t(std::stoul(text.substr(2*i,2),nullptr,16));
    return out;
}
// [[offset, hex], ...] runs (job_target_fixture.py runs()) into a buffer of size bytes.
std::vector<uint8_t> unruns(const json& runs,size_t size) {
    std::vector<uint8_t> out(size);
    for(const auto& run:runs) {
        const auto offset=run.at(0).get<size_t>();const auto bytes=unhex(run.at(1).get<std::string>());
        if(offset+bytes.size()>size) throw std::runtime_error("fixture run outside its region");
        std::copy(bytes.begin(),bytes.end(),out.begin()+std::ptrdiff_t(offset));
    }
    return out;
}

// Sparse address space (as tests/world_read_test.cpp): a read must lie inside one region.
struct FakeMemory {
    std::map<uintptr_t,std::vector<uint8_t>> regions;
    bool read(uintptr_t a,void* out,size_t n) const {
        auto it=regions.upper_bound(a);
        if(it==regions.begin()) return false;
        --it;
        if(a<it->first || a+n>it->first+it->second.size()) return false;
        std::memcpy(out,it->second.data()+(a-it->first),n);return true;
    }
    template<class T> T get(uintptr_t a) const {T v{};if(!read(a,&v,sizeof v)) throw std::runtime_error("fake read");return v;}
    template<class T> void put(uintptr_t a,const T& v) {
        auto it=regions.upper_bound(a);--it;
        if(a<it->first || a+sizeof v>it->first+it->second.size()) throw std::runtime_error("fake write outside its region");
        std::memcpy(it->second.data()+(a-it->first),&v,sizeof v);
    }
    static FakeMemory from(const json& regions) {
        FakeMemory m;
        for(const auto& r:regions) m.regions[hex(r.at("address"))]=unruns(r.at("data"),r.at("size").get<size_t>());
        return m;
    }
};
// A mapped image in one buffer at base.
struct BufferMemory {
    const std::vector<uint8_t>& image;uintptr_t base;
    bool read(uintptr_t a,void* out,size_t n) const {
        if(a<base || a-base>image.size() || n>image.size()-(a-base)) return false;
        std::memcpy(out,image.data()+(a-base),n);return true;
    }
};
// A PE file mapped as job_probe.py's Image does (each section at its RVA, min(raw, virtual) bytes),
// plus the headers, as the Windows loader maps them (resolve_static reads them).
std::vector<uint8_t> map_image(const std::vector<uint8_t>& file) {
    const auto u16=[&](size_t at){uint16_t v;std::memcpy(&v,file.data()+at,2);return v;};
    const auto u32=[&](size_t at){uint32_t v;std::memcpy(&v,file.data()+at,4);return v;};
    const auto pe=u32(0x3C);const auto count=u16(pe+6);const size_t table=pe+24+u16(pe+20);
    size_t size=u32(pe+24+56);
    for(uint16_t i=0;i<count;++i) {const auto e=table+40*i;size=std::max<size_t>(size,size_t(u32(e+12))+std::max(u32(e+8),u32(e+16)));}
    std::vector<uint8_t> image(size);
    std::copy_n(file.begin(),std::min<size_t>(u32(pe+24+60),file.size()),image.begin());
    for(uint16_t i=0;i<count;++i) {
        const auto e=table+40*i;const auto vsize=u32(e+8),va=u32(e+12),raw=u32(e+16),pointer=u32(e+20);
        const size_t n=std::min<size_t>(vsize?std::min(raw,vsize):raw,file.size()>pointer?file.size()-pointer:0);
        std::copy_n(file.begin()+pointer,n,image.begin()+va);
    }
    return image;
}
std::vector<uintptr_t> site_list(const json& sites,const char* key) {
    std::vector<uintptr_t> out;
    if(sites.contains(key)) for(const auto& v:sites.at(key)) out.push_back(hex(v));
    return out;
}
void compare_static(const job::Static& s,const json& probe,const std::string& name,uintptr_t hint) {
    const auto& sites=probe.at("sites");
    check(s.not_present_sites==site_list(sites,"economy_not_present_check"),name+": economy-not-present sites as job_probe");
    check(s.game_time_sites==site_list(sites,"game_time_registration"),name+": game.time sites as job_probe");
    if(probe.at("economy").is_null()) {
        check(!s.resolved && s.economy_rva==hint && !s.notes.empty(),name+": unresolved, hint used with a note");
    } else {
        check(s.resolved && s.economy_rva==hex(probe.at("economy")),name+": economy global as job_probe");
    }
}

// SCS world (x, y, z) to the ROS world of the state JSON.
std::array<double,3> ros(const json& scs) {return {scs.at(0).get<double>(),-scs.at(2).get<double>(),scs.at(1).get<double>()};}
// job_probe's forward_xz ([f.x, f.z], rounded to 1e-5) as a ROS yaw.
double probe_yaw(const json& forward_xz) {return std::atan2(-forward_xz.at(1).get<double>(),forward_xz.at(0).get<double>());}
constexpr const char* targets[]={"target_placement","target_placement_medium","target_placement_hard","target_placement_rigid"};

void compare_spot(const json& core,const json& probe,const std::string& what) {
    check(core.at("valid").get<bool>()==probe.at("valid").get<bool>(),what+" valid as job_probe");
    if(!probe.at("valid").get<bool>()) {check(core.at("x").is_null() && core.at("yaw").is_null(),what+" invalid: null");return;}
    const auto p=ros(probe.at("world_xyz"));
    near(d(core.at("x")),p[0],1e-3,what+" x");near(d(core.at("y")),p[1],1e-3,what+" y");near(d(core.at("z")),p[2],1e-3,what+" z");
    near_angle(d(core.at("yaw")),probe_yaw(probe.at("forward_xz")),1e-4,what+" yaw");
}

void scenarios(const json& schema,const json& fixture) {
    const auto layout=job::Layout::from_schema(schema);
    check(layout.usable,"layout from the schema: "+layout.error);
    const auto base=hex(fixture.at("image").at("base"));
    const ImageRange image{base,base+hex(fixture.at("image").at("size"))};
    job::Static scanned;scanned.economy_rva=hex(fixture.at("image").at("economy_rva"));scanned.resolved=true;
    for(const auto& sc:fixture.at("scenarios")) {
        const auto name=sc.at("name").get<std::string>();
        const auto memory=FakeMemory::from(sc.at("regions"));
        job::ClassNames classes;
        const auto r=job::read(memory,image,layout,&scanned,classes);
        const auto j=job::reading_json(r,77,5'250'123);
        const auto& probe=sc.at("probe");
        check(j.at("available").get<bool>(),name+": available");
        check(j.at("frame")==77 && j.at("paused_simulation_time_us")==5'250'123,name+": frame and time carried");
        check(r.reads>0 && r.reads<200,name+": reads bounded ("+std::to_string(r.reads)+")");
        // Economy and game time.
        const bool economy=!probe.at("economy").is_null();
        check(j.at("economy").get<bool>()==economy,name+": economy as job_probe");
        if(economy) check(j.at("game_time_min")==probe.at("economy").at("game_time_min"),name+": game time");
        else check(j.at("game_time_min")==-1,name+": no game time");
        // The job.
        const bool job=probe.contains("job") && !probe.at("job").is_null();
        check(j.at("job").get<bool>()==job,name+": job as job_probe");
        if(job) {
            const auto& J=probe.at("job");
            for(size_t i=0;i<4;++i) compare_spot(j.at("spots").at(i),J.at(targets[i]),name+" "+job::spot_names[i]);
            compare_spot(j.at("source_spot"),J.at("source_placement"),name+" source");
            check(j.at("selected_target")==J.at("selected_target"),name+": selected_target");
            check(j.at("selected_target_name")==J.at("selected_target_name"),name+": selected_target_name");
            check(j.at("choice_flag")==J.at("choice_flag_0xE8"),name+": choice flag");
            check(j.at("source_company")==J.at("source_company").at("sort_name"),name+": source company sort name");
            check(j.at("target_company")==J.at("target_company").at("sort_name"),name+": target company sort name");
            check(j.at("start_time_min")==J.at("start_time") && j.at("planned_distance_km")==J.at("planned_distance_km"),name+": start, distance");
            check(j.at("time_lower_limit_min")==J.at("time_lower_limit") && j.at("time_upper_limit_min")==J.at("time_upper_limit"),name+": time limits");
            check(j.at("trailer_loaded").get<bool>()==(J.at("is_trailer_loaded").get<int>()!=0),name+": trailer loaded");
            check(j.at("company_trailer").get<bool>()==!J.at("company_trailer").is_null(),name+": company trailer");
            // The selected spot is the one job_probe names.
            const auto selected=j.at("selected_target").get<uint32_t>();
            check(selected<4?J.at("selected_spot")==targets[selected]:J.at("selected_spot").is_null(),name+": selected spot");
        } else {
            check(j.at("selected_target")==job::selected_none && j.at("selected_target_name")=="none",name+": nothing selected without a job");
            for(const auto& s:j.at("spots")) check(!s.at("valid").get<bool>(),name+": no spot without a job");
        }
        // The trailer.
        const auto& t=j.at("trailer");
        const json* T=probe.contains("trailer") && probe.at("trailer").is_object()?&probe.at("trailer"):nullptr;
        const bool trailer=T && T->value("class","")=="game_trailer_actor";
        check(t.at("present").get<bool>()==trailer,name+": trailer present as job_probe (class game_trailer_actor)");
        if(T && !trailer) check(!t.at("coupled").get<bool>() && j.at("error").get<std::string>().find("trailer is a ")!=std::string::npos,
                                name+": a unit of another class is no trailer, and the error says so");
        else check(j.at("error")=="",name+": no error ("+j.at("error").get<std::string>()+")");
        if(trailer) {
            check(t.at("coupled")==T->at("is_coupled_trailer"),name+": coupled as job_probe");
            check(t.at("pose_available").get<bool>() && T->at("pose").at("available").get<bool>(),name+": trailer pose");
            const auto p=ros(T->at("pose").at("world_xyz"));
            near(d(t.at("x")),p[0],1e-3,name+" trailer x");near(d(t.at("y")),p[1],1e-3,name+" trailer y");near(d(t.at("z")),p[2],1e-3,name+" trailer z");
            near_angle(d(t.at("yaw")),probe_yaw(T->at("pose").at("forward_xz")),1e-4,name+" trailer yaw");
            const json* last=T->contains("last_trailer")?&T->at("last_trailer"):nullptr;
            check(t.at("chain")==(last?2:1),name+": chain length");
            near(d(t.at("reference_local_z_m")),(last?*last:*T).at("parking_reference_local_z").get<double>(),1e-6,name+" reference local z (last trailer)");
            const auto ref=ros(T->at("parking_reference_xyz"));
            for(int i=0;i<3;++i) near(d(t.at("reference").at(i)),ref[i],2e-3,name+" reference "+std::to_string(i));
            near_angle(d(t.at("reference_yaw")),probe_yaw((last?last->at("pose"):T->at("pose")).at("forward_xz")),1e-4,name+" reference yaw");
            // The game's acceptance as job_probe judges it, recomputed from the core's values.
            for(const auto& [spot,judged]:T->at("to_spots").items()) {
                size_t i=0;while(i<4 && job::spot_names[i]!=spot) ++i;
                const auto& s=j.at("spots").at(i);
                const double distance=std::hypot(t.at("reference").at(0).get<double>()-s.at("x").get<double>(),t.at("reference").at(1).get<double>()-s.at("y").get<double>());
                const double heading=angle_difference(t.at("reference_yaw").get<double>(),s.at("yaw").get<double>());
                near(distance,judged.at("horizontal_m").get<double>(),2e-3,name+" distance to "+spot);
                const bool tilted=std::abs(judged.at("heading_deg").get<double>()-heading*180/std::numbers::pi)<0.2;
                check(tilted,name+" heading to "+spot+" (yaw only, spots and trailer nearly level)");
                check((distance<1.2 && heading<10*std::numbers::pi/180)==judged.at("within_game_thresholds").get<bool>(),name+" acceptance as job_probe for "+spot);
            }
        } else {
            check(t.at("x").is_null() && t.at("reference").is_null() && t.at("chain")==0,name+": no trailer values");
        }
    }
}

// Values a check drops, on modified scenario images.
void dropped_values(const json& schema,const json& fixture) {
    const auto layout=job::Layout::from_schema(schema);
    const auto base=hex(fixture.at("image").at("base"));
    const ImageRange image{base,base+hex(fixture.at("image").at("size"))};
    job::Static scanned;scanned.economy_rva=hex(fixture.at("image").at("economy_rva"));scanned.resolved=true;
    const auto find=[&](const char* name)->const json& {
        for(const auto& s:fixture.at("scenarios")) if(s.at("name")==name) return s;
        throw std::runtime_error(std::string("no scenario ")+name);
    };
    const auto economy_of=[&](const FakeMemory& m){return m.get<uintptr_t>(base+scanned.economy_rva);};
    const auto front_trailer=[&](const FakeMemory& m){
        const auto controller=m.get<uintptr_t>(base+layout.controller_rva);
        return m.get<uintptr_t>(m.get<uintptr_t>(controller+layout.player_actor)+layout.actor_trailer);
    };
    {   // The player's class getter is not `lea rax,[descriptor]; ret`: noted, read on (job_probe describes it so).
        auto m=FakeMemory::from(find("easy_selected").at("regions"));
        const auto player=m.get<uintptr_t>(economy_of(m)+layout.economy_player);
        m.put<uintptr_t>(player,base+0x2000+0x40*5); // the fixture's "broken" vtable
        job::ClassNames classes;
        const auto r=job::read(m,image,layout,&scanned,classes);
        check(r.player && r.job && r.selected==0 && r.classes.player.empty(),"undecoded player class: read on");
        check(r.notes.text().find("player class not decoded: unit class getter not")!=std::string::npos,"undecoded player class noted: "+r.notes.text());
    }
    {   // A decoded class that is another one stops that branch.
        auto m=FakeMemory::from(find("easy_selected").at("regions"));
        const auto player=m.get<uintptr_t>(economy_of(m)+layout.economy_player);
        const auto job_unit=m.get<uintptr_t>(player+layout.player_job);
        m.put<uintptr_t>(job_unit,m.get<uintptr_t>(economy_of(m)));  // the economy's vtable
        job::ClassNames classes;
        const auto r=job::read(m,image,layout,&scanned,classes);
        check(!r.job && r.trailer && r.notes.text().find("current job is a economy, not player_job")!=std::string::npos,"job of another class: "+r.notes.text());
    }
    {   // A looping trailer chain is cut after one step.
        auto m=FakeMemory::from(find("double_medium_selected").at("regions"));
        const auto front=front_trailer(m);const auto rear=m.get<uintptr_t>(front+layout.trailer_slave);
        m.put<uintptr_t>(rear+layout.trailer_slave,front);
        job::ClassNames classes;
        const auto r=job::read(m,image,layout,&scanned,classes);
        check(r.trailer && r.chain==2 && r.reference && r.notes.text().find("trailer chain loops")!=std::string::npos,"looping chain cut: "+r.notes.text());
    }
    {   // An implausible check point offset is dropped, the pose kept.
        auto m=FakeMemory::from(find("easy_selected").at("regions"));
        m.put<float>(front_trailer(m)+layout.trailer_reference,1e9f);
        job::ClassNames classes;
        const auto r=job::read(m,image,layout,&scanned,classes);
        const auto j=job::reading_json(r,1,1);
        check(r.trailer && r.trailer_pose.available && !r.reference && j.at("trailer").at("reference").is_null() &&
              j.at("trailer").at("reference_local_z_m").is_null(),"implausible check point offset dropped");
    }
    {   // A physics backend of another type: no pose, the rest stays.
        auto m=FakeMemory::from(find("job_taken_uncoupled").at("regions"));
        const auto body=m.get<uintptr_t>(front_trailer(m)+layout.vehicle.vehicle_body);
        const auto backend=m.get<uintptr_t>(body+layout.vehicle.body_backend);
        m.put<uintptr_t>(backend,base+0x123450);
        job::ClassNames classes;
        const auto r=job::read(m,image,layout,&scanned,classes);
        check(r.trailer && !r.trailer_pose.available && !r.reference && r.job && r.notes.text().find("physics backend type not supported")!=std::string::npos,
              "unsupported physics backend: "+r.notes.text());
    }
    {   // No scan result yet, an unreadable global, a schema without the section.
        const auto m=FakeMemory::from(find("easy_selected").at("regions"));
        job::ClassNames classes;
        const auto none=job::read(m,image,layout,nullptr,classes);
        check(!none.available && none.error.find("not known yet")!=std::string::npos,"no scan yet: not available");
        job::Static elsewhere=scanned;elsewhere.economy_rva+=0x1000;
        const auto unreadable=job::read(m,image,layout,&elsewhere,classes);
        check(!unreadable.available && unreadable.error=="economy global unreadable","unreadable economy global");
        auto without=schema;without.erase("job_target");
        const auto off=job::Layout::from_schema(without);
        check(!off.usable && off.error=="job_target not in schema","layout without the section");
        const auto r=job::read(m,image,off,&scanned,classes);
        check(!r.available && r.error==off.error,"reading without the section says why");
        auto broken=schema;broken["job_target"]["job_target_placement_offsets"]=json::array({104,136});
        check(!job::Layout::from_schema(broken).usable,"layout with three spot offsets missing refused");
        broken=schema;broken["job_target"]["job_time_upper_limit_offset"]=0x400;
        check(!job::Layout::from_schema(broken).usable,"layout reading past the job block refused");
    }
}

void static_sites(const json& fixture,const char* exe_path) {
    constexpr uintptr_t hint=0x30AA900,base=0x140000000;
    for(const auto& e:fixture.at("executables")) {
        const auto file=unruns(e.at("data"),e.at("size").get<size_t>());
        const auto image=map_image(file);
        const auto s=job::resolve_static(BufferMemory{image,base},base,hint);
        compare_static(s,e.at("probe"),"synthetic "+e.at("name").get<std::string>(),hint);
        check(s.strings[0].size()==1 && s.strings[1].size()==1,"synthetic: one of each string (the X-prefixed one is no C string start)");
    }
    {   // Unreadable headers: the hint, with a note.
        const std::vector<uint8_t> empty(0x100);
        const auto s=job::resolve_static(BufferMemory{empty,base},base,hint);
        check(!s.resolved && s.economy_rva==hint && s.notes.size()==1,"headers unreadable: hint");
    }
    const auto& real=fixture.at("real_exe");
    if(!exe_path || real.is_null()) {std::cout<<"real executable: not given or not in the fixture (skipped)\n";return;}
    std::ifstream in(exe_path,std::ios::binary);
    if(!in) {std::cout<<"real executable: "<<exe_path<<" not found (skipped)\n";return;}
    const std::vector<uint8_t> file((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
    uint32_t pe=0,stamp=0,size_of_image=0;
    if(file.size()>0x400) {std::memcpy(&pe,file.data()+0x3C,4);std::memcpy(&stamp,file.data()+pe+8,4);std::memcpy(&size_of_image,file.data()+pe+24+56,4);}
    const auto& id=real.at("identity");
    if(file.size()!=id.at("size").get<size_t>() || stamp!=id.at("timestamp").get<uint32_t>() || size_of_image!=id.at("size_of_image").get<uint32_t>()) {
        std::cout<<"real executable: another build than the fixture's (skipped; regenerate the fixture to compare)\n";return;
    }
    const auto image=map_image(file);
    const auto start=std::chrono::steady_clock::now();
    const auto s=job::resolve_static(BufferMemory{image,base},base,hint);
    const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    compare_static(s,real.at("probe"),"installed executable",hint);
    check(s.notes.empty(),"installed executable: no notes");
    std::cout<<"real executable: economy global 0x"<<std::hex<<s.economy_rva<<std::dec<<(s.resolved?" (both code sites)":" (hint)")
             <<", "<<s.scanned_bytes<<" bytes scanned in "<<ms<<" ms\n";
}

void yaw(const json& fixture) {
    for(const auto& c:fixture.at("yaw_cases")) {
        const auto q=c.at("q_wxyz");
        near_angle(job::yaw_of({d(q.at(0)),d(q.at(1)),d(q.at(2)),d(q.at(3))}),d(c.at("yaw")),1e-5,"yaw as research/yard_parking/extract Yaw()");
    }
    // Heading h about SCS +Y (the SDK heading in turns is h / 2 pi): ROS yaw h + pi/2, as the relay's
    // trailer pose (2 pi heading + pi/2).
    for(double h:{0.0,0.5,-1.2,2.9,-3.1}) {
        const Quaternion q{std::cos(h/2),0,std::sin(h/2),0};
        near_angle(job::yaw_of(q),h+std::numbers::pi/2,1e-12,"heading "+std::to_string(h));
    }
    const auto y=job::yaw_of({0,0,1,0});  // heading pi: yaw -pi/2, in (-pi, pi]
    near(y,-std::numbers::pi/2,1e-12,"yaw range");
    // A spot in the ROS world: x = SCS X, y = -SCS Z, z = SCS Y.
    Placement p{100.25f,41.5f,200.5f,-35,18,1,0,0,0};
    const auto s=job::spot_from(p);
    check(s.valid && s.stored,"plain spot valid");
    near(s.ros.x,100.25-512*35,1e-9,"spot x");near(s.ros.y,-(200.5+512*18),1e-9,"spot y");near(s.ros.z,41.5,1e-9,"spot z");
    p.y=1e20f;check(!job::spot_from(p).valid,"y = 1e20: no spot");
    p={0,0,0,0,0,1,0,0,0};check(!job::spot_from(p).stored && !job::spot_from(p).valid,"empty placement");
    p={1,2,3,0,0,0,0,0,0};check(!job::spot_from(p).valid,"zero quaternion: no spot");
    p={1,2,3,0,0,std::numeric_limits<float>::quiet_NaN(),0,0,0};check(!job::spot_from(p).valid,"NaN: no spot");
}
}

int main(int argc,char** argv) {
    if(argc<3) {std::cerr<<"usage: job_target_test <fields.json> <job_target_fixture.json> [eurotrucks2.exe]\n";return 2;}
    try {
        const auto schema=load(argv[1]),fixture=load(argv[2]);
        scenarios(schema,fixture);dropped_values(schema,fixture);static_sites(fixture,argc>3?argv[3]:nullptr);yaw(fixture);
    } catch(const std::exception& e) {std::cerr<<"FAILED with exception: "<<e.what()<<"\n";return 1;}
    if(failures) {std::cerr<<failures<<" of "<<checks<<" check(s) failed\n";return 1;}
    std::cout<<"Job target tests passed ("<<checks<<" checks)\n";
    return 0;
}
