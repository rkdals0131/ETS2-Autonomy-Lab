// ot/native/world_read.hpp against a synthetic memory image (no game): AI vehicles with their
// trailer chains, parked vehicles and trailers, traffic lights and barriers, each check dropping only its item, the publish
// caps, the state slot fallback, and the state sizes and JSON costs (printed).
//   world_read_test <ot/schema/1.62.3.3/fields.json>
#include "world_read.hpp"
#include "ipc_layout.hpp"
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <stdexcept>

using namespace ot;
using namespace ot::world;
using json=nlohmann::json;

namespace {
int failures=0;
void check(bool ok,const std::string& what) {if(!ok) {++failures;std::cerr<<"FAILED: "<<what<<"\n";}}

// Sparse address space: regions by start address.
struct FakeMemory {
    std::map<uintptr_t,std::vector<uint8_t>> regions;
    uintptr_t next=0x20000000;
    mutable uint64_t reads=0;
    bool read(uintptr_t a,void* out,size_t n) const {
        ++reads;
        auto it=regions.upper_bound(a);
        if(it==regions.begin()) return false;
        --it;
        if(a<it->first || a+n>it->first+it->second.size()) return false;
        std::memcpy(out,it->second.data()+(a-it->first),n);return true;
    }
    uintptr_t region(uintptr_t at,size_t n) {regions[at].assign(n,0);return at;}
    uintptr_t alloc(size_t n) {const auto a=next;next+=(n+0xFFF)&~size_t(0xFFF);return region(a,n);}
    void write(uintptr_t a,const void* data,size_t n) {
        auto it=regions.upper_bound(a);--it;
        if(a+n>it->first+it->second.size()) throw std::runtime_error("fake write outside its region");
        std::memcpy(it->second.data()+(a-it->first),data,n);
    }
    template<class T> void put(uintptr_t a,const T& v) {write(a,&v,sizeof(T));}
};

constexpr uintptr_t base=0x140000000;
struct World {
    FakeMemory m;ImageRange image{base,base+0x4000000};
    json schema;TrafficLayout tl;SemaphoreLayout sl;
    uintptr_t string_vtable=base+0x2000000,manager=0,controller=0;
    std::map<uint32_t,uintptr_t> vtables;
    explicit World(const json& s):schema(s),tl(TrafficLayout::from_schema(s)),sl(SemaphoreLayout::from_schema(s)) {
        m.region(string_vtable,8);
        manager=m.alloc(0x300);controller=m.alloc(0x700);
        m.region(base+tl.traffic_rva,8);m.put(base+tl.traffic_rva,manager);
        m.region(base+sl.controller_rva,8);m.put(base+sl.controller_rva,controller);
    }
    // A vtable in the image whose slot 1 getter is `mov eax,type; ret`.
    uintptr_t vtable(uint32_t type) {
        if(auto it=vtables.find(type);it!=vtables.end()) return it->second;
        const auto at=base+0x2400000+vtables.size()*0x100;
        m.region(at,0x40);const uintptr_t getter=at+0x20;
        m.put(at+8,getter);
        const uint8_t code[6]{0xB8,uint8_t(type),uint8_t(type>>8),uint8_t(type>>16),uint8_t(type>>24),0xC3};m.write(getter,code,6);
        return vtables[type]=at;
    }
    uintptr_t object(uint32_t type,size_t size) {const auto o=m.alloc(size);m.put(o,vtable(type));return o;}
    void array(uintptr_t at,const std::vector<uintptr_t>& items,size_t stride) {
        uintptr_t data=0;
        if(!items.empty()) {data=m.alloc(items.size()*stride);for(size_t i=0;i<items.size();++i) m.put(data+i*stride,items[i]);}
        struct {uintptr_t first,data;uint64_t size,capacity;} h{0,data,items.size(),items.size()+3};m.put(at,h);
    }
    void name(uintptr_t at,const std::string& text) {
        const auto data=m.alloc(text.size()+1);m.write(data,text.data(),text.size());
        struct {uintptr_t vtable,text;uint32_t size,capacity;} s{string_vtable,data,uint32_t(text.size()),uint32_t(text.size()+8)};m.put(at,s);
    }
    void placement(uintptr_t object,float x,float z,float yaw=0) {
        // Rotation about +Y by yaw: SCS forward -Z turns towards -X for positive yaw.
        Placement p{x,30,z,0,0,std::cos(yaw/2),0,std::sin(yaw/2),0};m.put(object+tl.placement,p);
    }
    uintptr_t physics(float speed,float accel) {const auto p=m.alloc(0x100);m.put(p+tl.speed,speed);m.put(p+tl.accel,accel);return p;}
    uintptr_t vehicle(float x,float z,const std::string& model,const std::string& kind) {
        const auto v=object(tl.vehicle_type,0x600);placement(v,x,z);
        const float box[6]{-1.25f,0,-3,1.25f,3.8f,3};m.put(v+tl.aabb,box);
        m.put(v+tl.physics,physics(10,.5f));name(v+tl.id_name,model);name(v+tl.type_name,kind);
        return v;
    }
    uintptr_t trailer(uintptr_t owner,float x,float z,float length=13.6f) {
        const auto t=object(tl.trailer_type,0x400);placement(t,x,z);
        const float box[6]{-1.3f,.4f,-length+3,1.3f,4,3};m.put(t+tl.aabb,box);
        m.put(t+tl.trailer_physics,physics(9.5f,.25f));m.put(t+tl.owner,owner);
        return t;
    }
    void spawned(const std::vector<uintptr_t>& vehicles) {array(manager+tl.spawned[0],vehicles,16);array(manager+tl.spawned[1],{},16);}
    // A parked object (type 5 or 6) with the live box shape: the origin is not the box centre.
    uintptr_t parked(uint32_t type,float x,float z,float yaw=0) {
        const auto o=object(type,0x100);placement(o,x,z,yaw);
        const float box[6]{-1.08f,.18f,-.92f,1.08f,1.69f,3.87f};m.put(o+tl.aabb,box);
        return o;
    }
    void objects(const std::vector<uintptr_t>& items) {array(manager+tl.objects,items,8);}
};

json load(const char* path) {std::ifstream f(path);if(!f) throw std::runtime_error("cannot open the schema");return json::parse(f);}

void traffic_and_trailers(const json& schema) {
    World w(schema);
    check(w.tl.actors && w.sl.usable,"schema sections parse: "+w.tl.actors_error+w.sl.error);
    const auto car=w.vehicle(10,-20,"traffic.car.a","car");
    const auto truck=w.vehicle(0,-40,"traffic.volvo.fh_2024.gt_4x2","truck_semi");
    const auto first=w.trailer(truck,0,-50),second=w.trailer(first,0,-65,8);
    w.m.put(truck+w.tl.vehicle_trailer,first);w.m.put(first+w.tl.trailer_slave,second);
    // A truck whose trailer box fails its check: the trailer goes, the truck stays.
    const auto bad=w.vehicle(30,-40,"traffic.bad","truck_semi");
    const auto bad_trailer=w.trailer(bad,30,-50);
    const float flat[6]{-1,0,-5,1,0,5};w.m.put(bad_trailer+w.tl.aabb,flat);
    w.m.put(bad+w.tl.vehicle_trailer,bad_trailer);
    // A vehicle whose name is not printable keeps its box, loses its name.
    const auto unnamed=w.vehicle(-30,-40,"bad\x01name","car");
    w.spawned({car,truck,bad,unnamed});
    TypeCache types;TrafficCapture c;
    capture_traffic(w.m,w.image,w.tl,types,c);
    check(c.error.empty(),"traffic available: "+c.error);
    check(c.vehicles.size()==6,"4 vehicles + 2 trailers, got "+std::to_string(c.vehicles.size()));
    const auto find=[&](uintptr_t id)->const TrafficCapture::Vehicle* {for(const auto& v:c.vehicles) if(v.id==id) return &v;return nullptr;};
    check(find(first) && find(first)->towed_by==truck && find(first)->kind.view()=="trailer","first trailer towed by the truck");
    check(find(second) && find(second)->towed_by==first,"second trailer towed by the first");
    check(!find(bad_trailer) && find(bad),"a bad trailer box drops the trailer only");
    check(find(unnamed) && find(unnamed)->model.size==0,"an unprintable name drops the name only");
    check(find(truck)->model.view()=="traffic.volvo.fh_2024.gt_4x2" && find(truck)->kind.view()=="truck_semi","names read");
    check(std::abs(find(first)->accel-.25f)<1e-6 && std::abs(find(truck)->accel-.5f)<1e-6,"accelerations read");
    const auto text=c.notes.text();
    check(text.find("box extents")!=std::string::npos && text.find("printable")!=std::string::npos,"notes name the reasons: "+text);
    const auto j=traffic_json(c);
    check(j.at("available").get<bool>(),"traffic JSON available with notes");
    check(j.at("vehicles").size()==6,"traffic JSON entries");
    for(const auto& v:j.at("vehicles")) if(v.at("id")==first) {
        check(v.at("towed_by")==truck && v.at("model")=="" && v.at("kind")=="trailer","trailer JSON fields");
        check(std::abs(v.at("length_m").get<double>()-13.6)<1e-3,"trailer length");
    }
    // A loop in the chain stops at the repeat.
    w.m.put(second+w.tl.trailer_slave,first);
    capture_traffic(w.m,w.image,w.tl,types,c);
    check(c.notes.text().find("loops")!=std::string::npos && c.vehicles.size()==6,"a trailer loop is cut");
    // The second spawned array's header is not an array (1.62.3.3: +0x118 is a pointer): that array only.
    struct {uintptr_t a,data;uint64_t size,capacity;} bogus{0,w.m.alloc(16),0x1234567890,32};w.m.put(w.manager+w.tl.spawned[1],bogus);
    capture_traffic(w.m,w.image,w.tl,types,c);
    check(c.error.empty() && c.vehicles.size()==6 && c.notes.text().find("spawned array 2 header implausible")!=std::string::npos,"a bad array header drops that array only");
    w.m.put(w.manager+w.tl.spawned[0],bogus);
    capture_traffic(w.m,w.image,w.tl,types,c);
    check(!c.error.empty(),"no readable spawned array: unavailable");
    // Without traffic_actors in the schema: boxes only, said once.
    auto old=schema;old.erase("traffic_actors");
    const auto ol=TrafficLayout::from_schema(old);
    World w2(schema);w2.spawned({w2.vehicle(0,0,"x","y")});
    capture_traffic(w2.m,w2.image,ol,types,c);
    check(c.vehicles.size()==1 && !c.notes.empty(),"older schema: vehicles without trailers");
}

// Parked vehicles and trailers from the traffic object array next to the AI vehicles.
void parked_objects(const json& schema) {
    World w(schema);
    check(w.tl.parked && w.tl.parked_vehicle_type==5 && w.tl.parked_trailer_type==6 && w.tl.objects==0x1E8,"parked keys parse: "+w.tl.parked_error);
    const auto car=w.vehicle(0,-50,"traffic.car.a","car");
    const auto truck=w.vehicle(0,-80,"traffic.volvo.fh_2024.gt_4x2","truck_semi");
    const auto towed=w.trailer(truck,0,-90);w.m.put(truck+w.tl.vehicle_trailer,towed);
    w.spawned({car,truck});
    const auto parked_car=w.parked(5,10,-20),parked_trailer=w.parked(6,-20,-30);
    // A broken placement (NaN), a zero quaternion and a flat box: each dropped with its reason.
    const auto nan_parked=w.parked(5,15,-15);w.m.put(nan_parked+w.tl.placement,std::numeric_limits<float>::quiet_NaN());
    const auto zero_q=w.parked(5,16,-15);{Placement p{16,30,-15,0,0,0,0,0,0};w.m.put(zero_q+w.tl.placement,p);}
    const auto flat=w.parked(6,17,-15);{const float b[6]{-1,0,-5,1,0,5};w.m.put(flat+w.tl.aabb,b);}
    const auto far_cell=w.parked(5,18,-15);{Placement p{18,30,-15,2000,0,1,0,0,0};w.m.put(far_cell+w.tl.placement,p);}
    // A semaphore actor, an object of an unknown vtable (outside the image), the AI car again and
    // the parked car twice: skipped, noted, skipped, one entry.
    const auto semaphore=w.object(7,0x200);w.placement(semaphore,5,0);
    const auto stray=w.m.alloc(0x100);w.m.put(stray,uintptr_t(0x12345678));
    w.objects({parked_car,semaphore,nan_parked,zero_q,flat,far_cell,parked_trailer,stray,car,parked_car,0});
    TypeCache types;TrafficCapture c;
    capture_traffic(w.m,w.image,w.tl,types,c);
    c.ego=Vec3{0,30,0};  // set after the capture, as vehicle.cpp does
    check(c.error.empty(),"traffic with parked available: "+c.error);
    check(c.vehicles.size()==5,"car, truck, trailer, parked car, parked trailer; got "+std::to_string(c.vehicles.size()));
    const auto find=[&](uintptr_t id)->const TrafficCapture::Vehicle* {for(const auto& v:c.vehicles) if(v.id==id) return &v;return nullptr;};
    check(find(parked_car) && find(parked_car)->kind.view()=="parked_vehicle" && find(parked_car)->model.size==0 &&
          find(parked_car)->speed==0 && find(parked_car)->accel==0 && find(parked_car)->towed_by==0 && !find(parked_car)->trailer,"parked vehicle fields");
    check(find(parked_trailer) && find(parked_trailer)->kind.view()=="parked_trailer","parked trailer kind");
    check(!find(nan_parked) && !find(zero_q) && !find(flat) && !find(far_cell) && !find(semaphore) && !find(stray),"bad and other objects dropped");
    check(find(towed) && find(towed)->towed_by==truck,"AI trailer chain unchanged");
    const auto text=c.notes.text();
    for(const char* reason:{"parked object failed its check (dropped) (4)","placement not finite","placement quaternion norm not 1","box extents outside 0.2-40 m",
                            "placement out of map range","traffic object type getter not decoded (dropped)"})
        check(text.find(reason)!=std::string::npos,std::string("note names: ")+reason+" in: "+text);
    const auto j=traffic_json(c);
    check(j.at("available").get<bool>() && j.at("vehicles").size()==5,"JSON with parked entries");
    // Nearest first across both sources: parked car 22.4 m, parked trailer 36.1 m, car 50 m, truck+trailer 80 m.
    std::vector<uint64_t> order;for(const auto& v:j.at("vehicles")) order.push_back(v.at("id"));
    check(order==std::vector<uint64_t>({parked_car,parked_trailer,car,truck,towed}),"nearest first across AI and parked");
    for(const auto& v:j.at("vehicles")) if(v.at("id")==parked_car) {
        std::cout<<"parked vehicle JSON entry: "<<v.dump()<<" ("<<v.dump().size()+1<<" bytes)\n";
        // Box centre in the object frame (0, 0.935, 1.475) moved by the placement (10, 30, -20), yaw 0.
        check(std::abs(v.at("x").get<double>()-10)<1e-3 && std::abs(v.at("y").get<double>()-18.525)<1e-3 && std::abs(v.at("z").get<double>()-30.935)<1e-3,"parked box centre in ROS");
        check(std::abs(v.at("length_m").get<double>()-4.79)<1e-3 && std::abs(v.at("width_m").get<double>()-2.16)<1e-3 && std::abs(v.at("height_m").get<double>()-1.51)<1e-3,"parked box size");
        check(v.at("speed_mps")==0.0 && v.at("accel_mps2")==0.0 && v.at("towed_by")==0 && v.at("model")=="" && v.at("kind")=="parked_vehicle","parked JSON fields");
    }
    // A bad object array header drops the parked entries only.
    struct {uintptr_t a,data;uint64_t size,capacity;} bogus{0,w.m.alloc(16),0x1234567890,32};w.m.put(w.manager+w.tl.objects,bogus);
    capture_traffic(w.m,w.image,w.tl,types,c);
    check(c.error.empty() && c.vehicles.size()==3 && c.notes.text().find("traffic object array header implausible (parked dropped)")!=std::string::npos,"bad object array header: AI remain");
    // A schema without the parked keys: AI traffic as before, said once.
    auto old=schema;old["traffic_actors"].erase("parked_vehicle_type");
    const auto ol=TrafficLayout::from_schema(old);
    check(ol.actors && !ol.parked && !ol.parked_error.empty(),"missing parked key: AI part still parses");
    w.objects({parked_car});
    capture_traffic(w.m,w.image,ol,types,c);
    check(c.vehicles.size()==3 && c.notes.text().find("parked vehicles not read")!=std::string::npos,"missing parked key: no parked, a note");
    // The 256 cap keeps the nearest across both sources: 150 AI vehicles at 1, 3, 5 ... m and
    // 150 parked at 2, 4, 6 ... m -> 128 of each (up to 256 m), 44 dropped.
    World many(schema);
    std::vector<uintptr_t> ai,objects;
    for(int i=0;i<150;++i) {ai.push_back(many.vehicle(0,-float(2*i+1),"m","car"));objects.push_back(many.parked(i%2?6:5,float(2*i+2),0));}
    many.spawned(ai);many.objects(objects);
    TypeCache many_types;  // the fake vtables of another World sit at the same addresses
    TrafficCapture cap;capture_traffic(many.m,many.image,many.tl,many_types,cap);cap.ego=Vec3{0,30,0};
    check(cap.error.empty() && cap.vehicles.size()==300,"300 captured, got "+std::to_string(cap.vehicles.size())+" "+cap.notes.text());
    const auto capped=traffic_json(cap);
    size_t moving=0,still=0;
    for(const auto& v:capped.at("vehicles")) (v.at("kind").get<std::string>().rfind("parked_",0)==0?still:moving)++;
    check(capped.at("vehicles").size()==traffic_publish_limit && moving==128 && still==128,"cap: 128 AI + 128 parked, got "+std::to_string(moving)+" + "+std::to_string(still));
    check(capped.value("error","").find("44 farthest traffic entries over the publish limit of 256 dropped")!=std::string::npos,"cap says how many: "+capped.value("error",""));
}

void semaphores(const json& schema) {
    World w(schema);const auto& L=w.sl;
    const auto rule=[&](uint32_t state,float remaining) {
        const auto r=w.object(L.light_type,0x100);

        w.m.put(r+L.light_state,state);w.m.put(r+L.light_remaining,remaining);
        const uint64_t plan[4]{16000000,3000000,24000000,0};w.m.put(r+L.light_plan,plan);
        w.m.put(r+L.light_cycle,uint64_t{43000000});w.m.put(r+L.light_offset,uint64_t{22000000});
        w.m.put(r+L.sleep_from,uint32_t{1410});w.m.put(r+L.sleep_to,uint32_t{270});
        return r;
    };
    const auto actor=[&](uintptr_t r,float x,float z,uint8_t gate=4) {
        const auto a=w.object(L.semaphore_type,0x200);w.placement(a,x,z);w.m.put(a+L.actor_rule,r);w.m.put(a+L.gate_state,gate);return a;
    };
    const auto near_light=actor(rule(8,5.9f),10,0),far_light=actor(rule(2,20),100,0),broken=actor(rule(3,1),5,0);
    const auto barrier=actor(0,300,0,1);
    // Prefab with entries in the game's order: numbers 1, 0, 3 (not the index).
    const auto prefab=w.m.alloc(0x60);w.m.put(prefab+L.item_type,uint8_t(L.prefab_item_type));w.m.put(prefab+L.item_uid,uint64_t{0x057be2c3c76b0001});
    const auto segment=w.m.alloc(0xA0);w.m.put(prefab+L.prefab_segment,segment);
    const auto entries=w.m.alloc(3*16);
    const uintptr_t list[3]{far_light,near_light,broken};const uint32_t numbers[3]{1,0,3},raw[3]{4,3,3};
    for(int i=0;i<3;++i) {w.m.put(entries+i*16,numbers[i]);w.m.put(entries+i*16+4,raw[i]);w.m.put(entries+i*16+L.instance_actor,list[i]);}
    struct {uintptr_t f,d;uint64_t s,c;} h{0,entries,3,4};w.m.put(segment+L.segment_semaphores,h);
    const auto road=w.m.alloc(0x60);w.m.put(road+L.item_type,uint8_t(2));
    w.array(w.controller+L.nearby_items,{road,prefab},8);
    // The barrier only in the traffic object array; the near_light light is in both (one entry).
    w.array(w.manager+L.traffic_objects,{barrier,near_light,w.object(5,0x100)},8);
    SemaphoreReader reader;TypeCache types;SemaphoreCapture c;
    const Vec3 ego{0,30,0};
    reader.capture(w.m,w.image,L,types,ego,c);
    check(c.error.empty(),"semaphores available: "+c.error);
    check(c.items.size()==3,"near_light, far_light and the barrier (the bad state dropped), got "+std::to_string(c.items.size()));
    if(c.items.size()==3) {
        check(c.items[0].actor==near_light && c.items[1].actor==far_light && c.items[2].actor==barrier,"nearest first");
        check(c.items[0].number==0 && c.items[1].number==1 && c.items[0].type_raw==3 && c.items[1].type_raw==4,"number and raw word from the entry");
        check(c.items[0].prefab_uid==0x057be2c3c76b0001 && c.items[2].prefab_uid==0,"prefab uid; 0 without a prefab");
        check(c.items[0].kind==semaphore_light && c.items[0].state==8 && std::abs(c.items[0].remaining-5.9f)<1e-6,"light state and time");
        check(c.items[0].plan_s[0]==16 && c.items[0].plan_s[1]==3 && c.items[0].plan_s[2]==24 && c.items[0].cycle_s==43 && c.items[0].offset_s==22,"plan in seconds");
        check(c.items[0].sleep_from==1410 && c.items[0].sleep_to==270,"sleep window");
        check(c.items[2].kind==semaphore_gate && c.items[2].state==1,"barrier state");
    }
    check(c.notes.text().find("outside 0/1/2/4/8/32")!=std::string::npos,"the bad light state is named: "+c.notes.text());
    std::cout<<"semaphore frame: "<<c.reads<<" guarded reads (2 nearby items, 1 prefab, 3 traffic objects, 4 semaphores; type cache warm after the first frame)\n";
    reader.capture(w.m,w.image,L,types,ego,c);
    std::cout<<"semaphore frame, warm type cache: "<<c.reads<<" guarded reads\n";
    const auto j=semaphores_json(c);
    check(j.at("items").size()==3 && j.at("items")[2].at("time_remaining_s").is_null() && j.at("items")[2].at("sleep_from_min")==-1,"barrier JSON: null times, -1 sleep");
    check(j.at("items")[0].at("green_s")==16.0 && j.at("items")[0].at("x")==10.0 && j.at("items")[0].at("y")==-0.0,"light JSON: plan and ROS position");
    // A bad nearby header drops the prefab source only.
    struct {uintptr_t f,d;uint64_t s,c;} bogus{0,0x1234,50,10};w.m.put(w.controller+L.nearby_items,bogus);
    reader.capture(w.m,w.image,L,types,ego,c);
    check(c.items.size()==2 && c.notes.text().find("nearby map item array header implausible")!=std::string::npos,"bad nearby header: object-array semaphores remain");
    // The publish limit keeps the nearest.
    auto limited=L;limited.publish_limit=1;
    w.array(w.controller+L.nearby_items,{prefab},8);
    reader.capture(w.m,w.image,limited,types,ego,c);
    check(c.items.size()==1 && c.items[0].actor==near_light,"publish limit keeps the nearest");
}

TrafficCapture::Vehicle entry(uintptr_t id,float x,float z,bool trailer,uintptr_t towed) {
    TrafficCapture::Vehicle v;v.id=id;v.p={x,30,z,0,0,1,0,0,0};
    const float b[6]{-1.25f,0,-3,1.25f,3.8f,3};std::copy(b,b+6,v.bounds);v.speed=12.345678f;v.accel=-.4567f;
    v.trailer=trailer;v.towed_by=towed;
    const std::string model=trailer?"":"traffic.volvo.fh_2024.gt_4x2",kind=trailer?"trailer":"truck_semi";
    std::memcpy(v.model.text,model.data(),model.size());v.model.size=uint8_t(model.size());
    std::memcpy(v.kind.text,kind.data(),kind.size());v.kind.size=uint8_t(kind.size());
    return v;
}

void publish_cap() {
    TrafficCapture c;c.captured=true;c.ego=Vec3{0,30,0};
    // Farther combination first in the capture: truck 1 at 100 m with a trailer, car 3 at 10 m,
    // truck 4 at 50 m with two trailers.
    c.vehicles={entry(1,0,-100,false,0),entry(2,0,-115,true,1),entry(3,0,-10,false,0),
                entry(4,0,-50,false,0),entry(5,0,-65,true,4),entry(6,0,-75,true,5)};
    const auto j=traffic_json(c,4);
    std::vector<uint64_t> ids;for(const auto& v:j.at("vehicles")) ids.push_back(v.at("id"));
    check(ids==std::vector<uint64_t>({3,4,5,6}),"cap: nearest combinations, trailers with their tractor");
    check(j.at("available").get<bool>() && j.value("error","").find("2 farthest traffic entries over the publish limit of 4 dropped")!=std::string::npos,"cap says how many: "+j.value("error",""));
    const auto all=traffic_json(c,10);
    check(all.at("vehicles").size()==6 && !all.contains("error"),"under the cap: everything, no error");
}

// A frame-end state like the core's: every schema SDK channel, 10 truck and 8 trailer wheels,
// drive status, ego physics, drivetrain, 7 mirrors. Values from floats print at full width.
json base_state(const json& schema) {
    json sdk=json::object();uint64_t n=0;
    const auto value=[&](const std::string& type)->json {
        const double f=double(float(1.2345678+n*0.731));++n;
        if(type=="dplacement") return {{"position_m",{f*1000,f,-f*1000}},{"euler_rotations",{f/7,f/70,f/700}}};
        if(type=="fvector") return {f,-f,f/3};
        if(type=="bool") return n%2==0;
        if(type=="s32" || type=="u32") return int(n);
        return f;
    };
    for(const auto& field:schema.at("sdk_fields")) sdk[field.at("name").get<std::string>()]={{"available",true},{"observed_frame",123456},{"value",value(field.at("type"))}};
    // The second to tenth trailer (core 0.68.0), all present: the widest case.
    for(const auto& field:schema.value("sdk_extra_trailer_fields",json::array()))
        sdk[field.at("name").get<std::string>()]={{"available",true},{"observed_frame",123456},{"value",value(field.at("type"))}};
    for(int i=0;i<10;++i) for(const auto& field:schema.at("sdk_wheel_fields"))
        sdk[field.at("name").get<std::string>()+"["+std::to_string(i)+"]"]={{"available",true},{"observed_frame",123456},{"value",value(field.at("type"))}};
    for(int i=0;i<8;++i) for(const auto& field:schema.at("sdk_trailer_wheel_fields"))
        sdk[field.at("name").get<std::string>()+"["+std::to_string(i)+"]"]={{"available",true},{"observed_frame",123456},{"value",value(field.at("type"))}};
    json drive={{"available",true},{"permitted",true},{"profile_supported",true},{"armed",true},{"active",true},{"reason","command"},
        {"owner","drive_speed-0123456789abcdef"},{"epoch",12},{"sequence",123456},{"deadline_ms",1234567890},{"command_window_ms",200},
        {"steering",double(float(.1234567))},{"throttle",double(float(.2345678))},{"brake",0.0},{"manual_steering",0.0},{"manual_throttle",0.0},
        {"manual_brake",0.0},{"error",""},{"axes",7},{"independent_axes",true},{"auxiliary_brakes",true},{"retarder",2},{"engine_brake",false},{"turn_signals",true},
        {"activate",true},{"controls",1048575}};
    json mirrors=json::array();
    for(int i=0;i<7;++i) {
        std::vector<double> projection;for(int k=0;k<16;++k) projection.push_back(double(float(.987654321*(k+1)/(i+1))));
        mirrors.push_back({{"index",i},{"available",true},{"pose",{{"position_m",{double(float(-12345.6789)),double(float(34.5678)),double(float(98765.4321))}},
            {"quaternion_wxyz",{double(float(.70710677)),double(float(.001234)),double(float(.70710677)),double(float(-.002345))}},{"coordinate_space","unknown"}}},
            {"projection",projection}});
    }
    std::vector<double> torques(10,double(float(1234.5678)));
    json engine={{"available",true},{"phase","sdk_frame_end_before_render_preparation"},
        {"vehicle",{{"available",true},{"pose_physics",{{"position_m",{-29955.10263134,32.890625123,35821.77288812}},{"quaternion_wxyz",{.70091123456,0.001,.71325123,0.0002}},
            {"coordinate_space","world"}}},{"mass_center_local_m",{0.1234567,1.2345678,-2.3456789}},{"origin_shift",{0.0,1.2345678,0.0}},
            {"phase","sdk_frame_end"},{"source","physx_body_with_scs_origin_shift"}}},
        {"drivetrain",{{"available",true},{"phase","sdk_frame_end"},{"source","vehicle_physics_memory"},{"engine_speed_radps",double(float(141.23456))},
            {"output_shaft_speed_radps",double(float(20.123456))},{"engine_torque_nm",double(float(1523.4567))},{"output_torque_nm",double(float(9012.3456))},
            {"gear_ratio",double(float(6.912345))},{"clutch",double(float(.9876543))},{"retarder_level",double(float(.3456789))},{"engine_brake",double(float(.2345678))},
            {"wheel_brake_torque_nm",torques},{"trailer_wheel_brake_torque_nm",std::vector<double>(6,double(float(345.6789)))}}},
        {"mirrors",mirrors}};
    return {{"frame_id",1234567},{"truck_generation",3},{"configs_revision",123456},{"phase","sdk_frame_end"},{"render_frame_id",nullptr},{"render_coherent",false},{"paused",false},
        {"render_time_us",123456789012},{"simulation_time_us",123456789012},{"paused_simulation_time_us",123456789012},{"timer_flags",0},
        {"tier",1},{"sdk",sdk},{"drive",drive},{"engine",engine}};
}

SemaphoreCapture::Item light(int i) {
    SemaphoreCapture::Item s;s.prefab_uid=0x057be2c3c76b0001+i;s.number=i%4;s.type_raw=3;s.kind=semaphore_light;
    s.p={float(-259.10263+i),32.890625f,float(493.77289-i),-58,69,-.70091f,0,-.71325f,0};s.state=8;s.remaining=5.899491f;
    s.plan_s[0]=16;s.plan_s[1]=3;s.plan_s[2]=24;s.plan_s[3]=0;s.cycle_s=43;s.offset_s=22;s.sleep_from=1410;s.sleep_to=270;
    return s;
}

double ms_per(const std::function<void()>& f,int n=40) {
    f();
    const auto t0=std::chrono::steady_clock::now();
    for(int i=0;i<n;++i) f();
    return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/n;
}

void sizes(const json& schema) {
    const auto base=base_state(schema);
    const auto base_bytes=base.dump().size();
    std::cout<<"base state (SDK, 10+8 wheels, drive, ego, drivetrain, 7 mirrors): "<<base_bytes<<" bytes\n";
    check(base_bytes<=max_base_state_bytes,"base state within max_base_state_bytes");
    // Realistic: 150 vehicles, 30 of them semis with a trailer, 64 lights.
    TrafficCapture traffic;traffic.captured=true;traffic.ego=Vec3{-29955,32,35821};
    uintptr_t id=0x16609d70f60;
    for(int i=0;i<150;++i) {
        auto v=entry(id,float(-200+i*2.7),float(400-i*1.3),false,0);v.p.cx=-58;v.p.cz=69;traffic.vehicles.push_back(v);
        if(i<30) {auto t=entry(id+0x1000,float(-200+i*2.7),float(390-i*1.3),true,id);t.p.cx=-58;t.p.cz=69;traffic.vehicles.push_back(t);}
        id+=0x2000;
    }
    SemaphoreCapture lights;lights.captured=true;for(int i=0;i<64;++i) lights.items.push_back(light(i));
    auto state=base;state["engine"]["traffic"]=traffic_json(traffic);state["engine"]["semaphores"]=semaphores_json(lights);
    std::string text;
    const auto dump_ms=ms_per([&]{text=state.dump();});
    const auto parse_ms=ms_per([&]{auto parsed=json::parse(text);(void)parsed;});
    const auto traffic_ms=ms_per([&]{auto j=traffic_json(traffic);(void)j;});
    std::cout<<"150 vehicles + 30 trailers + 64 lights: "<<text.size()<<" bytes (traffic "<<state["engine"]["traffic"].dump().size()
             <<", semaphores "<<state["engine"]["semaphores"].dump().size()<<"); dump "<<dump_ms<<" ms, parse "<<parse_ms<<" ms, traffic_json "<<traffic_ms<<" ms\n";
    // Unrounded (as before 0.65.0: 17 significant digits, no names) for comparison.
    {
        json before=base;json list=json::array();
        for(const auto& v:traffic.vehicles) {
            const double f=double(float(v.p.x)+0.1f);
            list.push_back({{"id",v.id},{"x",f*123.456789},{"y",-f*98.7654321},{"yaw",double(float(1.2345678))},{"speed_mps",double(v.speed)},
                {"length_m",double(float(5.999999))},{"width_m",double(float(2.4999998))},{"z",double(float(33.123456))},{"height_m",double(float(3.8000001))}});
        }
        before["engine"]["traffic"]={{"available",true},{"phase","sdk_frame_end"},{"vehicles",list}};
        std::cout<<"same 180 boxes as before 0.65.0 (full precision, no new fields, no lights): "<<before.dump().size()<<" bytes\n";
    }
    // Worst case the caps allow: 256 entries and 64 semaphores at their widest.
    TrafficCapture wide;wide.captured=true;
    for(int i=0;i<300;++i) {
        auto v=entry(UINT64_MAX-i,-3.4e38f,3.4e38f,false,0);
        v.p.x=-4095.9999f;v.p.z=-4095.9999f;v.p.y=-4095.9999f;v.p.cx=-1024;v.p.cz=-1024;
        v.p.w=-.31234567f;v.p.qx=-.31234567f;v.p.qy=-.81234567f;v.p.qz=-.31234567f;
        const float b[6]{-39.123456f,-39.123456f,-39.123456f,.876543f,.876543f,.876543f};std::copy(b,b+6,v.bounds);
        v.speed=-3.4e38f;v.accel=-29.123456f;v.towed_by=UINT64_MAX;
        std::memset(v.model.text,'"',63);v.model.size=63;std::memset(v.kind.text,'\\',63);v.kind.size=63;
        wide.vehicles.push_back(v);
    }
    const auto wide_json=traffic_json(wide);
    size_t entry_max=0;for(const auto& v:wide_json.at("vehicles")) entry_max=std::max(entry_max,v.dump().size()+1);
    std::cout<<"widest traffic entry: "<<entry_max<<" bytes\n";
    check(entry_max<=max_traffic_entry_bytes,"widest traffic entry within max_traffic_entry_bytes");
    // Parked entries (0.66.0): the same keys, empty model, 14-character kind, speed and
    // acceleration 0, no tow link; widest and a live-like one.
    {
        TrafficCapture parked;parked.captured=true;
        auto v=wide.vehicles[0];v.speed=0;v.accel=0;v.towed_by=0;v.model=Name{};v.kind=Name{};
        std::memcpy(v.kind.text,"parked_trailer",14);v.kind.size=14;parked.vehicles.push_back(v);
        TrafficCapture::Vehicle live;live.id=0x16609d59f08;live.p={-115.8f,2.7f,-222.8f,9,-34,.70710677f,0,.70710677f,0};
        const float b[6]{-1.08f,.18f,-.92f,1.08f,1.69f,3.87f};std::copy(b,b+6,live.bounds);live.speed=0;live.accel=0;
        std::memcpy(live.kind.text,"parked_vehicle",14);live.kind.size=14;parked.vehicles.push_back(live);
        const auto pj=traffic_json(parked);
        const auto widest=pj.at("vehicles")[0].dump().size()+1,typical=pj.at("vehicles")[1].dump().size()+1;
        std::cout<<"widest parked entry: "<<widest<<" bytes; live-like parked entry: "<<typical<<" bytes\n";
        check(widest<=max_traffic_entry_bytes && widest<=entry_max,"parked entry within max_traffic_entry_bytes and not wider than the widest AI entry");
    }
    check(wide_json.at("vehicles").size()==traffic_publish_limit,"traffic cap at traffic_publish_limit");
    SemaphoreCapture wide_lights;wide_lights.captured=true;
    for(int i=0;i<64;++i) {
        auto s=light(i);s.prefab_uid=UINT64_MAX;s.number=UINT32_MAX;s.type_raw=UINT32_MAX;
        s.p={-4095.9999f,-4095.9999f,-4095.9999f,-1024,-1024,-.5123456f,-.5123456f,-.4876543f,-.4876543f};s.state=32;s.remaining=3599.1234f;
        for(auto& t:s.plan_s) t=3599.123456;s.cycle_s=3599.123456;s.offset_s=3599.123456;s.sleep_from=1440;s.sleep_to=1440;
        wide_lights.items.push_back(s);
    }
    const auto lights_json=semaphores_json(wide_lights);
    size_t light_max=0;for(const auto& s:lights_json.at("items")) light_max=std::max(light_max,s.dump().size()+1);
    std::cout<<"widest semaphore entry: "<<light_max<<" bytes\n";
    check(light_max<=max_semaphore_bytes,"widest semaphore within max_semaphore_bytes");
    auto worst=base;worst["engine"]["traffic"]=wide_json;worst["engine"]["semaphores"]=lights_json;
    std::string worst_text;
    const auto worst_dump=ms_per([&]{worst_text=worst.dump();},10);
    const auto worst_parse=ms_per([&]{auto parsed=json::parse(worst_text);(void)parsed;},10);
    std::cout<<"capped worst case (256 widest entries + 64 widest semaphores): "<<worst_text.size()<<" bytes of a "<<slot_bytes
             <<"-byte slot; dump "<<worst_dump<<" ms, parse "<<worst_parse<<" ms\n";
    check(worst_text.size()<=slot_bytes,"capped worst case fits the slot");
    check(traffic_publish_limit*max_traffic_entry_bytes+64*max_semaphore_bytes+max_base_state_bytes<=slot_bytes,"budget arithmetic within the slot");
    // 256 realistic entries (the cap in a crowded scene).
    TrafficCapture crowded;crowded.captured=true;crowded.ego=traffic.ego;
    for(int i=0;i<256;++i) {auto v=entry(id+i*0x2000,float(-200+i*1.7),float(400-i*.9),i%5==1,i%5==1?id+(i-1)*0x2000:0);v.p.cx=-58;v.p.cz=69;crowded.vehicles.push_back(v);}
    auto busy=base;busy["engine"]["traffic"]=traffic_json(crowded);busy["engine"]["semaphores"]=semaphores_json(lights);
    std::string busy_text;
    const auto busy_dump=ms_per([&]{busy_text=busy.dump();});
    const auto busy_parse=ms_per([&]{auto parsed=json::parse(busy_text);(void)parsed;});
    std::cout<<"capped realistic (256 entries + 64 lights): "<<busy_text.size()<<" bytes; dump "<<busy_dump<<" ms, parse "<<busy_parse<<" ms\n";
    std::cout<<"base state alone: dump "<<ms_per([&]{auto t=base.dump();(void)t;})<<" ms, parse "<<ms_per([&,t=base.dump()]{auto p=json::parse(t);(void)p;})<<" ms\n";
}

void fallback(const json& schema) {
    auto state=base_state(schema);
    TrafficCapture traffic;traffic.captured=true;for(int i=0;i<50;++i) traffic.vehicles.push_back(entry(i+1,float(i),0,false,0));
    SemaphoreCapture lights;lights.captured=true;for(int i=0;i<10;++i) lights.items.push_back(light(i));
    state["engine"]["traffic"]=traffic_json(traffic);state["engine"]["semaphores"]=semaphores_json(lights);
    const auto full=state.dump().size();
    auto fits=state;
    auto r=fit_state(fits,full);
    check(!r.fallback && r.text.size()==full,"a state within the slot goes out as built");
    const auto limit=full-1000;
    r=fit_state(state,limit);
    check(r.fallback,"over the slot: the fallback ran once");
    const auto out=json::parse(r.text);
    check(out.at("engine").at("traffic").at("vehicles").empty() && out.at("engine").at("semaphores").at("items").empty(),"fallback empties the optional lists");
    check(out.at("engine").at("traffic").at("error").get<std::string>().find("state slot full")!=std::string::npos &&
          out.at("engine").at("semaphores").at("error").get<std::string>().find("state slot full")!=std::string::npos,"fallback says so in both errors");
    check(out.at("sdk").size()==state.at("sdk").size() && out.at("engine").at("vehicle").at("available").get<bool>() && out.contains("drive"),"SDK and ego part always out");
    check(r.text.size()<=limit,"fallback fits");
}
}

int main(int argc,char** argv) {
    if(argc<2) {std::cerr<<"usage: world_read_test <fields.json>\n";return 2;}
    try {
        const auto schema=load(argv[1]);
        traffic_and_trailers(schema);parked_objects(schema);semaphores(schema);publish_cap();sizes(schema);fallback(schema);
    } catch(const std::exception& e) {std::cerr<<"FAILED with exception: "<<e.what()<<"\n";return 1;}
    if(failures) {std::cerr<<failures<<" check(s) failed\n";return 1;}
    std::cout<<"World read tests passed\n";
    return 0;
}
