#include "ot.hpp"
#include "../include/geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace ot {
namespace {
using Vec = std::array<double,3>;
using Quat = std::array<double,4>; // wxyz
struct PxPose { float x,y,z,w,px,py,pz; };
struct CellPosition { float x,y,z; int16_t cx,cz; };
static_assert(sizeof(PxPose)==28 && sizeof(CellPosition)==16);
Vec add(Vec a,Vec b) {return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
Vec negate(Vec a) {return {-a[0],-a[1],-a[2]};}
Vec cross(Vec a,Vec b) {return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
bool decode(const PxPose& p,Quat& q,Vec& position) {
    q={p.w,p.x,p.y,p.z};position={p.px,p.py,p.pz};
    double norm=0;
    for(auto x:q) {if(!std::isfinite(x)) return false;norm+=x*x;}
    for(auto x:position) if(!std::isfinite(x)) return false;
    if(norm==0) return false;
    for(auto& x:q) x/=std::sqrt(norm);
    return true;
}
}

namespace {
struct ProcessMemory {
    bool read(uintptr_t address,void* data,size_t size) const {return copy_memory(address,data,size);}
};
ImageRange executable_image() {
    const auto base=reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr));
    const auto* dos=reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    const auto* nt=reinterpret_cast<const IMAGE_NT_HEADERS64*>(base+dos->e_lfanew);
    return {base,base+nt->OptionalHeader.SizeOfImage};
}
}
WorldReader::WorldReader(const json& schema):traffic(world::TrafficLayout::from_schema(schema)),
    semaphores(world::SemaphoreLayout::from_schema(schema)),intent(world::IntentLayout::from_schema(schema)),
    blinkers(world::BlinkerLayout::from_schema(schema)),junctions(world::JunctionLayout::from_schema(schema)),image(executable_image()) {}
// vehicle: engine.vehicle (read_vehicle_physics); its world position ranks traffic and semaphores.
static std::optional<Vec3> ego_position(const json& vehicle) {
    if(!vehicle.is_object() || !vehicle.value("available",false)) return std::nullopt;
    return vehicle.at("pose_physics").at("position_m").get<Vec3>();
}
void capture_world_traffic(WorldReader& reader,const json& vehicle,TrafficCapture& capture,uint64_t* intent_ticks,uint64_t* slot_ticks) {
    world::capture_traffic(ProcessMemory{},reader.image,reader.traffic,reader.types,capture);
    capture.ego=ego_position(vehicle);
    // AI intent of the nearest AI vehicles (0.69.0): same frame end, same thread.
    if(!capture.error.empty()) return;
    const auto start=qpc_now();
    reader.intent_reader.capture(ProcessMemory{},reader.image,reader.intent,reader.types,capture);
    const auto intent_end=qpc_now();
    if(intent_ticks) *intent_ticks=intent_end-start;
    // AI turn signals and the junction conflict slots (0.72.0, docs/41 E6/E7): the slots start
    // from the rules the intent walk just read, in the same frame.
    world::capture_blinkers(ProcessMemory{},reader.image,reader.blinkers,capture);
    reader.intent_reader.capture_junctions(ProcessMemory{},reader.image,reader.intent,reader.junctions,reader.types,capture);
    if(slot_ticks) *slot_ticks=qpc_now()-intent_end;
}
void capture_semaphores(WorldReader& reader,const json& vehicle,SemaphoreCapture& capture) {
    reader.semaphore_reader.capture(ProcessMemory{},reader.image,reader.semaphores,reader.types,ego_position(vehicle),capture);
}
json read_world_traffic(const json& schema) {
    // The pipe thread: a reader of its own (the frame-end reader belongs to the game thread).
    // No AI intent here: its list walk belongs to the frame end, not to a thread racing the game.
    WorldReader reader(schema);TrafficCapture capture;
    world::capture_traffic(ProcessMemory{},reader.image,reader.traffic,reader.types,capture);
    return traffic_json(capture);
}

// Driveline and brake values a truck's CAN bus carries (J1939 EEC1 engine speed and actual
// torque, ETC1 output shaft speed, ERC1 retarder and engine brake, EBC wheel brakes) that
// the SDK does not publish. Found by correlating the vehicle's memory with SDK channels and
// checked against physics (docs/30): the output torque through the final drive and wheel
// radius explains the acceleration with the def rolling resistance and the truck's mass.
// The first trailer's wheel brake torques come from the trailer vehicle the truck points to.
json read_vehicle_drivetrain(uintptr_t actor,const json& schema,uint32_t wheels,uint32_t trailer_wheels) {
    if(!schema.contains("vehicle_drivetrain")) return {{"available",false},{"reason","not_in_schema"}};
    const auto& s=schema.at("vehicle_drivetrain");
    const auto offset=[&](const char* name) {return s.at(name).get<uintptr_t>();};
    auto missing=[](const char* reason) {return json{{"available",false},{"reason",reason}};};
    uintptr_t vehicle{},physics{},instruments{},brakes{};
    // The retarder ratio and engine brake live in the player actor; 1.61 schemas reach it
    // through the vehicle (instruments_offset), 1.62.3.3 reads it directly (fields.json evidence).
    const bool from_actor=s.value("instruments_object",std::string("vehicle_pointer"))=="actor";
    if(from_actor) instruments=actor;
    if(!read_memory(actor+schema.at("vehicle_physics").at("actor_vehicle_offset").get<uintptr_t>(),vehicle) || !vehicle ||
       !read_memory(vehicle+offset("physics_offset"),physics) || !physics ||
       (!from_actor && (!read_memory(vehicle+offset("instruments_offset"),instruments) || !instruments)) ||
       !read_memory(physics+offset("wheel_brake_torque_pointer_offset"),brakes) || !brakes)
        return missing("drivetrain_unavailable");
    json result={{"available",true},{"phase","sdk_frame_end"},{"source","vehicle_physics_memory"}};
    const std::pair<const char*,uintptr_t> fields[]{
        {"engine_speed_radps",physics+offset("engine_speed_offset")},
        {"output_shaft_speed_radps",physics+offset("output_shaft_speed_offset")},
        {"engine_torque_nm",physics+offset("engine_torque_offset")},
        {"output_torque_nm",physics+offset("output_torque_offset")},
        {"gear_ratio",physics+offset("gear_ratio_offset")},
        {"clutch",physics+offset("clutch_offset")},
        {"retarder_level",instruments+offset("retarder_level_offset")},
        {"engine_brake",instruments+offset("engine_brake_offset")}};
    for(const auto& [name,address]:fields) {
        float value{};
        if(!read_memory(address,value) || !std::isfinite(value) || std::abs(value)>1e7f) return missing("invalid_drivetrain_value");
        result[name]=value;
    }
    json torque=json::array();
    for(uint32_t i=0;i<std::min<uint32_t>(wheels,16);++i) {
        float value{};
        if(!read_memory(brakes+i*sizeof(float),value) || !std::isfinite(value) || std::abs(value)>1e7f) return missing("invalid_wheel_brake_torque");
        torque.push_back(value);
    }
    result["wheel_brake_torque_nm"]=std::move(torque);
    // The attached trailer is a vehicle of the same kind: same physics and brake layout.
    json trailer_torque=json::array();
    uintptr_t trailer{},trailer_physics{},trailer_brakes{};
    if(trailer_wheels && s.contains("trailer_vehicle_offset") &&
       read_memory(vehicle+offset("trailer_vehicle_offset"),trailer) && trailer &&
       read_memory(trailer+offset("physics_offset"),trailer_physics) && trailer_physics &&
       read_memory(trailer_physics+offset("wheel_brake_torque_pointer_offset"),trailer_brakes) && trailer_brakes) {
        for(uint32_t i=0;i<std::min<uint32_t>(trailer_wheels,16);++i) {
            float value{};
            if(!read_memory(trailer_brakes+i*sizeof(float),value) || !std::isfinite(value) || std::abs(value)>1e7f) {trailer_torque=json::array();break;}
            trailer_torque.push_back(value);
        }
    }
    result["trailer_wheel_brake_torque_nm"]=std::move(trailer_torque);
    return result;
}

json read_vehicle_physics(uintptr_t actor,const json& schema) {
    const auto& s=schema.at("vehicle_physics");
    const auto offset=[&](const char* name) {return s.at(name).get<uintptr_t>();};
    auto missing=[](const char* reason) {return json{{"available",false},{"reason",reason}};};
    uintptr_t vehicle{},body{},backend{},member{},vtable{};
    if(!read_memory(actor+offset("actor_vehicle_offset"),vehicle) || !vehicle ||
       !read_memory(vehicle+offset("vehicle_body_offset"),body) || !body ||
       !read_memory(body+offset("body_backend_offset"),backend) || !backend ||
       !read_memory(backend,vtable)) return missing("physics_body_unavailable");
    if(vtable!=reinterpret_cast<uintptr_t>(GetModuleHandleW(nullptr))+offset("backend_vtable_rva"))
        return missing("physics_backend_type_not_supported");
    uint32_t flags{}; uintptr_t local_address=backend+offset("backend_mass_pose_offset");
    if(!read_memory(backend+offset("backend_flags_offset"),flags)) return missing("physics_flags_unavailable");
    if(flags&s.at("buffered_mass_flag").get<uint32_t>()) {
        uintptr_t buffer{};
        if(!read_memory(backend+offset("backend_buffer_offset"),buffer) || !buffer) return missing("physics_buffer_unavailable");
        local_address=buffer+offset("buffer_mass_pose_offset");
    }
    PxPose local{},world{};std::array<float,3> shift{};CellPosition origin{};
    if(!read_memory(local_address,local) || !read_memory(backend+offset("backend_world_pose_offset"),world) ||
       !read_memory(vehicle+offset("vehicle_origin_shift_offset"),shift) ||
       !read_memory(body+offset("body_member_offset"),member)) return missing("physics_pose_unavailable");
    if(member && !read_memory(member+offset("member_origin_offset"),origin)) return missing("physics_origin_unavailable");
    Quat q_local{},q_world{};Vec p_local{},p_world{};
    if(!decode(local,q_local,p_local) || !decode(world,q_world,p_world)) return missing("invalid_physics_transform");
    for(float x:shift) if(!std::isfinite(x)) return missing("invalid_vehicle_origin_shift");
    if(!std::isfinite(origin.x) || !std::isfinite(origin.y) || !std::isfinite(origin.z)) return missing("invalid_physics_origin");
    // PhysX: actor_world = mass_world * inverse(mass_local).
    // SCS: vehicle_world = actor_world * Translation(-origin_shift).
    Quat rotation=multiply(q_world,conjugate(q_local));
    Vec position=add(p_world,rotate(rotation,negate(p_local)));
    position=add(position,{origin.x+512.0*origin.cx,origin.y,origin.z+512.0*origin.cz});
    position=add(position,rotate(rotation,{-shift[0],-shift[1],-shift[2]}));
    return {{"available",true},{"pose_physics",{{"position_m",position},{"quaternion_wxyz",rotation},{"coordinate_space","world"}}},
        {"mass_center_local_m",add(p_local,{shift[0],shift[1],shift[2]})},
        {"origin_shift",shift},{"phase","sdk_frame_end"},{"source","physx_body_with_scs_origin_shift"}};
}
}
