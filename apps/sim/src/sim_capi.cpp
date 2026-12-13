// C ABI over the simulator (sim.hpp) for Python's ctypes (python/ets2sim.py), the way
// apps/sysid/lateral_capi.cpp serves lane_test.py. One handle per environment; not thread-safe per
// handle. Functions return 0 on success and nonzero on failure (sim_last_error() then says why).
#include "sim.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <cstring>
#include <exception>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
thread_local std::string last_error;
struct Handle {
    std::unique_ptr<sim::Sim> sim;
    std::map<std::string,double> overrides;
};
template<class F> int guarded(F&& f) {
    try {f();return 0;}
    catch(const std::exception& e) {last_error=e.what();return 1;}
}
// Scenario fields settable by name (sim_set); applied over the preset at the next reset.
void apply(sim::Scenario& s,const std::string& key,double v) {
    auto& t=s.traffic_params;
    if(key=="lanes") s.lanes=int(v);
    else if(key=="curves") s.curves=v!=0;
    else if(key=="road_length_m") s.road_length_m=v;
    else if(key=="traffic") s.traffic=v!=0;
    else if(key=="density_per_km_lane") t.density_per_km_lane=v;
    else if(key=="truck_share") t.truck_share=v;
    else if(key=="fit_followers") t.fit_followers=v!=0;
    else if(key=="traffic_headway_scale") {
        if(!(std::isfinite(v) && v>0)) throw std::runtime_error("traffic_headway_scale must be positive");
        t.headway_scale=v;
    }
    else if(key=="ego_lane") s.ego_lane=int(v);
    else if(key=="ego_speed_kmh") s.ego_speed_kmh=v;
    else if(key=="lead_side") {
        if(v!=-1 && v!=0 && v!=1) throw std::runtime_error("lead_side must be -1, 0 or 1");
        s.lead_side=int(v);
    }
    else if(key=="lead_gap_m") s.lead_gap_m=v;
    else if(key=="lead_speed_mps") s.lead_speed_mps=v;
    else if(key=="lead_length_m") s.lead_length_m=v;
    else if(key=="lead_trailer") s.lead_trailer=v!=0;
    else if(key=="follower_gap_m") s.follower.gap_m=v;
    else if(key=="follower_speed_mps") s.follower.speed_mps=v;
    else if(key=="follower_length_m") s.follower.length_m=v;
    else if(key=="follower_heavy") s.follower.heavy=v!=0;
    else if(key=="set_speed_kmh") s.set_speed_kmh=v;
    else if(key=="set_speed_min_kmh") s.set_speed_min_kmh=v;
    else if(key=="set_speed_max_kmh") s.set_speed_max_kmh=v;
    else if(key=="time_gap_s") s.time_gap_s=v;
    else if(key=="episode_s") s.episode_s=v;
    else if(key=="decision_dt_s") s.decision_dt_s=v;
    else if(key=="lane_only") s.lane_only=v!=0;
    else if(key=="check_lane_entries") s.check_lane_entries=v!=0;
    else if(key=="speed_limit_kmh") s.speed_limit_kmh=v;
    else if(key=="speed_limit_tolerance") s.speed_limit_tolerance=v;
    else if(key=="speed_limit_margin_mps") s.speed_limit_margin_mps=v;
    else if(key=="signal_cost") s.signal_cost=v;
    else if(key=="setting_cost") s.setting_cost=v;
    else if(key=="progress_weight") s.progress_weight=v;
    else if(key=="lane_change_cost") s.lane_change_cost=v;
    else if(key=="ttc_limit_s") s.ttc_limit_s=v;
    else if(key=="ttc_weight") s.ttc_weight=v;
    else if(key=="terminal_penalty") s.terminal_penalty=v;
    else if(key=="keep_right_cost") s.keep_right_cost=v;
    else if(key=="keep_right_clear_m") s.keep_right_clear_m=v;
    else if(key=="time_gap_min_s") s.time_gap_min_s=v;
    else if(key=="time_gap_max_s") s.time_gap_max_s=v;
    else if(key=="ego_mass_kg") s.ego_mass_kg=v;
    else if(key=="ego_mass_prior_kg") s.ego_mass_prior_kg=v;
    else if(key=="ego_power_w") s.ego_power_w=v;
    // Traffic ranges.
    else if(key=="car_v0_min_kmh") t.car_v0_kmh[0]=v;
    else if(key=="car_v0_max_kmh") t.car_v0_kmh[1]=v;
    else if(key=="truck_v0_min_kmh") t.truck_v0_kmh[0]=v;
    else if(key=="truck_v0_max_kmh") t.truck_v0_kmh[1]=v;
    else if(key=="car_length_min_m") t.car_length[0]=v;
    else if(key=="car_length_max_m") t.car_length[1]=v;
    else if(key=="tractor_length_min_m") t.tractor_length[0]=v;
    else if(key=="tractor_length_max_m") t.tractor_length[1]=v;
    else if(key=="trailer_length_min_m") t.trailer_length[0]=v;
    else if(key=="trailer_length_max_m") t.trailer_length[1]=v;
    else if(key=="van_share") t.van_share=v;
    else if(key=="truck_time_gap_min_s") t.truck_time_gap_s[0]=v;
    else if(key=="truck_time_gap_max_s") t.truck_time_gap_s[1]=v;
    // Domain randomization (sim.hpp Randomization): randomize 0/1, then the ranges as
    // dr_<name>_min / dr_<name>_max, and dr_mass_prior_error.
    else if(key=="randomize") s.randomization.enabled=v!=0;
    else if(key=="dr_mass_prior_error") s.randomization.mass_prior_error=v;
    else {
        auto& r=s.randomization;
        const std::pair<const char*,double*> ranges[]{
            {"dr_density_per_km_lane",r.density_per_km_lane},{"dr_truck_share",r.truck_share},
            {"dr_car_v0_low_kmh",r.car_v0_low_kmh},{"dr_car_v0_width_kmh",r.car_v0_width_kmh},
            {"dr_truck_v0_low_kmh",r.truck_v0_low_kmh},{"dr_truck_v0_width_kmh",r.truck_v0_width_kmh},
            {"dr_length_scale",r.length_scale},{"dr_ego_mass_kg",r.ego_mass_kg},{"dr_time_gap_s",r.time_gap_s},
            {"dr_van_share",r.van_share}};
        for(const auto& [name,range]:ranges) {
            const std::string n=name;
            if(key==n+"_min") {range[0]=v;return;}
            if(key==n+"_max") {range[1]=v;return;}
        }
        throw std::runtime_error("Unknown scenario key "+key);
    }
}
void outputs(const sim::Sim& s,float* obs,unsigned char* mask) {
    if(obs) std::memcpy(obs,s.observation().data(),sizeof(float)*sim::obs_size);
    if(mask) for(int i=0;i<sim::ActionCount;++i) mask[i]=s.mask()[size_t(i)];
}
}

extern "C" {
// policy: 0 external (the caller's actions), 1 the behavior tree (behavior_tree: its file, or
// null/empty for the repo's config/behavior.xml), 2 IDM+MOBIL (Sim::idm_mobil_action). Returns
// nullptr on failure. Handles are independent; one process may hold several (not thread-safe per
// handle), and separate processes each load their own DLL.
__declspec(dllexport) void* sim_create(int policy,const char* behavior_tree) {
    try {
        sim::Sim::Config config;
        config.policy=policy==1?sim::Sim::Policy::BehaviorTree:policy==2?sim::Sim::Policy::IdmMobil:sim::Sim::Policy::External;
        if(behavior_tree) config.behavior_tree=behavior_tree;
        auto h=std::make_unique<Handle>();
        h->sim=std::make_unique<sim::Sim>(config);
        return h.release();
    } catch(const std::exception& e) {last_error=e.what();return nullptr;}
}
__declspec(dllexport) const char* sim_last_error() {return last_error.c_str();}
__declspec(dllexport) void sim_destroy(void* handle) {delete static_cast<Handle*>(handle);}
__declspec(dllexport) int sim_obs_size() {return sim::obs_size;}
__declspec(dllexport) int sim_action_count() {return sim::ActionCount;}
__declspec(dllexport) const char* sim_action_name(int action) {return sim::action_name(action);}
// A scenario field for the following resets (see apply above); key "clear" drops all overrides.
__declspec(dllexport) int sim_set(void* handle,const char* key,double value) {
    auto& h=*static_cast<Handle*>(handle);
    return guarded([&] {
        const std::string k=key?key:"";
        if(k=="clear") {h.overrides.clear();return;}
        sim::Scenario probe;apply(probe,k,value);   // unknown keys fail here
        h.overrides[k]=value;
    });
}
// Optional measured lead speeds at 2 Hz, starting one sample after the
// initial speed. The scenario owns its copy for this episode only.
__declspec(dllexport) int sim_reset_with_lead(void* handle,unsigned long long seed,int scenario,float* obs,unsigned char* mask,
                                             const double* speeds,int count) {
    auto& h=*static_cast<Handle*>(handle);
    return guarded([&] {
        auto s=sim::preset(scenario,seed);
        for(const auto& [k,v]:h.overrides) apply(s,k,v);
        if(count<0 || (count && (!speeds || s.lead_gap_m<0))) throw std::runtime_error("lead trace needs an observed leader");
        for(int i=0;i<count;++i)
            if(!(speeds[i]>=0 && std::isfinite(speeds[i]))) throw std::runtime_error("invalid lead speed");
        if(count) s.lead_trace_mps.assign(speeds,speeds+count);
        h.sim->reset(seed,s);
        outputs(*h.sim,obs,mask);
    });
}
// obs: sim_obs_size() floats, mask: sim_action_count() bytes (either may be null).
__declspec(dllexport) int sim_reset(void* handle,unsigned long long seed,int scenario,float* obs,unsigned char* mask) {
    return sim_reset_with_lead(handle,seed,scenario,obs,mask,nullptr,0);
}
__declspec(dllexport) int sim_step_with_limits(void* handle,int action,float* obs,unsigned char* mask,double* reward,int* terminated,int* truncated,
                                               double cruise_cap_mps,double accel_cap_mps2) {
    auto& h=*static_cast<Handle*>(handle);
    return guarded([&] {
        if(!(cruise_cap_mps>=0)) throw std::runtime_error("cruise cap must be nonnegative");
        if(!(std::isfinite(accel_cap_mps2) || accel_cap_mps2==INFINITY)) throw std::runtime_error("invalid acceleration limit");
        const auto r=h.sim->step(action,cruise_cap_mps,accel_cap_mps2);
        outputs(*h.sim,obs,mask);
        if(reward) *reward=r.reward;
        if(terminated) *terminated=r.terminated;
        if(truncated) *truncated=r.truncated;
    });
}
__declspec(dllexport) int sim_step(void* handle,int action,float* obs,unsigned char* mask,double* reward,int* terminated,int* truncated) {
    return sim_step_with_limits(handle,action,obs,mask,reward,terminated,truncated,INFINITY,INFINITY);
}
// The last step's decision in policy terms (Sim::teacher_action): the behavior tree's lane change
// wish, IDM+MOBIL's action, or the caller's action. 0 after reset.
__declspec(dllexport) int sim_teacher_action(void* handle) {return static_cast<Handle*>(handle)->sim->teacher_action();}
// What IDM+MOBIL would do now (Sim::idm_mobil_action), for any policy.
__declspec(dllexport) int sim_idm_mobil_action(void* handle) {return static_cast<Handle*>(handle)->sim->idm_mobil_action();}
// out[0..21]: time s, distance m (along the followed lane), mean speed m/s, lane changes started,
// done, interrupted, minimum TTC s (inf: never closing on a lead), collisions, off-road frames,
// reward sum, decisions, control steps, lane index, set speed m/s, time gap s, speed m/s, time out
// of the rightmost lane s, time charged by the keep-right term s, time with the signal on and no
// lane change moving over s, speed and time gap actions taken, speed limit m/s (0 none), set speed
// ceiling m/s. 22..24: follower braking due to ego (summed m/s, peak m/s^2),
// absolute acceleration variation m/s^2. 25..26: original traffic's total time
// lost and observed vehicle-seconds. 27..30: most recent lane change start
// and completion (episode time and distance, -1 if none). Writes at most n.
__declspec(dllexport) int sim_metrics(void* handle,double* out,int n) {
    const auto& s=*static_cast<Handle*>(handle)->sim;
    const auto& m=s.metrics();
    const double values[]{m.time_s,m.distance_m,m.mean_speed(),double(m.lane_changes_started),double(m.lane_changes_done),
                            double(m.lane_changes_interrupted),m.min_ttc_s,double(m.collisions),double(m.offroad),m.reward,
                            double(m.decisions),double(m.control_steps),double(s.lane_index()),s.set_speed(),s.time_gap(),s.ego().v,
                            m.out_of_right_s,m.keep_right_s,m.signal_idle_s,double(m.setting_actions),s.speed_limit(),s.set_speed_ceiling(),
                            m.follower_braking_mps,m.peak_follower_braking_mps2,m.accel_variation_mps2,
                            m.traffic_delay_s,m.traffic_vehicle_s,m.last_start_s,m.last_start_m,m.last_done_s,m.last_done_m};
    const int count=std::min(n,int(std::size(values)));
    for(int i=0;i<count;++i) out[i]=values[i];
    return count;
}
}
