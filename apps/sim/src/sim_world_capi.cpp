// C ABI over planning/sim_world.hpp for Python's ctypes (apps/learn/sim_world/native.py). One handle per planner;
// a handle keeps the last prepared scene's lanes and hypotheses for the calls that read them. Functions
// return 0 on success and nonzero on failure (sim_world_error() then says why).
#include "planning/sim_world.hpp"
#include "policy_observation.hpp"
#include <cstdio>
#include <cstdint>
#include <exception>
#include <string>
#include <vector>

#if defined(_WIN32)
#define SIM_WORLD_API extern "C" __declspec(dllexport)
#else
#define SIM_WORLD_API extern "C" __attribute__((visibility("default")))
#endif

namespace mw=planning::sim_world;

namespace {
struct Handle {
    mw::Params params;
    mw::Lanes lanes;
    std::vector<mw::LaneInfo> info;
    mw::Hypotheses hyp;
    std::size_t times=0;
    std::string error;
};
template<class F> int guarded(Handle* h,F&& f) {
    try {f();return 0;}
    catch(const std::exception& e) {h->error=e.what();return 1;}
}
}  // namespace

SIM_WORLD_API int sim_world_param_count() {return mw::kParamCount;}
SIM_WORLD_API int sim_world_seed_param_count() {return mw::kSeedParamCount;}
SIM_WORLD_API void sim_world_default_params(double* out) {mw::params_to(mw::Params{},out);}

SIM_WORLD_API void* sim_world_create() {return new Handle;}
SIM_WORLD_API void sim_world_destroy(void* h) {delete static_cast<Handle*>(h);}
SIM_WORLD_API const char* sim_world_error(void* h) {return static_cast<Handle*>(h)->error.c_str();}

// pts [P, 2] of every lane in a row, lane_end [L] the running end index; lane_info [L, 3]: width (m), on the
// route, a junction lane; objects [O, 9]: x, y, yaw, v, length, width, a, the chunk of the lane matched before
// (-1 none) and its half width; times [T]. sizes out: the dense lane points and the hypotheses.
SIM_WORLD_API int sim_world_prepare(void* hp,const double* params,const double* pts,const std::int64_t* lane_end,int n_lanes,
                                const double* lane_info,const double* objects,int n_objects,const double* times,int n_times,
                                std::int64_t* sizes) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        h->params=mw::params_from(params);
        std::vector<std::vector<mw::Pt>> lanes(static_cast<std::size_t>(n_lanes));
        h->info.assign(std::size_t(n_lanes),{});
        std::int64_t begin=0;
        for(int i=0;i<n_lanes;++i) {
            auto& l=lanes[std::size_t(i)];
            for(std::int64_t k=begin;k<lane_end[i];++k) l.push_back({pts[2*k],pts[2*k+1]});
            begin=lane_end[i];
            h->info[std::size_t(i)]={lane_info[3*i],lane_info[3*i+1]!=0,lane_info[3*i+2]!=0};
        }
        h->lanes=mw::build_lanes(lanes,h->params,h->info);
        std::vector<mw::Object> obj(static_cast<std::size_t>(n_objects));
        for(int o=0;o<n_objects;++o) {
            const double* r=objects+9*o;
            obj[std::size_t(o)]={r[0],r[1],r[2],r[3],r[4],r[5],r[6],int(r[7]),r[8]};
        }
        const std::vector<double> t(times,times+n_times);
        h->times=std::size_t(n_times);
        h->hyp=mw::predict_objects(h->lanes,obj,t,h->params);
        std::int64_t dense=0;
        for(const auto& d:h->lanes.dense_xy) dense+=std::int64_t(d.size());
        sizes[0]=dense;
        sizes[1]=std::int64_t(h->hyp.count());
    });
}

// The dense lane points [P, 2] in lane order.
SIM_WORLD_API int sim_world_lane_points(void* hp,double* xy) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        for(const auto& lane:h->lanes.dense_xy)
            for(const auto& p:lane) {*xy++=p[0];*xy++=p[1];}
    });
}

// Hypotheses: centres [H, T, 2], yaw [H, T], half sizes [H, 2], owner [H], speed [H].
SIM_WORLD_API int sim_world_objects(void* hp,double* cen,double* yaw,double* half,std::int64_t* owner,double* speed) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        const auto& y=h->hyp;
        for(std::size_t i=0;i<y.cen.size();++i) {cen[2*i]=y.cen[i][0];cen[2*i+1]=y.cen[i][1];}
        std::copy(y.yaw.begin(),y.yaw.end(),yaw);
        for(std::size_t i=0;i<y.half.size();++i) {half[2*i]=y.half[i][0];half[2*i+1]=y.half[i][1];}
        std::copy(y.owner.begin(),y.owner.end(),owner);
        std::copy(y.speed.begin(),y.speed.end(),speed);
    });
}

// Per object: the chunk of its match along a lane (-1 none) [O] and the projection there [O, 2].
SIM_WORLD_API int sim_world_matches(void* hp,std::int64_t* chunk,double* q) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        const auto& y=h->hyp;
        std::copy(y.match_chunk.begin(),y.match_chunk.end(),chunk);
        for(std::size_t i=0;i<y.match_q.size();++i) {q[2*i]=y.match_q[i][0];q[2*i+1]=y.match_q[i][1];}
    });
}

// q: rows s, d, cos, sin of q_stride floats each, the dense lane points from the row start. real_out [6, N]:
// width, left, right, edge_left, edge_right, v_ref; flags_out [5, N]: junction, covered, own_on, left_on, right_on.
SIM_WORLD_API int sim_world_stations(void* hp,const double* pf_s,const double* pf_heading,int n,const float* q,std::int64_t q_stride,
                                 double set_speed,double speed_limit,double* real_out,std::uint8_t* flags_out) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        const auto st=mw::build_stations(h->lanes,h->info,pf_s,pf_heading,std::size_t(n),q,std::size_t(q_stride),set_speed,speed_limit,h->params);
        const std::vector<double>* real[6]={&st.width,&st.left,&st.right,&st.edge_left,&st.edge_right,&st.v_ref};
        for(int r=0;r<6;++r) std::copy(real[r]->begin(),real[r]->end(),real_out+std::size_t(r)*std::size_t(n));
        const std::vector<std::uint8_t>* flag[5]={&st.junction,&st.covered,&st.own_on,&st.left_on,&st.right_on};
        for(int r=0;r<5;++r) std::copy(flag[r]->begin(),flag[r]->end(),flags_out+std::size_t(r)*std::size_t(n));
    });
}

// The path frame's stations of route [R, 2]: at most max_n into xy [N, 2], heading [N], s [N]; n_out and
// length_out: their count and the route's reach past the drive axle's projection.
SIM_WORLD_API int sim_world_path(void* hp,const double* route,int n_route,double behind_m,double ahead_m,double station_m,std::int64_t max_n,
                             double* xy,double* heading,double* s,std::int64_t* n_out,double* length_out) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        std::vector<mw::Pt> r(static_cast<std::size_t>(n_route));
        for(int i=0;i<n_route;++i) r[std::size_t(i)]={route[2*i],route[2*i+1]};
        const auto ps=mw::path_stations(r,behind_m,ahead_m,station_m);
        if(std::int64_t(ps.s.size())>max_n) throw std::length_error("path frame stations past the output size");
        for(std::size_t k=0;k<ps.s.size();++k) {xy[2*k]=ps.xy[k][0];xy[2*k+1]=ps.xy[k][1];heading[k]=ps.h[k];s[k]=ps.s[k];}
        *n_out=std::int64_t(ps.s.size());
        *length_out=ps.length_given;
    });
}

// pf_xy [N, 2], targets [B, N], lines [B] (NaN none), v_ref [N]; out [B, horizon, 2].
SIM_WORLD_API int sim_world_tracker_seed(void* hp,const double* params,const double* pf_xy,const double* pf_heading,const double* pf_s,int n,
                                     const double* targets,const double* lines,int b,const double* v_ref,double v0,double a0,double delta0,
                                     double* out) {
    auto* h=static_cast<Handle*>(hp);
    return guarded(h,[&] {
        mw::tracker_seed(mw::seed_params_from(params),pf_xy,pf_heading,pf_s,std::size_t(n),targets,lines,std::size_t(b),v_ref,v0,a0,delta0,out);
    });
}

// 현재 관측·과거 상태·이미 선택한 궤적만 받는다. 단건 추론도 호출자가 마련한 버퍼에 쓴다.
SIM_WORLD_API policy_observation::History* observation_history_create() {
    try {return new policy_observation::History;} catch(...) {return nullptr;}
}
SIM_WORLD_API void observation_history_destroy(policy_observation::History* history) {delete history;}

// 단건 실행기에서도 제출한 응답만 도시 풀과 같은 History에 반영한다.
SIM_WORLD_API int observation_remember(policy_observation::History* history,const char* json,char* error,size_t size) {
    try {
        const auto data=nlohmann::json::parse(json);
        history->remember(data.at(0),data.at(1),data.at(2));
        return 0;
    } catch(const std::exception& e) {
        std::snprintf(error,size,"%s",e.what());
        return -1;
    }
}

SIM_WORLD_API int observation_pack(const policy_observation::History* history,const char* json,float* dst,size_t width,int64_t* ids,char* error,size_t size) {
    try {
        if(width!=policy_observation::observation_width && width!=policy_observation::driving_width) throw std::invalid_argument("신경망 관측 버퍼 크기가 다릅니다.");
        auto* out=std::construct_at(reinterpret_cast<policy_observation::Observation*>(dst));
        auto* cruise=width==policy_observation::driving_width?std::construct_at(reinterpret_cast<policy_observation::Cruise*>(out+1)):nullptr;
        policy_observation::Details details{};
        const auto input=nlohmann::json::parse(json);
        if(history) history->pack(input.at("scene"),*out,details,input.at("road_input"),cruise);
        else policy_observation::History::observe(input,*out,details,cruise);
        std::copy_n(details.ids,details.count,ids);
        return int(details.count);
    } catch(const std::exception& e) {
        std::snprintf(error,size,"%s",e.what());
        return -1;
    }
}
