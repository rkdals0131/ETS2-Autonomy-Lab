#include "city/vector_pool.hpp"
#include <algorithm>

#define CITY_API extern "C" __declspec(dllexport)

using city::Pool;

// 정책이 읽는 장면과 평가자가 읽는 원본 차량 상태는 별도 버퍼다.
struct Request {
    int32_t index,objects;
    double t,v,steer,previous_time;
    int32_t lever,intent,safety_limits;
};
struct State {
    double t,distance,x,y,z,yaw,v,a,hitch,applied;
    int64_t path;
    int32_t collisions,red,emergencies,done;
    const char* end;
};

CITY_API Pool* city_vec_create(int slots,int threads) {
    if(slots<1 || threads<1) return nullptr;
    try {return new Pool(slots,slots==1?0:std::min(threads,slots));} catch(...) {return nullptr;}
}
CITY_API void city_vec_destroy(Pool* pool) {delete pool;}
CITY_API const char* city_vec_error(Pool* pool) {return pool->error.c_str();}

CITY_API int city_vec_configure(Pool* pool,int slot,int argc,const char* const* argv,int safety_limits) {
    return city::call(pool,[&]{pool->configure(slot,argc,argv,safety_limits!=0);});
}

CITY_API int city_vec_step(Pool* pool,Request* rows,int* count,const uint8_t* active) {
    return city::call(pool,[&]{
        pool->step(active);
        *count=int(pool->waiting.size());
        for(int i=0;i<*count;++i) {
            const int j=pool->waiting[i];
            const auto& slot=pool->slots[j];
            const auto& s=slot.sim->requested()->data;
            rows[i]={j,int32_t(s.at("objects").size()),s.at("t"),s.at("ego").at("v"),s.at("ego").at("steer"),
                     slot.observation->previous_time(),slot.lever,slot.intent,slot.safety_limits};
        }
    });
}

// 호출자가 고정한 텐서 버퍼에 직접 쓴다. 메모리에서 읽는 장면은 PlannerCore의 원본이다.
CITY_API int city_vec_pack(Pool* pool,int count,int width,float* dst,policy_observation::Details* details) {
    return city::call(pool,[&]{
        static_assert(std::is_standard_layout_v<policy_observation::Observation>);
        if(count!=int(pool->waiting.size()) || (width!=policy_observation::observation_width && width!=policy_observation::driving_width))
            throw std::invalid_argument("신경망 관측 버퍼 크기가 요청과 다릅니다.");
        pool->workers.run(pool->waiting.size(),[&](size_t i) {
            const auto& slot=pool->slots[pool->waiting[i]];
            auto* out=std::construct_at(reinterpret_cast<policy_observation::Observation*>(dst+i*width));
            slot.observation->pack(slot.sim->requested()->data,*out,details[i],true,
                                   width==policy_observation::driving_width?std::construct_at(reinterpret_cast<policy_observation::Cruise*>(out+1)):nullptr);
        });
    });
}

// 관측 대조 시험이나 명시적인 장면 덤프에만 사용한다. 배치 추론에서는 호출하지 않는다.
CITY_API int city_vec_scene(Pool* pool,int index,const char** data) {
    return city::call(pool,[&]{
        const auto& slot=pool->slots.at(index);
        if(!slot.sim || !slot.sim->requested()) throw std::logic_error("이 슬롯은 장면을 요청하지 않았습니다.");
        pool->diagnostic=slot.sim->requested()->data.dump();
        *data=pool->diagnostic.c_str();
    });
}

// 종단 가치용 표본은 차로·교통 객체와 경로의 나머지 점을 직렬화하지 않는다.
CITY_API int city_vec_sample(Pool* pool,int index,const char** data) {
    return city::call(pool,[&]{
        const auto& slot=pool->slots.at(index);
        if(!slot.sim || !slot.sim->requested()) throw std::logic_error("대기 중인 장면이 없습니다.");
        const auto& s=slot.sim->requested()->data;
        nlohmann::json sample;
        for(const auto key:{"t","pose","ego","stop","road_end"})
            if(s.contains(key)) sample[key]=s.at(key);
        const auto& route=s.at("route");
        sample["route"]=nlohmann::json::array();
        if(route.size()>=2) sample["route"]={route[0],route[1]};
        pool->diagnostic=sample.dump();
        *data=pool->diagnostic.c_str();
    });
}

CITY_API int city_vec_submit(Pool* pool,int count,int steps,const float* trajectory,const float* controls,
                              const int32_t* levers,const uint8_t* all_zero,const int32_t* intent) {
    return city::call(pool,[&]{
        if(count!=int(pool->waiting.size())) throw std::invalid_argument("대기 중인 슬롯 수와 응답 수가 다릅니다.");
        if(steps<1 || steps>80) throw std::invalid_argument("제어열은 1~80개 시점이어야 합니다.");
        pool->submit(steps,trajectory,controls,levers,all_zero,intent);
    });
}

CITY_API int city_vec_state(Pool* pool,int slot,State* state) {
    return city::call(pool,[&]{
        const auto& s=pool->slots.at(slot);
        if(!s.sim) throw std::logic_error("아직 시작하지 않은 슬롯입니다.");
        const auto& m=s.sim->metrics();
        const auto e=s.sim->ego();
        const auto lat=s.sim->lateral_now();
        *state={s.sim->time(),m.distance_m,e.x,e.y,e.z,e.yaw,e.v,e.a,e.hitch,lat.applied,lat.path_id,
            m.collisions,m.red_violations,m.acc_emergencies,s.finished,m.end_reason.c_str()};
    });
}

// Evaluation only. The observation and state ABIs stay unchanged.
CITY_API int city_vec_measures(Pool* pool,int index,const char** data) {
    return city::call(pool,[&]{
        const auto& slot=pool->slots.at(index);
        if(!slot.sim || slot.branch) throw std::logic_error("아직 실행하지 않은 분기입니다.");
        const auto& m=slot.sim->branch_measures();
        pool->diagnostic=nlohmann::json{
            {"allowed_m",m.allowed_m},{"overspeed_m",m.overspeed_m},{"headway_deficit_m_s",m.headway_deficit_m_s},
            {"following_s",m.following_s},{"entry_fraction",m.entry_fraction},{"front_shortfall_m",m.front_shortfall_m},{"rear_shortfall_m",m.rear_shortfall_m},
            {"induced_decel",m.induced_decel},{"offset_m_s",m.offset_m_s},{"lane_s",m.lane_s},
            {"center_fraction_s",m.center_fraction_s},{"exit_shortfall_m",m.exit_shortfall_m},{"exit_fraction",m.exit_fraction},
            {"passing_idle_s",m.passing_idle_s},{"acceleration_sq_s",m.acceleration_sq_s},{"lateral_peak",m.lateral_peak},
            {"entries",m.entries}}.dump();
        *data=pool->diagnostic.c_str();
    });
}

CITY_API int city_vec_hard_brakes(Pool* pool,int slot,int32_t* count) {
    return city::call(pool,[&]{
        const auto& s=pool->slots.at(slot);
        if(!s.sim) throw std::logic_error("아직 시작하지 않은 슬롯입니다.");
        *count=s.sim->metrics().hard_brakes();
    });
}

// 시각화 워커에서만 읽는다. 정책 입력 버퍼에는 넣지 않는다.
CITY_API int city_vec_dashboard(Pool* pool,int index,double* data) {
    return city::call(pool,[&]{
        const auto& slot=pool->slots.at(index);
        if(!slot.sim) throw std::logic_error("시작하지 않은 슬롯입니다.");
        const auto& drive=slot.sim->powertrain();
        data[0]=drive.gear;
        data[1]=drive.applied.brake;
        data[2]=drive.applied.throttle;
    });
}

CITY_API int city_vec_branch_mode(Pool* pool,int index,int safety_limits) {
    return city::call(pool,[&]{
        auto& slot=pool->slots.at(index);
        if(!slot.branch) throw std::logic_error("분기 직후에만 모드를 바꿀 수 있습니다.");
        slot.safety_limits=safety_limits!=0;
    });
}

CITY_API int city_vec_assertive(Pool* pool,int index) {
    return city::call(pool,[&]{
        auto& slot=pool->slots.at(index);
        if(!slot.branch) throw std::logic_error("분기 직후에만 교통 성향을 바꿀 수 있습니다.");
        slot.assertive=true;
    });
}

CITY_API int city_vec_snapshot_copy(Pool* pool,int source,int target,const char* out,double duration) {
    return city::call(pool,[&]{
        if(out && !(duration>0 && std::isfinite(duration))) throw std::invalid_argument("분기 기록에는 양의 주행 시간이 필요합니다.");
        pool->snapshot_copy(source,target);
        if(out) {
            auto& branch=pool->slots[target];
            branch.branch_out=out;
            branch.branch_duration=duration;
        }
    });
}
